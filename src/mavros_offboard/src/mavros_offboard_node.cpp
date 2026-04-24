#include <rclcpp/rclcpp.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>

using namespace std::chrono_literals;

// 任务状态机
enum class MissionState {
    WAITING,        // 等待连接与位置
    STREAMING,      // 持续发送期望值
    ARMING,         // 尝试解锁 + 切 OFFBOARD
    FLY_TO_POINT,   // 飞往
    HOVERING,       // 到达后悬停
    LANDING,        // 降落
    FINISHED        // 任务结束
};

class MavrosOffboard : public rclcpp::Node
{
public:
    MavrosOffboard() : Node("mavros_offboard")
    {
        // QoS 匹配 mavros
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

        // 订阅
        state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
            "/mavros/state", 10,
            std::bind(&MavrosOffboard::state_cb, this, std::placeholders::_1));

        local_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", qos,
            std::bind(&MavrosOffboard::local_pose_cb, this, std::placeholders::_1));

        // 发布
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mavros/setpoint_position/local", 10);

        // 服务客户端
        arm_client_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
        mode_client_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

        // 主定时器 20Hz
        timer_ = this->create_wall_timer(50ms, std::bind(&MavrosOffboard::timer_cb, this));

        last_request_ = this->now();
        RCLCPP_INFO(this->get_logger(), "✅ 定点 0 0 0.5 控制版已启动");
    }

private:
    // 状态机
    MissionState mission_state_ = MissionState::WAITING;

    // 飞控状态
    mavros_msgs::msg::State current_state_;
    geometry_msgs::msg::PoseStamped current_pose_;
    bool pose_received_ = false;

    // 悬停计时
    rclcpp::Time hover_start_time_;
    rclcpp::Time last_request_;

    // 安全停止
    bool stop_auto_ = false;

    // ====================== 1. 只加这个函数 ======================
    void set_target_pose(geometry_msgs::msg::PoseStamped& target_pose, double x, double y, double z)
    {
        target_pose.pose.position.x = x;
        target_pose.pose.position.y = y;
        target_pose.pose.position.z = z;
    }

    // 订阅回调
    void state_cb(const mavros_msgs::msg::State::SharedPtr msg)
    {
        current_state_ = *msg;
        if(current_state_.mode == "STABILIZED")
            stop_auto_ = true;
    }

    void local_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        current_pose_ = *msg;
        pose_received_ = true;
    }

    // 判断是否到达目标点（0.1米误差）
    bool is_reached(double tx, double ty, double tz)
    {
        double dx = current_pose_.pose.position.x - tx;
        double dy = current_pose_.pose.position.y - ty;
        double dz = current_pose_.pose.position.z - tz;
        return sqrt(dx*dx + dy*dy + dz*dz) < 0.1;
    }

    // 主循环
    void timer_cb()
    {
        if(stop_auto_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "🛑 已手动切STABILIZED，自动控制已停止");
            return;
        }
        if (!current_state_.connected || !pose_received_) {
            return;
        }

        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.stamp = this->now();
        target_pose.header.frame_id = "map";
        target_pose.pose.orientation.w = 1.0;

        // ====================== 状态机 ======================
        switch (mission_state_)
        {
            case MissionState::WAITING:
                mission_state_ = MissionState::STREAMING;
                RCLCPP_INFO(this->get_logger(), "📶 开始发送控制流");
                break;

            case MissionState::STREAMING:
                // 先流到 0 0 0.5
                set_target_pose(target_pose, 0.0, 0.0, 0.5);

                static int cnt = 0;
                if (++cnt > 100) {
                    mission_state_ = MissionState::ARMING;
                    RCLCPP_INFO(this->get_logger(), "🔐 准备解锁切 OFFBOARD");
                }
                break;

            case MissionState::ARMING:
                set_target_pose(target_pose, 0.0, 0.0, 0.5);

                if (this->now() - last_request_ > 2s)
                {
                    if (current_state_.mode != "OFFBOARD") {
                        auto mode_req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                        mode_req->custom_mode = "OFFBOARD";
                        mode_client_->async_send_request(mode_req);
                    } else if (!current_state_.armed) {
                        auto arm_req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
                        arm_req->value = true;
                        arm_client_->async_send_request(arm_req);
                    }
                    last_request_ = this->now();
                }

                if (current_state_.mode == "OFFBOARD" && current_state_.armed) {
                    mission_state_ = MissionState::FLY_TO_POINT;
                    RCLCPP_INFO(this->get_logger(), "✈️ 飞往目标点 0 0 0.5");
                }
                break;

            case MissionState::FLY_TO_POINT:
                // ====================== 2. 只改这一行 ======================
                set_target_pose(target_pose, 0.0, 0.0, 0.5);

                if (is_reached(0.0, 0.0, 0.5)) {
                    mission_state_ = MissionState::HOVERING;
                    hover_start_time_ = this->now();
                    RCLCPP_INFO(this->get_logger(), "✅ 已到达 0 0 0.5，开始悬停 5s");
                }
                break;

            case MissionState::HOVERING:
                set_target_pose(target_pose, 0.0, 0.0, 0.5);

                if (this->now() - hover_start_time_ > 5s) {
                    mission_state_ = MissionState::LANDING;
                    RCLCPP_INFO(this->get_logger(), "⬇️ 切换为 AUTO.LAND 自动降落");
                }
                break;

            case MissionState::LANDING:
                if (current_state_.mode != "AUTO.LAND")
                {
                    auto land_mode = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                    land_mode->custom_mode = "AUTO.LAND";
                    mode_client_->async_send_request(land_mode);
                }

                if (!current_state_.armed) {
                    mission_state_ = MissionState::FINISHED;
                }
                break;

            case MissionState::FINISHED:
                RCLCPP_INFO(this->get_logger(), "🏁 自动降落完成，任务结束！");
                rclcpp::shutdown();
                return;
        }

        pose_pub_->publish(target_pose);
    }

    // 成员变量
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MavrosOffboard>());
    rclcpp::shutdown();
    return 0;
}
