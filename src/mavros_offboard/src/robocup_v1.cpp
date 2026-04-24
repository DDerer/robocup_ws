//位置控制
//飞行不低于1.2
//投放不高于0.8
#include <rclcpp/rclcpp.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include "ros2_yolos_cpp/srv/detect_image.hpp"


using namespace std::chrono_literals;

// 任务状态机
enum class MissionState {

    WAITING,           // 等待连接与位置
    STREAMING,         // 持续发送期望值
    ARMING,            // 尝试解锁 + 切 OFFBOARD
    TAKEOFF,          // 起飞到1.4m
    HOVERING1,        // 到达后悬停

    MOVE_TO_QRCODE,     // 往前飞1.8m 到达二维码扫描
    HOVERING2,          // 到达后悬停

    MOVE_TO_OBSTA,       // 往前飞0.7m 然后绕半径1.8顺时针转
    TURNING,             // 绕半径1.8顺时针转

    MOVE_TO_POINT1,     // 往左飞1m 
    MOVE_TO_POINT2,     // 往前飞3.5m 
    DROP1,              //下降至0.7 xy不变
    PUT_1,              // 投放物料300g
    RISE1,              //上升回1.4 xy不变

    MOVE_TO_POINT3,     // 后退2.4m
    MOVE_TO_PICTURE1,   // 飞往图片靶param1  硬编码
    DROP2,              //下降至0.7 xy不变
    PUT_2,              // 投放物料150g
    RISE2,              //上升回1.4 xy不变

    MOVE_TO_PICTURE2,   // 飞往图片靶param2  硬编码
    DROP3,              //下降至0.7 xy不变
    PUT_3,              // 投放物料150g
    RISE3,              //上升回1.4 xy不变

    JUDGE1,             // 判断Y方向是否在1.4m附近(相对local_position) 若不是 则控制Y方向飞到这个位置 
    JUDGE2,             // 判断X方向是否在7.5m附近(相对local_position) 若不是 则控制X方向飞到这个位置 

    MOVE_TO_DETECT,     // 飞到合适的YOLO识别点
    DETECT,             // 检测获取微调距离
    WAITING_RESULT,     // 等待回调函数修改 mission_state_
    ADJUST,             // 微调
    PASSING_RING,       // 穿环

    JUDGE3,             // 判断X方向是否在1.5m附近(相对local_position) 若不是 则控制X方向飞到这个位置 
    RETURN_HOME,        // 回到原点  硬编码



    HOVERING3,       // 到达后悬停
    LANDING,        // 降落
    FINISHED        // 任务结束
};

int picture_num_1;
int picture_num_2;

int home_num; //1为左 2为右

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
        RCLCPP_INFO(this->get_logger(), "✅ offboard节点已启动");
        //
        detect_client_ = this->create_client<ros2_yolos_cpp::srv::DetectImage>("/yolos_detector/detect");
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

    // ====================== 完整状态机 ======================
    switch (mission_state_)
    {
        // 初始化
        case MissionState::WAITING:
            RCLCPP_INFO(this->get_logger(), "[状态] WAITING → 开始初始化控制流");
            mission_state_ = MissionState::STREAMING;
            break;

        case MissionState::STREAMING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] STREAMING → 预占位 (0,0,1.4)");
            set_target_pose(target_pose, 0.0, 0.0, 1.4);

            static int cnt = 0;
            if (++cnt > 100) {
                RCLCPP_INFO(this->get_logger(), "[状态] STREAMING → 准备解锁并切换OFFBOARD");
                mission_state_ = MissionState::ARMING;
            }
            break;

        case MissionState::ARMING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] ARMING → 等待解锁与OFFBOARD模式");
            set_target_pose(target_pose, 0.0, 0.0, 1.4);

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
                RCLCPP_INFO(this->get_logger(), "[状态] ARMING → 解锁成功，开始起飞");
                mission_state_ = MissionState::TAKEOFF;
            }
            break;

        case MissionState::TAKEOFF:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] TAKEOFF → 飞往起飞点 (0,0,1.4)");
            set_target_pose(target_pose, 0.0, 0.0, 1.4);

            if (is_reached(0.0, 0.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] TAKEOFF → 已到达起飞点");
                mission_state_ = MissionState::HOVERING1;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::HOVERING1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] HOVERING1 → 起飞点悬停中");
            set_target_pose(target_pose, 0.0, 0.0, 1.4);

            if (this->now() - hover_start_time_ > 3s) {
                RCLCPP_INFO(this->get_logger(), "[状态] HOVERING1 → 悬停结束，飞往二维码");
                mission_state_ = MissionState::MOVE_TO_QRCODE;
            }
            break;

        // 二维码
        case MissionState::MOVE_TO_QRCODE:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_QRCODE → 飞往二维码 (1.8,0,1.4)");
            set_target_pose(target_pose, 1.8, 0.0, 1.4);

            if (is_reached(1.8, 0.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_QRCODE → 已到达二维码位置");
                mission_state_ = MissionState::HOVERING2;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::HOVERING2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] HOVERING2 → 二维码悬停扫描");
            set_target_pose(target_pose, 1.8, 0.0, 1.4);

            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] HOVERING2 → 扫描完成，飞往障碍物点");
                mission_state_ = MissionState::MOVE_TO_OBSTA;
            }
            break;

        // 绕障
        case MissionState::MOVE_TO_OBSTA:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_OBSTA → 飞往障碍物点 (2.5,0,1.4)");
            set_target_pose(target_pose, 2.5, 0.0, 1.4);

            if (is_reached(2.5, 0.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_OBSTA → 已到达，前往投放点1");
                mission_state_ = MissionState::MOVE_TO_POINT1;
            }
            break;

        case MissionState::TURNING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] TURNING → 绕圈飞行中");
            break;

        // 投放航线
        case MissionState::MOVE_TO_POINT1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT1 → 飞往投放点1 (2.5,1.0,1.4)");
            set_target_pose(target_pose, 2.5, 1.0, 1.4);

            if (is_reached(2.5, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT1 → 已到达，前往投放点2");
                mission_state_ = MissionState::MOVE_TO_POINT2;
            }
            break;

        case MissionState::MOVE_TO_POINT2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT2 → 飞往投放点2 (6.0,1.0,1.4)");
            set_target_pose(target_pose, 6.0, 1.0, 1.4);

            if (is_reached(6.0, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT2 → 到达投放点，开始下降");
                mission_state_ = MissionState::DROP1;
            }
            break;

        case MissionState::DROP1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP1 → 下降至投放高度0.7m");
            set_target_pose(target_pose, 6.0, 1.0, 0.7);
            if (is_reached(6.0, 1.0, 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP1 → 已到达投放高度，开始投放");
                mission_state_ = MissionState::PUT_1;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_1 → 投放300g物料中");
            set_target_pose(target_pose, 6.0, 1.0, 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_1 → 投放完成，开始上升");
                mission_state_ = MissionState::RISE1;
            }
            break;

        case MissionState::RISE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE1 → 上升至安全高度1.4m");
            set_target_pose(target_pose, 6.0, 1.0, 1.4);
            if (is_reached(6.0, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE1 → 上升完成，前往返航点");
                mission_state_ = MissionState::MOVE_TO_POINT3;
            }
            break;

        case MissionState::MOVE_TO_POINT3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT3 → 飞往中转点 (3.6,1.0,1.4)");
            set_target_pose(target_pose, 3.6, 1.0, 1.4);

            if (is_reached(3.6, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT3 → 到达中转点，前往图片靶1");
                mission_state_ = MissionState::MOVE_TO_PICTURE1;
            }
            break;

        // 图片靶
        case MissionState::MOVE_TO_PICTURE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_PICTURE1 → 飞往图片靶%d", picture_num_1);
            set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4);

            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_PICTURE1 → 到达图片靶%d，开始下降", picture_num_1);
                mission_state_ = MissionState::DROP2;
            }
            break;

        case MissionState::DROP2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP2 → 图片靶1下降至0.7m");
            set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7);
            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP2 → 到达高度，开始投放");
                mission_state_ = MissionState::PUT_2;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_2 → 图片靶1投放150g物料");
            set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_2 → 投放完成，上升");
                mission_state_ = MissionState::RISE2;
            }
            break;

        case MissionState::RISE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE2 → 上升回安全高度1.4m");
            set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4);
            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE2 → 前往图片靶2");
                mission_state_ = MissionState::MOVE_TO_PICTURE2;
            }
            break;

        case MissionState::MOVE_TO_PICTURE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_PICTURE2 → 飞往图片靶%d", picture_num_2);
            set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4);

            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_PICTURE2 → 到达图片靶%d，开始下降", picture_num_2);
                mission_state_ = MissionState::DROP3;
            }
            break;

        case MissionState::DROP3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP3 → 图片靶2下降至0.7m");
            set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7);
            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP3 → 到达高度，开始投放");
                mission_state_ = MissionState::PUT_3;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_3 → 图片靶2投放150g物料");
            set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_3 → 投放完成，准备上升");
                mission_state_ = MissionState::RISE3;
            }
            break;

        case MissionState::RISE3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE3 → 上升回安全高度1.4m");
            set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4);
            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE3 → 全部投放结束，开始坐标校准");
                mission_state_ = MissionState::JUDGE1;
            }
            break;

        // 位置校准  
        case MissionState::JUDGE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE1 → 校准Y坐标至1.4");
            set_target_pose(target_pose, PICTURE[picture_num_2][0], 1.6, 1.4);

            if (is_reached(PICTURE[picture_num_2][0], 1.6, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE1 → Y坐标校准完成");
                mission_state_ = MissionState::JUDGE2;
            }
            break;

        case MissionState::JUDGE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE2 → 校准X坐标至7.5");
            set_target_pose(target_pose, 6.0, 1.6, 1.4);

            if (is_reached(6.0, 1.6, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE2 → 坐标校准完成，前往识别点");
                mission_state_ = MissionState::MOVE_TO_DETECT;
            }
            break;

        // YOLO 识别穿环  具体位置待测
        case MissionState::MOVE_TO_DETECT:
            RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_DETECT → 前往YOLO识别区域");
            mission_state_ = MissionState::DETECT;
            break;

        case MissionState::DETECT:
        {
            RCLCPP_INFO(this->get_logger(), "[状态] DETECT → 准备发送 YOLO 请求");
        
            // 1. 检查服务是否存在
            if (!detect_client_->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "检测服务不可用，重试中...");
                break; 
            }
        
            // 2. 创建请求（根据 srv 定义，Request 可能是空的）
            auto request = std::make_shared<ros2_yolos_cpp::srv::DetectImage::Request>();
        
            // 3. 发送异步请求，并绑定回调函数
            using ServiceResponseFuture = rclcpp::Client<ros2_yolos_cpp::srv::DetectImage>::SharedFuture;
            auto response_received_callback = [this](ServiceResponseFuture future) {
                auto response = future.get();
                if (response && response->distance_m.data.size() >= 2) {
                    // 获取你关心的两个参数
                    double planar_dist = response->distance_m.data[0];
                    double line_dist = response->distance_m.data[1];
                
                    RCLCPP_INFO(this->get_logger(), "获取数据成功: 平面距离=%.2f, 直线距离=%.2f", 
                                planar_dist, line_dist);
                
                    // 只有拿到有效数据后，才进入下一步状态
                    this->target_planar_dist_ = planar_dist; // 假设你有存数据的变量
                    this->target_line_dist_ = line_dist;
                    this->mission_state_ = MissionState::ADJUST;
                } else {
                    RCLCPP_ERROR(this->get_logger(), "检测失败或未发现目标，保持 DETECT 状态重试");
                    this->mission_state_ = MissionState::DETECT;
                }
            };
        
            // 执行异步调用
            detect_client_->async_send_request(request, response_received_callback);
        
            // 4. 进入等待状态，防止在回调回来之前重复发送请求
            mission_state_ = MissionState::WAITING_RESULT; 
            break;
        }
        
        case MissionState::WAITING_RESULT:
            // 这里什么都不做，单纯等待回调函数修改 mission_state_
            break;    

        case MissionState::ADJUST:  //根据偏移调整
            RCLCPP_INFO(this->get_logger(), "[状态] ADJUST → 位置姿态微调中");
            mission_state_ = MissionState::PASSING_RING;
            break;

        case MissionState::PASSING_RING:
            RCLCPP_INFO(this->get_logger(), "[状态] PASSING_RING → 执行穿环动作");

            set_target_pose(target_pose, 6.0, -2.0, 1.4);
            if (is_reached(6.0, -2, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE2 → 坐标校准完成，前往识别点");
                mission_state_ = MissionState::JUDGE3;
            }

            break;

        // 返航校准
        case MissionState::JUDGE3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE3 → 返航前校准X=1.5");
            set_target_pose(target_pose, 0.0, -2, 1.4);

            if (is_reached(0.0, -2, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE3 → 校准完成，开始返航");
                mission_state_ = MissionState::RETURN_HOME;
            }
            break;

        // 返航
        case MissionState::RETURN_HOME:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RETURN_HOME → 返航至起点 (0,0,1.4)");
            set_target_pose(target_pose, 0.0, HOME_POS[home_num], 1.4);

            if (is_reached(0.0, HOME_POS[home_num], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RETURN_HOME → 已回到起点");
                mission_state_ = MissionState::HOVERING3;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::HOVERING3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] HOVERING3 → 终点悬停等待降落");
            set_target_pose(target_pose, 0.0, HOME_POS[home_num], 1.4);

            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] HOVERING3 → 悬停结束，开始降落");
                mission_state_ = MissionState::LANDING;
            }
            break;

        // 降落结束
        case MissionState::LANDING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] LANDING → 自动降落中");
            if (current_state_.mode != "AUTO.LAND")
            {
                auto land_mode = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                land_mode->custom_mode = "AUTO.LAND";
                mode_client_->async_send_request(land_mode);
            }

            if (!current_state_.armed) {
                RCLCPP_INFO(this->get_logger(), "[状态] LANDING → 降落完成，任务即将结束");
                mission_state_ = MissionState::FINISHED;
            }
            break;

        case MissionState::FINISHED:
            RCLCPP_INFO(this->get_logger(), "🏁 全部任务圆满完成！");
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
    rclcpp::Client<ros2_yolos_cpp::srv::DetectImage>::SharedPtr detect_client_;
    
    // 定义存储结果的变量
    double target_planar_dist_ = 0.0;
    double target_line_dist_ = 0.0;


    // 4个图片靶坐标：[序号][0=X, 1=Y]
    const float PICTURE[4][2] = {
        {3.6, -1.6},   // 0号
        {1.8, -1.6},   // 1号
        {3.6,  1.6},   // 2号
        {1.8,  1.6}    // 3号
    };
    const float HOME_POS[3] = { 0, -1.6, 1.6 };//第一个不要 

};


// ====================== main 函数（已修复参数读取） ======================
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    // 读取参数（ROS2 Humble 正确写法）
    auto param_node = std::make_shared<rclcpp::Node>("param_reader");
    int param1 = 0;
    int param2 = 1;
    int param3 = 1;

    param_node->declare_parameter("param1", param1);
    param_node->declare_parameter("param2", param2);
    param_node->declare_parameter("param3", param3);

    param_node->get_parameter("param1", param1);
    param_node->get_parameter("param2", param2);
    param_node->get_parameter("param3", param3);


    picture_num_1 = param1;
    picture_num_2 = param2;
    home_num = param3;

    // RCLCPP_INFO(rclcpp::get_logger("main"), "=================================");
    // RCLCPP_INFO(rclcpp::get_logger("main"), "✅ 传入参数1 = %d", param1);
    // RCLCPP_INFO(rclcpp::get_logger("main"), "✅ 传入参数2 = %d", param2);
    // RCLCPP_INFO(rclcpp::get_logger("main"), "=================================");

    // 启动无人机节点
    auto drone_node = std::make_shared<MavrosOffboard>();
    rclcpp::spin(drone_node);

    rclcpp::shutdown();
    return 0;
}
