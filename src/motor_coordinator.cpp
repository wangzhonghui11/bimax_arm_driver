#include "motor_coordinator.hpp"
#include <chrono>
#include <cmath>
#include "bimax_msgs/msg/motor_state.hpp"
using namespace std::chrono_literals;
// ========== MotorThreadPool 实现 ==========
MotorThreadPool::MotorThreadPool(size_t threads) : stop_(false) {
    for(size_t i = 0; i < threads; ++i) {
        workers_.emplace_back([this] {
            for(;;) {
                std::function<void()> task;
                {
                    std::unique_lock<std::mutex> lock(queue_mutex_);
                    condition_.wait(lock, [this] { 
                        return stop_ || !tasks_.empty(); 
                    });
                    if(stop_ && tasks_.empty()) return;
                    task = std::move(tasks_.front());
                    tasks_.pop();
                }
                task();
            }
        });
    }
}

MotorThreadPool::~MotorThreadPool() {
    shutdown();
}

void MotorThreadPool::shutdown() {
    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        stop_ = true;
        while(!tasks_.empty()) {
            tasks_.pop();
        }
    }
    condition_.notify_all();
}

// ========== MotorCoordinator 实现 ==========
MotorCoordinator::MotorCoordinator() 
    : Node("motor_coordinator"),
      pool_(4),
      left_arm_device_(5, {1,2}, get_logger()),
      right_arm_device_(6, {4,5,6}, get_logger())
{
    initROSInterfaces();
    if (!initHardware()) {
        RCLCPP_FATAL(get_logger(), "Hardware initialization failed!");
        rclcpp::shutdown();
        return;
    }
    timer_ = create_wall_timer(20ms, std::bind(&MotorCoordinator::publishMotorState, this));
    RCLCPP_INFO(get_logger(), "Motor coordinator initialized");
}

MotorCoordinator::~MotorCoordinator() {
    pool_.shutdown();
    timer_->cancel();
}
bimax_msgs::msg::MotorState createMotorState(int id = 0, float q = 0.0f, float dq = 0.0f, float ddq = 0.0f, float tau = 0.0f )
    {
        bimax_msgs::msg::MotorState m;
        m.id = id;
        m.q = q;
        m.dq = dq;
        m.ddq = ddq;
        m.tau = tau;
        return m;
    }
void MotorCoordinator::initROSInterfaces() {
    // 命令订阅 (使用Best Effort QoS)
    rclcpp::QoS command_qos(1);
    command_qos.best_effort();
    cmd_sub_ = create_subscription<bimax_msgs::msg::RobotCommand>(
        "/bimaxArmCommandValues", command_qos,
        std::bind(&MotorCoordinator::commandCallback, this, std::placeholders::_1));

    // 状态发布
    state_pub_ = create_publisher<bimax_msgs::msg::RobotState>("/bimaxArmStateValues", 10);

    // 服务接口
    command_service_ = create_service<my_motor_driver::srv::NormalCommand>(
        "/motor_coordinator/command",
        std::bind(&MotorCoordinator::handleServiceCommand, this, 
                 std::placeholders::_1, std::placeholders::_2));

    // 升降机构接口
    lifter_control_pub_ = create_publisher<sensor_msgs::msg::JointState>(
        "/device/control/lifter_driver", 10);
    lifter_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/device/state/lifter_driver", 10,
        std::bind(&MotorCoordinator::lifterStateCallback, this, std::placeholders::_1));

    // 机械臂状态接口
    arm_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
        "/device/state/arm_driver", 10);
}

bool MotorCoordinator::initHardware() {
    if (!left_arm_device_.init()) {
        RCLCPP_ERROR(get_logger(), "Left arm device initialization failed");
        return false;
    }
    if (!right_arm_device_.init()) {
        RCLCPP_ERROR(get_logger(), "Left arm device initialization failed");
        return false;
    }
    return true;
}

void MotorCoordinator::commandCallback(const bimax_msgs::msg::RobotCommand::SharedPtr msg) {
    // 1. 处理升降机构控制
    handleLifterControl(msg);

    // 2. 模式切换检查
    if (msg->motor_command[1].mode != current_arm_mode_) {
        if (!switchControlMode(msg->motor_command[1].mode)) {
            return;
        }
    }

    // 3. 执行控制命令
    executeControlCommands(msg);
}

void MotorCoordinator::handleLifterControl(const bimax_msgs::msg::RobotCommand::SharedPtr msg) {
    auto lifter_msg = sensor_msgs::msg::JointState();
    lifter_msg.position.push_back(msg->motor_command[0].q);
    lifter_msg.position.push_back(msg->motor_command[4].q);
    lifter_control_pub_->publish(lifter_msg);
}

bool MotorCoordinator::switchControlMode(int new_mode) {
    is_stop_get_state_ = true;
    bool success = false;
    isUpdate = true;
    switch (new_mode) {
        case 0: // 轮廓位置模式
            isUpdate = false;
            left_arm_device_.setprofilePositionMode();
            right_arm_device_.setprofilePositionMode();
            RCLCPP_INFO(get_logger(), "Switched to mode %d", new_mode);
            success=1;
            break;
        case 1: // 插补位置模式
            success = left_arm_device_.setinterPosMode();
            break;
        case 2: // 同步位置模式
            success = left_arm_device_.setCyclicSyncPositionMode();
            break;
        case 3: // 阻抗模式
            success = left_arm_device_.setCyclicSyncTorqueMode();
            break;
        default:
            RCLCPP_ERROR(get_logger(), "Unknown control mode: %d", new_mode);
            return false;
    }

    if (success) {
        current_arm_mode_ = new_mode;
        RCLCPP_INFO(get_logger(), "Switched to mode %d", new_mode);
    } else {
        RCLCPP_ERROR(get_logger(), "Failed to switch to mode %d", new_mode);
    }

    is_stop_get_state_ = false;
    return success;
}

void MotorCoordinator::executeControlCommands(const bimax_msgs::msg::RobotCommand::SharedPtr msg) {
    std::vector<std::future<bool>> results;
    // 左臂控制 (电机1-2)
    // 左臂控制 (电机1-2)
    for (int i = 0; i <2; ++i) {
        const auto& cmd = msg->motor_command[i + 1];
        float sign = (i == 0) ? 1.0f : -1.0f;        
        switch (current_arm_mode_) {
            case 0: // 轮廓位置模式
                results.push_back(pool_.enqueue([this, i, sign,cmd]() {
                    return left_arm_device_.setprofileTargetPosition(5, i+1,sign*cmd.q);
                }));
                break;
            case 1: // 插补模式
                results.push_back(pool_.enqueue([this, i, sign,cmd]() {
                    return left_arm_device_. setPositionModeValue(i, sign*cmd.q);
                }));
                break;
            case 2: // 同步位置模式
                results.push_back(pool_.enqueue([this, i, sign,cmd]() {
                    return left_arm_device_.setPositionModeValue(i, sign*cmd.q);
                }));
                break;
            case 3: // 阻抗模式
                 handleImpedanceControl(msg);
                break;
        }
    }
    // 右臂控制 (电机4-6)
    for (int i = 0; i <3; ++i) {
        const auto& cmd = msg->motor_command[i + 5];
        float sign = (i == 1) ? -1.0f : 1.0f;
        switch (current_arm_mode_) {
            case 0: // 轮廓位置模式
                results.push_back(pool_.enqueue([this, i, sign,cmd]() {
                    return right_arm_device_.setprofileTargetPosition(6, i+4,sign*cmd.q);
                }));
                break;
            case 1: // 插补模式
                // results.push_back(pool_.enqueue([this, i, cmd,sign]() {
                //     return right_arm_device_. setPositionModeValue(i, sign*cmd.q);
                // }));
                break;
            case 2: // 同步位置模式
                // results.push_back(pool_.enqueue([this, i, sign,cmd]() {
                //     return right_arm_device_.setPositionModeValue(i, sign*cmd.q);
                // }));
                break;
            case 3: // 阻抗模式
                 break;
        }
    }
    // 检查执行结果
    for (auto& fut : results) {
        if (!fut.get()) {
            RCLCPP_ERROR(get_logger(), "Command execution failed");
        }
    }
}

void MotorCoordinator::publishMotorState() {
    if (is_stop_get_state_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, 
                           "Motor state retrieval is stopped");
        return;
    }
    auto state_msg = bimax_msgs::msg::RobotState();
        state_msg.motor_state.push_back(createMotorState(
            0, left_lifter_position_, left_lifter_velocity_, 0.0f, left_lifter_torque_
        ));
    // 获取左臂状态
    auto [left_pos, left_vel, left_tor] = left_arm_device_.getMotorStatesAsync();
    for (size_t i = 0; i < 3; ++i)
        {
            float pos = (i == 0) ? left_pos[i] : -left_pos[i];
            float vel = (i == 0) ? left_vel[i] : -left_vel[i];
            float tau = (i == 0) ? left_tor[i] : -left_tor[i];
            state_msg.motor_state.push_back(createMotorState(i + 1, pos, vel, 0.0f, tau));
        }
    auto [right_pos, right_vel, right_tor] = right_arm_device_.getMotorStatesAsync();
        state_msg.motor_state.push_back(createMotorState(
            4, right_lifter_position_, right_lifter_velocity_, 0.0f, right_lifter_torque_
        ));
    // 填充状态消息

    for (size_t i = 0; i < 3; ++i)
        {
            float pos = (i == 0||i==2) ? right_pos[i] : -right_pos[i];
            float vel = (i == 0||i==2) ? right_vel[i] : -right_vel[i];
            float tau = (i == 0||i==2) ? right_tor[i] : -right_tor[i];
            state_msg.motor_state.push_back(createMotorState(i + 5, pos, vel, 0.0f, tau));
        }

    // 发布状态
    state_pub_->publish(state_msg);

    // 同时发布为JointState格式
    publishJointStates(state_msg);

}

void MotorCoordinator::publishJointStates(const bimax_msgs::msg::RobotState& state_msg) {
    auto joint_msg = sensor_msgs::msg::JointState();
    
    // 添加机械臂状态
    for (const auto& state : state_msg.motor_state) {
        joint_msg.position.push_back(state.q);
        joint_msg.velocity.push_back(state.dq);
        joint_msg.effort.push_back(state.tau);
    }
    
    arm_state_pub_->publish(joint_msg);
}



void MotorCoordinator::lifterStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
       if (msg->position.size() == 2 && msg->velocity.size() == 2 && msg->effort.size() == 2)
        {
            left_lifter_position_ = msg->position[0];
            right_lifter_position_ = msg->position[1];
            left_lifter_velocity_ = msg->velocity[0];
            right_lifter_velocity_ = msg->velocity[1];
            left_lifter_torque_ = msg->effort[0];
            right_lifter_torque_ = msg->effort[1];
        }
}

void MotorCoordinator::handleServiceCommand(
    const std::shared_ptr<my_motor_driver::srv::NormalCommand::Request> req,
    std::shared_ptr<my_motor_driver::srv::NormalCommand::Response> res)
{
    switch (req->idx) {
        case 0: // 测试命令
            res->result = "Test OK";
            break;
        case 1: // 显示电机参数
            left_arm_device_.showMotorRatio();
            res->result = "Motor ratios displayed";
            break;
        default:
            res->result = "Unknown command index: " + std::to_string(req->idx);
            RCLCPP_WARN(get_logger(), "%s", res->result.c_str());
    }
}

void MotorCoordinator::handleImpedanceControl(const bimax_msgs::msg::RobotCommand::SharedPtr msg) {
    // 1. 批量获取电机状态（异步）
    auto [positions, velocities, torques] = left_arm_device_.getMotorStatesAsync();

    // 2. 左臂电机ID配置
    const std::array<int, 2> LEFT_MOTOR_IDS = {1, 2}; // 电机ID 1和2
    const std::array<float, 2> TORQUE_LIMITS = {8.0f, 3.0f}; // 对应扭矩限制

    // 3. 处理每个电机命令
    for (const auto& cmd : msg->motor_command) {
        // 检查是否为左臂电机
        auto it = std::find(LEFT_MOTOR_IDS.begin(), LEFT_MOTOR_IDS.end(), cmd.id);
        if (it == LEFT_MOTOR_IDS.end()) continue;

        // 计算数组索引
        size_t idx = cmd.id - 1;
        float sign = (cmd.id == 1) ? 1.0f : -1.0f;

        // 4. 计算阻抗控制扭矩
        float pos_error = cmd.q - sign * positions[idx];
        float vel_error = cmd.dq - sign * velocities[idx];
        float torque = sign * (cmd.kp * pos_error + cmd.kd * vel_error + cmd.tau);

        // 5. 扭矩限幅
        float limit = TORQUE_LIMITS[idx];
        torque = std::clamp(torque, -limit, limit);

        // 6. 调试日志（限频输出）
        RCLCPP_INFO(get_logger(), 
            "Motor %d: T=%.3f, PosErr=%.3f, VelErr=%.3f (Target=%.3f, Actual=%.3f)",
            cmd.id, torque, pos_error, vel_error, cmd.q, sign * positions[idx]);

        // 7. 异步发送扭矩指令
        pool_.enqueue([this, idx, cmd, torque]() {
            try {
                if (!left_arm_device_.setCyclicSyncTorqueModeValue(idx, torque)) {
                    throw std::runtime_error("CAN write failed");
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Motor %d torque set error: %s", cmd.id, e.what());
            }
        });
     }
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotorCoordinator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}