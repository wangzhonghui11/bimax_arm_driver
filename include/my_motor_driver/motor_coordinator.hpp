#ifndef MOTOR_COORDINATOR_HPP
#define MOTOR_COORDINATOR_HPP
#include "bimax_msgs/msg/motor_command.hpp"
#include "motor_driver.hpp"
#include "rclcpp/rclcpp.hpp"
#include "bimax_msgs/msg/robot_command.hpp"
#include "bimax_msgs/msg/robot_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "my_motor_driver/srv/normal_command.hpp"
#include <vector>
#include <string>
#include <mutex>
#include <unordered_map>
#include <future>
#include "std_srvs/srv/set_bool.hpp"  // 使用ROS标准布尔服务
#include <queue>
struct MotorInfo {
    float position;
    float velocity;
    float torque;
    uint8_t status;
};

struct MotorControlParams {
    int id;
    float q;    // 目标位置
    float dq;   // 目标速度
    float tau;  // 目标扭矩
    float kp;   // 刚度系数
    float kd;   // 阻尼系数
};
class MotorThreadPool {
public:
    explicit MotorThreadPool(size_t threads = 4);
    ~MotorThreadPool();

    template<class F>
    auto enqueue(F&& f) -> std::future<decltype(f())>;

    void shutdown();

private:
    std::vector<std::thread> workers_;
    std::queue<std::function<void()>> tasks_;
    std::mutex queue_mutex_;
    std::condition_variable condition_;
    bool stop_;
};

class MotorCoordinator : public rclcpp::Node {
public:
    MotorCoordinator();
    ~MotorCoordinator();

private:
    // ROS接口
    rclcpp::Subscription<bimax_msgs::msg::RobotCommand>::SharedPtr cmd_sub_;
    rclcpp::Publisher<bimax_msgs::msg::RobotState>::SharedPtr state_pub_;
    rclcpp::Service<my_motor_driver::srv::NormalCommand>::SharedPtr command_service_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr lifter_control_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr lifter_state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr arm_state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 硬件驱动
    MotorThreadPool pool_;
    ArmCanopenGroup left_arm_device_;
    ArmCanopenGroup right_arm_device_;

    // 状态变量
    float left_lifter_position_ = 0;
    float right_lifter_position_ = 0;
    float left_lifter_velocity_ = 0;
    float right_lifter_velocity_ = 0;
    float left_lifter_torque_ = 0;
    float right_lifter_torque_ = 0;
    int current_arm_mode_ = -1;
    bool is_stop_get_state_ = false;
    bool isUpdate=true;
    // 其他成员变量
    std::unordered_map<std::string, MotorInfo> motor_info_map_;
    std::unordered_map<std::string, std::string> motor_name_to_id_;

    // 初始化方法
    void initROSInterfaces();
    bool initHardware();

    // 核心控制逻辑
    void commandCallback(const bimax_msgs::msg::RobotCommand::SharedPtr msg);
    void handleLifterControl(const bimax_msgs::msg::RobotCommand::SharedPtr msg);
    bool switchControlMode(int new_mode);
    void executeControlCommands(const bimax_msgs::msg::RobotCommand::SharedPtr msg);

    // 状态发布
    void publishMotorState();
    void publishJointStates(const bimax_msgs::msg::RobotState& state_msg);
    // 使用明确的5参数版本（无默认参数）
    // 辅助方法
    void lifterStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void handleServiceCommand(
        const std::shared_ptr<my_motor_driver::srv::NormalCommand::Request> req,
        std::shared_ptr<my_motor_driver::srv::NormalCommand::Response> res);
        
    void handleImpedanceControl(const bimax_msgs::msg::RobotCommand::SharedPtr msg);

    // 异步状态获取
    // template<typename DeviceT>
    // std::tuple<std::vector<float>, std::vector<float>, std::vector<float>>
    // getMotorStatesAsync(DeviceT& device) {
    //     auto pos_future = pool_.enqueue([&device]() { return device.getPositions(); });
    //     auto vel_future = pool_.enqueue([&device]() { return device.getVelocities(); });
    //     auto tor_future = pool_.enqueue([&device]() { return device.getTorques(); });
    //     return std::make_tuple(pos_future.get(), vel_future.get(), tor_future.get());
    // }
};

// 模板实现必须放在头文件中
template<class F>
auto MotorThreadPool::enqueue(F&& f) -> std::future<decltype(f())> {
    using return_type = decltype(f());
    
    auto task = std::make_shared<std::packaged_task<return_type()>>(
        std::forward<F>(f)
    );
    
    std::future<return_type> res = task->get_future();
    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        if(stop_) throw std::runtime_error("enqueue on stopped ThreadPool");
        tasks_.emplace([task](){ (*task)(); });
    }
    condition_.notify_one();
    return res;
}

#endif // MOTOR_COORDINATOR_HPP