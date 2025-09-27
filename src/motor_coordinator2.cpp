#include "rclcpp/rclcpp.hpp"
#include "bimax_msgs/msg/motor_command.hpp"
#include "bimax_msgs/msg/motor_state.hpp"
#include "bimax_msgs/msg/robot_command.hpp"
#include "bimax_msgs/msg/robot_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "hrobot_motor_driver/srv/normal_command.hpp"

#include "std_srvs/srv/trigger.hpp"
#include <vector>
#include <string>
#include <mutex>
#include <cmath>
#include <unordered_map>
#include <chrono>
#include <thread>

// CANopen 电机驱动头文件
#include "hrobot_motor_driver/motor_coordinator.hpp"
#include "eu_harmonic.h"
#include <future>
#include <queue>

class MotorThreadPool {
public:
    explicit MotorThreadPool(size_t threads = 4) : stop(false) {
        for(size_t i = 0; i < threads; ++i) {
            workers.emplace_back([this] {
                for(;;) {
                    std::function<void()> task;
                    {
                        std::unique_lock<std::mutex> lock(queue_mutex);
                        condition.wait(lock, [this] { 
                            return stop || !tasks.empty(); 
                        });
                        if(stop && tasks.empty()) return;
                        task = std::move(tasks.front());
                        tasks.pop();
                    }
                    task();
                }
            });
        }
    }

    template<class F>
    auto enqueue(F&& f) -> std::future<decltype(f())> {
        using return_type = decltype(f());
        
        auto task = std::make_shared<std::packaged_task<return_type()>>(
            std::forward<F>(f)
        );
        
        std::future<return_type> res = task->get_future();
        {
            std::unique_lock<std::mutex> lock(queue_mutex);
            if(stop) throw std::runtime_error("enqueue on stopped ThreadPool");
            tasks.emplace([task](){ (*task)(); });
        }
        condition.notify_one();
        return res;
    }

    ~MotorThreadPool() {
        {
            std::unique_lock<std::mutex> lock(queue_mutex);
            stop = true;
        }
        condition.notify_all();
        for(std::thread &worker: workers) {
            if(worker.joinable()) {
                worker.join();
            }
        }
    }

    void shutdown() {
        {
            std::unique_lock<std::mutex> lock(queue_mutex);
            stop = true;
            // 清空任务队列
            while(!tasks.empty()) {
                tasks.pop();
            }
        }
        condition.notify_all();
    }

private:
    std::vector<std::thread> workers;
    std::queue<std::function<void()>> tasks;
    std::mutex queue_mutex;
    std::condition_variable condition;
    bool stop;
};
class ArmCanopenGroup
{
public:
    ArmCanopenGroup(const int& can_id, const std::vector<int>& motor_ids, rclcpp::Logger logger): can_id_(can_id), motor_ids_(motor_ids), logger_(logger)
    {
        // 额定扭矩，单位Nm
        // rated_torques_ = {9.6f, 5.0f, 2.4f, 9.6f, 5.0f, 2.4f};
        rated_torques_ = {14.0f, 6.8f, 1.6f, 14.0f, 6.8f, 1.6f};
    }

    bool init()
    {
        if (HARMONIC_SUCCESS != harmonic_initDLL(harmonic_DeviceType_Canable, can_id_, harmonic_Baudrate_1000,false))
        {
            RCLCPP_ERROR(logger_, "harmonic_init failed!");
            harmonic_freeDLL(can_id_);
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    }

    bool setTargetPosition(int motor_index, float position, bool isUpdate = true,huint32 motor_vel=0,huint32 motor_acc=0, huint32 motor_dec=0)
    {
        int result = harmonic_profilePositionControl(can_id_, motor_ids_[motor_index], radToPulse(position), vel, motor_acc, motor_dec, isRelative, isImmediately, isUpdate);
        if (HARMONIC_SUCCESS != result)
        {
            RCLCPP_ERROR(logger_, "Failed to set position for motor %d on CAN %d, error code: %d",
                motor_index, can_id_, result);
            return false;
        }
        return true;
    }

    bool setTargetTorque(int motor_index, float torque, bool isUpdate = true)
    {
        huint16 value = static_cast<huint16>(torque / rated_torques_[motor_index] * 1000.0f);
        int result = harmonic_profileTorqueControl(can_id_, motor_ids_[motor_index], value, slope, isUpdate);
        if (HARMONIC_SUCCESS != result)
        {
            RCLCPP_ERROR(logger_, "Failed to set torque for motor %d on CAN %d, error code: %d",
                motor_index, can_id_, result);
            return false;
        }
        return true;
    }
    
    std::vector<float> getPositions()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        std::vector<float> positions;

        for (int id : motor_ids_)
        {
            hint32 pos;
            int result = harmonic_getActualPos(can_id_, id, &pos);
            if (HARMONIC_SUCCESS != result)
            {
                RCLCPP_WARN(logger_, "Failed to get position for motor %d on CAN %d, error code: %d",
                    id, can_id_, result);
                positions.push_back(NAN);  // 或者填 0.0f
            }
            else
            {
                positions.push_back(pulseToRad(pos));
            }
        }
        return positions;
    }

    std::vector<float> getVelocities()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        std::vector<float> velocities;

        for (int id : motor_ids_)
        {
            hint32 vel;
            int result = harmonic_getActualVelocity(can_id_, id, &vel);
            if (HARMONIC_SUCCESS != result)
            {
                RCLCPP_WARN(logger_, "Failed to get velocity for motor %d on CAN %d, error code: %d",
                    id, can_id_, result);
                velocities.push_back(NAN);  // 或者填 0.0f
            }
            else
            {
                velocities.push_back(pulseToRad(vel));
            }
        }
        return velocities;
    }

    std::vector<float> getTorques()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        std::vector<float> torques;

        for (size_t i = 0; i < motor_ids_.size(); ++i)
        {
            hint16 torque;
            int result = harmonic_getActualTorque(can_id_, motor_ids_[i], &torque);
            if (HARMONIC_SUCCESS != result)
            {
                RCLCPP_WARN(logger_, "Failed to get torque for motor %d on CAN %d, error code: %d",
                    motor_ids_[i], can_id_, result);
                torques.push_back(NAN);  // 或者填 0.0f
            }
            else
            {
                torques.push_back(static_cast<float>(torque) / 1000.0f * rated_torques_[i]);
            }
        }
        return torques;
    }

    void showMotorRatio()
    {
        for (int id : motor_ids_)
        {
            huint32 pos;
            int result = harmonic_getGearRatioMotorRevolutions(can_id_, id, &pos);
            if (HARMONIC_SUCCESS != result)
            {
                RCLCPP_ERROR(logger_, "Failed to get ratio for motor %d on CAN %d, error code: %d",
                    id, can_id_, result);
            }
            else
            {
                RCLCPP_INFO(logger_, "The gear ratio of motor %d on CAN %d is: %d",id, can_id_, pos);
            }
        }
    }
    
    bool setinterPosMode()
    {
        for (int id : motor_ids_)
        {
            if (HARMONIC_SUCCESS != harmonic_setOperateMode(can_id_,id, harmonic_OperateMode_InterpolatedPosition))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(can_id_,id, itpv))
            {
                RCLCPP_ERROR(logger_, "SetInterpolationTimePeriodValue failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_,id, 0))
            {
                std::cout << "[test]setSyncCounter failed !" << std::endl;
                return -false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_,id, 0, (0x80 << 24) + 0x200 + id))
            {
                std::cout << "[test]setRPDOCobId failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_,id, 0, 0))
            {
                std::cout << "[test]setRPDOMaxMappedCount failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(can_id_,id, 0, type))
            {
                std::cout << "[test]setRPDOTransmitType failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(can_id_,id, 0, 0, (0x60C1 << 16) + 0x0120))
            {
                std::cout << "[test]setRPDOMapped failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_,id, 0, 1))
            {
                std::cout << "[test]setRPDOMaxMappedCount failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_,id, harmonic_NMTState_Reset_Node))
            {
                std::cout << "[test]setNodeState failed !" << std::endl;
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_,id, harmonic_NMTState_Start_Node))
            {
                std::cout << "[test]setNodeState failed !" << std::endl;
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_,id, 0, 0x200 + id))
            {
                std::cout << "[test]setRPDOCobId failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_,id, 0x06))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_,id, 0x07))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_,id, 0x0F))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_,id, 0x1F))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                return false;
            }
        }
    return true;
    }
    // 设置电机的同步力矩模式控制
    bool setCyclicSyncTorqueMode()
    {
        // 设置电机的同步力矩模式
        for (int id : motor_ids_)
        {
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setOperateMode(can_id_, id, harmonic_OperateMode_CyclicSyncTorque))
            {
                RCLCPP_ERROR(logger_, "SetOperateMode failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(can_id_, id, itpv))
            {
                RCLCPP_ERROR(logger_, "SetInterpolationTimePeriodValue failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_, id, 0))
            {
                RCLCPP_ERROR(logger_, "SetSyncCounter failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, (0x80 << 24) + 0x200 + id))
            {
                RCLCPP_ERROR(logger_, "SetRPDOCobId failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 0))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(can_id_, id, 0, type))
            {
                RCLCPP_ERROR(logger_, "SetRPDOTransmitType failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(can_id_, id, 0, 0, (0x6071 << 16) + 0x10))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMapped failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 1))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Reset_Node))
            {
                RCLCPP_ERROR(logger_, "SetNodeState failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Start_Node))
            {
                RCLCPP_ERROR(logger_, "SetNodeState failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, 0x200 + id))
            {
                RCLCPP_ERROR(logger_, "SetRPDOCobId failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x07))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x07 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x0F))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x0F failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            // if (HARMONIC_SUCCESS != harmonic_getActualTorque(can_id_, id, &startTor))
            // {
            //     RCLCPP_ERROR(logger_, "Harmonic_getActualTorque failed for motor %d on CAN %d", id, can_id_);
            //     return false;
            // }
        }
        return true;
    }

    // 设置电机的同步位置模式控制
    bool setCyclicSyncPositionMode()
    {
        // 设置电机的同步位置模式
        for (int id : motor_ids_)
        {
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setOperateMode(can_id_, id, harmonic_OperateMode_CyclicSyncPosition))
            {
                RCLCPP_ERROR(logger_, "SetOperateMode failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(can_id_, id, itpv))
            {
                RCLCPP_ERROR(logger_, "SetInterpolationTimePeriodValue failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_, id, 0))
            {
                RCLCPP_ERROR(logger_, "SetSyncCounter failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, (0x80 << 24) + 0x200 + id))
            {
                RCLCPP_ERROR(logger_, "SetRPDOCobId failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 0))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(can_id_, id, 0, type))
            {
                RCLCPP_ERROR(logger_, "SetRPDOTransmitType failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(can_id_, id, 1, 0, (0x607A << 16) + 0x020))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMapped failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 1))
            {
                RCLCPP_ERROR(logger_, "SetRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Reset_Node))
            {
                RCLCPP_ERROR(logger_, "SetNodeState failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Start_Node))
            {
                RCLCPP_ERROR(logger_, "SetNodeState failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, 0x200 + id))
            {
                RCLCPP_ERROR(logger_, "SetRPDOCobId failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x07))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x07 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x0F))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x0F failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            // if (HARMONIC_SUCCESS != harmonic_getActualPos(can_id_, id, &startPos))
            // {
            //     RCLCPP_ERROR(logger_, "getActualPos failed for motor %d on CAN %d", id, can_id_);
            //     return false;
            // }
        }
        return true;
    }

    bool setCyclicSyncTorqueModeValue(int motor_index, float torque)
    {
        int tor = static_cast<int>(torque / rated_torques_[motor_index] * 1000.0f);
        huint8 data[4];
        data[0] = (unsigned)tor & 0x000000ff;
        data[1] = ((unsigned)tor & 0x0000ff00) >> 8;
        data[2] = ((unsigned)tor & 0x00ff0000) >> 16;
        data[3] = ((unsigned)tor & 0xff000000) >> 24;
        
        if (HARMONIC_SUCCESS != harmonic_writeCanData(can_id_, 0x200 + motor_ids_[motor_index], data, 4))
        {
            RCLCPP_ERROR(logger_, "Failed to write CAN data for motor %d on CAN %d", motor_index, can_id_);
            return false;
        }
        if (isSync)
        {
            huint8 data[1] = {0};
            if (HARMONIC_SUCCESS != harmonic_writeCanData(can_id_, 0x80, data, 1))
            {
                RCLCPP_ERROR(logger_, "Failed to write sync data for motor %d on CAN %d", motor_index, can_id_);
                return false;
            }
        }
        return true;
    }

    // 设置电机的同步位置模式控制
    bool setPositionModeValue(int motor_index, float position)
    {
        int pos = radToPulse(position);
        huint8 data[4];
        data[0] = (unsigned)pos & 0x000000ff;
        data[1] = ((unsigned)pos & 0x0000ff00) >> 8;
        data[2] = ((unsigned)pos & 0x00ff0000) >> 16;
        data[3] = ((unsigned)pos & 0xff000000) >> 24;
        RCLCPP_INFO(logger_, "Failed to write CAN data for motor %d ", pos);
        if (HARMONIC_SUCCESS != harmonic_writeCanData(can_id_, 0x200 + motor_ids_[motor_index], data, 4))
        {
            RCLCPP_ERROR(logger_, "Failed to write CAN data for motor %d on CAN %d", motor_index, can_id_);
            return false;
        }
        if (isSync)
        {
            huint8 data[1] = {0};
            if (HARMONIC_SUCCESS != harmonic_writeCanData(can_id_, 0x80, data, 1))
            {
                RCLCPP_ERROR(logger_, "Failed to write sync data for motor %d on CAN %d", motor_index, can_id_);
                return false;
            }
        }
        return true;
    }

private:
    int can_id_;
    std::vector<int> motor_ids_;  // 电机CAN ID
    rclcpp::Logger logger_;
    std::mutex mtx_;  // 线程安全
    huint32 vel = 4000000;
    huint32 acc = 4000000;
    huint32 dec = 4000000;
    bool isRelative = false;    // 是否是相对位置
    bool isImmediately = true; // 是否立即生效
    // bool isTargetPositionUpdate = false;      // 是否采用更新位置模式
    // bool isTargetTorqueUpdate = false;      // 是否采用更新位置模式
    hint16 slope = 3000;         // 扭矩斜坡，千分之300/s
    // std::vector<float> current_positions_ = std::vector<float>(6, 0.0f);
    // std::vector<float> last_target_positions_ = std::vector<float>(6, 0.0f);
    // 额定扭矩
    std::vector<float> rated_torques_;

    huint8 id = 1;
    bool isSync = true;     // 是否采用同步方式
    huint8 type = isSync ? 0x01 : 0xFF;
    hint16 startTor = 0;    // 存放规划起始位置值
    int itpv = 1;          // 插补周期，单位ms
    int step = 1;           // 轨迹点步长

    static float pulseToRad(int val)
    {
        // return static_cast<float>(val) / 1000.0f * static_cast<float>(M_PI) / 180.0f;
        return static_cast<float>(val) / 6619136.0f * 2.0f * static_cast<float>(M_PI);
    }

    static int radToPulse(float rad)
    {
        // return static_cast<hint32>(rad * 180.0f / static_cast<float>(M_PI) * 1000.0f);
        return static_cast<hint32>(rad / (2.0f * static_cast<float>(M_PI)) * 6619136.0f);
    }

    // 可选：记录当前目标位置等状态
};

class MotorCoordinator : public rclcpp::Node
{
public:

    MotorCoordinator()
        : Node("motor_driver_node"), 
          pool_(4),
          left_arm_device_(0, {1}, this->get_logger()) // can1控制左臂(电机ID 1,2,3)
         // right_arm_device_(6, {4,5,6}, this->get_logger())   // can2控制右臂(电机ID 4,5,6)
    {
        rclcpp::QoS commandQosProfile(1); // depth = 1
        commandQosProfile.best_effort();
        commandQosProfile.durability_volatile();
        cmd_sub_ = this->create_subscription<bimax_msgs::msg::RobotCommand>
        (
            "/bimaxArmCommandValues", commandQosProfile,
            std::bind(&MotorCoordinator::commandCallback, this, std::placeholders::_1)
        );
        state_pub_ = this->create_publisher<bimax_msgs::msg::RobotState>("/bimaxArmStateValues", 10);
        // 初始化 Python 驱动调用的 ROS ServiceClient
        // brush_client_ = this->create_client<bimax_msgs::srv::LeftHandCommand>("/device/command/left_hand_driver");
        // lift_client_ = this->create_client<bimax_msgs::srv::LifterCommand>("/device/lifter_driver_service");
        command_service_ = this->create_service<hrobot_motor_driver::srv::NormalCommand>(
            "/motor_coordinator/command",
            std::bind(&MotorCoordinator::serverCommandCallback, this, std::placeholders::_1, std::placeholders::_2)
        );
        lifter_control_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/device/control/lifter_driver", 10);
        lifter_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>
        (
            "/device/state/lifter_driver", 10,
            std::bind(&MotorCoordinator::lifterStateCallback, this, std::placeholders::_1)
        );
        arm_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/device/state/arm_driver", 10);

        std::vector<std::string> motor_ids = {"2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12"};
        for (const auto& id : motor_ids)
        {
            std::string base = "motors." + id;

            // 显式声明嵌套参数
            this->declare_parameter(base + ".name", "");
            this->declare_parameter(base + ".type", "");
            this->declare_parameter(base + ".sub_id", -1);
            this->declare_parameter(base + ".can_id", -1);
            this->declare_parameter(base + ".control_pin", -1);

            MotorInfo info;
            info.name = this->get_parameter(base + ".name").as_string();
            info.type = this->get_parameter(base + ".type").as_string();
            info.sub_id = this->get_parameter(base + ".sub_id").as_int();
            info.can_id = this->get_parameter(base + ".can_id").as_int();
            info.control_pin = this->get_parameter(base + ".control_pin").as_int();
            motor_info_map[id] = info;
            motor_name_to_id[info.name] = id;
        }

        // 初始化canopen 驱动
        if (!left_arm_device_.init() )
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to init arm devices.");
            rclcpp::shutdown();
        }

        // 定时器：100Hz 获取电机位置并发布
        timer_ = this->create_wall_timer(std::chrono::milliseconds(10),std::bind(&MotorCoordinator::publishMotorState, this));
    }
    ~MotorCoordinator() {
        // 关闭线程池
        pool_.shutdown();
        RCLCPP_INFO(this->get_logger(), "Failed to init arm devices.");
        // 停止定时器
        timer_->cancel();
    }
private:
    rclcpp::Subscription<bimax_msgs::msg::RobotCommand>::SharedPtr cmd_sub_;
    rclcpp::Publisher<bimax_msgs::msg::RobotState>::SharedPtr state_pub_;

    rclcpp::Service<hrobot_motor_driver::srv::NormalCommand>::SharedPtr command_service_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr lifter_control_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr lifter_state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr arm_state_pub_;
    // rclcpp::Client<bimax_msgs::srv::LeftHandCommand>::SharedPtr brush_client_;
    // rclcpp::Client<bimax_msgs::srv::LifterCommand>::SharedPtr lift_client_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::unordered_map<std::string, MotorInfo> motor_info_map;
    std::unordered_map<std::string, std::string> motor_name_to_id;
    MotorThreadPool pool_;
    float left_lifter_position_ = 0;
    float right_lifter_position_ = 0;
    float left_lifter_velocity_ = 0;
    float right_lifter_velocity_ = 0;
    float left_lifter_torque_ = 0;
    float right_lifter_torque_ = 0;
    ArmCanopenGroup left_arm_device_;  // 左臂CAN设备
   // ArmCanopenGroup right_arm_device_; // 右臂CAN设备
    int current_arm_mode_ = -1;
    bool isStopGetState_ = false; // 停止获取位置标志

    template<typename DeviceT>
    std::tuple<std::vector<float>, std::vector<float>, std::vector<float>>
        getMotorStatesAsync(DeviceT& device) {
            auto pos_future = pool_.enqueue([&device]() { return device.getPositions(); });
            auto vel_future = pool_.enqueue([&device]() { return device.getVelocities(); });
            auto tor_future = pool_.enqueue([&device]() { return device.getTorques(); });
            
            return std::make_tuple(pos_future.get(), vel_future.get(), tor_future.get());
        }
    void handleImpedanceControl(const std::vector<MotorControlParams>& params) {
        //1. 批量获取所有设备状态
        auto [left_positions, left_velocities, left_torques] = getMotorStatesAsync(left_arm_device_);
       // auto [right_positions, right_velocities, right_torques] = getMotorStatesAsync(right_arm_device_);
        
        // 2. 数据验证
        if (left_positions.size() < 3 ) {
            RCLCPP_ERROR(get_logger(), "Invalid state data size: left=%zu, right=%zu", 
                    left_positions.size());
            return;
        }
        const int left_motor_ids[] = {1, 2, 3};
        // 3. 处理左臂电机（1,2,3）
        for (int motor_id : left_motor_ids) {
            size_t idx = motor_id - 1; // 电机ID 1→索引0, 2→1, 3→2
            
            // 查找左臂电机的参数
            const MotorControlParams* found_param = nullptr;
            for (const auto& param : params) {
                if (param.id == motor_id ) {
                    found_param = &param;
                    break;
                }
            }
            
            if (found_param == nullptr) {
                RCLCPP_WARN(get_logger(), "No control params for left motor %d", motor_id);
                continue;
            }
            
            const auto& param = *found_param;
            float sign = (motor_id == 1) ? 1.0f : -1.0f;
            
            float pos_error = param.q - sign * left_positions[idx];
            float vel_error = param.dq - sign * left_velocities[idx];
            float torque = param.kp * pos_error + param.kd * vel_error + param.tau;
            RCLCPP_INFO(get_logger(), "No control params for left motor torque %d",torque);
            // pool_.enqueue([this, idx, motor_id, sign, torque]() {
            //     if (!left_arm_device_.setTargetTorque(idx, sign * torque)) {
            //         RCLCPP_ERROR(this->get_logger(), 
            //                     "Failed to set torque for right motor %d", motor_id);
            //     }
            // });
        }
        
        // 右臂电机ID数组
        const int right_motor_ids[] = {5, 6, 7};

        for (int motor_id : right_motor_ids) {
            int idx = motor_id - 5; // 转换为设备索引：5→0, 6→1, 7→2
            
            // 查找右臂电机的参数
            const MotorControlParams* found_param = nullptr;
            for (const auto& param : params) {
                if (param.id == motor_id ) {
                    found_param = &param;
                    break;
                }
            }
            
            if (found_param == nullptr) {
                RCLCPP_WARN(get_logger(), "No control params for right motor %d", motor_id);
                continue;
            }
            
            // const auto& param = *found_param;
            // float sign = (motor_id == 5) ? 1.0f : -1.0f;
            
            // float pos_error = param.q - sign * right_positions[idx];
            // float vel_error = param.dq - sign * right_velocities[idx];
            // float torque = param.kp * pos_error + param.kd * vel_error + param.tau;
            
            // pool_.enqueue([this, idx, motor_id, sign, torque]() {
            //     if (!right_arm_device_.setTargetTorque(idx, sign * torque)) {
            //         RCLCPP_ERROR(this->get_logger(), 
            //                     "Failed to set torque for right motor %d", motor_id);
            //     }
            // });
        }
    }

    void commandCallback(const bimax_msgs::msg::RobotCommand::SharedPtr msg)
    {
        huint32 vel = 4000000;
        huint32 acc = 4000000;
        huint32 dec = 4000000;
        std::stringstream ss;
        // 电机控制信号是否是更新信号（不需要重新配置前置）
        bool isUpdate = true;
        std::vector<MotorControlParams> control_params;
        assert(msg->motor_command.size() == 8);

        for (size_t i = 0; i < msg->motor_command.size(); ++i) {
        MotorControlParams param;
        param.mode = msg->motor_command[i].mode;
        param.id = static_cast<int8_t>(i + 1);
        param.q = msg->motor_command[i].q;
        param.dq = msg->motor_command[i].dq;
        param.tau = msg->motor_command[i].tau;
        param.kp = msg->motor_command[i].kp;
        param.kd = msg->motor_command[i].kd;
        control_params.push_back(param);
        }
        // ss << "commandCallback received msg with " << msg->motor_command.size() << " commands: ";

        // for (const auto& cmd : msg->motor_command)
        // {git push origin arm_launch
        //     ss << "[id: " << cmd.id << ", position: " << cmd.q << "] ";
        // }
        // RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
        assert(msg->motor_command.size() == 8);
        // rclcpp::Time now = this->get_clock()->now();
        // // 消息时间
        // rclcpp::Time msg_time(msg->header.stamp);
        // // 计算延迟
        // rclcpp::Duration latency = now - msg_time;
        // double latency_ms = latency.seconds() * 1000.0;
        // RCLCPP_INFO(this->get_logger(), "接收时间: %.9f s，延迟: %.3f ms",
        //             now.seconds(), latency_ms);
        sensor_msgs::msg::JointState lifterState;
        lifterState.position.push_back(msg->motor_command[0].q);
        lifterState.position.push_back(msg->motor_command[4].q);
        lifter_control_pub_->publish(lifterState);
        if (msg->motor_command[1].mode != current_arm_mode_)
        {
            isUpdate = false;
            current_arm_mode_ = msg->motor_command[1].mode;
            if (msg->motor_command[1].mode == 0) // 位置控制
            {
                RCLCPP_INFO(this->get_logger(), "Switching to position control mode.");
                isStopGetState_ = true;
                if (!left_arm_device_.setinterPosMode() )
                {
                    RCLCPP_ERROR(this->get_logger(), "Failed to set Cyclic Sync Position Mode.");
                    current_arm_mode_ = -1; // 重置模式
                    return;
                }
                isStopGetState_ = false;
            }
            else if (msg->motor_command[1].mode == 2) // 力矩控制
            {
                RCLCPP_INFO(this->get_logger(), "Switching to torque control mode.");
                isStopGetState_ = true;
                if (!left_arm_device_.setCyclicSyncTorqueMode())
                {
                    RCLCPP_ERROR(this->get_logger(), "Failed to set Cyclic Sync Torque Mode.");
                    current_arm_mode_ = -1; // 重置模式
                    return;
                }
                isStopGetState_ = false;
            }
        }
        if (current_arm_mode_ == 0) // 0: 位置控制
        {
            
            // if (!left_arm_device_.setPositionModeValue(0, msg->motor_command[1].q))
            //     RCLCPP_ERROR(this->get_logger(), "Failed to set left csp");
            // pool_.enqueue([this, msg, isUpdate,vel,acc,dec]() {
            //     if (!left_arm_device_.setTargetPosition(0, msg->motor_command[1].q,isUpdate,vel,acc*2,dec*2)) {
            //         RCLCPP_ERROR(this->get_logger(), "Failed to call left arm driver1");
            //     }
            // });
            // pool_.enqueue([this, msg, isUpdate,vel,acc,dec](){
            //     if (!left_arm_device_.setTargetPosition(1, -msg->motor_command[2].q,isUpdate,vel,acc*2,dec*2)) {
            //         RCLCPP_ERROR(this->get_logger(), "Failed to call left arm driver2");
            //     }
            // });
            // pool_.enqueue([this, msg, isUpdate,vel,acc,dec]() {
            //     if (!right_arm_device_.setTargetPosition(0, msg->motor_command[5].q,isUpdate,vel,acc,dec)) {
            //         RCLCPP_ERROR(this->get_logger(), "Failed to call left arm driver1");
            //     }
            // });
            // pool_.enqueue([this, msg, isUpdate,vel,acc,dec]() {
            //     if (!right_arm_device_.setTargetPosition(1, -msg->motor_command[6].q,isUpdate,vel,acc,dec)) {
            //         RCLCPP_ERROR(this->get_logger(), "Failed to call left arm driver2");
            //     }
            // });
            // pool_.enqueue([this, msg, isUpdate,vel,acc,dec]() {
            //     if (!right_arm_device_.setTargetPosition(2, msg->motor_command[7].q,isUpdate,vel,acc,dec)) {
            //         RCLCPP_ERROR(this->get_logger(), "Failed to call left arm driver2");
            //     }
            // });            
            pool_.enqueue([this, msg](){
                if (!left_arm_device_.setPositionModeValue(0, msg->motor_command[1].q))
               RCLCPP_ERROR(this->get_logger(), "Failed to set left csp");
            });
            //if (!left_arm_device_.setCyclicSyncPositionModeValue(2, msg->motor_command[3].q))
            //   RCLCPP_ERROR(this->get_logger(), "Failed to set left csp");
                
            // if (!right_arm_device_.setTargetPosition(0, msg->motor_command[5].q,isUpdate))
            //     RCLCPP_ERROR(this->get_logger(), "Failed to call right arm driver5");
            // if (!right_arm_device_.setTargetPosition(1, -msg->motor_command[6].q,isUpdate))
            //     RCLCPP_ERROR(this->get_logger(), "Failed to call right arm driver6");
            // if (!right_arm_device_.setTargetPosition(2, -msg->motor_command[7].q,isUpdate))
            //     RCLCPP_ERROR(this->get_logger(), "Failed to call right arm driver7");

        }
        else if (current_arm_mode_ == 2) // 2: 力矩控制
        {
            // 左臂控制 (can1)
            for (size_t i = 0; i < 2; i++)
            {
                if (!left_arm_device_.setCyclicSyncTorqueModeValue(i, -msg->motor_command[i+1].tau))
                    RCLCPP_ERROR(this->get_logger(), "Failed to set left cst");
            }
            if (!left_arm_device_.setCyclicSyncTorqueModeValue(2, msg->motor_command[3].tau))
                RCLCPP_ERROR(this->get_logger(), "Failed to set left cst");
                
            // 右臂控制 (can2)
            // for (size_t i = 0; i < 2; i++)
            // {
            //     if (!right_arm_device_.setCyclicSyncTorqueModeValue(i, -msg->motor_command[i+1].tau))
            //         RCLCPP_ERROR(this->get_logger(), "Failed to set right cst");
            // }
            // if (!right_arm_device_.setCyclicSyncTorqueModeValue(2, msg->motor_command[7].tau))
            //     RCLCPP_ERROR(this->get_logger(), "Failed to set right cst");
        }
        else  if(current_arm_mode_ == 3)  
        {
            handleImpedanceControl(control_params);
        }  
        else
        {
            RCLCPP_WARN(this->get_logger(), "Unknown arm mode: %d", current_arm_mode_);
            return;
        }
    }

    bool serverCommandCallback(const std::shared_ptr<hrobot_motor_driver::srv::NormalCommand::Request> req,
                    std::shared_ptr<hrobot_motor_driver::srv::NormalCommand::Response> res)
    {
        int idx = req->idx;
        // RCLCPP_INFO_STREAM(this->get_logger(), "Received command request with idx: " << idx);
        RCLCPP_INFO(this->get_logger(), "Received command request with idx: %d", idx);

        // 示例逻辑：根据 idx 做不同的操作（这里只是演示用）
        if (idx == 0) 
        {
            res->result = "test ok";
        } 
        else if (idx == 9) 
        {
            left_arm_device_.showMotorRatio();
           // right_arm_device_.showMotorRatio();
            res->result = "Handled command idx 1: Show Motor Ratio";
        } 
        else 
        {
            res->result = "Unknown command idx: " + std::to_string(idx);
        }
        return true;
    }

    void publishMotorState()
    {
        if (isStopGetState_)
        {
            RCLCPP_WARN(this->get_logger(), "Motor state retrieval is stopped.");
            return;
        }
        bimax_msgs::msg::RobotState msg;
        msg.motor_num = 8;
        msg.motor_state.push_back(createMotorState(0, left_lifter_position_, left_lifter_velocity_, 0.0f, left_lifter_torque_));

        // 获取左臂状态 (can1)
    // 异步获取状态
        auto [left_positions, left_velocities, left_torques] = getMotorStatesAsync(left_arm_device_);
        //auto [right_positions, right_velocities, right_torques] = getMotorStatesAsync(right_arm_device_);
        for (size_t i = 0; i < 3; ++i)
        {
            float pos = (i == 0) ? left_positions[i] : -left_positions[i];
            float vel = (i == 0) ? left_velocities[i] : -left_velocities[i];
            float tau = (i == 0) ? left_torques[i] : -left_torques[i];
            msg.motor_state.push_back(createMotorState(1+i, pos, vel, 0.0f, tau));
        }
        msg.motor_state.push_back(createMotorState(4, right_lifter_position_, right_lifter_velocity_, 0.0f, right_lifter_torque_));

        // for (size_t i = 0; i < 3; ++i)
        // {
        //     float pos = (i == 0||i == 2) ? right_positions[i] : -right_positions[i];
        //     float vel = (i == 0||i == 2) ? right_velocities[i] : -right_velocities[i];
        //     float tau = (i == 0||i == 2) ? right_torques[i] : -right_torques[i];
        //     msg.motor_state.push_back(createMotorState(5+i, pos, vel, 0.0f, tau));
        // }
        state_pub_->publish(msg);

        sensor_msgs::msg::JointState armState;
        for (const auto& motor : msg.motor_state)
        {
            armState.position.push_back(motor.q);
            armState.velocity.push_back(motor.dq);
            armState.effort.push_back(motor.tau);
        }
        arm_state_pub_->publish(armState);
    }

    void lifterStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (msg->position.size() == 2 && msg->velocity.size() == 2 && msg->effort.size() == 2)
        {
            left_lifter_position_ = msg->position[0];
            right_lifter_position_ = msg->position[1];
            left_lifter_velocity_ = msg->velocity[0];
            right_lifter_velocity_ = msg->velocity[1];
            left_lifter_torque_ = msg->effort[0];
            right_lifter_torque_ = msg->effort[1];
        }
        else
            RCLCPP_WARN(this->get_logger(), "Received JointState with insufficient position data.");
    }

    MotorInfo getMotorInfo(const std::map<std::string, rclcpp::ParameterValue> &map) 
    {
        MotorInfo info;
        try 
        {
            // 必选参数
            info.name = map.at("name").get<std::string>();
            info.type = map.at("type").get<std::string>();

            // 可选参数 sub_id
            auto it_sub = map.find("can_id");
            if (it_sub != map.end())
                info.sub_id = it_sub->second.get<int>();

            // 可选参数 can_id
            auto it_can = map.find("sub_id");
            if (it_can != map.end())
                info.can_id = it_can->second.get<int>();
        } catch (const std::exception &e)
        {
            throw std::runtime_error(std::string("Failed to parse MotorInfo: ") + e.what());
        }

        return info;
    }

    bimax_msgs::msg::MotorState createMotorState(int id = 0, float q = 0.0f, float dq = 0.0f, float ddq = 0.0f, float tau = 0.0f, 
                                            float temp = 0.0f, float vol = 0.0f, int8_t error_id = 0, int8_t mode = 0)
    {
        bimax_msgs::msg::MotorState m;
        // m.id = id
        m.q = q;
        m.dq = dq;
        m.ddq = ddq;
        m.tau = tau;
        m.temp = temp;
        m.vol = vol;
        m.error_id = error_id;
        m.mode = mode;
        return m;
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotorCoordinator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}