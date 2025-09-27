#ifndef MOTOR_DRIVER_HPP
#define MOTOR_DRIVER_HPP

#include "rclcpp/rclcpp.hpp"
#include "eu_harmonic.h"
#include <vector>
#include <mutex>
#include <string>

class ArmCanopenGroup {
public:
    ArmCanopenGroup(const int& can_id, const std::vector<int>& motor_ids, rclcpp::Logger logger);
    
    bool init();
    bool setTargetPosition(int motor_index, float position, bool isUpdate = true, huint32 motor_vel=4000000, huint32 motor_acc=4000000, huint32 motor_dec=4000000);
    bool setTargetTorque(int motor_index, float torque, bool isUpdate = true);
    std::vector<float> getPositions();
    std::vector<float> getVelocities();
    std::vector<float> getTorques();
    void handleCANMessage(huint8 dev, const harmonic_CanMsg* msg);
    // 新增方法
    void setCANReceiveCallback(std::function<void(huint8, const harmonic_CanMsg*)> callback);
    void showMotorRatio();
    bool setinterPosMode();
    bool setCyclicSyncTorqueMode();
    bool setCyclicSyncPositionMode();
    bool setCyclicSyncTorqueModeValue(int motor_index, float torque);
    bool setPositionModeValue(int motor_index, float position);
    // 新增PDO相关方法
    static void staticCANCallback(huint8 dev, const harmonic_CanMsg* msg);
    bool configureTPDO(uint8_t motor_id, uint16_t report_interval_ms = 20);
    std::tuple<std::vector<float>, std::vector<float>, std::vector<float>> getMotorStatesAsync();
    bool setprofileTargetPosition(int can_id_, int id,float position);
    bool setprofilePositionMode();
private:
    static float pulseToRad(int val);
    static int radToPulse(float rad);
        // 静态成员用于实例管理
    static std::mutex instances_mutex_;
    static std::unordered_map<huint8, ArmCanopenGroup*> instances_;

    // 实例获取方法
    static ArmCanopenGroup* getInstanceByDevice(huint8 dev_id);
    // 新增私有成员
    std::mutex pdo_mutex_;
    std::unordered_map<uint16_t, std::array<float, 3>> motor_states_; // [position, velocity, torque]
    // PDO处理函数
    void handlePDOMessage(uint16_t can_id, const uint8_t* data, uint8_t len);
    int can_id_;
    std::vector<int> motor_ids_;
    rclcpp::Logger logger_;
    std::mutex mtx_;
    std::vector<float> rated_torques_;
    
    // 运动控制参数
    huint32 vel = 2000000;
    huint32 acc = 2000000;
    huint32 dec = 2000000;
    bool isRelative = false;
    bool isImmediately = true;
    hint16 slope = 3000;
    
    // 同步控制参数
    huint8 id = 1;
    bool isSync = true;
    huint8 type = isSync ? 0x01 : 0xFF;
    hint16 startTor = 0;
    int itpv = 10;
    int step = 1;
};

#endif // MOTOR_DRIVER_HPP