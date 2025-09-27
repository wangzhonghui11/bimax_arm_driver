#include "motor_driver.hpp"
#include <chrono>
#include <cmath>

ArmCanopenGroup::ArmCanopenGroup(const int& can_id, const std::vector<int>& motor_ids, rclcpp::Logger logger)
    : can_id_(can_id), motor_ids_(motor_ids), logger_(logger)
{
    rated_torques_ = {14.0f, 6.8f, 1.6f, 14.0f, 6.8f, 1.6f};
}

bool ArmCanopenGroup::init()
{
    // 注册当前实例到静态映射表
    {
        std::lock_guard<std::mutex> lock(instances_mutex_);
        instances_[can_id_] = this;
    }

    // 初始化CAN接口
    if (HARMONIC_SUCCESS != harmonic_initDLL(harmonic_DeviceType_Canable, can_id_, harmonic_Baudrate_1000, false)) {
        RCLCPP_ERROR(logger_, "harmonic_init failed!");
        
        // 清理实例映射
        std::lock_guard<std::mutex> lock(instances_mutex_);
        instances_.erase(can_id_);
        
        return false;
    }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // 设置静态回调
    if (HARMONIC_SUCCESS != harmonic_setReceiveDataCallBack(staticCANCallback)) {
        RCLCPP_ERROR(logger_, "Failed to register callback");
        
        std::lock_guard<std::mutex> lock(instances_mutex_);
        instances_.erase(can_id_);
        harmonic_freeDLL(can_id_);
        
        return false;
    }

    // 配置所有电机的PDO
    for (auto id : motor_ids_) {
        if (!configureTPDO(id)) {
            RCLCPP_ERROR(logger_, "Failed to configure PDO for motor %d", id);
            
            std::lock_guard<std::mutex> lock(instances_mutex_);
            instances_.erase(can_id_);
            harmonic_freeDLL(can_id_);
            
            return false;
        }
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    RCLCPP_INFO(logger_, "CAN interface initialized successfully");
    return true;
}
// 初始化静态成员
std::mutex ArmCanopenGroup::instances_mutex_;
std::unordered_map<huint8, ArmCanopenGroup*> ArmCanopenGroup::instances_;

ArmCanopenGroup* ArmCanopenGroup::getInstanceByDevice(huint8 dev_id) {
    std::lock_guard<std::mutex> lock(instances_mutex_);
    auto it = instances_.find(dev_id);
    return (it != instances_.end()) ? it->second : nullptr;
}

void ArmCanopenGroup::staticCANCallback(huint8 dev, const harmonic_CanMsg* msg) {
    if (auto instance = getInstanceByDevice(dev)) {
        instance->handleCANMessage(dev, msg);
    }
}
void ArmCanopenGroup::handleCANMessage(huint8 dev, const harmonic_CanMsg* msg) {
    if (dev != can_id_) return;  // 过滤非本设备的CAN消息

    uint8_t motor_id = msg->canId & 0x0F;  // 提取电机ID
    
    std::lock_guard<std::mutex> lock(pdo_mutex_);  // 加锁保护共享数据

    switch (msg->canId & 0xF80) {
        case 0x180:  // TPDO1: 位置 + 速度
            if (msg->len >= 8) {
                int32_t pos = *(int32_t*)&msg->data[0];
                int32_t vel = *(int32_t*)&msg->data[4];
                
                motor_states_[motor_id][0] = pulseToRad(pos);  // 更新位置
                motor_states_[motor_id][1] = pulseToRad(vel);  // 更新速度
                
                // RCLCPP_INFO(logger_, "Motor %d - Pos: %.3f rad, Vel: %.3f rad/s", 
                //            motor_id, motor_states_[motor_id][0], motor_states_[motor_id][1]);
            }
            break;
            
        case 0x280:  // TPDO2: 扭矩 + 状态
            if (msg->len >= 3) {
                int16_t torque = *(int16_t*)&msg->data[0];
                motor_states_[motor_id][2] = torque/ 1000.0f * rated_torques_[0];  // 更新扭矩
                // RCLCPP_INFO(logger_, "Motor %d - tau: %.3f rad", 
                //            motor_id, motor_states_[motor_id][2]);
            
            }
            break;
    }
}

std::tuple<std::vector<float>, std::vector<float>, std::vector<float>> 
ArmCanopenGroup::getMotorStatesAsync() {
    std::vector<float> positions, velocities, torques;
    
    std::lock_guard<std::mutex> lock(pdo_mutex_);  // 加锁保护共享数据
    
    for (auto id : motor_ids_) {
        if (motor_states_.count(id)) {  // 如果该电机有数据
            positions.push_back(motor_states_[id][0]);  // 位置
            velocities.push_back(motor_states_[id][1]);  // 速度
            torques.push_back(motor_states_[id][2]);     // 扭矩
        } else {  // 如果没有数据，返回NaN
            positions.push_back(NAN);
            velocities.push_back(NAN);
            torques.push_back(NAN);
        }
    }
    
    return {positions, velocities, torques};
}


// 配置TPDO
bool ArmCanopenGroup::configureTPDO(uint8_t motor_id, uint16_t report_interval_ms) {
    // 第一阶段：初始化TPDO参数
       for (int index = 0; index < 4; ++index)
    {
        harmonic_setTPDOCobId(can_id_, motor_id, index, (0x80 << 24) + 0x180 + index * 0x100 + id); // 无效TPDO CobId(0x1800+index,0x01)
        harmonic_setTPDOMaxMappedCount(can_id_, motor_id, index, 0);                                // 设置TPDO映射数量(0x1a00+index,0x00)
        harmonic_setTPDOTransmitType(can_id_, motor_id, index, 0xFF);                               // 设置TPDO传输类型(0x1800+index,0x02)
        harmonic_setTPDOInhibitTime(can_id_, motor_id, index, 0);                                   // 设置InhibitTime(0x1800+index,0x03)
        harmonic_setTPDOEventTimer(can_id_, motor_id, index, report_interval_ms);                         // 设置TPDO定时发送周期(0x1800+index,0x05)
        harmonic_setTPDOSYNCStartValue(can_id_, motor_id, index, 0);                                // 设置同步帧起始值(0x1800+index,0x06)(最多只能发送8字节)
    }
    // 配置TPDO1映射 (位置+速度)
    harmonic_setTPDOMapped(can_id_, motor_id, 0, 0, (0x6064 << 16) + 0x20); // 实际位置
    harmonic_setTPDOMapped(can_id_, motor_id, 0, 1, (0x606C << 16) + 0x20); // 实际速度
    harmonic_setTPDOMaxMappedCount(can_id_, motor_id, 0, 2);

    // 配置TPDO2映射 (扭矩+状态)
    harmonic_setTPDOMapped(can_id_, motor_id, 1, 0, (0x6077 << 16) + 0x10); // 设置第1个映射地址(0x1a01,0x01)（1个PDO只能映射8个字节所以需要配置第2个RPDO）
    harmonic_setTPDOMapped(can_id_, motor_id, 1, 1, (0x6041 << 16) + 0x10); // 设置第2个映射地址(0x1a01,0x02)
    harmonic_setTPDOMapped(can_id_, motor_id, 1, 2, (0x603f << 16) + 0x10); // 设置第3个映射地址(0x1a01,0x03)
    harmonic_setTPDOMaxMappedCount(can_id_, motor_id, 1, 3);                // 设置TPDO2映射数量(0x1a01,0x00)

    // 激活TPDO
    harmonic_setTPDOCobId(can_id_, motor_id, 0, 0x180 + motor_id);
    harmonic_setTPDOCobId(can_id_, motor_id, 1, 0x280 + motor_id);

    // 重启节点应用配置
    harmonic_setNodeState(can_id_, motor_id, harmonic_NMTState_Reset_Node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    harmonic_setNodeState(can_id_, motor_id, harmonic_NMTState_Start_Node);
    
    RCLCPP_INFO(logger_, "Configured TPDO for motor %d: TPDO1(0x%X), TPDO2(0x%X)", 
               motor_id, 0x180 + motor_id, 0x280 + motor_id);
    return true;
}

bool ArmCanopenGroup::setTargetPosition(int motor_index, float position, bool isUpdate, huint32 motor_vel, huint32 motor_acc, huint32 motor_dec)
{

    RCLCPP_INFO(logger_, " write CAN data for motor %d on CAN %d  " , motor_index, can_id_);
    int result = harmonic_profilePositionControl(can_id_, motor_ids_[motor_index], radToPulse(position), 
                                               motor_vel ? motor_vel : vel, 
                                               motor_acc ? motor_acc : acc, 
                                               motor_dec ? motor_dec : dec, 
                                               isRelative, isImmediately, isUpdate);
    if (HARMONIC_SUCCESS != result)
    {
        RCLCPP_ERROR(logger_, "Failed to set position for motor %d on CAN %d, error code: %d",
            motor_index, can_id_, result);
        return false;
    }
    return true;
}

bool ArmCanopenGroup::setTargetTorque(int motor_index, float torque, bool isUpdate)
{
    huint16 value = static_cast<huint16>(torque / rated_torques_[motor_index] * 1000.0f);
    RCLCPP_INFO(logger_, " write CAN data for motor %d on CAN %d  " , motor_index, can_id_);
    int result = harmonic_profileTorqueControl(can_id_, motor_ids_[motor_index], value, slope, isUpdate);
    if (HARMONIC_SUCCESS != result)
    {
        RCLCPP_ERROR(logger_, "Failed to set torque for motor %d on CAN %d, error code: %d",
            motor_index, can_id_, result);
        return false;
    }
    return true;
}

std::vector<float> ArmCanopenGroup::getPositions()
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
            positions.push_back(NAN);
        }
        else
        {
            positions.push_back(pulseToRad(pos));
        }
    }
    return positions;
}

std::vector<float> ArmCanopenGroup::getVelocities()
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
            velocities.push_back(NAN);
        }
        else
        {
            velocities.push_back(pulseToRad(vel));
        }
    }
    return velocities;
}

std::vector<float> ArmCanopenGroup::getTorques()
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
            torques.push_back(NAN);
        }
        else
        {
            torques.push_back(static_cast<float>(torque) / 1000.0f * rated_torques_[i]);
        }
    }
    return torques;
}

void ArmCanopenGroup::showMotorRatio()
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
            RCLCPP_INFO(logger_, "The gear ratio of motor %d on CAN %d is: %d", id, can_id_, pos);
        }
    }
}

bool ArmCanopenGroup::setinterPosMode()
{
    for (int id : motor_ids_)
    {
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
        {
            RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (HARMONIC_SUCCESS != harmonic_setOperateMode(can_id_, id, harmonic_OperateMode_InterpolatedPosition))
        {
            RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(can_id_, id, itpv))
        {
            RCLCPP_ERROR(logger_, "SetInterpolationTimePeriodValue failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_, id, 0))
        {
            RCLCPP_ERROR(logger_, "setSyncCounter failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, (0x80 << 24) + 0x200 + id))
        {
            RCLCPP_ERROR(logger_, "setRPDOCobId failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 0))
        {
            RCLCPP_ERROR(logger_, "setRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(can_id_, id, 0, type))
        {
            RCLCPP_ERROR(logger_, "setRPDOTransmitType failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(can_id_, id, 0, 0, (0x60C1 << 16) + 0x0120))
        {
            RCLCPP_ERROR(logger_, "setRPDOMapped failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 1))
        {
            RCLCPP_ERROR(logger_, "setRPDOMaxMappedCount failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Reset_Node))
        {
            RCLCPP_ERROR(logger_, "setNodeState failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Start_Node))
        {
            RCLCPP_ERROR(logger_, "setNodeState failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, 0x200 + id))
        {
            RCLCPP_ERROR(logger_, "setRPDOCobId failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
        {
            RCLCPP_ERROR(logger_, "setControlword failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x07))
        {
            RCLCPP_ERROR(logger_, "setControlword failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x0F))
        {
            RCLCPP_ERROR(logger_, "setControlword failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x1F))
        {
            RCLCPP_ERROR(logger_, "setControlword failed for motor %d on CAN %d", id, can_id_);
            return false;
        }
    }
    return true;
}

bool ArmCanopenGroup::setCyclicSyncTorqueMode()
{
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
    }
    return true;
}

bool ArmCanopenGroup::setCyclicSyncPositionMode()
{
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
                std::cout << "[test]setOperateMode failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(can_id_, id, itpv))
            {
                std::cout << "[test]setInterpolationTimePeriodValue failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_, id, 0))
            {
                std::cout << "[test]setSyncCounter failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, (0x80 << 24) + 0x200 + id))
            {
                std::cout << "[test]setRPDOCobId failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 0))
            {
                std::cout << "[test]setRPDOMaxMappedCount failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(can_id_, id, 0, type))
            {
                std::cout << "[test]setRPDOTransmitType failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(can_id_, id, 0, 0, (0x607A << 16) + 0x020))
            {
                std::cout << "[test]setRPDOMapped failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(can_id_, id, 0, 1))
            {
                std::cout << "[test]setRPDOMaxMappedCount failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Reset_Node))
            {
                std::cout << "[test]setNodeState failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setNodeState(can_id_, id, harmonic_NMTState_Start_Node))
            {
                std::cout << "[test]setNodeState failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(can_id_, id, 0, 0x200 + id))
            {
                std::cout << "[test]setRPDOCobId failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x07))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x0F))
            {
                std::cout << "[test]setControlword failed !" << std::endl;
                harmonic_freeDLL(can_id_);
                return -1;
            }
            // if (HARMONIC_SUCCESS != harmonic_getActualPos(can_id_, id, &startPos))
            // {
            //     RCLCPP_ERROR(logger_, "getActualPos failed for motor %d on CAN %d", id, can_id_);
            //     return false;
            // }
        }
        return true;
}

bool ArmCanopenGroup::setprofilePositionMode()
{
        for (int id : motor_ids_)
        {

            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                RCLCPP_ERROR(logger_, "SetControlword 0x06 failed for motor %d on CAN %d", id, can_id_);
                return false;
            }
            if (HARMONIC_SUCCESS != harmonic_setOperateMode(can_id_, id, harmonic_OperateMode_ProfilePosition))
            {
                std::cout << "[error]failed to harmonic_setOperateMode";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setSyncCounter(can_id_, id, 0))
            {
                std::cout << "[error]failed to harmonic_setSyncCounter";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setProfileVelocity(can_id_, id, vel))
            {
                std::cout << "[error]failed to harmonic_setProfileVelocity";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setProfileAcceleration(can_id_, id, acc))
            {
                std::cout << "[error]failed to harmonic_setProfileAcceleration";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setProfileDeceleration(can_id_, id, dec))
            {
                std::cout << "[error]failed to harmonic_setProfileDeceleration";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x06))
            {
                std::cout << "[error]failed to harmonic_setControlword";
                harmonic_freeDLL(can_id_);
                return -1;
            }
            if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, 0x07))
            {
                std::cout << "[error]failed to harmonic_setControlword";
                harmonic_freeDLL(can_id_);
                return -1;
            }
                    // if (HARMONIC_SUCCESS != harmonic_getActualPos(can_id_, id, &startPos))
            // {
            //     RCLCPP_ERROR(logger_, "getActualPos failed for motor %d on CAN %d", id, can_id_);
            //     return false;
            // }
        }
        return true;
}

bool ArmCanopenGroup::setprofileTargetPosition(int can_id_, int id,float position)
{
    unsigned ctlword = 0x0F;
    if (isRelative)
        ctlword |= 0x40;
    if (isImmediately)
        ctlword |= 0x20;   

        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, ctlword))
            {
                RCLCPP_ERROR(logger_, "[error]failed to harmonic_setControlword %d",harmonic_setControlword(can_id_, id, ctlword));
                 return false;
            }
        if (HARMONIC_SUCCESS != harmonic_setTargetPos(can_id_, id, radToPulse(position)))
            {
                RCLCPP_ERROR(logger_, "[error]failed to harmonic_harmonic_setTargetPos %d,id=%d",harmonic_setTargetPos(can_id_, id, radToPulse(position)),id);
                 return false;
            }
        if (HARMONIC_SUCCESS != harmonic_setControlword(can_id_, id, ctlword | 0x10))
            {
                RCLCPP_ERROR(logger_, "[error]failed to harmonic_setctlword | 0x10 %d",harmonic_setControlword(can_id_, id, ctlword | 0x10));
                 return false;
            }
    return true;

}
bool ArmCanopenGroup::setCyclicSyncTorqueModeValue(int motor_index, float torque)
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

bool ArmCanopenGroup::setPositionModeValue(int motor_index, float position)
    {
        int pos = radToPulse(position);
        huint8 data[4];
        data[0] = (unsigned)pos & 0x000000ff;
        data[1] = ((unsigned)pos & 0x0000ff00) >> 8;
        data[2] = ((unsigned)pos & 0x00ff0000) >> 16;
        data[3] = ((unsigned)pos & 0xff000000) >> 24;
        RCLCPP_INFO(logger_, " write CAN data for motor %d on CAN %d  and pos %d" , motor_index, can_id_,pos);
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

float ArmCanopenGroup::pulseToRad(int val)
{
    return static_cast<float>(val) / 6619136.0f * 2.0f * static_cast<float>(M_PI);
}

int ArmCanopenGroup::radToPulse(float rad)
{
    return static_cast<int>(rad / (2.0f * static_cast<float>(M_PI)) * 6619136.0f);
}