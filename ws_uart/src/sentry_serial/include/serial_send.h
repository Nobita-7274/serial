#ifndef SERIAL_SEND_H
#define SERIAL_SEND_H

// C++ 标准库
#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <functional>

// ROS 2 相关库
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

// 串口库
#include <serial/serial.h>

// ==========================================
// 1. 定义通信协议结构体 (完全对齐原厂 ControlCommand)
// ==========================================
#pragma pack(push, 1) // 强制 1 字节对齐
union Serial_Package
{
    // 视角 1: 用于串口发送的字节数组 (共 15 字节)
    uint8_t buffer[15];

    // 视角 2: 结构化数据映射
    struct
    {
        uint8_t head;       // [0] 帧头 0xAA
        uint8_t frame_type; // [1] 帧类型 0x01
        uint8_t move_mode;  // [2] movecontrol (0:stop, 1:fast, 2:slow)
        
        // vx (X轴速度)
        uint8_t vx_high;    // [3]
        uint8_t vx_low;     // [4]
        
        // vy (Y轴速度)
        uint8_t vy_high;    // [5]
        uint8_t vy_low;     // [6]
        
        // theta (对应原代码的 flag / yaw偏转角)
        uint8_t theta_high; // [7]
        uint8_t theta_low;  // [8]
        
        uint8_t gone;       // [9] 到达标志 (gone_)
        
        // yaw_b (堡垒 yaw)
        uint8_t yaw_b_high; // [10]
        uint8_t yaw_b_low;  // [11]
        
        // buy_control (16位，拆为高低8位)
        uint8_t buy_ctrl_h; // [12] 高 8 位
        uint8_t buy_ctrl_l; // [13] 低 8 位
        
        uint8_t tail;       // [14] 帧尾 0xDD
    } data;

    // 构造函数：初始化默认值
    Serial_Package() {
        std::memset(buffer, 0, sizeof(buffer));
        data.head = 0xAA;
        data.frame_type = 0x01; 
        data.move_mode = 1;     // 默认 1 (快速运动) - 根据你的需求修改
        data.tail = 0xDD;       // 固定帧尾
    }

    // 辅助函数：完全复刻原代码的浮点数压缩算法 (Float -> 2 Bytes)
    void setCompressedFloat(float val, uint8_t& high_ref, uint8_t& low_ref) {
        double integer_part;
        double fraction_part = std::modf(static_cast<double>(val), &integer_part);

        // 处理整数部分
        double int_abs = (std::abs(integer_part) > 63.0) ? 63.0 : std::abs(integer_part);
        uint8_t int_val = static_cast<uint8_t>(int_abs);
        
        if (val < 0) {
            high_ref = 0x40 + int_val; // 0x40 即符号位
        } else {
            high_ref = int_val;
        }

        // 处理小数部分 (采用原本的 std::round 防止精度截断问题)
        double frac_abs = std::round(std::abs(fraction_part * 100.0));
        low_ref = static_cast<uint8_t>(frac_abs);
    }
};
#pragma pack(pop) // 恢复对齐

// ==========================================
// 2. ROS 2 节点类定义
// ==========================================
class Serial_Node : public rclcpp::Node
{
public:
    Serial_Node() : Node("Serial_Node")
    {
        std::string cmd_vel_topic = this->declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
        std::string port_name = this->declare_parameter<std::string>("port_name", "/dev/ttyUSB1");
        int baud_rate = this->declare_parameter<int>("baud_rate", 500000);

        try {
            serial_port_.setPort(port_name);
            serial_port_.setBaudrate(baud_rate);
            serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
            serial_port_.setTimeout(timeout);
            serial_port_.open();
        } catch (serial::IOException& e) {
            RCLCPP_ERROR(this->get_logger(), "Unable to open port: %s", e.what());
        }

        if(serial_port_.isOpen()){
             RCLCPP_INFO(this->get_logger(), "Serial Port Initialized Successfully.");
        }

        sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic, 10, std::bind(&Serial_Node::callback, this, std::placeholders::_1));
    }

    ~Serial_Node() {
        if (serial_port_.isOpen()) {
            serial_port_.close();
        }
    }

private:
    serial::Serial serial_port_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;

    void callback(const geometry_msgs::msg::Twist::SharedPtr cmd_vel)
    {
        if (!serial_port_.isOpen()) return;

        // 1. 初始化数据包
        Serial_Package pkg;

        // 2. 根据 ROS 标准坐标系映射 (如果方向反了，可以加负号)
        pkg.setCompressedFloat(cmd_vel->linear.x, pkg.data.vx_high, pkg.data.vx_low);
        pkg.setCompressedFloat(cmd_vel->linear.y, pkg.data.vy_high, pkg.data.vy_low);
        
        // Angular.z 通常映射为偏转角 / 角速度 (原代码中的 flag/theta)
        pkg.setCompressedFloat(cmd_vel->angular.z, pkg.data.theta_high, pkg.data.theta_low);

        // 3. 填充其他业务逻辑所需的固定或默认值
        pkg.data.move_mode = 1; // 1:快速运动, 2:慢速运动 (可以考虑把这个写成ROS参数)
        pkg.data.gone = 0;      // 默认未到达
        pkg.setCompressedFloat(0.0f, pkg.data.yaw_b_high, pkg.data.yaw_b_low); // 堡垒Yaw默认置0
        
        uint16_t buy_control_val = 0; // 根据你的业务需求修改
        pkg.data.buy_ctrl_h = static_cast<uint8_t>(buy_control_val >> 8);
        pkg.data.buy_ctrl_l = static_cast<uint8_t>(buy_control_val & 0xFF);

        // 4. 发送数据
        try {
            serial_port_.write(pkg.buffer, sizeof(pkg.buffer));
            
            // 调试用日志，验证是否与下位机 ROS_INFO 打印的一致
            RCLCPP_DEBUG(this->get_logger(), 
                "Send -> Mode:%d, Vx[%d,%d], Vy[%d,%d], Theta[%d,%d]", 
                pkg.data.move_mode, pkg.data.vx_high, pkg.data.vx_low, 
                pkg.data.vy_high, pkg.data.vy_low, pkg.data.theta_high, pkg.data.theta_low);

        } catch (serial::IOException& e) {
            RCLCPP_ERROR(this->get_logger(), "Serial write failed: %s", e.what());
        }
    }
};

#endif // SERIAL_SEND_H
