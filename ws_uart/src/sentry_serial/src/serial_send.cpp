#include "serial_send.h"
#include <rclcpp/rclcpp.hpp>
#include <memory>

int main(int argc, char ** argv)
{
    // 1. 初始化 ROS 2 上下文
    rclcpp::init(argc, argv);

    // 2. 创建节点
    // 注意：Serial_Node 的构造函数会自动执行以下操作：
    //   a. 读取 "port_name" 和 "baud_rate" 参数
    //   b. 尝试打开串口
    //   c. 如果失败，会在终端打印红色 Error 日志，但在回调中会安全处理，不会崩溃
    auto node = std::make_shared<Serial_Node>();

    // 3. 开始自旋 (Spin)
    // 节点开始运行，监听 /cmd_vel 话题并发送串口数据
    rclcpp::spin(node);

    // 4. 关闭 ROS 2 上下文
    // 节点析构时会自动关闭串口 (serial_port_.close())
    rclcpp::shutdown();

    return 0;
}