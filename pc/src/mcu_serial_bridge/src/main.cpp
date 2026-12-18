/**
 * @file main.cpp
 * @brief mcu_serial_bridge 节点入口
 */
#include <rclcpp/rclcpp.hpp>

#include "mcu_serial_bridge/bridge_node.hpp"

/**
 * @brief 程序入口
 * @param argc 参数个数
 * @param argv 参数列表
 * @return 进程退出码
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<mcu_serial_bridge::BridgeNode>());
    rclcpp::shutdown();
    return 0;
}
