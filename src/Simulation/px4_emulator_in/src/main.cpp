#include <rclcpp/rclcpp.hpp>
#include "px4_emulator_in/px4_emulator_in.hpp"

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PX4EmulatorInNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}