#include <rclcpp/rclcpp.hpp>
#include "px4_emulator_out/px4_emulator_out.hpp"

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PX4EmulatorOutNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}