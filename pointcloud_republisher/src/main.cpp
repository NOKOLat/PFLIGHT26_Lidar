#include "pointcloud_republisher_node.hpp"

#include "rclcpp/rclcpp.hpp"

// メイン関数
int main(int argc, char* argv[]) {

    rclcpp::init(argc, argv);

    auto node = std::make_shared<PointCloudRepublisherNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
