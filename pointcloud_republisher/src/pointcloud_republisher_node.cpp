#include <chrono>
#include <algorithm>
#include <deque>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rmw/rmw.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
constexpr char kDefaultBagPath[] =
  "raw_data/nokolat_pointcloud_Building2_01";
constexpr char kDefaultTopicName[] = "/livox/pointcloud";
constexpr double kDefaultPublishRateHz = 10.0;
constexpr double kDefaultIntegrationTimeSec = 1.0;
constexpr std::size_t kDefaultQueueDepth = 3;
}  // namespace

class PointCloudRepublisherNode : public rclcpp::Node
{
public:
  explicit PointCloudRepublisherNode(const rclcpp::NodeOptions & options)
  : Node("pointcloud_republisher", options)
  {
    declare_parameter<std::string>("bag_path", kDefaultBagPath);
    declare_parameter<std::string>("topic_name", kDefaultTopicName);
    declare_parameter<double>("publish_rate_hz", kDefaultPublishRateHz);
    declare_parameter<double>("integration_time_sec", kDefaultIntegrationTimeSec);

    bag_path_ = get_parameter("bag_path").as_string();
    topic_name_ = get_parameter("topic_name").as_string();
    publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();
    integration_time_sec_ = get_parameter("integration_time_sec").as_double();

    if (bag_path_.empty()) {
      throw std::runtime_error("bag_path parameter is empty");
    }
    if (topic_name_.empty()) {
      throw std::runtime_error("topic_name parameter is empty");
    }
    if (publish_rate_hz_ <= 0.0) {
      throw std::runtime_error("publish_rate_hz must be positive");
    }
    if (integration_time_sec_ <= 0.0) {
      throw std::runtime_error("integration_time_sec must be positive");
    }

    load_bag_messages();
    integration_window_messages_ = std::max<std::size_t>(
      1, static_cast<std::size_t>(integration_time_sec_ * publish_rate_hz_));

    auto qos = rclcpp::QoS(rclcpp::KeepLast(kDefaultQueueDepth)).reliable().durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_, qos);

    const auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      std::bind(&PointCloudRepublisherNode::on_timer, this));
  }

private:
  void load_bag_messages()
  {
    rosbag2_cpp::Reader reader;
    rosbag2_storage::StorageOptions storage_options;
    resolved_bag_path_ = resolve_workspace_path(bag_path_);
    storage_options.uri = resolved_bag_path_;
    storage_options.storage_id = "sqlite3";

    rosbag2_cpp::ConverterOptions converter_options;
    converter_options.input_serialization_format = rmw_get_serialization_format();
    converter_options.output_serialization_format = rmw_get_serialization_format();

    reader.open(storage_options, converter_options);

    while (reader.has_next()) {
      auto bag_message = reader.read_next();
      if (bag_message->topic_name != topic_name_) {
        continue;
      }

      rclcpp::SerializedMessage serialized_message(*bag_message->serialized_data);
      sensor_msgs::msg::PointCloud2 cloud_message;
      rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
      serializer.deserialize_message(&serialized_message, &cloud_message);
      messages_.push_back(std::move(cloud_message));
    }

    if (messages_.empty()) {
      throw std::runtime_error("No PointCloud2 messages were loaded from the bag");
    }

    RCLCPP_INFO(
      get_logger(),
      "Loaded %zu PointCloud2 messages from %s for topic %s. Integration window: %zu messages (%0.3f sec)",
      messages_.size(), resolved_bag_path_.c_str(), topic_name_.c_str(),
      integration_window_messages_, integration_time_sec_);
  }

  std::string resolve_workspace_path(const std::string & path) const
  {
    const std::filesystem::path path_object(path);
    if (path_object.is_absolute()) {
      return path;
    }

    return (std::filesystem::current_path() / path_object).lexically_normal().string();
  }

  void on_timer()
  {
    if (current_index_ >= messages_.size()) {
      if (!window_messages_.empty()) {
        publish_window_messages();
      }
      RCLCPP_INFO(get_logger(), "Finished replaying %zu messages", messages_.size());
      timer_->cancel();
      rclcpp::shutdown();
      return;
    }

    window_messages_.push_back(messages_[current_index_]);
    while (window_messages_.size() > integration_window_messages_) {
      window_messages_.pop_front();
    }
    ++current_index_;

    publish_window_messages();
  }

  void publish_window_messages()
  {
    if (window_messages_.empty()) {
      return;
    }

    auto integrated_message = window_messages_.front();
    validate_window_messages();

    std::size_t total_width = 0;
    std::size_t total_bytes = 0;
    bool is_dense = true;
    for (const auto & message : window_messages_) {
      total_width += message.width;
      total_bytes += message.data.size();
      is_dense = is_dense && message.is_dense;
    }

    integrated_message.header.stamp = current_time_stamp();
    integrated_message.height = 1;
    integrated_message.width = static_cast<uint32_t>(total_width);
    integrated_message.row_step = integrated_message.point_step * integrated_message.width;
    integrated_message.is_dense = is_dense;
    integrated_message.data.clear();
    integrated_message.data.reserve(total_bytes);

    for (const auto & message : window_messages_) {
      integrated_message.data.insert(
        integrated_message.data.end(), message.data.begin(), message.data.end());
    }

    publisher_->publish(integrated_message);

    RCLCPP_INFO(
      get_logger(),
      "Published integrated cloud from %zu messages (%0.3f sec)",
      window_messages_.size(),
      window_messages_.size() / publish_rate_hz_);
  }

  void validate_window_messages() const
  {
    const auto & base = window_messages_.front();
    for (const auto & message : window_messages_) {
      if (message.header.frame_id != base.header.frame_id) {
        throw std::runtime_error("PointCloud2 frame_id differs within the integration window");
      }
      if (message.fields != base.fields || message.point_step != base.point_step ||
        message.is_bigendian != base.is_bigendian)
      {
        throw std::runtime_error("PointCloud2 layout differs within the integration window");
      }
    }
  }

  builtin_interfaces::msg::Time current_time_stamp() const
  {
    const auto stamp = now();
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(stamp.nanoseconds() / 1000000000LL);
    time_msg.nanosec = static_cast<uint32_t>(stamp.nanoseconds() % 1000000000LL);
    return time_msg;
  }

  std::string bag_path_;
  std::string topic_name_;
  double publish_rate_hz_{kDefaultPublishRateHz};
  double integration_time_sec_{kDefaultIntegrationTimeSec};
  std::size_t integration_window_messages_{1};
  std::vector<sensor_msgs::msg::PointCloud2> messages_;
  std::deque<sensor_msgs::msg::PointCloud2> window_messages_;
  std::string resolved_bag_path_;
  std::size_t current_index_{0};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<PointCloudRepublisherNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("pointcloud_republisher"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}