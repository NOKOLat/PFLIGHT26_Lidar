#include "pointcloud_republisher_node.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>

#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rmw/rmw.h"

namespace {

// デフォルト設定値
constexpr char k_default_bag_path[] = "raw_data/nokolat_pointcloud_Building2_01";
constexpr char k_default_topic_name[] = "/livox/pointcloud";
constexpr double k_default_publish_rate_hz = 10.0;
constexpr double k_default_integration_time_sec = 1.0;
constexpr std::size_t k_default_queue_depth = 3;

}  // namespace

PointCloudRepublisherNode::PointCloudRepublisherNode(const rclcpp::NodeOptions& options)
    : Node("pointcloud_republisher", options) {

    declare_parameter<std::string>("bag_path", k_default_bag_path);
    declare_parameter<std::string>("topic_name", k_default_topic_name);
    declare_parameter<double>("publish_rate_hz", k_default_publish_rate_hz);
    declare_parameter<double>("integration_time_sec", k_default_integration_time_sec);

    bag_path_ = get_parameter("bag_path").as_string();
    topic_name_ = get_parameter("topic_name").as_string();
    publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();
    integration_time_sec_ = get_parameter("integration_time_sec").as_double();

    if (bag_path_.empty()) {

        RCLCPP_FATAL(get_logger(), "bag_path parameter is empty");
        rclcpp::shutdown();
        return;
    }

    if (topic_name_.empty()) {

        RCLCPP_FATAL(get_logger(), "topic_name parameter is empty");
        rclcpp::shutdown();
        return;
    }

    if (publish_rate_hz_ <= 0.0) {

        RCLCPP_FATAL(get_logger(), "publish_rate_hz must be positive");
        rclcpp::shutdown();
        return;
    }

    if (integration_time_sec_ <= 0.0) {

        RCLCPP_FATAL(get_logger(), "integration_time_sec must be positive");
        rclcpp::shutdown();
        return;
    }

    if (!LoadBagMessages()) {

        rclcpp::shutdown();
        return;
    }

    integration_window_messages_ = std::max<std::size_t>(
        1, static_cast<std::size_t>(integration_time_sec_ * publish_rate_hz_));

    auto qos = rclcpp::QoS(rclcpp::KeepLast(k_default_queue_depth))
        .reliable()
        .durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_, qos);

    const auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
        std::bind(&PointCloudRepublisherNode::OnTimer, this));
}

// Rosbag2ファイルからポイントクラウドメッセージを読み込む
// 成功時は true、失敗時は false を返す
bool PointCloudRepublisherNode::LoadBagMessages() {

    rosbag2_cpp::Reader reader;
    rosbag2_storage::StorageOptions storage_options;
    resolved_bag_path_ = ResolveWorkspacePath(bag_path_);
    storage_options.uri = resolved_bag_path_;
    storage_options.storage_id = "sqlite3";

    rosbag2_cpp::ConverterOptions converter_options;
    converter_options.input_serialization_format = rmw_get_serialization_format();
    converter_options.output_serialization_format = rmw_get_serialization_format();

    reader.open(storage_options, converter_options);

    // Rosbag2からメッセージを順序に読む
    while (reader.has_next()) {

        auto bag_message = reader.read_next();
        // 指定したトピックのメッセージのみ処理
        if (bag_message->topic_name != topic_name_) {

            continue;
        }

        // シリアル化されたメッセージをPointCloud2型にデシリアライズ
        rclcpp::SerializedMessage serialized_message(*bag_message->serialized_data);
        sensor_msgs::msg::PointCloud2 cloud_message;
        rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
        serializer.deserialize_message(&serialized_message, &cloud_message);
        messages_.push_back(std::move(cloud_message));
    }

    if (messages_.empty()) {

        RCLCPP_FATAL(
            get_logger(),
            "No PointCloud2 messages were loaded from the bag");
        return false;
    }

    RCLCPP_INFO(
        get_logger(),
        "Loaded %zu PointCloud2 messages from %s for topic %s. "
        "Integration window: %zu messages (%0.3f sec)",
        messages_.size(),
        resolved_bag_path_.c_str(),
        topic_name_.c_str(),
        integration_window_messages_,
        integration_time_sec_);

    return true;
}

// 相対パスを絶対パスに変換する（既に絶対パスならそのまま返す）
std::string PointCloudRepublisherNode::ResolveWorkspacePath(const std::string& path) const {

    const std::filesystem::path path_object(path);
    if (path_object.is_absolute()) {

        return path;
    }

    return (std::filesystem::current_path() / path_object)
        .lexically_normal()
        .string();
}

// タイマーコールバック：定期的にメッセージを処理して発行する
void PointCloudRepublisherNode::OnTimer() {

    if (current_index_ >= messages_.size()) {

        if (!window_messages_.empty()) {

            PublishWindowMessages();
        }

        RCLCPP_INFO(get_logger(), "Finished replaying %zu messages", messages_.size());
        timer_->cancel();
        rclcpp::shutdown();
        return;
    }

    // ウィンドウにメッセージを追加
    window_messages_.push_back(messages_[current_index_]);
    // ウィンドウサイズが最大値を超えたら古いメッセージを削除
    while (window_messages_.size() > integration_window_messages_) {

        window_messages_.pop_front();
    }

    ++current_index_;

    PublishWindowMessages();
}

// ウィンドウ内のメッセージを統合して発行する
void PointCloudRepublisherNode::PublishWindowMessages() {

    if (window_messages_.empty()) {

        return;
    }

    auto integrated_message = window_messages_.front();
    if (!ValidateWindowMessages()) {

        return;
    }

    // 全メッセージの統計情報を計算
    std::size_t total_width = 0;
    std::size_t total_bytes = 0;
    bool is_dense = true;
    for (const auto& message : window_messages_) {

        total_width += message.width;
        total_bytes += message.data.size();
        is_dense = is_dense && message.is_dense;
    }

    // 統合メッセージのメタデータを設定
    integrated_message.header.stamp = CurrentTimeStamp();
    integrated_message.height = 1;
    integrated_message.width = static_cast<uint32_t>(total_width);
    integrated_message.row_step = integrated_message.point_step * integrated_message.width;
    integrated_message.is_dense = is_dense;
    integrated_message.data.clear();
    integrated_message.data.reserve(total_bytes);

    // 全メッセージのポイントデータを統合
    for (const auto& message : window_messages_) {

        integrated_message.data.insert(
            integrated_message.data.end(),
            message.data.begin(),
            message.data.end());
    }

    publisher_->publish(integrated_message);

    RCLCPP_INFO(
        get_logger(),
        "Published integrated cloud from %zu messages (%0.3f sec)",
        window_messages_.size(),
        window_messages_.size() / publish_rate_hz_);
}

// ウィンドウ内のメッセージが互換性のあるレイアウトであることを確認する
// 成功時は true、失敗時は false を返す
bool PointCloudRepublisherNode::ValidateWindowMessages() const {

    // 最初のメッセージを基準として他のメッセージと比較
    const auto& base = window_messages_.front();
    for (const auto& message : window_messages_) {

        // フレームID（座標系）の確認
        if (message.header.frame_id != base.header.frame_id) {

            RCLCPP_ERROR(
                get_logger(),
                "PointCloud2 frame_id differs within the integration window");
            return false;
        }

        // ポイント形式（fields, point_step, エンディアン）の確認
        if (message.fields != base.fields ||
            message.point_step != base.point_step ||
            message.is_bigendian != base.is_bigendian) {

            RCLCPP_ERROR(
                get_logger(),
                "PointCloud2 layout differs within the integration window");
            return false;
        }
    }

    return true;
}

// 現在時刻をメッセージ形式で返す
builtin_interfaces::msg::Time PointCloudRepublisherNode::CurrentTimeStamp() const {

    const auto stamp = now();
    builtin_interfaces::msg::Time time_msg;
    // ナノ秒から秒とナノ秒成分に分割（1秒 = 10^9 ナノ秒）
    time_msg.sec = static_cast<int32_t>(stamp.nanoseconds() / 1000000000LL);
    time_msg.nanosec = static_cast<uint32_t>(stamp.nanoseconds() % 1000000000LL);
    return time_msg;
}
