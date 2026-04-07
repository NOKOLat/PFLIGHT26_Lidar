#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// Rosbag2ファイルからポイントクラウドメッセージを読み込み、指定されたレートで再発行するノード
class PointCloudRepublisherNode : public rclcpp::Node {

    public:

        // コンストラクタ
        explicit PointCloudRepublisherNode(const rclcpp::NodeOptions& options);

    private:

        // Rosbag2ファイルからポイントクラウドメッセージを読み込む
        // 成功時は true、失敗時は false を返す
        bool LoadBagMessages();

        // 相対パスを絶対パスに変換する（既に絶対パスならそのまま返す）
        std::string ResolveWorkspacePath(const std::string& path) const;

        // タイマーコールバック：定期的にメッセージを処理して発行する
        void OnTimer();

        // ウィンドウ内のメッセージを統合して発行する
        void PublishWindowMessages();

        // ウィンドウ内のメッセージが互換性のあるレイアウトであることを確認する
        // 成功時は true、失敗時は false を返す
        bool ValidateWindowMessages() const;

        // 現在時刻をメッセージ形式で返す
        builtin_interfaces::msg::Time CurrentTimeStamp() const;

        std::string bag_path_;
        std::string topic_name_;
        double publish_rate_hz_;
        double integration_time_sec_;
        std::size_t integration_window_messages_;
        std::vector<sensor_msgs::msg::PointCloud2> messages_;
        std::deque<sensor_msgs::msg::PointCloud2> window_messages_;
        std::string resolved_bag_path_;
        std::size_t current_index_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};
