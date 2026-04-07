#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <yaml-cpp/yaml.h>

// 反射強度（Intensity）を保持するポイント型
using PointT = pcl::PointXYZI;
using PointCloudT = pcl::PointCloud<PointT>;

// ポイントクラウド前処理ノード：フィルタリングを適用
class PointCloudPreprocesserNode : public rclcpp::Node {

    public:

        // コンストラクタ
        explicit PointCloudPreprocesserNode(const rclcpp::NodeOptions& options);

    private:

        // サブスクライバーコールバック：入力ポイントクラウドを受け取る
        void PointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

        // YAMLコンフィグファイルを読み込む
        bool LoadConfig(const std::string& config_path);

        // フィルター処理を実行
        PointCloudT::Ptr ApplyFilters(const PointCloudT::ConstPtr& cloud);

        // 距離フィルター：指定した範囲外のポイントを除去
        PointCloudT::Ptr ApplyDistanceFilter(const PointCloudT::ConstPtr& cloud);

        // Voxelフィルター：ボクセル格子でダウンサンプリング
        PointCloudT::Ptr ApplyVoxelFilter(const PointCloudT::ConstPtr& cloud);

        // SORフィルター（Statistical Outlier Removal）：統計的外れ値除去
        PointCloudT::Ptr ApplyStatisticalOutlierRemovalFilter(const PointCloudT::ConstPtr& cloud);

        // 軸ごとの距離フィルターパラメータ
        struct AxisDistanceFilter {

            bool enabled;
            double min;
            double max;
        };

        // フィルターパラメータ構造体
        struct FilterParameters {

            // 距離フィルターパラメータ（全体と各軸）
            bool distance_enabled;
            AxisDistanceFilter distance_x;
            AxisDistanceFilter distance_y;
            AxisDistanceFilter distance_z;

            // Voxelフィルターパラメータ
            bool voxel_enabled;
            double voxel_size;

            // SORフィルターパラメータ
            bool sor_enabled;
            int sor_mean_k;
            double sor_std_dev_mul_thresh;
        };

        // トピック名設定構造体
        struct TopicParameters {

            std::string input;
            std::string output;
        };

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscriber_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
        FilterParameters filter_params_;
        TopicParameters topic_params_;
};
