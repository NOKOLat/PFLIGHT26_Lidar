#include "preprocesser.hpp"

#include <filesystem>

#include "pcl_conversions/pcl_conversions.h"
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>

namespace {

// デフォルトパラメータ
constexpr bool k_default_distance_enabled = true;
constexpr bool k_default_axis_distance_x_enabled = false;
constexpr double k_default_axis_distance_min = -100.0;
constexpr double k_default_axis_distance_max = 100.0;
constexpr bool k_default_axis_distance_y_enabled = false;
constexpr bool k_default_axis_distance_z_enabled = true;
constexpr double k_default_axis_distance_z_min = 0.0;
constexpr double k_default_axis_distance_z_max = 100.0;
constexpr bool k_default_voxel_enabled = true;
constexpr double k_default_voxel_size = 0.01;
constexpr bool k_default_sor_enabled = true;
constexpr int k_default_sor_mean_k = 50;
constexpr double k_default_sor_std_dev_mul_thresh = 1.0;

}  // namespace

PointCloudPreprocesserNode::PointCloudPreprocesserNode(const rclcpp::NodeOptions& options)
    : Node("pointcloud_preprocesser", options) {

    // コンフィグファイルパラメータを宣言
    declare_parameter<std::string>("config_file", "config/filter_config.yaml");
    std::string config_file = get_parameter("config_file").as_string();

    // デフォルトトピック名を設定
    topic_params_.input = "/input_cloud";
    topic_params_.output = "/output_cloud";

    // デフォルト値を設定
    filter_params_.distance_enabled = k_default_distance_enabled;
    filter_params_.distance_x.enabled = k_default_axis_distance_x_enabled;
    filter_params_.distance_x.min = k_default_axis_distance_min;
    filter_params_.distance_x.max = k_default_axis_distance_max;
    filter_params_.distance_y.enabled = k_default_axis_distance_y_enabled;
    filter_params_.distance_y.min = k_default_axis_distance_min;
    filter_params_.distance_y.max = k_default_axis_distance_max;
    filter_params_.distance_z.enabled = k_default_axis_distance_z_enabled;
    filter_params_.distance_z.min = k_default_axis_distance_z_min;
    filter_params_.distance_z.max = k_default_axis_distance_z_max;
    filter_params_.voxel_enabled = k_default_voxel_enabled;
    filter_params_.voxel_size = k_default_voxel_size;
    filter_params_.sor_enabled = k_default_sor_enabled;
    filter_params_.sor_mean_k = k_default_sor_mean_k;
    filter_params_.sor_std_dev_mul_thresh = k_default_sor_std_dev_mul_thresh;

    // YAMLコンフィグを読み込む
    if (!LoadConfig(config_file)) {

        RCLCPP_WARN(
            get_logger(),
            "Failed to load config file: %s, using default parameters",
            config_file.c_str());
    } else {

        RCLCPP_INFO(get_logger(), "Loaded config file: %s", config_file.c_str());
    }

    // ロードされたパラメータをログに出力
    RCLCPP_INFO(
        get_logger(),
        "Filter configuration:"
        " distance[%s]("
        "x[%s]%.2f-%.2f, "
        "y[%s]%.2f-%.2f, "
        "z[%s]%.2f-%.2f),"
        " voxel[%s](%.4f),"
        " sor[%s](k=%d, thresh=%.2f)",
        filter_params_.distance_enabled ? "ON" : "OFF",
        filter_params_.distance_x.enabled ? "ON" : "OFF",
        filter_params_.distance_x.min,
        filter_params_.distance_x.max,
        filter_params_.distance_y.enabled ? "ON" : "OFF",
        filter_params_.distance_y.min,
        filter_params_.distance_y.max,
        filter_params_.distance_z.enabled ? "ON" : "OFF",
        filter_params_.distance_z.min,
        filter_params_.distance_z.max,
        filter_params_.voxel_enabled ? "ON" : "OFF",
        filter_params_.voxel_size,
        filter_params_.sor_enabled ? "ON" : "OFF",
        filter_params_.sor_mean_k,
        filter_params_.sor_std_dev_mul_thresh);

    // サブスクライバーとパブリッシャーを作成
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    subscriber_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        topic_params_.input,
        qos,
        std::bind(&PointCloudPreprocesserNode::PointCloudCallback, this, std::placeholders::_1));

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_params_.output, qos);

    RCLCPP_INFO(
        get_logger(),
        "Preprocesser node initialized. Subscribing to '%s', publishing to '%s'",
        topic_params_.input.c_str(),
        topic_params_.output.c_str());
}

// YAMLコンフィグファイルを読み込む
bool PointCloudPreprocesserNode::LoadConfig(const std::string& config_path) {

    try {

        // 相対パスを絶対パスに変換
        std::filesystem::path config_file_path(config_path);
        if (!config_file_path.is_absolute()) {

            config_file_path = std::filesystem::current_path() / config_file_path;
        }

        if (!std::filesystem::exists(config_file_path)) {

            RCLCPP_WARN(get_logger(), "Config file not found: %s", config_file_path.c_str());
            return false;
        }

        // YAMLファイルを読み込む
        YAML::Node config = YAML::LoadFile(config_file_path.string());

        // トピック名を読み込む
        if (config["topics"]) {

            topic_params_.input = config["topics"]["input"].as<std::string>(
                topic_params_.input);
            topic_params_.output = config["topics"]["output"].as<std::string>(
                topic_params_.output);
        }

        // 距離フィルターパラメータを読み込む
        if (config["distance_filter"]) {

            filter_params_.distance_enabled = config["distance_filter"]["enabled"].as<bool>(
                k_default_distance_enabled);

            // X軸フィルターパラメータを読み込む
            if (config["distance_filter"]["x"]) {

                filter_params_.distance_x.enabled =
                    config["distance_filter"]["x"]["enabled"].as<bool>(
                        k_default_axis_distance_x_enabled);
                filter_params_.distance_x.min = config["distance_filter"]["x"]["min"].as<double>(
                    k_default_axis_distance_min);
                filter_params_.distance_x.max = config["distance_filter"]["x"]["max"].as<double>(
                    k_default_axis_distance_max);
            }

            // Y軸フィルターパラメータを読み込む
            if (config["distance_filter"]["y"]) {

                filter_params_.distance_y.enabled =
                    config["distance_filter"]["y"]["enabled"].as<bool>(
                        k_default_axis_distance_y_enabled);
                filter_params_.distance_y.min = config["distance_filter"]["y"]["min"].as<double>(
                    k_default_axis_distance_min);
                filter_params_.distance_y.max = config["distance_filter"]["y"]["max"].as<double>(
                    k_default_axis_distance_max);
            }

            // Z軸フィルターパラメータを読み込む
            if (config["distance_filter"]["z"]) {

                filter_params_.distance_z.enabled =
                    config["distance_filter"]["z"]["enabled"].as<bool>(
                        k_default_axis_distance_z_enabled);
                filter_params_.distance_z.min = config["distance_filter"]["z"]["min"].as<double>(
                    k_default_axis_distance_z_min);
                filter_params_.distance_z.max = config["distance_filter"]["z"]["max"].as<double>(
                    k_default_axis_distance_z_max);
            }
        }

        // Voxelフィルターパラメータを読み込む
        if (config["voxel_filter"]) {

            filter_params_.voxel_enabled = config["voxel_filter"]["enabled"].as<bool>(
                k_default_voxel_enabled);
            filter_params_.voxel_size = config["voxel_filter"]["size"].as<double>(
                k_default_voxel_size);
        }

        // SORフィルターパラメータを読み込む
        if (config["statistical_outlier_removal_filter"]) {

            filter_params_.sor_enabled =
                config["statistical_outlier_removal_filter"]["enabled"].as<bool>(
                    k_default_sor_enabled);
            filter_params_.sor_mean_k = config["statistical_outlier_removal_filter"]["mean_k"]
                .as<int>(k_default_sor_mean_k);
            filter_params_.sor_std_dev_mul_thresh =
                config["statistical_outlier_removal_filter"]["std_dev_mul_thresh"]
                    .as<double>(k_default_sor_std_dev_mul_thresh);
        }

        return true;
    } catch (const std::exception& e) {

        RCLCPP_ERROR(get_logger(), "Error loading config: %s", e.what());
        return false;
    }
}

// ポイントクラウドコールバック
void PointCloudPreprocesserNode::PointCloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg) {

    // PointCloud2をPCLクラウドに変換（PointXYZIで反射強度を保持）
    PointCloudT::Ptr input_cloud(new PointCloudT());
    pcl::fromROSMsg(*msg, *input_cloud);

    // フィルター処理を実行
    PointCloudT::Ptr filtered_cloud = ApplyFilters(input_cloud);

    // フィルター済みクラウドをPointCloud2に変換して発行
    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(*filtered_cloud, output_msg);
    output_msg.header = msg->header;

    publisher_->publish(output_msg);

    RCLCPP_DEBUG(
        get_logger(),
        "Processed cloud: input size=%zu, output size=%zu",
        input_cloud->size(),
        filtered_cloud->size());
}

// フィルター処理メイン関数
PointCloudT::Ptr PointCloudPreprocesserNode::ApplyFilters(const PointCloudT::ConstPtr& cloud) {

    // 入力クラウドをコピーして処理開始
    PointCloudT::Ptr filtered(new PointCloudT(*cloud));

    // 距離フィルターを適用（有効な場合のみ）
    if (filter_params_.distance_enabled) {

        filtered = ApplyDistanceFilter(filtered);
    }

    // Voxelフィルターを適用（有効な場合のみ）
    if (filter_params_.voxel_enabled) {

        filtered = ApplyVoxelFilter(filtered);
    }

    // SORフィルターを適用（有効な場合のみ）
    if (filter_params_.sor_enabled) {

        filtered = ApplyStatisticalOutlierRemovalFilter(filtered);
    }

    return filtered;
}

// 距離フィルター：指定した範囲外のポイントを除去
PointCloudT::Ptr PointCloudPreprocesserNode::ApplyDistanceFilter(
    const PointCloudT::ConstPtr& cloud) {

    PointCloudT::Ptr filtered(new PointCloudT(*cloud));
    std::size_t input_size = cloud->size();

    // X軸フィルターを適用（有効な場合のみ）
    if (filter_params_.distance_x.enabled) {

        PointCloudT::Ptr temp(new PointCloudT());
        pcl::PassThrough<PointT> pass;
        pass.setInputCloud(filtered);
        pass.setFilterFieldName("x");
        pass.setFilterLimits(filter_params_.distance_x.min, filter_params_.distance_x.max);
        pass.filter(*temp);
        filtered = temp;

        RCLCPP_DEBUG(
            get_logger(),
            "Distance filter X: input=%zu, output=%zu",
            input_size,
            filtered->size());
    }

    // Y軸フィルターを適用（有効な場合のみ）
    if (filter_params_.distance_y.enabled) {

        PointCloudT::Ptr temp(new PointCloudT());
        pcl::PassThrough<PointT> pass;
        pass.setInputCloud(filtered);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(filter_params_.distance_y.min, filter_params_.distance_y.max);
        pass.filter(*temp);
        filtered = temp;

        RCLCPP_DEBUG(
            get_logger(),
            "Distance filter Y: input=%zu, output=%zu",
            input_size,
            filtered->size());
    }

    // Z軸フィルターを適用（有効な場合のみ）
    if (filter_params_.distance_z.enabled) {

        PointCloudT::Ptr temp(new PointCloudT());
        pcl::PassThrough<PointT> pass;
        pass.setInputCloud(filtered);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(filter_params_.distance_z.min, filter_params_.distance_z.max);
        pass.filter(*temp);
        filtered = temp;

        RCLCPP_DEBUG(
            get_logger(),
            "Distance filter Z: input=%zu, output=%zu",
            input_size,
            filtered->size());
    }

    return filtered;
}

// Voxelフィルター：ボクセル格子でダウンサンプリング
PointCloudT::Ptr PointCloudPreprocesserNode::ApplyVoxelFilter(const PointCloudT::ConstPtr& cloud) {

    PointCloudT::Ptr filtered(new PointCloudT());

    // ボクセルグリッドフィルターを使用してダウンサンプリング
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(
        filter_params_.voxel_size,
        filter_params_.voxel_size,
        filter_params_.voxel_size);
    voxel.filter(*filtered);

    RCLCPP_DEBUG(
        get_logger(),
        "Voxel filter: input=%zu, output=%zu",
        cloud->size(),
        filtered->size());

    return filtered;
}

// SORフィルター（Statistical Outlier Removal）：統計的外れ値除去
PointCloudT::Ptr PointCloudPreprocesserNode::ApplyStatisticalOutlierRemovalFilter(
    const PointCloudT::ConstPtr& cloud) {

    PointCloudT::Ptr filtered(new PointCloudT());

    // 統計的外れ値除去フィルター
    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(cloud);
    // 各ポイントについて、指定されたkNN内の平均距離を計算
    sor.setMeanK(filter_params_.sor_mean_k);
    // 平均距離の標準偏差の倍数でしきい値を設定
    sor.setStddevMulThresh(filter_params_.sor_std_dev_mul_thresh);
    sor.filter(*filtered);

    RCLCPP_DEBUG(
        get_logger(),
        "SOR filter: input=%zu, output=%zu",
        cloud->size(),
        filtered->size());

    return filtered;
}
