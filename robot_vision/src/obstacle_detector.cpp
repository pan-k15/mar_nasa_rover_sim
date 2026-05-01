/**
 * obstacle_detector.cpp
 *
 * Subscribes to /lidar/points (PointCloud2) and uses a simple height-threshold
 * pass-through filter + clustering to detect obstacles.  Publishes the nearest
 * obstacle pose on /vision/obstacle_pose.
 *
 * Relies on PCL for cloud processing and publishes visualization markers.
 */

#include <memory>
#include <vector>
#include <limits>
#include <string>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/header.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

#include "pcl_conversions/pcl_conversions.h"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/centroid.h>

using namespace std::chrono_literals;

class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector()
  : Node("obstacle_detector")
  {
    // ── Parameters ─────────────────────────────────────────────────────────
    declare_parameter<double>("min_height",         0.10);  // m above ground
    declare_parameter<double>("max_height",         2.00);
    declare_parameter<double>("voxel_size",         0.05);  // m
    declare_parameter<double>("cluster_tolerance",  0.30);  // m
    declare_parameter<int>   ("min_cluster_size",   20);
    declare_parameter<int>   ("max_cluster_size",   10000);
    declare_parameter<double>("danger_distance",    1.50);  // m — triggers obstacle alert

    min_height_        = get_parameter("min_height").as_double();
    max_height_        = get_parameter("max_height").as_double();
    voxel_size_        = get_parameter("voxel_size").as_double();
    cluster_tolerance_ = get_parameter("cluster_tolerance").as_double();
    min_cluster_size_  = get_parameter("min_cluster_size").as_int();
    max_cluster_size_  = get_parameter("max_cluster_size").as_int();
    danger_distance_   = get_parameter("danger_distance").as_double();

    // ── I/O ────────────────────────────────────────────────────────────────
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetector::cloudCallback, this, std::placeholders::_1));

    obstacle_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/vision/obstacle_pose", 10);

    detections_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(
      "/vision/detections3d", 10);

    filtered_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/vision/filtered_cloud", rclcpp::SensorDataQoS());

    RCLCPP_INFO(get_logger(),
      "ObstacleDetector ready. Danger threshold: %.1f m", danger_distance_);
  }

private:
  // Subscriptions / publishers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr  obstacle_pub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr     filtered_cloud_pub_;

  // Parameters
  double min_height_, max_height_, voxel_size_, cluster_tolerance_, danger_distance_;
  int    min_cluster_size_, max_cluster_size_;

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // ── 1. Convert to PCL ──────────────────────────────────────────────────
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) return;

    // ── 2. Height pass-through (remove ground) ────────────────────────────
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(min_height_, max_height_);
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pass.filter(*filtered);

    // ── 3. Voxel down-sample ──────────────────────────────────────────────
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(filtered);
    vg.setLeafSize(
      static_cast<float>(voxel_size_),
      static_cast<float>(voxel_size_),
      static_cast<float>(voxel_size_));
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>);
    vg.filter(*downsampled);

    // Publish filtered cloud for RViz2 debug
    sensor_msgs::msg::PointCloud2 filtered_ros;
    pcl::toROSMsg(*downsampled, filtered_ros);
    filtered_ros.header = msg->header;
    filtered_cloud_pub_->publish(filtered_ros);

    if (downsampled->empty()) return;

    // ── 4. Euclidean cluster extraction ───────────────────────────────────
    auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
    tree->setInputCloud(downsampled);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cluster_tolerance_);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(downsampled);
    ec.extract(cluster_indices);

    if (cluster_indices.empty()) return;

    // ── 5. Find closest cluster centroid ─────────────────────────────────
    double min_dist = std::numeric_limits<double>::max();
    Eigen::Vector4f nearest_centroid;

    vision_msgs::msg::Detection3DArray detections;
    detections.header = msg->header;

    for (const auto & indices : cluster_indices) {
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*downsampled, indices.indices, centroid);

      double dist = std::sqrt(
        centroid[0] * centroid[0] + centroid[1] * centroid[1]);

      vision_msgs::msg::Detection3D det;
      det.header = msg->header;
      det.bbox.center.position.x = static_cast<double>(centroid[0]);
      det.bbox.center.position.y = static_cast<double>(centroid[1]);
      det.bbox.center.position.z = static_cast<double>(centroid[2]);
      detections.detections.push_back(det);

      if (dist < min_dist) {
        min_dist = dist;
        nearest_centroid = centroid;
      }
    }

    detections_pub_->publish(detections);

    // ── 6. Alert if too close ─────────────────────────────────────────────
    if (min_dist < danger_distance_) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg->header;
      pose.pose.position.x = static_cast<double>(nearest_centroid[0]);
      pose.pose.position.y = static_cast<double>(nearest_centroid[1]);
      pose.pose.position.z = static_cast<double>(nearest_centroid[2]);
      pose.pose.orientation.w = 1.0;

      obstacle_pub_->publish(pose);

      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Obstacle at %.2f m! (%.2f, %.2f)",
        min_dist,
        static_cast<double>(nearest_centroid[0]),
        static_cast<double>(nearest_centroid[1]));
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
