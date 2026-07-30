#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <pcl/common/common.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.hpp>
#include "pd_find_pattern/utils.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <pcl/point_types.h>
#include <chrono>
#include <pcl/point_types_conversion.h>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "marker_interfaces/msg/marker.hpp"
#include "marker_interfaces/msg/marker_array.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

class PatternFinder : public rclcpp::Node
{
public:
  PatternFinder()
      : Node("pattern_finder")
  {
    this->declare_parameter<std::string>("topic_name", "livox/lidar");
    std::string topic_name = this->get_parameter("topic_name").as_string();
    cloud_subscribers_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic_name, 10, std::bind(&PatternFinder::cloud_callback, this, _1));
    cloud_publishers_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_cloud", 10);
    viz_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker", 1);
    marker_array_pub_ = this->create_publisher<marker_interfaces::msg::MarkerArray>("detected_markers", 1);
    this->declare_parameter<std::string>("target_frame", "base_link");
    this->declare_parameter<std::string>("source_frame", "livox");


    // Marker detector and its params
    marker_detector_ = std::make_shared<MarkerDetector>();
    {
      {
        rcl_interfaces::msg::ParameterDescriptor int_desc;
        rcl_interfaces::msg::IntegerRange ir;
        ir.from_value = 0; ir.to_value = 255; ir.step = 1;
        int_desc.integer_range.push_back(ir);
        int_desc.description = "Intensity range (0-255)";
        this->declare_parameter<int>("min_intensity", 50, int_desc);
        this->declare_parameter<int>("max_intensity", 255, int_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor cluster_tolerance_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 0.1; fr.step = 0.001;
        cluster_tolerance_desc.floating_point_range.push_back(fr);
        cluster_tolerance_desc.description = "Cluster tolerance (0.0 to 0.1)";
        this->declare_parameter<double>("cluster_tolerance", 0.05, cluster_tolerance_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor cluster_size_desc;
        rcl_interfaces::msg::IntegerRange ir;
        ir.from_value = 1; ir.to_value = 10000; ir.step = 1;
        cluster_size_desc.integer_range.push_back(ir);
        cluster_size_desc.description = "Cluster size (1 to 10000)";
        this->declare_parameter<int>("cluster_min_size", 30, cluster_size_desc);
        this->declare_parameter<int>("cluster_max_size", 1000, cluster_size_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor cluster_max_length_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 1.0; fr.step = 0.01;
        cluster_max_length_desc.floating_point_range.push_back(fr);
        cluster_max_length_desc.description = "Cluster max length (0.0 to 1.0)";
        this->declare_parameter<double>("cluster_max_length", 0.17, cluster_max_length_desc);
      }
      {
        this->declare_parameter<bool>("enable_filter_by_intensity", true);
        this->declare_parameter<bool>("enable_filter_by_cluster_size", true);
        this->declare_parameter<bool>("enable_filter_by_length", true);
        this->declare_parameter<bool>("enable_get_marker", true);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor plane_seg_distance_threshold_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 1.0; fr.step = 0.01;
        plane_seg_distance_threshold_desc.floating_point_range.push_back(fr);
        plane_seg_distance_threshold_desc.description = "Plane segmentation distance threshold (0.0 to 1.0)";
        this->declare_parameter<double>("plane_seg_distance_threshold", 0.01, plane_seg_distance_threshold_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor marker_type_tolerance_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 1.0; fr.step = 0.01;
        marker_type_tolerance_desc.floating_point_range.push_back(fr);
        marker_type_tolerance_desc.description = "Marker type tolerance (0.0 to 1.0)";
        this->declare_parameter<double>("marker_type_tolerance", 0.05, marker_type_tolerance_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor X_type_length_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 0.2; fr.step = 0.01;
        X_type_length_desc.floating_point_range.push_back(fr);
        X_type_length_desc.description = "X type length (0.0 to 0.2)";
        this->declare_parameter<double>("X_type_length", 0.15, X_type_length_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor O_type_length_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 0.2; fr.step = 0.01;
        O_type_length_desc.floating_point_range.push_back(fr);
        O_type_length_desc.description = "O type length (0.0 to 0.2)";
        this->declare_parameter<double>("O_type_length", 0.1, O_type_length_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor T_type_vertical_length_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 0.2; fr.step = 0.001;
        T_type_vertical_length_desc.floating_point_range.push_back(fr);
        T_type_vertical_length_desc.description = "T type vertical length (0.0 to 0.2)";
        this->declare_parameter<double>("T_type_vertical_length", 0.195, T_type_vertical_length_desc);
      }
      {
        rcl_interfaces::msg::ParameterDescriptor T_type_horizontal_length_desc;
        rcl_interfaces::msg::FloatingPointRange fr;
        fr.from_value = 0.0; fr.to_value = 0.2; fr.step = 0.001;
        T_type_horizontal_length_desc.floating_point_range.push_back(fr);
        T_type_horizontal_length_desc.description = "T type horizontal length (0.0 to 0.2)";
        this->declare_parameter<double>("T_type_horizontal_length", 0.13, T_type_horizontal_length_desc);
      }
    }

    // Timer
    this->declare_parameter<int>("process_interval", 50);
    this->declare_parameter<int>("max_cache_age_ms", 200);
    process_timer = this->create_wall_timer(
      std::chrono::milliseconds(this->get_parameter("process_interval").as_int()),
      [this]() { this->process_point_cloud(cloud_cache_); });

    // TF
    tf_buffer_    = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_  = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // pre-allocate/reuse conversions to avoid per-callback allocations
    rgb_cloud_cache_.reset(new pcl::PointCloud<pcl::PointXYZRGB>());
    cloud_cache_.reset(new pcl::PointCloud<pcl::PointXYZI>());
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscribers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publishers_;
  rclcpp::Publisher<marker_interfaces::msg::MarkerArray>::SharedPtr marker_array_pub_;
  std::shared_ptr<MarkerDetector> marker_detector_;
  rclcpp::TimerBase::SharedPtr process_timer;

  // caches to reuse memory between callbacks
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb_cloud_cache_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_cache_;

  rclcpp::Time last_cloud_time_;
  int max_cache_age_ms_{200};

  // TF
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  geometry_msgs::msg::TransformStamped T_target_source;
  std::string source_frame = "";
  std::string target_frame = "";

  // Process point cloud data
  void process_point_cloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud)
  {

    // do we have new data?
    if (last_cloud_time_ + std::chrono::milliseconds(max_cache_age_ms_) < rclcpp::Clock().now()) {
      RCLCPP_DEBUG(this->get_logger(), "Cached cloud is stale, skipping processing.");
      return;
    }

    // Track process time 
    auto start_time = std::chrono::high_resolution_clock::now();

    // Print monochrome cloud information
    RCLCPP_DEBUG(this->get_logger(), "Monochrome PointCloud2 message has %ld points", cloud->size());
    
    // Process the point cloud (e.g., filtering, segmentation)
    std::vector<Marker> markers = detect_markers_pipeline(cloud);

    auto process_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(process_time - start_time);
    RCLCPP_DEBUG(this->get_logger(), "Detected %zu markers. Processing time: %ld ms", markers.size(), duration.count());
    if (markers.size()) {
      // Get number of detected markers for each type
      std::map<MarkerType, size_t> marker_counts;
      for (const auto &marker : markers) {
        marker_counts[marker.type]++;
      }
      for (const auto &[type, count] : marker_counts) {
        RCLCPP_DEBUG(this->get_logger(), "Detected %zu markers of type '%s'", count, MarkerTypeToString(type));
      }
    }

    publish_viz_markers(markers);
    publish_detected_markers(markers);

  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    RCLCPP_DEBUG(this->get_logger(), "#### Received PointCloud2 message with width: %d, height: %d", msg->width, msg->height);
    
    // decide how to interpret incoming PointCloud2
    bool has_rgb = false;
    for (const auto &f : msg->fields) {
      if (f.name == "rgb" || f.name == "rgba") { has_rgb = true; break; }
    }
    
    RCLCPP_DEBUG(this->get_logger(), "PointCloud2 messassge has %s", has_rgb ? "RGB" : "no RGB");
    
    // Track process time 
    auto start_time = std::chrono::high_resolution_clock::now();
    
    auto cloud = cloud_cache_;
    if (has_rgb) {
      // Handle RGB point cloud
      auto rgb_cloud = rgb_cloud_cache_;
      pcl::fromROSMsg(*msg, *rgb_cloud);
      // Print RGB point cloud information
      RCLCPP_DEBUG(this->get_logger(), "RGB PointCloud2 message has %ld points", rgb_cloud->size());
      // Convert RGB to Monochrome
      const size_t N = rgb_cloud->points.size();
      cloud->points.resize(N);
      cloud->width = rgb_cloud->width;
      cloud->height = rgb_cloud->height;
      cloud->is_dense = rgb_cloud->is_dense;
      cloud->header = rgb_cloud->header;

      for (size_t i = 0; i < rgb_cloud->points.size(); ++i) {
        PointXYZRGBtoXYZI(rgb_cloud->points[i], cloud->points[i]);
      }

    }
    else {
      pcl::fromROSMsg(*msg, *cloud);
    }

    last_cloud_time_ = rclcpp::Clock().now();

    auto conversion_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(conversion_time - start_time);
    RCLCPP_DEBUG(this->get_logger(), "PointCloud2 conversion time: %ld ns", duration.count());
  }

  std::vector<Marker> detect_markers_pipeline(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud)
  {
      std::vector<Marker> markers_vec;
      // RCLCPP_DEBUG(this->get_logger(), "####### Starting marker detection pipeline #########");

      pcl::PCLHeader header = cloud->header;

      auto min_intensity = this->get_parameter("min_intensity").as_int();
      auto max_intensity = this->get_parameter("max_intensity").as_int();
      auto cluster_tolerance = this->get_parameter("cluster_tolerance").as_double();
      auto cluster_min_size = this->get_parameter("cluster_min_size").as_int();
      auto cluster_max_size = this->get_parameter("cluster_max_size").as_int();
      auto cluster_max_length = this->get_parameter("cluster_max_length").as_double();
      auto plane_seg_distance_threshold = this->get_parameter("plane_seg_distance_threshold").as_double();
      auto marker_type_tolerance = this->get_parameter("marker_type_tolerance").as_double();
      auto X_type_length = this->get_parameter("X_type_length").as_double();
      auto O_type_length = this->get_parameter("O_type_length").as_double();
      auto T_type_vertical_length = this->get_parameter("T_type_vertical_length").as_double();
      auto T_type_horizontal_length = this->get_parameter("T_type_horizontal_length").as_double();

      bool enable_filter_by_intensity = this->get_parameter("enable_filter_by_intensity").as_bool();
      bool enable_filter_by_cluster = this->get_parameter("enable_filter_by_cluster_size").as_bool();
      bool enable_filter_by_length = this->get_parameter("enable_filter_by_length").as_bool();
      bool enable_get_marker = this->get_parameter("enable_get_marker").as_bool();

      auto cloud_current = cloud;

      if (enable_filter_by_intensity) {
        auto cloud_filtered = marker_detector_->filter_by_intensity(cloud, min_intensity, max_intensity);
        RCLCPP_DEBUG(this->get_logger(), "Filtered %ld points by intensity", cloud->size() - cloud_filtered->size());
        cloud_current = cloud_filtered;
      }

      // Precheck cloud empty
      if (cloud_current->empty()) return markers_vec;

      std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> clusters;
      if (enable_filter_by_cluster) {
        clusters = marker_detector_->get_clusters(cloud_current, cluster_tolerance, cluster_min_size, cluster_max_size);
        RCLCPP_DEBUG(this->get_logger(), "Detected %ld clusters", clusters.size());
      } else {
        // treat whole cloud as single cluster when clustering is disabled
        clusters.clear();
        clusters.push_back(cloud_current);
        RCLCPP_DEBUG(this->get_logger(), "Clustering disabled: treating whole cloud as one cluster (%zu points)", cloud_current->size());
      }

      // Precheck clusters empty
      if (clusters.empty()) return markers_vec;

      std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> final_clusters;
      if (enable_filter_by_length) {
        final_clusters = marker_detector_->filter_clusters_by_length(clusters, cluster_max_length, cluster_max_length, true);
        RCLCPP_DEBUG(this->get_logger(), "Filtered clusters by length -> %zu clusters remain", final_clusters.size());
      } else {
        final_clusters = std::move(clusters);
        RCLCPP_DEBUG(this->get_logger(), "Length filtering disabled: keeping %zu clusters", final_clusters.size());
      }

      // Precheck final clusters empty
      if (final_clusters.empty()) return markers_vec;

      auto clusters_cloud = concatenate_cluster_to_cloud(final_clusters, header);
      publish_debug_points(clusters_cloud);

      // Check if transform is needed
      target_frame = this->get_parameter("target_frame").as_string();
      if (source_frame != header.frame_id) { 
        source_frame = header.frame_id; // So no longer need to transform
        try {
          T_target_source = tf_buffer_->lookupTransform(
            target_frame, source_frame,
            tf2::TimePointZero,
            50ms);
        } catch (const tf2::TransformException & ex) {
          RCLCPP_ERROR(this->get_logger(),
            "Could not transform %s to %s: %s",
            target_frame.c_str(), source_frame.c_str(), ex.what());
        }

        // Print transform information
        RCLCPP_DEBUG(this->get_logger(), "Transform from %s to %s:",
                    source_frame.c_str(), target_frame.c_str());
        RCLCPP_DEBUG(this->get_logger(), " Translation: [%.2f, %.2f, %.2f]",
                    T_target_source.transform.translation.x,
                    T_target_source.transform.translation.y,
                    T_target_source.transform.translation.z);
        RCLCPP_DEBUG(this->get_logger(), " Rotation: [%.2f, %.2f, %.2f, %.2f]",
                    T_target_source.transform.rotation.x,
                    T_target_source.transform.rotation.y,
                    T_target_source.transform.rotation.z,
                    T_target_source.transform.rotation.w);
      }

      // Transform final_clusters to target frame
      std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> transformed_clusters;
      for (const auto& cluster : final_clusters) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cluster(new pcl::PointCloud<pcl::PointXYZI>());
        pcl_ros::transformPointCloud(*cluster, *transformed_cluster, T_target_source);
        transformed_clusters.push_back(transformed_cluster);
      }
      
      if (enable_get_marker) {
        for (const auto& marker : transformed_clusters)
        {
            auto [plane_coeff, inlier] = marker_detector_->get_plane_coefficient(marker, plane_seg_distance_threshold);
            // check if segmentation is valid
            if (!inlier) {
              RCLCPP_ERROR(this->get_logger(), "Invalid segmentation for marker");
              continue;
            }
            auto centroid = marker_detector_->get_centroid(marker);
            MarkerType marker_type = marker_detector_->get_marker_type(marker, marker_type_tolerance, X_type_length, O_type_length, T_type_vertical_length, T_type_horizontal_length);

            if (marker_type == MarkerType::UNKNOW) {
              // Print out unknown marker type information
              RCLCPP_WARN(this->get_logger(), "Detected unknown marker type");
              RCLCPP_WARN(this->get_logger(), " Marker centroid: [%f, %f, %f]", centroid[0], centroid[1], centroid[2]);
              RCLCPP_WARN(this->get_logger(), " Plane coefficients: [%f, %f, %f]", plane_coeff.values[0], plane_coeff.values[1], plane_coeff.values[2]);
              RCLCPP_WARN(this->get_logger(), " Marker dimensions: [%.2f, %.2f]", marker_detector_->get_cluster_horizontal_length(marker), marker_detector_->get_cluster_vertical_length(marker));
            }
            if (marker_type == MarkerType::T) {
              RCLCPP_INFO(this->get_logger(), "Detected T marker");
            }
            if (marker_type == MarkerType::O) {
              RCLCPP_INFO(this->get_logger(), "Detected O marker");
            }
            if (marker_type == MarkerType::X) {
              RCLCPP_INFO(this->get_logger(), "Detected X marker");
            }

            // auto marker_pt = Marker(marker_type, centroid[0], centroid[1], centroid[2],
            //     plane_coeff.values[0], plane_coeff.values[1], plane_coeff.values[2]);

            auto marker_pt = Marker();
            marker_pt.type = marker_type;
            marker_pt.position[0] = centroid[0];
            marker_pt.position[1] = centroid[1];
            marker_pt.position[2] = centroid[2];
            marker_pt.normal[0] = plane_coeff.values[0];
            marker_pt.normal[1] = plane_coeff.values[1];
            marker_pt.normal[2] = plane_coeff.values[2];
            marker_pt.frame_id = target_frame;

            markers_vec.push_back(marker_pt);
        }
      }

      return markers_vec;
  }

  void publish_debug_points(pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud) 
  {
    sensor_msgs::msg::PointCloud2::SharedPtr debug_cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(*cloud, *debug_cloud);
    debug_cloud->header.frame_id = cloud->header.frame_id;
    debug_cloud->header.stamp = rclcpp::Clock().now();
    this->cloud_publishers_->publish(*debug_cloud);
  }

  void publish_viz_markers(std::vector<Marker> markers) 
  {
    visualization_msgs::msg::MarkerArray marker_array;

    size_t id = 0;
    for (const auto &raw_marker : markers) {
      visualization_msgs::msg::Marker marker;
      marker.id = id++;
      marker.header.frame_id = raw_marker.frame_id;
      marker.header.stamp = rclcpp::Clock().now();

      marker.color.r = 0.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;

      switch (raw_marker.type)
      {
      case MarkerType::T :
        marker.color.b = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "T_shape";
        break;
      case MarkerType::O :
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
        marker.color.b = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "O_shape";
        break;
      case MarkerType::X :
        marker.color.r = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "X_shape";
        break;
      
      case MarkerType::UNKNOW:
        marker.color.r = 0.5f;
        marker.color.g = 0.5f;
        marker.color.b = 0.0f;
        marker.ns = "unknown_shape";
        marker.type = visualization_msgs::msg::Marker::ARROW;
        break;
      }
      

      marker.action = visualization_msgs::msg::Marker::ADD;

      // marker.pose.position.x = raw_marker.position[0];
      // marker.pose.position.y = raw_marker.position[1];
      // marker.pose.position.z = raw_marker.position[2];
      // marker.pose.orientation.x = 0.0;
      // marker.pose.orientation.y = 0.0;
      // marker.pose.orientation.z = 0.0;
      // marker.pose.orientation.w = 1.0;
      geometry_msgs::msg::Point start;
      start.x = raw_marker.position[0];
      start.y = raw_marker.position[1];
      start.z = raw_marker.position[2];
      marker.points.push_back(start);

      geometry_msgs::msg::Point end;
      double scale = 0.3;
      end.x = raw_marker.position[0] + raw_marker.normal[0] * scale;
      end.y = raw_marker.position[1] + raw_marker.normal[1] * scale;
      end.z = raw_marker.position[2] + raw_marker.normal[2] * scale;
      marker.points.push_back(end);

      marker.scale.x = 0.05;
      marker.scale.y = 0.1;
      marker.scale.z = 0.15;

      marker.lifetime = rclcpp::Duration::from_seconds(0.5);

      marker_array.markers.push_back(marker);
    }

    this->viz_marker_pub_->publish(marker_array);
  }

  void publish_detected_markers(const std::vector<Marker> &markers)
  {
    marker_interfaces::msg::MarkerArray marker_array;
    for (const auto &marker : markers) {
      marker_interfaces::msg::Marker marker_msg;
      marker_msg.type = static_cast<int32_t>(marker.type);
      marker_msg.position.x = marker.position[0];
      marker_msg.position.y = marker.position[1];
      marker_msg.position.z = marker.position[2];
      marker_msg.normal.x = marker.normal[0];
      marker_msg.normal.y = marker.normal[1];
      marker_msg.normal.z = marker.normal[2];
      marker_msg.header.frame_id = marker.frame_id;
      marker_msg.header.stamp = rclcpp::Clock().now();
      marker_array.markers.push_back(marker_msg);

      assert(marker_msg.header.frame_id == this->get_parameter("target_frame").as_string());
    }
    this->marker_array_pub_->publish(marker_array);
  }
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatternFinder>());
  rclcpp::shutdown();
  return 0;
}
