#include "rclcpp/rclcpp.hpp"
#include "marker_interfaces/msg/marker.hpp"
#include "marker_interfaces/msg/marker_array.hpp"
#include "markers_tracker/kalmanfilter.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <vector>
#include "Eigen/Dense"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_eigen/tf2_eigen.hpp"

namespace markers_tracker
{
// Functions prototypes
Eigen::VectorXd getMarkerStateVector(const marker_interfaces::msg::Marker& marker);

class MarkersTracker : public rclcpp::Node
{
public:
  MarkersTracker() : Node("markers_tracker")
  {
    marker_array_sub_ = this->create_subscription<marker_interfaces::msg::MarkerArray>(
      "detected_markers", 10, std::bind(&MarkersTracker::handleMeasurementCallback, this, std::placeholders::_1));
    marker_array_pub_ = this->create_publisher<marker_interfaces::msg::MarkerArray>("tracked_markers", 10);
    marker_array_viz_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("tracked_markers_viz", 10);
    publish_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&MarkersTracker::publish_tracked_markers, this));

    // TF
    tf_buffer_    = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_  = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Declare parameters
    {
      rcl_interfaces::msg::ParameterDescriptor data_association_threshold_desc;
      rcl_interfaces::msg::FloatingPointRange fr;
      fr.from_value = 0.0; fr.to_value = 1.0; fr.step = 0.01;
      data_association_threshold_desc.floating_point_range.push_back(fr);
      data_association_threshold_desc.description = "Data association threshold (0.0 to 1.0)";
      this->declare_parameter<double>("data_association_threshold", 0.2);
    }
    {
      rcl_interfaces::msg::ParameterDescriptor target_frame_desc;
      target_frame_desc.description = "Target frame for marker transformations";
      this->declare_parameter<std::string>("target_frame", "odom", target_frame_desc);
    }
    {
      this->declare_parameter<bool>("track_unknown_markers", false);
      this->declare_parameter<bool>("publish_detected_X_type", true);
      this->declare_parameter<bool>("publish_detected_X_type_viz", true);
    }
    {
      // min measurements to be tracked
      rcl_interfaces::msg::ParameterDescriptor min_measurements_desc;
      rcl_interfaces::msg::IntegerRange ir;
      ir.from_value = 1; ir.to_value = 100; ir.step = 1;
      min_measurements_desc.integer_range.push_back(ir);
      min_measurements_desc.description = "Minimum measurements to be tracked (1 to 100)";
      this->declare_parameter<int>("min_measurements", 5, min_measurements_desc);
    }
  }
private:
  // Add your private members and methods here
  rclcpp::Subscription<marker_interfaces::msg::MarkerArray>::SharedPtr marker_array_sub_;
  rclcpp::Publisher<marker_interfaces::msg::MarkerArray>::SharedPtr marker_array_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_viz_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  std::vector<KalmanFilterLKF> m_trackers;
  std::string m_frame_id;

  // TF
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  void handleMeasurementCallback(const marker_interfaces::msg::MarkerArray::SharedPtr msg)
  {
    RCLCPP_DEBUG(this->get_logger(), "Received measurements");
    marker_interfaces::msg::MarkerArray measurements = *msg;
    
    // Transform measurement to our target frame
    m_frame_id = this->get_parameter("target_frame").as_string();
    for (auto &marker : measurements.markers)
    {
      if (marker.header.frame_id != m_frame_id)
      {
        // Transform marker to our target frame
        transformMarkerToFrame(marker, m_frame_id);
      }
    }

    // Feed measurements to trackers
    double data_association_threshold = this->get_parameter("data_association_threshold").as_double();
    try 
    {
      for (const auto &marker : measurements.markers)
      {
        // Track unknown markers?
        bool track_unknown_markers = this->get_parameter("track_unknown_markers").as_bool();
        if (!track_unknown_markers && marker.type == marker_interfaces::msg::Marker::UNKNOW) return;

        // Data association
        double min_distance = std::numeric_limits<double>::max();
        int best_tracker_idx = -1;

        for (size_t i = 0; i < m_trackers.size(); ++i)
        {
          auto tracker_marker_vector = markers_tracker::getMarkerStateVector(m_trackers[i].getMarkerState());
          auto marker_vector = markers_tracker::getMarkerStateVector(marker);
          double distance = (tracker_marker_vector - marker_vector).norm();
          if (distance < min_distance)
          {
            min_distance = distance;
            best_tracker_idx = static_cast<int>(i);
          }
        }

        // If the best tracker is close enough, update it with the new measurement
        if (best_tracker_idx != -1 && min_distance < data_association_threshold)
        {
          m_trackers[best_tracker_idx].handleMeasurement(marker);
        }
        else
        {
          // If no existing tracker is close enough, create a new one
          KalmanFilterLKF new_tracker;
          new_tracker.id = m_trackers.size();
          new_tracker.handleMeasurement(marker);
          m_trackers.push_back(new_tracker);
        }
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Error processing measurements: %s", e.what());
    }
  }

  void publish_tracked_markers() 
  {
    auto tracked_markers = get_tracked_markers();
    RCLCPP_DEBUG(this->get_logger(), "Current tracked markers: %zu", tracked_markers.size());
    publish_viz_markers(tracked_markers);
    publish_filtered_markers(tracked_markers);
  }

  void publish_filtered_markers(std::vector<marker_interfaces::msg::Marker> markers) 
  {
    marker_interfaces::msg::MarkerArray marker_array;
    for (const auto &marker : markers)
    {
      // Skip publishing if the marker is of type X and the parameter is set
      if (marker.type == marker_interfaces::msg::Marker::X && !this->get_parameter("publish_detected_X_type").as_bool()) {
        continue;
      }
      marker_array.markers.push_back(marker);
    }
    this->marker_array_pub_->publish(marker_array);
  }

  void publish_viz_markers(std::vector<marker_interfaces::msg::Marker> markers) 
  {
    visualization_msgs::msg::MarkerArray marker_array;

    for (const auto &raw_marker : markers) {
      // Skip publishing if the marker is of type X and the parameter is set
      if (raw_marker.type == marker_interfaces::msg::Marker::X && !this->get_parameter("publish_detected_X_type_viz").as_bool()) {
        continue;
      }

      visualization_msgs::msg::Marker marker;
      marker.id = raw_marker.id;
      marker.header.frame_id = m_frame_id;
      marker.header.stamp = rclcpp::Clock().now();

      marker.color.r = 0.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;

      switch (raw_marker.type)
      {
      case marker_interfaces::msg::Marker::T :
        marker.color.b = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "T_shape";
        break;
      case marker_interfaces::msg::Marker::O :
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
        marker.color.b = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "O_shape";
        break;
      case marker_interfaces::msg::Marker::X :
        marker.color.r = 1.0f;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.ns = "X_shape";
        break;

      case marker_interfaces::msg::Marker::UNKNOW:
        marker.color.r = 0.5f;
        marker.color.g = 0.5f;
        marker.color.b = 0.0f;
        marker.ns = "unknown_shape";
        marker.type = visualization_msgs::msg::Marker::ARROW;
        break;
      }
      

      marker.action = visualization_msgs::msg::Marker::ADD;

      geometry_msgs::msg::Point start = raw_marker.position;
      marker.points.push_back(start);

      geometry_msgs::msg::Point end = raw_marker.position;
      double scale = 0.3;
      end.x += raw_marker.normal.x * scale;
      end.y += raw_marker.normal.y * scale;
      end.z += raw_marker.normal.z * scale;
      marker.points.push_back(end);

      marker.scale.x = 0.05;
      marker.scale.y = 0.1;
      marker.scale.z = 0.15;

      marker.lifetime = rclcpp::Duration::from_seconds(0.5);

      marker_array.markers.push_back(marker);
    }

    this->marker_array_viz_pub_->publish(marker_array);
  }

  std::vector<marker_interfaces::msg::Marker> get_tracked_markers() 
  {
    std::vector<marker_interfaces::msg::Marker> tracked_markers;
    for (const auto &tracker : m_trackers)
    {
      auto marker = tracker.getMarkerState();
      marker.header.frame_id = m_frame_id;
      auto min_measurements = this->get_parameter("min_measurements").as_int();
      if (tracker.m_num_measurements >= min_measurements)
        tracked_markers.push_back(marker);
    }
    return tracked_markers;
  }

  void transformMarkerToFrame(marker_interfaces::msg::Marker& marker, const std::string& target_frame)
  {
      // TF transform to get the transform that maps points from the source frame into the target frame
      const std::string source_frame = marker.header.frame_id;
      geometry_msgs::msg::TransformStamped T_target_source;
      try {
        T_target_source = tf_buffer_->lookupTransform(
          target_frame, source_frame,
          tf2::TimePointZero);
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

      // Apply the transform to the marker's position and normal
      // create homogeneous transformation matrices
      Eigen::Matrix4d T_source_target = Eigen::Matrix4d::Identity();
      T_source_target.block<3, 3>(0, 0) = tf2::transformToEigen(T_target_source).rotation();
      T_source_target.block<3, 1>(0, 3) = tf2::transformToEigen(T_target_source).translation();

      Eigen::Vector4d position(marker.position.x, marker.position.y, marker.position.z, 1.0);
      Eigen::Vector4d normal(marker.normal.x, marker.normal.y, marker.normal.z, 0.0);

      position = T_source_target * position;
      normal = T_source_target * normal;

      marker.position.x = position.x();
      marker.position.y = position.y();
      marker.position.z = position.z();
      marker.normal.x = normal.x();
      marker.normal.y = normal.y();
      marker.normal.z = normal.z();
  }

};

// Helper function to convert a Marker message to an Eigen vector
Eigen::VectorXd getMarkerStateVector(const marker_interfaces::msg::Marker& marker)
{
  Eigen::VectorXd state(6);
  state << marker.position.x, marker.position.y, marker.position.z,
           marker.normal.x, marker.normal.y, marker.normal.z;
  return state;
}

}  // namespace markers_tracker


int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<markers_tracker::MarkersTracker>());
  rclcpp::shutdown();
  return 0;
}
