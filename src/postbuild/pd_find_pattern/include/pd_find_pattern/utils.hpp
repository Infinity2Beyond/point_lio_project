//
// Created by huynh on 10/21/25.
//

#ifndef PCL_FIND_PATTERN_UTILS_H
#define PCL_FIND_PATTERN_UTILS_H

#include <chrono>
#include <iostream>
#include <ostream>
#include <thread>
#include <utility>
#include <vector>
#include <pcl/ModelCoefficients.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/search/kdtree.h>
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_plotter.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/common/transforms.h>

enum MarkerType
{
    T, O, X, UNKNOW
};

// convert MarkerType -> string (fast, constexpr-like)
inline const char * MarkerTypeToString(MarkerType m) noexcept {
    switch (m) {
        case T:       return "T";
        case O:       return "O";
        case X:       return "X";
        case UNKNOW:  return "UNKNOW";
        default:      return "UNKNOWN";
    }
}

struct Marker
{
    Marker(MarkerType type, float x, float y, float z, float nx, float ny, float nz)
        : type(type)
    {
        this->position[0] = x;
        this->position[1] = y;
        this->position[2] = z;
        this->normal[0] = nx;
        this->normal[1] = ny;
        this->normal[2] = nz;
    }

    Marker(){}

    friend std::ostream& operator<<(std::ostream& os, const Marker& obj)
    {
        return os
            << "Pose3D(\n"
            << "- type: " << obj.type << "\n"
            << "- position:\n" << obj.position << "\n"
            << "- normal:\n" << obj.normal
            << "\n)\n";
    }

    Eigen::Vector3f position; // [x, y, z]
    Eigen::Vector3f normal; // [nx, ny, nz]
    MarkerType type;
    std::string frame_id;

};

class MarkerDetector
{
public:
    MarkerDetector() = default;

    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> get_clusters(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float tolerance, const uint32_t min_size, const uint32_t max_size);

    MarkerType get_marker_type(const pcl::PointCloud<pcl::PointXYZI>::Ptr& marker, const float tolerance, const float X_type_length, const float O_type_length, const float T_type_vertical_length, const float T_type_horizontal_length);

    Eigen::Vector4f get_centroid(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cluster);

    std::pair<pcl::ModelCoefficients, pcl::PointIndices::Ptr> get_plane_coefficient(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float distance_threshold = 0.01);

    std::vector<Marker> detect_markers_pipeline(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float tolerance=0.01, bool visualize = false);

    void plot_intensity_histogram(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const uint8_t nbins = 50);
    void plot_cloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud);
    void plot_cloud_plane_line(const pcl::PointCloud<pcl::PointXYZI>::Ptr &marker, const pcl::ModelCoefficients &plane_coeff);
    pcl::PointCloud<pcl::PointXYZI>::Ptr filter_by_intensity(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in, const uint8_t min=50, const uint8_t max=255);
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> filter_clusters_by_volume(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, const float threshold = 0.05);
    double get_cluster_vertical_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cluster);
    double get_cluster_horizontal_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cluster);
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> filter_clusters_by_length(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, const float vlength, const float hlength, bool take_smaller = false, const float tolerance = 0.05);

private:
    // Add private member variables and methods as needed
};


pcl::PointCloud<pcl::PointXYZI>::Ptr concatenate_cluster_to_cloud(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, pcl::PCLHeader &header);


#endif //PCL_FIND_PATTERN_UTILS_H