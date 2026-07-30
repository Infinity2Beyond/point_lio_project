#include "pd_find_pattern/utils.hpp"
// #include "utils.hpp"

//
// Created by huynh on 10/21/25.
//


// Actual implementation of function
void MarkerDetector::plot_intensity_histogram(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const uint8_t nbins)
{
    if (std::getenv("DISPLAY") == nullptr) {
        // headless: skip visualization
        return;
    }
    auto plotter = pcl::visualization::PCLPlotter();
    std::vector<double> intensity_vec{};
    intensity_vec.reserve(cloud->points.size());
    for (const auto &p : *cloud)
    {
        intensity_vec.push_back(p.intensity);
    }
    plotter.addHistogramData(intensity_vec, nbins);
    plotter.plot();
}

void MarkerDetector::plot_cloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud)
{
    pcl::visualization::CloudViewer viewer("Cloud Viewer");
    viewer.showCloud(cloud);
    while (!viewer.wasStopped()){}
}

void MarkerDetector::plot_cloud_plane_line(const pcl::PointCloud<pcl::PointXYZI>::Ptr& marker, const pcl::ModelCoefficients& plane_coeff)
{
    pcl::visualization::PCLVisualizer::Ptr viewer (new pcl::visualization::PCLVisualizer ("3D Viewer"));
    viewer->setBackgroundColor (0.0, 0.0, 0.0);
    viewer->addPointCloud<pcl::PointXYZI>(marker, "marker");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "marker");
    viewer->addCoordinateSystem (1.0);
    viewer->initCameraParameters();

    viewer->addPlane(plane_coeff, "plane");

    auto centroid = get_centroid(marker);
    pcl::ModelCoefficients line_coeff;
    line_coeff.values.resize(6);
    line_coeff.values[0] = centroid[0];
    line_coeff.values[1] = centroid[1];
    line_coeff.values[2] = centroid[2];

    line_coeff.values[3] = plane_coeff.values[0];
    line_coeff.values[4] = plane_coeff.values[1];
    line_coeff.values[5] = plane_coeff.values[2];

    viewer->addLine(line_coeff, "line");



    while (!viewer->wasStopped())
    {
        viewer->spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}



pcl::PointCloud<pcl::PointXYZI>::Ptr MarkerDetector::filter_by_intensity(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in, const uint8_t min, const uint8_t max)
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PassThrough<pcl::PointXYZI> pass;
    pass.setInputCloud(cloud_in);
    pass.setFilterFieldName("intensity");
    pass.setFilterLimits(min, max);
    pass.filter(*cloud_filtered);
    return cloud_filtered;
}

std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> MarkerDetector::filter_clusters_by_volume(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, const float threshold)
{
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> filtered_clusters{};
    for (const auto& cluster : clusters)
    {
        pcl::PointXYZI min_pt, max_pt;
        pcl::getMinMax3D(*cluster, min_pt, max_pt);
        double volume = (max_pt.x - min_pt.x) * (max_pt.y - min_pt.y) * (max_pt.z - min_pt.z);
        if (volume < threshold)
        {
            filtered_clusters.push_back(cluster);
        }
    }
    return filtered_clusters;
}

double MarkerDetector::get_cluster_vertical_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cluster) {
    pcl::PointXYZI min_pt, max_pt;
    pcl::getMinMax3D(*cluster, min_pt, max_pt);
    double z_length = (max_pt.z - min_pt.z);
    return z_length;
}

double MarkerDetector::get_cluster_horizontal_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cluster) {
    pcl::PointXYZI min_pt, max_pt;
    pcl::getMinMax3D(*cluster, min_pt, max_pt);
    // double z_length = (max_pt.z - min_pt.z);
    double x_length = (max_pt.x - min_pt.x);
    double y_length = (max_pt.y - min_pt.y);
    double horizontal_length = sqrt(x_length * x_length + y_length * y_length);
    return horizontal_length;
}

bool is_cluster_fit_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cluster, const float vlength, const float hlength, const float tolerance = 0.05) {
    pcl::PointXYZI min_pt, max_pt;
    pcl::getMinMax3D(*cluster, min_pt, max_pt);
    double z_length = (max_pt.z - min_pt.z);
    double x_length = (max_pt.x - min_pt.x);
    double y_length = (max_pt.y - min_pt.y);
    double horizontal_length = sqrt(x_length * x_length + y_length * y_length);
    if (abs(z_length - vlength) < tolerance && abs(horizontal_length - hlength) < tolerance)
        return true;
    return false;
}

bool is_cluster_smaller_than_length(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cluster, const float vlength, const float hlength) {
    pcl::PointXYZI min_pt, max_pt;
    pcl::getMinMax3D(*cluster, min_pt, max_pt);
    double z_length = (max_pt.z - min_pt.z);
    double x_length = (max_pt.x - min_pt.x);
    double y_length = (max_pt.y - min_pt.y);
    double horizontal_length = sqrt(x_length * x_length + y_length * y_length);
    if ((z_length < vlength) && (horizontal_length < hlength))
        return true;
    return false;
}

std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> MarkerDetector::filter_clusters_by_length(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, const float vlength, const float hlength,
     bool take_smaller, const float tolerance)
{
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> filtered_clusters{};
    for (const auto &cluster : clusters)
    {
        if (is_cluster_fit_length(cluster, vlength, hlength, tolerance))
        {
            filtered_clusters.push_back(cluster);
        }
        else if (take_smaller && is_cluster_smaller_than_length(cluster, vlength, hlength))
        {
            filtered_clusters.push_back(cluster);
        }
    }
    return filtered_clusters;
}


std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> MarkerDetector::get_clusters(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float tolerance, const uint32_t min_size, const uint32_t max_size)
{
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(cloud);
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(tolerance); // 2cm
    ec.setMinClusterSize(min_size);
    ec.setMaxClusterSize(max_size);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);

    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> clusters{};
    // std::cout << "Number of cluster: " << cluster_indices.size() << std::endl;
    for (const auto& cluster : cluster_indices)
    {
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZI>);
        for (const auto& idx : cluster.indices)
        {
            cloud_cluster->push_back((*cloud)[idx]);
        }
        cloud_cluster->width = cloud_cluster->size();
        cloud_cluster->height = 1;
        cloud_cluster->is_dense = true;
        clusters.push_back(cloud_cluster);
    }
    return clusters;
}

MarkerType MarkerDetector::get_marker_type(const pcl::PointCloud<pcl::PointXYZI>::Ptr& marker, const float tolerance, const float X_type_length, const float O_type_length, const float T_type_vertical_length, const float T_type_horizontal_length) {
    // Constant to compare
    // float X_type_length = 0.15; // unit: meter
    // float O_type_length = 0.1;
    // float T_type_vertical_length = 0.195;
    // float T_type_horizontal_length = 0.13;

    if (is_cluster_fit_length(marker, X_type_length, X_type_length, tolerance))
        return MarkerType::X;
    if (is_cluster_fit_length(marker, O_type_length, O_type_length, tolerance))
        return MarkerType::O;
    if (is_cluster_fit_length(marker, T_type_vertical_length, T_type_horizontal_length, tolerance))
        return MarkerType::T;
    return MarkerType::UNKNOW;
}



Eigen::Vector4f MarkerDetector::get_centroid(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cluster)
{
    Eigen::Vector4f centroid;
    pcl::compute3DCentroid(*cluster, centroid);

    return centroid;
}

std::pair<pcl::ModelCoefficients, pcl::PointIndices::Ptr> MarkerDetector::get_plane_coefficient(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float distance_threshold)
{
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    // Create segmentation object
    pcl::SACSegmentation<pcl::PointXYZI> seg;
    // Optional
    seg.setOptimizeCoefficients(true);
    // Mandatory
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(distance_threshold);

    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty())
    {
        PCL_ERROR("Could not estimate a planar model for the given dataset.\n");
        return {};
    }

    // Make sure the normal vector always face to the coordinate system
    float a = coefficients->values[0];
    float b = coefficients->values[1];
    float c = coefficients->values[2];
    float d = coefficients->values[3];

    auto p = cloud->points[inliers->indices[0]];

    Eigen::Vector3f n(a,b,c);
    Eigen::Vector3f point(p.x,p.y,p.z);

    n.normalize();

    if (n.dot(point) > 0)
    {
        n = -n;
        d = -d;
    }

    coefficients->values[0] = n(0);
    coefficients->values[1] = n(1);
    coefficients->values[2] = n(2);
    coefficients->values[3] = d;

    return {*coefficients, inliers};
}


std::vector<Marker> MarkerDetector::detect_markers_pipeline(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const float tolerance, bool visualize)
{
    std::vector<Marker> markers_vec;
    auto cloud_filtered = filter_by_intensity(cloud);
    auto clusters = get_clusters(cloud_filtered, 0.05, 30, 1000);
    auto markers = filter_clusters_by_length(clusters, 0.17, 0.17, true);


    // for (const auto& marker : markers)
    // {
    //     auto centroid = get_centroid(marker);
    //     markers_vec.push_back(centroid);
    //     // plot_cloud(marker);
    //     std::cout << centroid << std::endl;
    // }

    // for (const auto& marker : markers)
    // {
    //     auto [plane_coeff, inlier] = get_plane_coefficient(marker, 0.01);
    //     auto centroid = get_centroid(marker);
    //     MarkerType marker_type = get_marker_type(marker, tolerance);

    //     auto marker_pt = Marker(marker_type, centroid[0], centroid[1], centroid[2],
    //         plane_coeff.values[0], plane_coeff.values[1], plane_coeff.values[2]);

    //     markers_vec.push_back(marker_pt);

    //     if (visualize)
    //     {
    //         plot_cloud_plane_line(marker, plane_coeff);
    //     }
    // }
    return markers_vec;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr concatenate_cluster_to_cloud(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clusters, pcl::PCLHeader &header)
{
// Concatenate clusters into a single cloud
pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);

// Concatenate clusters into a single cloud
cloud->header = header;

for (const auto& cluster : clusters)
{
    *cloud += *cluster;
}
return cloud;
}