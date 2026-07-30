#ifndef INCLUDE_AKFSFSIM_KALMANFILTER_H
#define INCLUDE_AKFSFSIM_KALMANFILTER_H

#include <vector>
#include <Eigen/Dense>
#include "marker_interfaces/msg/marker.hpp"
#include <map>

using Eigen::VectorXd;
using Eigen::Vector2d;
using Eigen::Vector4d;

using Eigen::MatrixXd;
using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::Matrix4d;
using marker_interfaces::msg::Marker;

class KalmanFilterBase
{
public:
    KalmanFilterBase():m_initialised(false){}
    KalmanFilterBase(std::string set_name):m_initialised(false), m_name(set_name){}
    virtual ~KalmanFilterBase(){}
    void reset(){m_initialised = false;}
    bool isInitialised() const {return m_initialised;}

    virtual Marker getMarkerState() const = 0;
    virtual Matrix3d getMarkerStatePositionCovariance() = 0;

    virtual void predictionStep(double dt) = 0;

    virtual bool handleMeasurement(const Marker& marker) = 0;

    virtual std::string getName() const {return m_name;}


protected:
    VectorXd getState() const {return m_state;}
    MatrixXd getCovariance()const {return m_covariance;}
    void setState(const VectorXd& state ) {m_state = state; m_initialised = true;}
    void setCovariance(const MatrixXd& cov ){m_covariance = cov;}

private:
    bool m_initialised = false;
    VectorXd m_state;
    MatrixXd m_covariance;
    std::string m_name;
};

class KalmanFilterLKF : public KalmanFilterBase
{
public:
KalmanFilterLKF() = default;
KalmanFilterLKF(std::string name): KalmanFilterBase(name){}
Marker getMarkerState() const override;
Matrix3d getMarkerStatePositionCovariance() override;

void predictionStep(double dt) override;

bool handleMeasurement(const Marker& marker) override;
uint64_t m_num_measurements = 0;
uint64_t id;
private:
std::map<uint8_t, uint64_t> m_marker_type{{0, 0}, {1, 0}, {2, 0}, {3, 0}};

};

#endif // INCLUDE_AKFSFSIM_KALMANFILTER_H