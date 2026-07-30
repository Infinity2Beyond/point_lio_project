#include "markers_tracker/kalmanfilter.hpp"

// -------------------------------------------------- //
constexpr double INIT_POS_STD = 1.0;
constexpr double INIT_NORMAL_STD = 1.0;
constexpr double ACCEL_STD = 1.0;
constexpr double GPS_POS_STD = 2.0;


constexpr double NIS_THRESHOLD = 50.0; // Normalised Innovation Squared threshold

constexpr bool INIT_ON_FIRST_PREDICTION = false;
constexpr bool REJECT_FAULTY_MEASUREMENTS = false;
// -------------------------------------------------- //

void KalmanFilterLKF::predictionStep(double dt)
{
    dt = dt; // Prevent unused variable warning
    if (!isInitialised() && INIT_ON_FIRST_PREDICTION)
    {
        // TODO: Should we add the marker type to the state vector?
        Eigen::Matrix<double, 6, 1> state = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();

        state << 0, 0, 0, 0, 0, 0;

        // Set the initial covariance
        double init_pos_var = INIT_POS_STD * INIT_POS_STD;
        double init_normal_var = INIT_NORMAL_STD * INIT_NORMAL_STD;
        cov <<  init_pos_var, 0, 0, 0, 0, 0,
                0, init_pos_var, 0, 0, 0, 0,
                0, 0, init_pos_var, 0, 0, 0,
                0, 0, 0, init_normal_var, 0, 0,
                0, 0, 0, 0, init_normal_var, 0,
                0, 0, 0, 0, 0, init_normal_var;

        setState(state);
        setCovariance(cov);
        // ----------------------------------------------------------------------- //
    }

    if (isInitialised())
    {
        Eigen::Matrix<double, 6, 1> state = getState();
        Eigen::Matrix<double, 6, 6> cov = getCovariance();

        auto F = Eigen::Matrix<double, 6, 6>::Identity();

        // Predict the state
        state = F * state;

        // Predict the covariance
        MatrixXd Q = MatrixXd::Identity(6,6) * ACCEL_STD * ACCEL_STD;
        MatrixXd L =  MatrixXd::Identity(6,6);

        cov = F * cov * F.transpose() + L * Q * L.transpose();


        // ----------------------------------------------------------------------- //

        setState(state);
        setCovariance(cov);
    }
}

bool KalmanFilterLKF::handleMeasurement(const Marker& meas)
{
    if(isInitialised())
    {
        Eigen::Matrix<double, 6, 1> state = getState();
        Eigen::Matrix<double, 6, 6> cov = getCovariance();
        Eigen::Matrix<double, 6, 1> z;
        z << meas.position.x, meas.position.y, meas.position.z, meas.normal.x, meas.normal.y, meas.normal.z;


        MatrixXd R = MatrixXd::Identity(6,6) * GPS_POS_STD * GPS_POS_STD;
        MatrixXd H = MatrixXd::Identity(6,6);

        VectorXd y = z - H * state;
        MatrixXd S = H*cov*H.transpose() + R;
        MatrixXd K = cov*H.transpose()*S.inverse();

        state = state + K*y;
        cov = (MatrixXd::Identity(6,6) - K*H) * cov;

        /* Faulty measurement test */
        double NIS = y.transpose()*S.inverse()*y;
        if (NIS >= NIS_THRESHOLD && REJECT_FAULTY_MEASUREMENTS) {
            // std::cout << "GPS NIS Failed: " << NIS << std::endl;
            return false; // Skip the update step if the measurement is faulty
        }

        // ----------------------------------------------------------------------- //

        setState(state);
        setCovariance(cov);
        m_marker_type[meas.type]++;
    }
    else
    {
        VectorXd state = Eigen::Matrix<double, 6, 1>::Zero();
        MatrixXd cov = MatrixXd::Zero(6, 6);

        state << meas.position.x, meas.position.y, meas.position.z, meas.normal.x, meas.normal.y, meas.normal.z;

        // Set the initial covariance
        double init_pos_var = GPS_POS_STD * GPS_POS_STD;
        double init_normal_var = INIT_NORMAL_STD * INIT_NORMAL_STD;
        cov <<  init_pos_var, 0, 0, 0, 0, 0,
                0, init_pos_var, 0, 0, 0, 0,
                0, 0, init_pos_var, 0, 0, 0,
                0, 0, 0, init_normal_var, 0, 0,
                0, 0, 0, 0, init_normal_var, 0,
                0, 0, 0, 0, 0, init_normal_var;

        setState(state);
        setCovariance(cov);
        m_marker_type[meas.type] = 1;
        // ----------------------------------------------------------------------- //
    }
    m_num_measurements++;
    return true; // Measurement processed successfully
}

Matrix3d KalmanFilterLKF::getMarkerStatePositionCovariance()
{
    Matrix3d pos_cov = Matrix3d::Zero();
    MatrixXd cov = getCovariance();
    if (isInitialised() && cov.size() != 0){pos_cov << cov(0,0), cov(1,1), cov(2,2);}
    return pos_cov;
}


Marker KalmanFilterLKF::getMarkerState() const
{
    if (isInitialised())
    {
        VectorXd state = getState(); // STATE VECTOR [X,Y,Z,NX,NY,NZ]
        Marker marker;
        marker.position.x = state[0];
        marker.position.y = state[1];
        marker.position.z = state[2];
        marker.normal.x = state[3];
        marker.normal.y = state[4];
        marker.normal.z = state[5];
        marker.id = id;
        // get marker type with biggest count
        auto max_type = 
            std::max_element(
                m_marker_type.begin(), 
                m_marker_type.end(),
                [](const auto& a, const auto& b) { return a.second < b.second; }
            );
        if (max_type != m_marker_type.end()) {
            marker.type = max_type->first;
        }
        else 
        {
            marker.type = marker_interfaces::msg::Marker::UNKNOW; // unknown
        }
        return marker;
    }
    return Marker();
}
