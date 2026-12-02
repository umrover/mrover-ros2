#include "simulator.publisher.hpp"

namespace mrover {

    FakeSensorPublisher::FakeSensorPublisher(rclcpp::NodeOptions const& options)
        : Node("fake_sensor_publisher", options) {

        declare_parameter("ref_lat", 42.293195);
        declare_parameter("ref_lon", -83.7096706);
        declare_parameter("ref_alt", 0.0);
        declare_parameter("ref_heading", 90.0);
        declare_parameter("gps_rate_hz", 10.0);
        declare_parameter("imu_rate_hz", 50.0);
        declare_parameter("gps_noise_std", 0.02);
        declare_parameter("gps_noise_tau", 10.0);
        declare_parameter("antenna_baseline_m", 0.2);

        mRefLat = get_parameter("ref_lat").as_double();
        mRefLon = get_parameter("ref_lon").as_double();
        mRefAlt = get_parameter("ref_alt").as_double();
        mRefHeadingDeg = get_parameter("ref_heading").as_double();
        mGpsRateHz = get_parameter("gps_rate_hz").as_double();
        mImuRateHz = get_parameter("imu_rate_hz").as_double();
        mGpsNoiseStd = get_parameter("gps_noise_std").as_double();
        mGpsNoiseTau = get_parameter("gps_noise_tau").as_double();
        mAntennaBaselineM = get_parameter("antenna_baseline_m").as_double();

        mGpsNoiseProcess.sigma = mGpsNoiseStd;
        mGpsNoiseProcess.tau = mGpsNoiseTau;
        mGpsNoiseProcess.reset(mRng);

        // Subscribe to simulator ground truth
        mGroundTruthSub = create_subscription<nav_msgs::msg::Odometry>(
            "/ground_truth", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr const& msg) {
                groundTruthCallback(msg);
            });
        
        // Publishers for GPS
        mGpsCenterPub = create_publisher<sensor_msgs::msg::NavSatFix>("/gps/fix", 10);
        mGpsLeftPub = create_publisher<sensor_msgs::msg::NavSatFix>("/left_gps/fix", 10);
        mGpsRightPub = create_publisher<sensor_msgs::msg::NavSatFix>("/right_gps/fix", 10);
        mGpsStatusPub = create_publisher<mrover::msg::FixStatus>("/gps_fix_status", 10);

        // Publishers for IMU
        mImuDataPub = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
        mImuRawPub = create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", 10);
        mZedImuRawPub = create_publisher<sensor_msgs::msg::Imu>("/zed_imu/data_raw", 10);

        // Timers
        auto gpsPeriod = std::chrono::duration<double>(1.0 / mGpsRateHz);
        mGpsTimer = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(gpsPeriod),
            [this]() { publishGps(); });

        auto imuPeriod = std::chrono::duration<double>(1.0 / mImuRateHz);
        mImuTimer = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(imuPeriod),
            [this]() { publishImu(); });

        RCLCPP_INFO(get_logger(),
                    "FakeSensorPublisher (C++) initialized. ref_lat=%.6f, ref_lon=%.6f, gps_rate=%.1f Hz, imu_rate=%.1f Hz, gps_noise_std=%.3f m, gps_noise_tau=%.1f s",
                    mRefLat, mRefLon, mGpsRateHz, mImuRateHz, mGpsNoiseStd, mGpsNoiseTau);
    }

    void FakeSensorPublisher::groundTruthCallback(nav_msgs::msg::Odometry::ConstSharedPtr const& msg) {
        mPosEnu = {msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z};
        mQuat = Eigen::Quaterniond{
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z}
                    .normalized();

        Eigen::Vector3d linearVel{
            msg->twist.twist.linear.x,
            msg->twist.twist.linear.y,
            msg->twist.twist.linear.z};
        mAngularVel = {
            msg->twist.twist.angular.x,
            msg->twist.twist.angular.y,
            msg->twist.twist.angular.z};

        rclcpp::Time stamp{msg->header.stamp};
        if (mHasGroundTruth && mLastGroundTruthStamp) {
            double dt = (stamp - *mLastGroundTruthStamp).seconds();
            if (dt > 1e-4) {
                Eigen::Vector3d worldAccel = (linearVel - mLinearVel) / dt;
                mLinearAccel = mQuat.inverse() * (worldAccel + Eigen::Vector3d{0.0, 0.0, 9.81});
            }
        } else {
            mLinearAccel = mQuat.inverse() * Eigen::Vector3d{0.0, 0.0, 9.81};
        }

        mLinearVel = linearVel;
        mLastGroundTruthStamp = stamp;
        mHasGroundTruth = true;
    }

    auto FakeSensorPublisher::cartesianToGeodetic(Eigen::Vector3d const& cartesian) const -> Eigen::Vector3d {
        constexpr double equatorialRadius = 6378137.0;
        constexpr double flattening = 1.0 / 298.257223563;
        constexpr double eccentricity2 = 2 * flattening - flattening * flattening;
        constexpr double degToRad = std::numbers::pi_v<double> / 180.0;

        double lat0 = mRefLat * degToRad;
        double lon0 = mRefLon * degToRad;
        double h0 = mRefAlt;

        double sinLat0 = std::sin(lat0);
        double temp = 1.0 / (1.0 - eccentricity2 * sinLat0 * sinLat0);
        double primeVerticalRadius = equatorialRadius * std::sqrt(temp);
        double radiusNorth = primeVerticalRadius * (1 - eccentricity2) * temp;
        double radiusEast = primeVerticalRadius * std::cos(lat0);

        double refHeadingRad = mRefHeadingDeg * degToRad;
        double lat = (lat0 + (std::cos(refHeadingRad) * cartesian.x() + std::sin(refHeadingRad) * cartesian.y()) / radiusNorth) / degToRad;
        double lon = (lon0 - (-std::sin(refHeadingRad) * cartesian.x() + std::cos(refHeadingRad) * cartesian.y()) / radiusEast) / degToRad;
        double alt = h0 + cartesian.z();

        return {lat, lon, alt};
    }

    auto FakeSensorPublisher::makeNavSatFix(Eigen::Vector3d const& geodetic, std::string const& frameId, rclcpp::Time const& stamp) const -> sensor_msgs::msg::NavSatFix {
        sensor_msgs::msg::NavSatFix fix;
        fix.header.stamp = stamp;
        fix.header.frame_id = frameId;
        fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
        fix.latitude = geodetic.x();
        fix.longitude = geodetic.y();
        fix.altitude = geodetic.z();
        double var = mGpsNoiseStd * mGpsNoiseStd;
        fix.position_covariance = {var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var};
        fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        return fix;
    }

    void FakeSensorPublisher::publishGps() {
        if (!mHasGroundTruth) return;

        auto now = get_clock()->now();
        double dt = mLastGpsTime ? (now - *mLastGpsTime).seconds() : 0.0;
        mLastGpsTime = now;

        Eigen::Vector3d const& noise = mGpsNoiseProcess.step(dt, mRng);
        Eigen::Vector3d noisyCenterPos = mPosEnu + noise;

        // In rover body frame, +Y is lateral to the left
        Eigen::Vector3d leftOffsetBody{0.0, mAntennaBaselineM / 2.0, 0.0};
        Eigen::Vector3d leftOffsetWorld = mQuat * leftOffsetBody;

        // 1. Center GPS (/gps/fix)
        Eigen::Vector3d centerGeo = cartesianToGeodetic(noisyCenterPos);
        mGpsCenterPub->publish(makeNavSatFix(centerGeo, "center_gps", now));

        // 2. Left GPS (/left_gps/fix)
        Eigen::Vector3d leftGeo = cartesianToGeodetic(noisyCenterPos + leftOffsetWorld);
        mGpsLeftPub->publish(makeNavSatFix(leftGeo, "left_gps", now));

        // 3. Right GPS (/right_gps/fix)
        Eigen::Vector3d rightGeo = cartesianToGeodetic(noisyCenterPos - leftOffsetWorld);
        mGpsRightPub->publish(makeNavSatFix(rightGeo, "right_gps", now));

        // 4. GPS Fix Status (/gps_fix_status)
        mrover::msg::FixStatus fixStatus;
        fixStatus.header.stamp = now;
        fixStatus.header.frame_id = "gps";
        fixStatus.fix_type.fix = mrover::msg::FixType::FIXED;
        mGpsStatusPub->publish(fixStatus);
    }

    void FakeSensorPublisher::publishImu() {
        if (!mHasGroundTruth) return;

        auto now = get_clock()->now();

        sensor_msgs::msg::Imu imuMsg;
        imuMsg.header.stamp = now;
        imuMsg.header.frame_id = "imu";

        imuMsg.orientation.w = mQuat.w();
        imuMsg.orientation.x = mQuat.x();
        imuMsg.orientation.y = mQuat.y();
        imuMsg.orientation.z = mQuat.z();

        imuMsg.angular_velocity.x = mAngularVel.x();
        imuMsg.angular_velocity.y = mAngularVel.y();
        imuMsg.angular_velocity.z = mAngularVel.z();

        imuMsg.linear_acceleration.x = mLinearAccel.x();
        imuMsg.linear_acceleration.y = mLinearAccel.y();
        imuMsg.linear_acceleration.z = mLinearAccel.z();

        imuMsg.orientation_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
        imuMsg.angular_velocity_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
        imuMsg.linear_acceleration_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};

        // 1. Calibrated IMU (/imu/data)
        mImuDataPub->publish(imuMsg);

        // 2. Raw IMU (/imu/data_raw & /zed_imu/data_raw) with sensor noise
        sensor_msgs::msg::Imu rawMsg = imuMsg;
        rawMsg.angular_velocity.x += mGyroDist(mRng);
        rawMsg.angular_velocity.y += mGyroDist(mRng);
        rawMsg.angular_velocity.z += mGyroDist(mRng);
        rawMsg.linear_acceleration.x += mAccelDist(mRng);
        rawMsg.linear_acceleration.y += mAccelDist(mRng);
        rawMsg.linear_acceleration.z += mAccelDist(mRng);

        mImuRawPub->publish(rawMsg);
        mZedImuRawPub->publish(rawMsg);
    }

} // namespace mrover

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<mrover::FakeSensorPublisher>());
    rclcpp::shutdown();
    return 0;
}

