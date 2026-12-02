#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <mrover/msg/fix_status.hpp>
#include <mrover/msg/fix_type.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace mrover {

    /**
     * Discrete-time First-Order Gauss-Markov (Ornstein-Uhlenbeck) process in 3D:
     *   x_{k+1} = phi * x_k + sigma * sqrt(1 - phi^2) * w_k,  phi = exp(-dt / tau)
     * where sigma is the stationary standard deviation (m) and tau is the correlation time constant (s).
     */
    struct FirstOrderGaussMarkov {
        double sigma{0.02};
        double tau{10.0};
        Eigen::Vector3d state{Eigen::Vector3d::Zero()};
        std::normal_distribution<double> unitNormal{0.0, 1.0};

        void reset(std::default_random_engine& rng, bool steadyState = true) {
            if (!steadyState || sigma <= 0.0) {
                state.setZero();
                return;
            }
            state = sigma * Eigen::Vector3d{unitNormal(rng), unitNormal(rng), unitNormal(rng)};
        }

        auto step(double dt, std::default_random_engine& rng) -> Eigen::Vector3d const& {
            if (sigma <= 0.0) {
                state.setZero();
                return state;
            }

            Eigen::Vector3d whiteNoise{unitNormal(rng), unitNormal(rng), unitNormal(rng)};

            if (tau <= 0.0) {
                // Degenerates to uncorrelated white Gaussian noise
                state = sigma * whiteNoise;
                return state;
            }

            double clampedDt = std::max(0.0, dt);
            double phi = std::exp(-clampedDt / tau);
            double drivingStd = sigma * std::sqrt(std::max(0.0, 1.0 - phi * phi));
            state = phi * state + drivingStd * whiteNoise;
            return state;
        }
    };

    class FakeSensorPublisher : public rclcpp::Node {
    public:
        explicit FakeSensorPublisher(rclcpp::NodeOptions const& options = rclcpp::NodeOptions{});

    private:
        // ROS Subscribers & Publishers
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mGroundTruthSub;

        rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr mGpsCenterPub;
        rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr mGpsLeftPub;
        rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr mGpsRightPub;
        rclcpp::Publisher<mrover::msg::FixStatus>::SharedPtr mGpsStatusPub;

        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr mImuDataPub;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr mImuRawPub;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr mZedImuRawPub;

        // Timers
        rclcpp::TimerBase::SharedPtr mGpsTimer;
        rclcpp::TimerBase::SharedPtr mImuTimer;

        // Parameters
        double mRefLat{42.293195};
        double mRefLon{-83.7096706};
        double mRefAlt{0.0};
        double mRefHeadingDeg{90.0};
        double mGpsRateHz{10.0};
        double mImuRateHz{50.0};
        double mGpsNoiseStd{0.02};
        double mGpsNoiseTau{10.0};
        double mAntennaBaselineM{0.2};
        bool mSimulateMotion{false};

        // State tracking
        Eigen::Vector3d mPosEnu{0.0, 0.0, 0.0};
        Eigen::Quaterniond mQuat{1.0, 0.0, 0.0, 0.0};
        Eigen::Vector3d mAngularVel{0.0, 0.0, 0.0};
        Eigen::Vector3d mLinearAccel{0.0, 0.0, 9.81};
        bool mHasGroundTruth{false};
        rclcpp::Time mStartTime;
        rclcpp::Time mLastGpsTime;

        // Random Number Generators & Noise Processes
        std::default_random_engine mRng{std::random_device{}()};
        FirstOrderGaussMarkov mGpsNoiseProcess;
        std::normal_distribution<double> mGyroDist{0.0, 0.005};

        // Callbacks & Helpers
        void groundTruthCallback(nav_msgs::msg::Odometry::ConstSharedPtr const& msg);
        void publishGps();
        void publishImu();
        void updateSyntheticMotion();

        [[nodiscard]] auto cartesianToGeodetic(Eigen::Vector3d const& cartesian) const -> Eigen::Vector3d;
        [[nodiscard]] auto makeNavSatFix(Eigen::Vector3d const& geodetic, std::string const& frameId, rclcpp::Time const& stamp) const -> sensor_msgs::msg::NavSatFix;
    };

} // namespace mrover

