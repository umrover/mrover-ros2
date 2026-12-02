#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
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
     * 3D Standard Wiener Process (Brownian Motion):
     *   W(0) = 0,  dW = W(t + dt) - W(t) ~ N(0, dt * I_3)
     */
    struct WienerProcess {
        Eigen::Vector3d state{Eigen::Vector3d::Zero()};
        std::normal_distribution<double> unitNormal{0.0, 1.0};

        void reset() {
            state.setZero();
        }

        auto increment(double dt, std::default_random_engine& rng) -> Eigen::Vector3d {
            double clampedDt = std::max(0.0, dt);
            if (clampedDt <= 0.0) {
                return Eigen::Vector3d::Zero();
            }
            Eigen::Vector3d dW = std::sqrt(clampedDt) * Eigen::Vector3d{unitNormal(rng), unitNormal(rng), unitNormal(rng)};
            state += dW;
            return dW;
        }
    };

    /**
     * Discrete-time First-Order Gauss-Markov (Ornstein-Uhlenbeck) process in 3D:
     *   dx_t = -(1 / tau) * x_t * dt + sigma * sqrt(2 / tau) * dW_t
     * Discretized using Wiener process increments dW ~ N(0, dt * I_3):
     *   x_{k+1} = phi * x_k + sigma * sqrt((1 - phi^2) / dt) * dW_k,  phi = exp(-dt / tau)
     * where sigma is the stationary standard deviation (m) and tau is the correlation time constant (s).
     */
    struct FirstOrderGaussMarkov {
        double sigma{0.01};
        double tau{10.0};
        Eigen::Vector3d state{Eigen::Vector3d::Zero()};
        WienerProcess wiener;

        void reset(std::default_random_engine& rng, bool steadyState = true) {
            wiener.reset();
            if (!steadyState || sigma <= 0.0) {
                state.setZero();
                return;
            }
            state = sigma * Eigen::Vector3d{wiener.unitNormal(rng), wiener.unitNormal(rng), wiener.unitNormal(rng)};
        }

        auto step(double dt, std::default_random_engine& rng) -> Eigen::Vector3d const& {
            if (sigma <= 0.0) {
                state.setZero();
                return state;
            }

            if (tau <= 0.0) {
                // Degenerates to uncorrelated white Gaussian noise
                state = sigma * Eigen::Vector3d{wiener.unitNormal(rng), wiener.unitNormal(rng), wiener.unitNormal(rng)};
                return state;
            }

            double clampedDt = std::max(0.0, dt);
            if (clampedDt <= 0.0) {
                return state;
            }

            Eigen::Vector3d dW = wiener.increment(clampedDt, rng);
            double phi = std::exp(-clampedDt / tau);
            double wienerGain = sigma * std::sqrt(std::max(0.0, 1.0 - phi * phi) / clampedDt);
            state = phi * state + wienerGain * dW;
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

        // State tracking (updated from /ground_truth)
        Eigen::Vector3d mPosEnu{0.0, 0.0, 0.0};
        Eigen::Quaterniond mQuat{1.0, 0.0, 0.0, 0.0};
        Eigen::Vector3d mLinearVel{0.0, 0.0, 0.0};
        Eigen::Vector3d mAngularVel{0.0, 0.0, 0.0};
        Eigen::Vector3d mLinearAccel{0.0, 0.0, 9.81};
        bool mHasGroundTruth{false};
        std::optional<rclcpp::Time> mLastGroundTruthStamp;
        std::optional<rclcpp::Time> mLastGpsTime;

        // Random Number Generators & Noise Processes
        std::default_random_engine mRng{std::random_device{}()};
        FirstOrderGaussMarkov mGpsNoiseProcess;
        std::normal_distribution<double> mGyroDist{0.0, 0.005};
        std::normal_distribution<double> mAccelDist{0.0, 0.01};

        // Callbacks & Helpers
        void groundTruthCallback(nav_msgs::msg::Odometry::ConstSharedPtr const& msg);
        void publishGps();
        void publishImu();

        [[nodiscard]] auto cartesianToGeodetic(Eigen::Vector3d const& cartesian) const -> Eigen::Vector3d;
        [[nodiscard]] auto makeNavSatFix(Eigen::Vector3d const& geodetic, std::string const& frameId, rclcpp::Time const& stamp) const -> sensor_msgs::msg::NavSatFix;
    };

} // namespace mrover

