#include "zed_wrapper.hpp"
#include <stdexcept>

namespace mrover {
    template<typename TEnum>
    [[nodiscard]] auto stringToZedEnum(std::string_view string) -> TEnum {
        using int_t = std::underlying_type_t<TEnum>;
        for (int_t i = 0; i < static_cast<int_t>(TEnum::LAST); ++i) {
            if (sl::String{string.data()} == sl::toString(static_cast<TEnum>(i))) {
                return static_cast<TEnum>(i);
            }
        }
        throw std::invalid_argument("Invalid enum string");
    }


    ZedWrapper::ZedWrapper(rclcpp::NodeOptions const& options) : Node(NODE_NAME, options), mLoopProfilerGrab{get_logger()}, mLoopProfilerUpdate{get_logger()} {
        try {
            RCLCPP_INFO(this->get_logger(), "Created Zed Wrapper Node, %s", NODE_NAME);

            // Declare and set Params
            int imageWidth{};
            int imageHeight{};

            std::string svoFile{};

            std::string grabResolutionString, depthModeString;

            std::vector<ParameterWrapper> params{
                    {"device_name", mDeviceName, "zed"},
                    {"depth_confidence", mDepthConfidence, 70},
                    {"serial_number", mSerialNumber, -1},
                    {"grab_target_fps", mGrabTargetFps, 60},
                    {"texture_confidence", mTextureConfidence, 100},
                    {"image_width", imageWidth, 1280},
                    {"image_height", imageHeight, 720},
                    {"svo_file", svoFile, ""},
                    {"use_depth_stabilization", mUseDepthStabilization, false},
                    {"grab_resolution", grabResolutionString, std::string{sl::toString(sl::RESOLUTION::HD720)}},
                    {"depth_mode", depthModeString, std::string{sl::toString(sl::DEPTH_MODE::NEURAL)}},
                    {"depth_maximum_distance", mDepthMaximumDistance, 12.0},
                    {"use_builtin_visual_odom", mUseBuiltinPosTracking, false},
                    {"use_pose_smoothing", mUsePoseSmoothing, true},
                    {"use_area_memory", mUseAreaMemory, true},
                    {"use_body_tracking", mBodyTrackingEnabled, true},
                    {"use_right_image", mUseRightImage, true}};

            ParameterWrapper::declareParameters(this, params);

            // Publishers
            mRightImgPub = create_publisher<sensor_msgs::msg::Image>(std::format("/{}/right/image", mDeviceName), 1);
            mLeftImgPub = create_publisher<sensor_msgs::msg::Image>(std::format("/{}/left/image", mDeviceName), 1);
            mImuPub = create_publisher<sensor_msgs::msg::Imu>(std::format("/{}_imu/data_raw", mDeviceName), 1);
            mMagPub = create_publisher<sensor_msgs::msg::MagneticField>(std::format("/{}_imu/mag", mDeviceName), 1);
            mPcPub = create_publisher<sensor_msgs::msg::PointCloud2>(std::format("/{}/left/points", mDeviceName), 1);
            mRightCamInfoPub = create_publisher<mrover::msg::CameraInfo>(std::format("/{}/right/camera_info", mDeviceName), 1);
            mLeftCamInfoPub = create_publisher<mrover::msg::CameraInfo>(std::format("/{}/left/camera_info", mDeviceName), 1);
            mMagHeadingPub = create_publisher<mrover::msg::Heading>(std::format("/{}_imu/mag_heading", mDeviceName), 1);
            mBodyPub = create_publisher<mrover::msg::Body>(std::format("/{}/body", mDeviceName), 1);

            mSvoPath = svoFile.c_str();

            if (imageWidth < 0 || imageHeight < 0) {
                throw std::invalid_argument("Invalid image dimensions");
            }
            if (mGrabTargetFps < 0) {
                throw std::invalid_argument("Invalid grab target framerate");
            }

            mImageResolution = sl::Resolution(imageWidth, imageHeight);
            mPointResolution = sl::Resolution(imageWidth, imageHeight);
            mNormalsResolution = sl::Resolution(imageWidth, imageHeight);

            RCLCPP_INFO_STREAM(get_logger(), std::format("Resolution: {} image: {}x{} points: {}x{}",
                                                         grabResolutionString, mImageResolution.width, mImageResolution.height, mPointResolution.width, mPointResolution.height)
                                                     .c_str());
            RCLCPP_INFO_STREAM(get_logger(), std::format("Use builtin visual odometry: {}", mUseBuiltinPosTracking ? "true" : "false"));

            sl::InitParameters initParameters;

            if (mSvoPath) {
                initParameters.input.setFromSVOFile(mSvoPath);
            } else {
                if (mSerialNumber == -1) {
                    initParameters.input.setFromCameraID(-1);
                } else {
                    initParameters.input.setFromSerialNumber(mSerialNumber);
                }
            }

            RCLCPP_INFO_STREAM(get_logger(), grabResolutionString);

            initParameters.depth_stabilization = mUseDepthStabilization;
            initParameters.camera_resolution = stringToZedEnum<sl::RESOLUTION>(grabResolutionString);
            initParameters.depth_mode = stringToZedEnum<sl::DEPTH_MODE>(depthModeString);
            initParameters.coordinate_units = sl::UNIT::METER;
            initParameters.sdk_verbose = true; // Log useful information
            initParameters.camera_fps = mGrabTargetFps;
            initParameters.coordinate_system = sl::COORDINATE_SYSTEM::RIGHT_HANDED_Z_UP_X_FWD; // Match ROS
            initParameters.depth_maximum_distance = static_cast<float>(mDepthMaximumDistance);
            RCLCPP_INFO_STREAM(get_logger(), depthModeString);

            mDepthEnabled = initParameters.depth_mode != sl::DEPTH_MODE::NONE;

            if (mZed.open(initParameters) != sl::ERROR_CODE::SUCCESS) {
                throw std::runtime_error(std::format("{} failed to open", mDeviceName));
            }

            mZedInfo = mZed.getCameraInformation();

            if (mUseBuiltinPosTracking) {
                sl::PositionalTrackingParameters positionalTrackingParameters;
                positionalTrackingParameters.enable_pose_smoothing = mUsePoseSmoothing;
                positionalTrackingParameters.enable_area_memory = mUseAreaMemory;
                mZed.enablePositionalTracking(positionalTrackingParameters);
            }

            // body tracking set up
            if (mBodyTrackingEnabled) {
                if (!mDepthEnabled) {
                    RCLCPP_WARN(get_logger(), "Body tracking requires depth, disabling it");
                    mBodyTrackingEnabled = false;
                } else {
                    // Body tracking requires positional tracking. TF publishing stays gated on mUseBuiltinPosTracking.
                    if (!mUseBuiltinPosTracking) {
                        mZed.enablePositionalTracking(sl::PositionalTrackingParameters{});
                    }

                    sl::BodyTrackingParameters bodyParams;
                    bodyParams.detection_model = sl::BODY_TRACKING_MODEL::HUMAN_BODY_FAST;
                    // BODY_18 is the smallest skeleton. It has no root orientation output, so derive it from keypoints.
                    bodyParams.body_format = sl::BODY_FORMAT::BODY_18;
                    bodyParams.enable_tracking = true;
                    bodyParams.enable_body_fitting = false;
                    bodyParams.allow_reduced_precision_inference = true;

                    if (sl::ERROR_CODE err = mZed.enableBodyTracking(bodyParams); err != sl::ERROR_CODE::SUCCESS) {
                        RCLCPP_WARN_STREAM(get_logger(), std::format("Failed to enable body tracking: {}", sl::toString(err).c_str()));
                        mBodyTrackingEnabled = false;
                    }
                    mBodyRuntimeParams.detection_confidence_threshold = 40;
                }
            }

            // cudaDeviceProp is a data structure that stores the configs and capabilities of a GPU
            cudaDeviceProp prop{};
            cudaGetDeviceProperties(&prop, 0);

            // Log the specs of the current GPU running the ZED wrapper
            RCLCPP_INFO_STREAM(get_logger(), std::format("MP count: {}, Max threads/MP: {}, Max blocks/MP: {}, max threads/block: {}",
                                                         prop.multiProcessorCount, prop.maxThreadsPerMultiProcessor, prop.maxBlocksPerMultiProcessor, prop.maxThreadsPerBlock));

            // Create thread that retrieve()s ZED frames and swap()s the data when mutex is not held.
            mGrabThread = std::thread(&ZedWrapper::grabThread, this);

            // Create thread that safely publishes the swapped data.
            mPointCloudThread = std::thread(&ZedWrapper::pointCloudUpdateThread, this);
        } catch (std::exception const& e) {
            RCLCPP_FATAL_STREAM(get_logger(), std::format("Exception while starting: {}", e.what()));
            rclcpp::shutdown();
        }
    }


    auto ZedWrapper::grabThread() -> void {
        RCLCPP_INFO(this->get_logger(), "Starting grab thread");

        // Initialize runtime parameters outside of loop
        sl::RuntimeParameters runtimeParameters;
        runtimeParameters.confidence_threshold = mDepthConfidence;
        runtimeParameters.texture_confidence_threshold = mTextureConfidence;

        while (rclcpp::ok()) {
            try {
                mLoopProfilerGrab.beginLoop();

                // grab measures from ZED
                if (sl::ERROR_CODE error = mZed.grab(runtimeParameters); error != sl::ERROR_CODE::SUCCESS)
                    throw std::runtime_error(std::format("{} failed to grab {}", mDeviceName, sl::toString(error).c_str()));

                mLoopProfilerGrab.measureEvent(std::format("{}_grab", mDeviceName));

                // Retrieval has to happen on the same thread as grab so that the image and point cloud are synced
                if (mUseRightImage) {
                    if (mZed.retrieveImage(mGrabMeasures.rightImage, sl::VIEW::RIGHT, sl::MEM::GPU, mImageResolution) != sl::ERROR_CODE::SUCCESS)
                        throw std::runtime_error(std::format("{} failed to retrieve right image", mDeviceName));

                    mLoopProfilerGrab.measureEvent(std::format("{}_retrieve_right_image", mDeviceName));
                }

                // Retrieve left image
                if (mZed.retrieveImage(mGrabMeasures.leftImage, sl::VIEW::LEFT, sl::MEM::GPU, mImageResolution) != sl::ERROR_CODE::SUCCESS)
                    throw std::runtime_error(std::format("{} failed to retrieve left image", mDeviceName));

                mLoopProfilerGrab.measureEvent(std::format("{}_retrieve_left_image", mDeviceName));

                // Only left set is used for processing
                // If depth is enabled, retrieve point cloud
                if (mDepthEnabled) {
                    if (mZed.retrieveMeasure(mGrabMeasures.leftPoints, sl::MEASURE::XYZ, sl::MEM::GPU, mPointResolution) != sl::ERROR_CODE::SUCCESS)
                        throw std::runtime_error(std::format("{} failed to retrieve point cloud", mDeviceName));
                    if (mZed.retrieveMeasure(mGrabMeasures.leftNormals, sl::MEASURE::NORMALS, sl::MEM::GPU, mNormalsResolution) != sl::ERROR_CODE::SUCCESS)
                        throw std::runtime_error(std::format("{} failed to retrieve point cloud normals", mDeviceName));
                    mLoopProfilerGrab.measureEvent(std::format("{}_retrieve_left_points", mDeviceName));
                }

                mGrabMeasures.time = mSvoPath.c_str() ? now() : slTime2Ros(mZed.getTimestamp(sl::TIME_REFERENCE::IMAGE));
                // Captured before the swap below, after which mGrabMeasures holds an older frame
                rclcpp::Time const grabTime = mGrabMeasures.time;

                // If the processing thread is busy skip
                // We want this thread to run as fast as possible for grab and positional tracking
                if (mSwapMutex.try_lock()) {
                    mGrabMeasures.swap(mPcMeasures);
                    // if lock is obtained, the other thread isn't reading from mPcMeasures

                    // set condition variable, unlock, and notify potentially waiting pub thread.
                    mIsSwapReady = true;
                    mSwapMutex.unlock();
                    mSwapCv.notify_one();
                }

                // Positional tracking module publishing
                if (mUseBuiltinPosTracking) {
                    sl::Pose pose;
                    sl::POSITIONAL_TRACKING_STATE status = mZed.getPosition(pose);
                    if (status == sl::POSITIONAL_TRACKING_STATE::OK) {
                        sl::Translation const& translation = pose.getTranslation();
                        sl::Orientation const& orientation = pose.getOrientation();
                        try {
                            SE3d leftCameraInOdom{{translation.x, translation.y, translation.z},
                                                  Eigen::Quaterniond{orientation.w, orientation.x, orientation.y, orientation.z}.normalized()};
                            SE3d baseLinkToLeftCamera = SE3Conversions::fromTfTree(*mTfBuffer, "base_link", std::format("{}_left_camera_frame", mDeviceName));
                            SE3d baseLinkInOdom = leftCameraInOdom * baseLinkToLeftCamera;
                            SE3Conversions::pushToTfTree(*mTfBroadcaster, "base_link", "odom", baseLinkInOdom, now());
                        } catch (tf2::TransformException& e) {
                            RCLCPP_INFO_STREAM(get_logger(), "Failed to get transform: " << e.what());
                        }
                    } else {
                        RCLCPP_INFO_STREAM(get_logger(), "Positional tracking failed: " << status);
                    }
                }

                mLoopProfilerGrab.measureEvent("pose_tracking");
                // body tracking module publishing
                if (mBodyTrackingEnabled && mZed.retrieveBodies(mBodies, mBodyRuntimeParams) == sl::ERROR_CODE::SUCCESS) {
                    // choose person with the highest detection confidence
                    sl::BodyData const* best = nullptr;
                    for (sl::BodyData const& body : mBodies.body_list) {
                        if (body.tracking_state == sl::OBJECT_TRACKING_STATE::OK && (!best || body.confidence > best->confidence)) {
                            best = &body;
                        }
                    }

                    // construct message
                    mrover::msg::Body bodyMsg;
                    bodyMsg.header.stamp = grabTime;
                    bodyMsg.header.frame_id = std::format("{}_left_camera_frame", mDeviceName);
                    bodyMsg.detected = best != nullptr;
                    if (best) {
                        bodyMsg.id = best->id;
                        bodyMsg.confidence = best->confidence;
                        
                        // fill in 3 dimensional keypoints for t pose detection
                        bodyMsg.keypoints.reserve(best->keypoint.size());
                        for (sl::float3 const& kp : best->keypoint) {
                            geometry_msgs::msg::Point p;
                            p.x = kp.x;
                            p.y = kp.y;
                            p.z = kp.z;
                            bodyMsg.keypoints.push_back(p);
                        }

                        // fill in 2 dimensional keypoints for drawing overlay
                        // keypoint_2d is in pixels of the grab resolution; normalize to [0, 1] so consumers don't
                        // depend on any image size (published image, stream resolution, client widget)
                        sl::Resolution const grabRes = mZedInfo.camera_configuration.resolution;
                        double const invW = 1.0 / static_cast<double>(grabRes.width);
                        double const invH = 1.0 / static_cast<double>(grabRes.height);
                        bodyMsg.keypoints_2d.reserve(best->keypoint_2d.size());
                        for (sl::float2 const& kp : best->keypoint_2d) {
                            geometry_msgs::msg::Point p;
                            // Negative means undetected; keep it negative
                            p.x = kp.x < 0 ? -1.0 : kp.x * invW;
                            p.y = kp.y < 0 ? -1.0 : kp.y * invH;
                            bodyMsg.keypoints_2d.push_back(p);
                        }
                        bodyMsg.keypoint_confidences.assign(best->keypoint_confidence.begin(), best->keypoint_confidence.end());
                        bodyMsg.position.x = best->position.x;
                        bodyMsg.position.y = best->position.y;
                        bodyMsg.position.z = best->position.z;
                    }
                    mBodyPub->publish(bodyMsg);
                }

                mLoopProfilerGrab.measureEvent("body_tracking");

                if (mZedInfo.camera_model != sl::MODEL::ZED) {
                    sl::SensorsData sensorData;
                    mZed.getSensorsData(sensorData, sl::TIME_REFERENCE::CURRENT);

                    sensor_msgs::msg::Imu imuMsg;
                    fillImuMessage(this, sensorData.imu, imuMsg);
                    imuMsg.header.frame_id = std::format("{}_mag_frame", mDeviceName);
                    imuMsg.header.stamp = now();
                    mImuPub->publish(imuMsg);

                    if (mZedInfo.camera_model != sl::MODEL::ZED_M) {
                        sensor_msgs::msg::MagneticField magMsg;
                        mrover::msg::Heading headingMsg;
                        fillMagMessage(sensorData.magnetometer, magMsg, headingMsg);
                        magMsg.header.frame_id = std::format("{}_mag_frame", mDeviceName);
                        magMsg.header.stamp = now();
                        mMagPub->publish(magMsg);
                        headingMsg.header.frame_id = std::format("{}_mag_frame", mDeviceName);
                        headingMsg.header.stamp = now();
                        mMagHeadingPub->publish(headingMsg);
                    }
                }

                mLoopProfilerGrab.measureEvent("publish_imu_and_mag");

            } catch (std::runtime_error const& e) {
                RCLCPP_WARN_STREAM(get_logger(), std::format("Exception while running grab thread: {}", e.what()));
            }
        }

        mZed.close();
        RCLCPP_INFO(get_logger(), "Grab thread finished");
    }

    auto ZedWrapper::pointCloudUpdateThread() -> void {
        try {
            RCLCPP_INFO(get_logger(), "Starting point cloud thread");

            // Create local variable only mutated by this thread
            Measures localMeasures;

            while (rclcpp::ok()) {
                mLoopProfilerUpdate.beginLoop();

                // TODO(quintin): May be bad to allocate every update, best case optimized by tcache
                // Needed because publish directly shares the pointer to other nodelets running in this process
                auto pointCloudMsg = std::make_unique<sensor_msgs::msg::PointCloud2>();

                // Swap critical section
                {
                    std::unique_lock lock{mSwapMutex};

                    // Waiting on the condition variable will drop the lock and reacquire it when the condition is met
                    // Force wakeup after 500 ms in case grabThread() is killed while this thread is sleeping so that Ctrl-C works.
                    if (!mSwapCv.wait_for(lock, std::chrono::milliseconds(500), [this] { return mIsSwapReady || !rclcpp::ok(); }))
                        continue;
                    // If wakeup was because node was shutting down, break.
                    if (!rclcpp::ok())
                        break;

                    mIsSwapReady = false;

                    // swap localMeasures and mPcMeasures so that grab thread cannot mutate published state.
                    localMeasures.swap(mPcMeasures);

                    // Drop the lock to publish without stalling grab thread, since mPcMeasures is no longer shared
                }

                mLoopProfilerUpdate.measureEvent("wait_and_alloc");

                // Publish from localMeasures without holding lock
                if (mDepthEnabled) {
                    fillPointCloudMessageFromGpu(localMeasures.leftPoints, localMeasures.leftImage, localMeasures.leftNormals, mPointCloudGpu, pointCloudMsg);
                    pointCloudMsg->header.stamp = localMeasures.time;
                    pointCloudMsg->header.frame_id = std::format("{}_left_camera_frame", mDeviceName);
                    mLoopProfilerUpdate.measureEvent("fill_pc");
                }

                // Publish left image
                auto leftImgMsg = std::make_unique<sensor_msgs::msg::Image>();
                fillImageMessage(localMeasures.leftImage, leftImgMsg);
                leftImgMsg->header.frame_id = std::format("{}_left_camera_optical_frame", mDeviceName);
                leftImgMsg->header.stamp = localMeasures.time;
                mLeftImgPub->publish(std::move(leftImgMsg));
                mLoopProfilerUpdate.measureEvent("pub_left");

                // Publish right image
                if (mUseRightImage) {
                    auto rightImgMsg = std::make_unique<sensor_msgs::msg::Image>();
                    fillImageMessage(localMeasures.rightImage, rightImgMsg);
                    rightImgMsg->header.frame_id = std::format("{}_right_camera_optical_frame", mDeviceName);
                    rightImgMsg->header.stamp = localMeasures.time;
                    mRightImgPub->publish(std::move(rightImgMsg));
                    mLoopProfilerUpdate.measureEvent("pub_right");
                }

                // Publish large depth message after image frames to prevent stalling
                if (mDepthEnabled) {
                    mPcPub->publish(std::move(pointCloudMsg));
                    mLoopProfilerUpdate.measureEvent("pub_pc");
                }

                sl::CalibrationParameters calibration = mZedInfo.camera_configuration.calibration_parameters;
                auto leftCamInfoMsg = mrover::msg::CameraInfo();
                auto rightCamInfoMsg = mrover::msg::CameraInfo();
                fillCameraInfoMessages(calibration, mImageResolution, leftCamInfoMsg.info, rightCamInfoMsg.info);
                leftCamInfoMsg.info.header.frame_id = std::format("{}_left_camera_optical_frame", mDeviceName);
                leftCamInfoMsg.info.header.stamp = localMeasures.time;
                leftCamInfoMsg.fov = calibration.left_cam.h_fov;
                mLeftCamInfoPub->publish(leftCamInfoMsg);
                if (mUseRightImage) {
                    rightCamInfoMsg.info.header.frame_id = std::format("{}_right_camera_optical_frame", mDeviceName);
                    rightCamInfoMsg.info.header.stamp = localMeasures.time;
                    rightCamInfoMsg.fov = calibration.right_cam.h_fov;
                    mRightCamInfoPub->publish(rightCamInfoMsg);
                }

                mLoopProfilerUpdate.measureEvent("pub_camera_info");
            }

            RCLCPP_INFO(get_logger(), "Publishing thread finished");
        } catch (std::exception const& e) {
            RCLCPP_FATAL_STREAM(get_logger(), std::format("Exception while running point cloud thread: {}", e.what()));
            rclcpp::shutdown();
            std::exit(EXIT_FAILURE);
        }
    }

    ZedWrapper::~ZedWrapper() {
        RCLCPP_INFO(get_logger(), "%s node shutting down", mDeviceName.c_str());
        mPointCloudThread.join();
        mGrabThread.join();
    }

}; // namespace mrover

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(mrover::ZedWrapper)
