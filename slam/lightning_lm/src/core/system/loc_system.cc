//
// Created by xiang on 25-9-12.
//

#include <algorithm>

#include "core/system/loc_system.h"
#include "utils/console.h"
#include "core/lightning_math.hpp"
#include "core/localization/localization.h"
#include "io/yaml_io.h"
#include "wrapper/ros_utils.h"
#include "wrapper/online_visualization.h"

namespace lightning {
namespace {

std::optional<SE3> ReadInitialPose(const std::string& frame, const geometry_msgs::msg::Pose& p) {
    if (frame != "map") return std::nullopt;
    Quatd q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    const double norm = q.norm();
    const Vec3d t(p.position.x, p.position.y, p.position.z);
    if (!q.coeffs().allFinite() || !t.allFinite() || !std::isfinite(norm) || norm < 1e-6) return std::nullopt;
    q.normalize();
    return SE3(q, t);
}

geometry_msgs::msg::PoseStamped PoseFromTransform(const geometry_msgs::msg::TransformStamped& transform) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = transform.header;
    pose.pose.position.x = transform.transform.translation.x;
    pose.pose.position.y = transform.transform.translation.y;
    pose.pose.position.z = transform.transform.translation.z;
    pose.pose.orientation = transform.transform.rotation;
    return pose;
}

}  // namespace

LocSystem::LocSystem(LocSystem::Options options) : options_(options) {}
LocSystem::~LocSystem() { sensor_queue_.Quit(); if (loc_) loc_->Finish(); }

bool LocSystem::Init(const std::string &yaml_path, const std::string &map_override) {
    loc::Localization::Options opt;
    opt.online_mode_ = true;
    opt.trajectory_path_ = options_.trajectory_path_;
    opt.global_init_ = options_.global_init_;
    loc_ = std::make_shared<loc::Localization>(opt);

    YAML_IO yaml(yaml_path);

    std::string map_path = map_override.empty() ? yaml.GetValue<std::string>("system", "map_path") : map_override;
    options_.pub_tf_ = yaml.GetValue<bool>("system", "pub_tf");

    LOG(INFO) << "online mode, creating ros2 node ... ";

    /// subscribers
    node_ = std::make_shared<rclcpp::Node>("lightning_localization");
    const double pose_query_max_age = node_->declare_parameter<double>("pose_query_max_age_sec", 1.0);
    if (!std::isfinite(pose_query_max_age) || pose_query_max_age <= 0.) {
        throw std::invalid_argument("pose_query_max_age_sec must be finite and positive");
    }
    if (options_.with_rviz_) {
        rviz_ = std::make_shared<OnlineVisualization>(node_);
        loc_->SetVisualizationCallback([this](double stamp, const SE3& pose, const CloudPtr& scan) {
            rviz_->Publish(stamp, pose, scan);
        });
    }

    imu_topic_ = yaml.GetValue<std::string>("common", "imu_topic");
    cloud_topic_ = yaml.GetValue<std::string>("common", "lidar_topic");
    livox_topic_ = yaml.GetValue<std::string>("common", "livox_lidar_topic");

    auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(1000));
    auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(16));
    const auto reliability = YAML::LoadFile(yaml_path)["common"]["sensor_qos"].as<std::string>("best_effort");
    if (reliability == "best_effort") { imu_qos.best_effort(); lidar_qos.best_effort(); }
    else if (reliability != "reliable") throw std::invalid_argument("sensor_qos must be reliable or best_effort");

    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, imu_qos, [this](sensor_msgs::msg::Imu::SharedPtr msg) {
            console::ReceivedImu();
            IMUPtr imu = std::make_shared<IMU>();
            imu->timestamp = ToSec(msg->header.stamp);
            imu->linear_acceleration =
                Vec3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
            imu->angular_velocity = Vec3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);

            sensor_queue_.AddMessage([this, imu]() { ProcessIMU(imu); }, sizeof(IMU) + 128);
        });

    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, lidar_qos, [this](sensor_msgs::msg::PointCloud2::SharedPtr cloud) {
            console::ReceivedLidar();
            loc_->NoteLidarReceived(ToSec(cloud->header.stamp));
            sensor_queue_.AddMessage([this, cloud]() { ProcessLidar(cloud); }, cloud->data.size() + sizeof(*cloud) + 256);
        });

    livox_sub_ = node_->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        livox_topic_, lidar_qos, [this](livox_ros_driver2::msg::CustomMsg ::SharedPtr cloud) {
            console::ReceivedLidar();
            loc_->NoteLidarReceived(ToSec(cloud->header.stamp));
            sensor_queue_.AddMessage([this, cloud]() { ProcessLidar(cloud); },
                                    cloud->points.size() * sizeof(cloud->points[0]) + sizeof(*cloud) + 128);
        });

    if (options_.pub_tf_) tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("lightning/pose", 10);
    loc_->SetTFCallback([this](const geometry_msgs::msg::TransformStamped& transform) {
        if (!rclcpp::ok()) return;
        if (tf_broadcaster_) tf_broadcaster_->sendTransform(transform);
        pose_pub_->publish(PoseFromTransform(transform));
    });
    initial_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
            const auto pose = ReadInitialPose(msg->header.frame_id, msg->pose.pose);
            if (!pose) {
                LOG(ERROR) << "Initial pose must use frame map and contain a finite, valid pose";
                return;
            }
            loc_->RequestRelocalization(*pose);
        });

    using Relocalize = lightning::srv::Relocalize;
    relocalize_service_ = node_->create_service<Relocalize>(
        "lightning/relocalize", [this](std::shared_ptr<Relocalize::Request> request,
                                       std::shared_ptr<Relocalize::Response> response) {
            const auto pose = ReadInitialPose(request->pose.header.frame_id, request->pose.pose);
            if (!pose) {
                response->message = "Require frame map, finite position and a nonzero finite quaternion";
                return;
            }
            response->request_id = loc_->RequestRelocalization(*pose);
            response->accepted = true;
            response->message = "Accepted; query get_localization_status for the match result";
        });

    using GetStatus = lightning::srv::GetLocalizationStatus;
    localization_status_service_ = node_->create_service<GetStatus>(
        "lightning/get_localization_status", [this](std::shared_ptr<GetStatus::Request> request,
                                                    std::shared_ptr<GetStatus::Response> response) {
            const auto status = loc_->GetStatus();
            response->latest_request_id = status.request_id;
            if (request->request_id > status.request_id) {
                response->request_state = GetStatus::Response::REQUEST_UNKNOWN;
            } else if (request->request_id != 0 && request->request_id < status.request_id) {
                response->request_state = GetStatus::Response::REQUEST_SUPERSEDED;
            } else {
                response->request_state = static_cast<std::uint8_t>(status.request_state);
            }
            response->tracking_state = static_cast<std::uint8_t>(status.tracking_state);
            response->has_match = status.has_match;
            response->match_accepted = status.match_accepted;
            response->match_sensor_time_sec = status.match_sensor_time_sec;
            response->match_age_sec = status.has_match
                ? std::chrono::duration<double>(std::chrono::steady_clock::now() - status.match_at).count() : -1.;
            response->confidence = status.confidence;
        });

    using GetPose = lightning::srv::GetPose;
    using PoseResponse = GetPose::Response;
    using RequestState = loc::Localization::RequestState;
    pose_service_ = node_->create_service<GetPose>(
        "lightning/get_pose", [this, pose_query_max_age](std::shared_ptr<GetPose::Request>,
                                                        std::shared_ptr<PoseResponse> response) {
            const auto status = loc_->GetStatus();
            const auto now = std::chrono::steady_clock::now();
            const auto age = [now](auto stamp) { return std::chrono::duration<double>(now - stamp).count(); };
            response->location = PoseResponse::LOCATION_LOST;
            response->pose.header.frame_id = "map";
            response->relocation_request_id = status.request_id;
            response->ndt_score = status.confidence;
            response->pose_age_sec = status.pose ? age(status.pose_at) : -1.;
            response->match_age_sec = status.has_match ? age(status.match_at) : -1.;
            switch (status.request_state) {
                case RequestState::NONE:
                    response->relocation = status.has_match ? PoseResponse::RELOCATION_IDLE
                                                            : PoseResponse::RELOCATION_DEFAULT;
                    break;
                case RequestState::PENDING: response->relocation = PoseResponse::RELOCATION_RUNNING; break;
                case RequestState::SUCCEEDED: response->relocation = PoseResponse::RELOCATION_SUCCEEDED; break;
                case RequestState::FAILED: response->relocation = PoseResponse::RELOCATION_FAILED; break;
            }
            if (!status.pose || !status.match_accepted || status.request_state == RequestState::PENDING ||
                status.pose_sensor_time_sec < status.match_sensor_time_sec ||
                response->pose_age_sec > pose_query_max_age || response->match_age_sec > pose_query_max_age) return;

            const auto pose = PoseFromTransform(*status.pose);
            const auto se3 = ReadInitialPose(pose.header.frame_id, pose.pose);
            if (!se3) return;
            const auto rpy = math::SE3ToRollPitchYaw(*se3);
            response->pose = pose;
            response->child_frame_id = status.pose->child_frame_id;
            response->roll = rpy.roll;
            response->pitch = rpy.pitch;
            response->yaw = rpy.yaw;
            response->confidence = std::clamp((status.confidence - 1.) / 2., 0., 1.);
            response->pose_valid = true;
            response->location = PoseResponse::LOCATION_NORMAL;
        });

    bool ret = loc_->Init(yaml_path, map_path);
    loc_started_ = ret;
    if (ret) {
        sensor_queue_.SetName("sensor input");
        sensor_queue_.SetMaxSize(4096);
        sensor_queue_.SetMaxBytes(128 * 1024 * 1024);
        sensor_queue_.SetProcFunc([](const std::function<void()>& process) { process(); });
        sensor_queue_.Start();
        LOG(INFO) << "online loc node has been created.";
    }

    return ret;
}

void LocSystem::ProcessIMU(const IMUPtr &imu) {
    if (loc_started_) {
        loc_->ProcessIMUMsg(imu);
    }
}

void LocSystem::ProcessLidar(const sensor_msgs::msg::PointCloud2::SharedPtr &cloud) {
    if (loc_started_) {
        loc_->ProcessLidarMsg(cloud);
    }
}

void LocSystem::ProcessLidar(const livox_ros_driver2::msg::CustomMsg::SharedPtr &cloud) {
    if (loc_started_) {
        loc_->ProcessLivoxLidarMsg(cloud);
    }
}

void LocSystem::Spin() {
    if (node_ != nullptr) {
        spin(node_);
    }
}

}  // namespace lightning
