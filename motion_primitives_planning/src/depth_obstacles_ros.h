#ifndef DEPTH_OBSTACLES_ROS_H
#define DEPTH_OBSTACLES_ROS_H

#include "depth_obstacle_geometry.h"
#include <message_filters/subscriber.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <cstring>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>

class DepthObstacles {
public:
    DepthObstacles(ros::NodeHandle& nh, std::function<void()> on_cloud)
        : body_frame_(nh.getNamespace().substr(1) + "/base_link"), on_cloud_(std::move(on_cloud)),
          listener_(buffer_, nh, false), image_filter_(image_sub_, buffer_, "", 4, nh) {
        std::string image_topic, info_topic;
        nh.param<std::string>("depth_cloud/image_topic", image_topic, "front_depth/depth/image_raw");
        nh.param<std::string>("depth_cloud/camera_info_topic", info_topic, "front_depth/depth/camera_info");
        nh.param<std::string>("depth_cloud/body_frame", body_frame_, body_frame_);
        nh.param<float>("depth_cloud/max_age", max_age_, .40f);
        nh.param<float>("depth_cloud/aircraft_radius", aircraft_radius_, 1.5f);
        nh.param<float>("depth_cloud/voxel_size", voxel_size_, .60f);
        voxel_size_ = std::isfinite(voxel_size_) ? std::max(.05f, voxel_size_) : .60f;
        aircraft_radius_ = std::isfinite(aircraft_radius_) ? std::max(.1f, aircraft_radius_) : 1.5f;
        max_age_ = std::isfinite(max_age_) && max_age_ > 0.f ? max_age_ : .40f;
        image_filter_.setTargetFrames({"world", body_frame_});
        image_filter_.registerCallback(&DepthObstacles::on_image, this);
        image_sub_.subscribe(nh, image_topic, 1);
        info_sub_ = nh.subscribe(info_topic, 1, &DepthObstacles::on_camera_info, this);
        cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("front_depth/points_body", 1);
    }

    bool available(const ros::Time& now) const {
        return !stamp_.isZero() && now >= stamp_ && (now - stamp_).toSec() <= max_age_;
    }

    // Both segments and occupied points use the aircraft body frame at acquisition time.
    bool check_segment(const obstacle_geometry::Vector& world_from, const obstacle_geometry::Vector& world_to,
                       float margin, float& clearance) const {
        using depth_obstacle_geometry::transform_point;
        return cloud_.check_segment(transform_point(body_from_world_, world_from),
                                    transform_point(body_from_world_, world_to), margin, clearance);
    }

    std::size_t point_count() const { return cloud_.points().size(); }

private:
    void on_image(const sensor_msgs::Image::ConstPtr& image) {
        const auto now = ros::Time::now();
        if (stamp_ > now) stamp_ = ros::Time(0);
        if (image_ && image_->header.stamp > now) image_.reset();
        const auto stamp = image->header.stamp;
        if (stamp <= stamp_ || stamp > now || (now - stamp).toSec() > max_age_ ||
            (image_ && stamp < image_->header.stamp)) return;
        image_ = image;
        process_pending_image();
    }

    void on_camera_info(const sensor_msgs::CameraInfo::ConstPtr& info) {
        info_ = info;
        process_pending_image();
    }

    void process_pending_image() {
        if (!image_ || !info_ || image_->width != info_->width || image_->height != info_->height ||
            image_->header.frame_id != info_->header.frame_id) return;
        const auto image = std::move(image_);
        const auto now = ros::Time::now();
        if (image->header.stamp > now || (now - image->header.stamp).toSec() > max_age_) return;
        update_cloud(*image);
    }

    void update_cloud(const sensor_msgs::Image& image) {
        const depth_obstacle_geometry::Intrinsics camera{static_cast<float>(info_->K[0]),
            static_cast<float>(info_->K[4]), static_cast<float>(info_->K[2]), static_cast<float>(info_->K[5])};
        if (!camera.valid() || image.encoding != sensor_msgs::image_encodings::TYPE_32FC1 ||
            image.width == 0 || image.height == 0 || image.step / sizeof(float) < image.width ||
            image.data.size() / image.step < image.height) {
            ROS_WARN_THROTTLE(2.0, "Ignoring invalid front depth image or camera calibration");
            return;
        }
        tf::Transform body_from_optical, body_from_world;
        try {
            tf::transformMsgToTF(buffer_.lookupTransform(body_frame_, image.header.frame_id,
                                                        image.header.stamp).transform, body_from_optical);
            tf::transformMsgToTF(buffer_.lookupTransform(body_frame_, "world", image.header.stamp).transform,
                                 body_from_world);
        } catch (const tf2::TransformException&) {
            return;
        }

        const std::uint16_t native_order = 1;
        const bool host_big_endian = *reinterpret_cast<const std::uint8_t*>(&native_order) == 0;
        const bool swap_bytes = (image.is_bigendian != 0) != host_big_endian;
        std::vector<obstacle_geometry::Vector> points;
        points.reserve(static_cast<std::size_t>(image.width) * image.height);
        for (std::size_t row = 0; row < image.height; ++row) {
            const auto* pixel = image.data.data() + row * image.step;
            for (std::size_t column = 0; column < image.width; ++column, pixel += sizeof(float)) {
                float depth;
                std::memcpy(&depth, pixel, sizeof(depth));
                if (swap_bytes) {
                    auto* bytes = reinterpret_cast<std::uint8_t*>(&depth);
                    std::reverse(bytes, bytes + sizeof(depth));
                }
                obstacle_geometry::Vector optical;
                if (camera.project(column, row, depth, 200.f, optical))
                    points.push_back(depth_obstacle_geometry::transform_point(body_from_optical, optical));
            }
        }
        cloud_ = depth_obstacle_geometry::BodyCloud(std::move(points), aircraft_radius_, voxel_size_);
        body_from_world_ = body_from_world;
        stamp_ = image.header.stamp;
        publish_cloud();
        on_cloud_();
    }

    void publish_cloud() {
        if (cloud_pub_.getNumSubscribers() == 0) return;
        sensor_msgs::PointCloud2 msg;
        msg.header.frame_id = body_frame_;
        msg.header.stamp = stamp_;
        sensor_msgs::PointCloud2Modifier modifier(msg);
        modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
                                      sensor_msgs::PointField::FLOAT32, "z", 1, sensor_msgs::PointField::FLOAT32);
        msg.height = 1;
        modifier.resize(cloud_.points().size());
        msg.is_dense = true;
        if (!cloud_.points().empty()) {
            sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
            for (const auto& point : cloud_.points()) {
                *x = point.x;
                *y = point.y;
                *z = point.z;
                ++x;
                ++y;
                ++z;
            }
        }
        cloud_pub_.publish(msg);
    }

    std::string body_frame_;
    std::function<void()> on_cloud_;
    float max_age_, aircraft_radius_, voxel_size_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    message_filters::Subscriber<sensor_msgs::Image> image_sub_;
    tf2_ros::MessageFilter<sensor_msgs::Image> image_filter_;
    ros::Subscriber info_sub_;
    ros::Publisher cloud_pub_;
    sensor_msgs::Image::ConstPtr image_;
    sensor_msgs::CameraInfo::ConstPtr info_;
    ros::Time stamp_;
    tf::Transform body_from_world_;
    depth_obstacle_geometry::BodyCloud cloud_;
};

#endif
