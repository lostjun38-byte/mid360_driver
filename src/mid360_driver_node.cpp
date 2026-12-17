/**
 * This file is part of Mid-360 driver.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "mid360_driver_node.h"

namespace mid360_driver {

    static constexpr uint64_t kNsPerSec = 1'000'000'000ULL;

    // 点云发布端历史深度。进程内通信不使用发布端缓存；跨进程时 DDS 写端会按此深度
    // 保留历史样本，原先的 1000 帧点云可能占用数百 MB，故只保留少量帧。IMU 消息很小，保持 1000。
    static constexpr std::size_t kLidarQueueDepth = 10;

    static inline void fill_stamp_from_ns(builtin_interfaces::msg::Time &stamp, uint64_t ts_ns) {
        stamp.sec = static_cast<int32_t>(ts_ns / kNsPerSec);
        stamp.nanosec = static_cast<uint32_t>(ts_ns % kNsPerSec);
    }

    LidarPublisher::LidarPublisher() {
        points_wait_to_publish.reserve(24000);
        points_to_publish.reserve(24000);
        imu_wait_to_publish.reserve(64);
        imu_to_publish.reserve(64);
    }

    void LidarPublisher::make_sure_init(rclcpp::Node &node, const std::string &lidar_topic, const std::string &imu_topic, PublishType type) {
        if (!is_init) {
            publish_type = type;
            if (publish_type == PublishType::Custom) {
                custom_publisher = node.create_publisher<livox_ros_driver2::msg::CustomMsg>(
                    lidar_topic, rclcpp::QoS(kLidarQueueDepth));
            } else {
                pointcloud_publisher = node.create_publisher<sensor_msgs::msg::PointCloud2>(
                    lidar_topic, rclcpp::QoS(kLidarQueueDepth));
            }
            imu_publisher = node.create_publisher<sensor_msgs::msg::Imu>(imu_topic, rclcpp::QoS(100));
            is_init = true;
        }
    }

    void LidarPublisher::make_sure_init(rclcpp::Node &node, const std::string &lidar_topic, const std::string &imu_topic, PublishType type, const asio::ip::address &lidar_ip) {
        if (!is_init) {
            publish_type = type;
            auto lidar_ip_bytes = lidar_ip.to_v4().to_bytes();
            lidar_id = lidar_ip_bytes[3];
            std::string lidar_ip_str;
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[0])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[1])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[2])));
            lidar_ip_str.push_back('_');
            lidar_ip_str.append(std::to_string(static_cast<int>(lidar_ip_bytes[3])));
            if (publish_type == PublishType::Custom) {
                custom_publisher = node.create_publisher<livox_ros_driver2::msg::CustomMsg>(lidar_topic + lidar_ip_str, kLidarQueueDepth);
            } else {
                pointcloud_publisher = node.create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic + lidar_ip_str, kLidarQueueDepth);
            }
            imu_publisher = node.create_publisher<sensor_msgs::msg::Imu>(
                imu_topic + lidar_ip_str, rclcpp::QoS(100));
            is_init = true;
        }
    }

    void LidarPublisher::set_lidar_id(uint8_t id) {
        lidar_id = id;
    }

    void LidarPublisher::on_receive_pointcloud(const std::vector<Point> &points) {
        points_wait_to_publish.insert(points_wait_to_publish.end(), points.begin(), points.end());
    }

    void LidarPublisher::on_receive_imu(const ImuMsg &imu_msg) {
        imu_wait_to_publish.push_back(imu_msg);
    }

    void LidarPublisher::prepare_pointcloud_to_publish() {
        std::swap(points_wait_to_publish, points_to_publish);
        points_wait_to_publish.clear();
    }

    void LidarPublisher::prepare_imu_to_publish() {
        std::swap(imu_wait_to_publish, imu_to_publish);
        imu_wait_to_publish.clear();
    }

    void LidarPublisher::publish_pointcloud(const std::string &frame_id) const {
        if (points_to_publish.empty()) {
            return;
        }
        uint64_t t_min_ns = std::numeric_limits<uint64_t>::max();
        for (const auto &point: points_to_publish) {
            if (point.timestamp < t_min_ns) {
                t_min_ns = point.timestamp;
            }
        }
        // 在堆上构造并以 unique_ptr 发布：进程内订阅者直接接管这块内存，不再拷贝点云。
        auto msg_ptr = std::make_unique<sensor_msgs::msg::PointCloud2>();
        auto &msg = *msg_ptr;
        fill_stamp_from_ns(msg.header.stamp, t_min_ns);
        msg.header.frame_id = frame_id;
        msg.width = points_to_publish.size();
        msg.height = 1;
        msg.fields.reserve(5);
        sensor_msgs::msg::PointField field;
        field.name = "x";
        field.offset = 0;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "y";
        field.offset = 4;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "z";
        field.offset = 8;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "intensity";
        field.offset = 12;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        msg.fields.push_back(field);
        field.name = "timestamp";
        field.offset = 16;
        field.datatype = sensor_msgs::msg::PointField::FLOAT64;
        field.count = 1;
        msg.fields.push_back(field);
        msg.is_bigendian = false;
        msg.point_step = 24;
        msg.row_step = msg.width * msg.point_step;
        msg.data.resize(msg.row_step * msg.height);
        auto pointer = reinterpret_cast<float *>(msg.data.data());
        for (const auto &point: points_to_publish) {
            *pointer = point.x;
            ++pointer;
            *pointer = point.y;
            ++pointer;
            *pointer = point.z;
            ++pointer;
            *pointer = point.intensity;
            ++pointer;
            *reinterpret_cast<double *>(pointer) = static_cast<double>(point.timestamp) * 1e-9;
            pointer += 2;
        }
        msg.is_dense = true;
        pointcloud_publisher->publish(std::move(msg_ptr));
    }

    void LidarPublisher::publish_custom(const std::string &frame_id) const {
        if (points_to_publish.empty()) {
            return;
        }
        uint64_t timebase_ns = std::numeric_limits<uint64_t>::max();
        for (const auto &point: points_to_publish) {
            if (point.timestamp < timebase_ns) {
                timebase_ns = point.timestamp;
            }
        }
        auto msg_ptr = std::make_unique<livox_ros_driver2::msg::CustomMsg>();
        auto &msg = *msg_ptr;
        fill_stamp_from_ns(msg.header.stamp, timebase_ns);
        msg.header.frame_id = frame_id;
        msg.timebase = timebase_ns;
        msg.point_num = points_to_publish.size();
        msg.lidar_id = lidar_id;
        msg.points.resize(points_to_publish.size());
        for (size_t i = 0; i < points_to_publish.size(); ++i) {
            const auto &p = points_to_publish[i];
            auto &pt = msg.points[i];
            pt.offset_time = static_cast<uint32_t>(p.timestamp - timebase_ns);
            pt.x = p.x;
            pt.y = p.y;
            pt.z = p.z;
            pt.reflectivity = static_cast<uint8_t>(p.intensity);
            pt.tag = p.tag;
            pt.line = p.line;
        }
        custom_publisher->publish(std::move(msg_ptr));
    }

    void LidarPublisher::publish_lidar(const std::string &frame_id) const {
        if (publish_type == PublishType::Custom) {
            publish_custom(frame_id);
        } else {
            publish_pointcloud(frame_id);
        }
    }

    void LidarPublisher::publish_imu(const std::string &frame_id) const {
        for (const auto &imu: imu_to_publish) {
            auto msg_ptr = std::make_unique<sensor_msgs::msg::Imu>();
            auto &msg = *msg_ptr;
            fill_stamp_from_ns(msg.header.stamp, imu.timestamp);
            msg.header.frame_id = frame_id;
            msg.angular_velocity.x = imu.angular_velocity_x;
            msg.angular_velocity.y = imu.angular_velocity_y;
            msg.angular_velocity.z = imu.angular_velocity_z;
            msg.linear_acceleration.x = imu.linear_acceleration_x;
            msg.linear_acceleration.y = imu.linear_acceleration_y;
            msg.linear_acceleration.z = imu.linear_acceleration_z;
            msg.orientation_covariance[0] = -1.0;
            imu_publisher->publish(std::move(msg_ptr));
        }
    }

    Mid360DriverNode::Mid360DriverNode(const rclcpp::NodeOptions &options)
        : Node("mid360_driver_node", options) {
        std::string lidar_topic = declare_parameter<std::string>("lidar_topic");
        std::string lidar_frame = declare_parameter<std::string>("lidar_frame");
        std::string imu_topic = declare_parameter<std::string>("imu_topic");
        std::string imu_frame = declare_parameter<std::string>("imu_frame");
        std::string host_ip = declare_parameter<std::string>("host_ip");
        double lidar_publish_time_interval = declare_parameter<double>("lidar_publish_time_interval");
        bool is_topic_name_with_lidar_ip = declare_parameter<bool>("is_topic_name_with_lidar_ip");
        std::string publish_type_str = declare_parameter<std::string>("publish_type", "pointcloud2");
        int lidar_id_param = declare_parameter<int>("lidar_id", 0);
        bool enable_tag_filter = declare_parameter<bool>("enable_tag_filter", true);
        int udp_receive_buffer_bytes = declare_parameter<int>("udp_receive_buffer_bytes", 4 * 1024 * 1024);
        if (lidar_id_param < 0 || lidar_id_param > 255) {
            throw std::invalid_argument("lidar_id must be in [0, 255], got: " + std::to_string(lidar_id_param));
        }
        const auto single_lidar_id = static_cast<uint8_t>(lidar_id_param);
        PublishType publish_type;
        if (publish_type_str == "pointcloud2") {
            publish_type = PublishType::PointCloud2;
        } else if (publish_type_str == "custom") {
            publish_type = PublishType::Custom;
        } else {
            throw std::invalid_argument("publish_type must be \"pointcloud2\" or \"custom\", got: " + publish_type_str);
        }
        if (!is_topic_name_with_lidar_ip) {
            lidar_publisher.make_sure_init(*this, lidar_topic, imu_topic, publish_type);
            lidar_publisher.set_lidar_id(single_lidar_id);
        }
        mid360_driver = std::make_unique<mid360_driver::Mid360Driver>(
                io_context,
                asio::ip::make_address(host_ip),
                enable_tag_filter,
                [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const std::vector<Point> &points) {
                    if (is_topic_name_with_lidar_ip) {
                        std::lock_guard<std::mutex> lock(multi_lidar_mutex);
                        auto iter = muti_lidar_publisher.find(lidar_ip);
                        if (iter == muti_lidar_publisher.end()) {
                            iter = muti_lidar_publisher.emplace(lidar_ip, std::make_unique<LidarPublisher>()).first;
                        }
                        iter->second->on_receive_pointcloud(points);
                    } else {
                        std::lock_guard<std::mutex> lock(pointcloud_mutex);
                        lidar_publisher.on_receive_pointcloud(points);
                    }
                },
                [this, is_topic_name_with_lidar_ip](const asio::ip::address &lidar_ip, const ImuMsg &imu_msg) {
                    if (is_topic_name_with_lidar_ip) {
                        std::lock_guard<std::mutex> lock(multi_lidar_mutex);
                        auto iter = muti_lidar_publisher.find(lidar_ip);
                        if (iter == muti_lidar_publisher.end()) {
                            iter = muti_lidar_publisher.emplace(lidar_ip, std::make_unique<LidarPublisher>()).first;
                        }
                        iter->second->on_receive_imu(imu_msg);
                    } else {
                        std::lock_guard<std::mutex> lock(imu_mutex);
                        lidar_publisher.on_receive_imu(imu_msg);
                    }
                },
                udp_receive_buffer_bytes);
        if (is_topic_name_with_lidar_ip) {
            publish_pointcloud_timer = rclcpp::create_timer(this, get_clock(), std::chrono::duration<double, std::ratio<1, 1>>(lidar_publish_time_interval), [this, lidar_topic, imu_topic, lidar_frame, publish_type]() {
                {
                    std::lock_guard<std::mutex> lock(multi_lidar_mutex);
                    for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                        lidar_publisher->prepare_pointcloud_to_publish();
                    }
                    if (muti_lidar_publisher_temp.size() != muti_lidar_publisher.size()) {
                        muti_lidar_publisher_temp.clear();
                        muti_lidar_publisher_temp.reserve(muti_lidar_publisher.size());
                        for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                            muti_lidar_publisher_temp.emplace_back(lidar_ip, lidar_publisher.get());
                        }
                    }
                }
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                    lidar_publisher->make_sure_init(*this, lidar_topic, imu_topic, publish_type, lidar_ip);
                    lidar_publisher->publish_lidar(lidar_frame);
                }
            });
            publish_imu_timer = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(1), [this, lidar_topic, imu_topic, imu_frame, publish_type]() {
                {
                    std::lock_guard<std::mutex> lock(multi_lidar_mutex);
                    for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                        lidar_publisher->prepare_imu_to_publish();
                    }
                    if (muti_lidar_publisher_temp.size() != muti_lidar_publisher.size()) {
                        muti_lidar_publisher_temp.clear();
                        muti_lidar_publisher_temp.reserve(muti_lidar_publisher.size());
                        for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher) {
                            muti_lidar_publisher_temp.emplace_back(lidar_ip, lidar_publisher.get());
                        }
                    }
                }
                for (auto &[lidar_ip, lidar_publisher]: muti_lidar_publisher_temp) {
                    lidar_publisher->make_sure_init(*this, lidar_topic, imu_topic, publish_type, lidar_ip);
                    lidar_publisher->publish_imu(imu_frame);
                }
            });
        } else {
            publish_pointcloud_timer = rclcpp::create_timer(this, get_clock(), std::chrono::duration<double, std::ratio<1, 1>>(lidar_publish_time_interval), [this, lidar_frame]() {
                {
                    std::lock_guard<std::mutex> lock(pointcloud_mutex);
                    lidar_publisher.prepare_pointcloud_to_publish();
                }
                lidar_publisher.publish_lidar(lidar_frame);
            });
            publish_imu_timer = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(4), [this, imu_frame]() {
                {
                    std::lock_guard<std::mutex> lock(imu_mutex);
                    lidar_publisher.prepare_imu_to_publish();
                }
                lidar_publisher.publish_imu(imu_frame);
            });
        }
        io_thread = std::thread([this]() {
            io_context.run();
        });
    }

    Mid360DriverNode::~Mid360DriverNode() {
        if (mid360_driver) {
            mid360_driver->stop();
        }
        io_thread.join();
    }

}// namespace mid360_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(mid360_driver::Mid360DriverNode)
