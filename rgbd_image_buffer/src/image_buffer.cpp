#include "rgbd/image_buffer/image_buffer.hpp"

#include <geolib/datatypes.hpp>
#include <geolib/ros/msg_conversions.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <rgbd/client.hpp>
#include <rgbd/types.hpp>

#include <rgbd/image.hpp> // IWYU pragma: keep

#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>

#if __has_include(<tf2/exceptions.hpp>)
#include <tf2/exceptions.hpp> // IWYU pragma: keep
#else
#include <tf2/exceptions.h> // IWYU pragma: keep
#endif
#if __has_include(<tf2/time.hpp>)
#include <tf2/time.hpp>
#else
#include <tf2/time.h>
#endif

#if __has_include(<tf2_ros/transform_listener.hpp>)
#include <tf2_ros/transform_listener.hpp> // IWYU pragma: keep
#else
#include <tf2_ros/transform_listener.h> // IWYU pragma: keep
#endif

#include <algorithm>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/types.h>

namespace rgbd
{

namespace
{

/**
 * @brief Sleep for the rest of the cycle, unless ROS is shut down
 * @param rate Rate to sleep with
 * @return false if ROS is shut down, which can happen between checking rclcpp::ok() and calling this function
 * @throws std::runtime_error from Rate::sleep while ROS is still running
 */
bool sleepUnlessShutdown(rclcpp::Rate& rate)
{
    try
    {
        rate.sleep();
    }
    catch (const std::runtime_error&)
    {
        // Rate::sleep throws when the context is shut down: "context cannot be slept with because it's invalid"
        if (rclcpp::ok())
        {
            throw;
        }
        return false;
    }
    return rclcpp::ok();
}

} // namespace

ImageBuffer::ImageBuffer(const rclcpp::Node::SharedPtr& node) :
    node_(node ? node : rclcpp::Node::make_shared("rgbd_image_buffer")), rgbd_client_(nullptr),
    tf_buffer_(node_->get_clock()), tf_listener_(nullptr), shutdown_(false)
{
}

ImageBuffer::~ImageBuffer()
{
    shutdown_ = true;
    if (worker_thread_ptr_)
        worker_thread_ptr_->join();
}

void ImageBuffer::initialize(const std::string& topic, const std::string& root_frame, float worker_thread_frequency)
{
    root_frame_ = root_frame;

    if (!rgbd_client_)
        rgbd_client_ = std::make_unique<rgbd::Client>(node_);

    rgbd_client_->initialize(topic);

    if (!tf_listener_)
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);

    worker_thread_ptr_ = std::make_unique<std::thread>(&ImageBuffer::workerThreadFunc, this, worker_thread_frequency);
}

bool ImageBuffer::waitForRecentImage(rgbd::ImageConstPtr& image,
                                     geo::Pose3D& sensor_pose,
                                     double timeout_sec,
                                     double check_rate)
{
    if (!rgbd_client_)
    {
        RCLCPP_ERROR(rclcpp::get_logger("image_buffer"), "[IMAGE_BUFFER] No RGBD client");
        return false;
    }

    const rclcpp::Time t_start = node_->now();
    const rclcpp::Time t_end = t_start + rclcpp::Duration::from_seconds(timeout_sec);
    if (check_rate <= 0)
    {
        check_rate = 10.;
    }
    rclcpp::Rate r(check_rate);

    rgbd::ImageConstPtr rgbd_image;
    while (rclcpp::ok())
    {
        rgbd_image = rgbd_client_->nextImage();

        if (rgbd_image)
        {
            break;
        }
        if (node_->now() > t_end)
        {
            RCLCPP_ERROR(rclcpp::get_logger("image_buffer"), "[IMAGE_BUFFER] timeout waiting for rgbd image");
            return false;
        }
        if (!sleepUnlessShutdown(r))
        {
            break;
        }
    }

    if (!rgbd_image)
    {
        // ROS was shut down before an image arrived
        return false;
    }

    const rclcpp::Time image_stamp = rclcpp::Time(static_cast<int64_t>(rgbd_image->getTimestamp() * 1e9));
    if (!tf_buffer_.canTransform(root_frame_, rgbd_image->getFrameId(), image_stamp))
    {
        if (!tf_buffer_.canTransform(root_frame_,
                                     rgbd_image->getFrameId(),
                                     image_stamp,
                                     tf2::durationFromSec(std::max(0.0, (t_end - node_->now()).seconds()))))
        {
            RCLCPP_ERROR(rclcpp::get_logger("image_buffer"), "[IMAGE_BUFFER] timeout waiting for tf");
            return false;
        }
    }

    try
    {
        const geometry_msgs::msg::TransformStamped t_sensor_pose =
            tf_buffer_.lookupTransform(root_frame_, rgbd_image->getFrameId(), image_stamp);
        geo::convert(t_sensor_pose.transform, sensor_pose);
    }
    catch (tf2::TransformException& ex)
    {
        RCLCPP_ERROR(rclcpp::get_logger("image_buffer"), "[IMAGE_BUFFER] Could not get sensor pose: %s", ex.what());
        return false;
    }

    sensor_pose.R = sensor_pose.R * geo::Matrix3(1, 0, 0, 0, -1, 0, 0, 0, -1);

    image = rgbd_image;

    return true;
}

bool ImageBuffer::waitForRecentImage(rgbd::ImageConstPtr& image,
                                     geo::Pose3D& sensor_pose,
                                     double timeout_sec,
                                     uint timeout_tries)
{
    if (timeout_tries <= 0)
    {
        timeout_tries = 25;
    }
    const double freq = timeout_sec > 0 ? timeout_tries / timeout_sec : 1000;

    return waitForRecentImage(image, sensor_pose, timeout_sec, freq);
}

bool ImageBuffer::nextImage(rgbd::ImageConstPtr& image, geo::Pose3D& sensor_pose)
{
    const std::scoped_lock lg(recent_image_mutex_);
    if (!recent_image_.first)
    {
        return false;
    }

    image = recent_image_.first;
    sensor_pose = recent_image_.second;

    recent_image_.first.reset();

    return true;
}

bool ImageBuffer::getMostRecentImageTF()
{
    if (!rgbd_client_)
    {
        RCLCPP_ERROR(rclcpp::get_logger("image_buffer"), "[IMAGE_BUFFER] No RGBD client");
        return false;
    }

    {
        const rgbd::ImageConstPtr new_image = rgbd_client_->nextImage();
        if (new_image)
        {
            image_buffer_.push_front(new_image);
        }
    }

    geo::Pose3D sensor_pose;

    for (auto it = image_buffer_.begin(); it != image_buffer_.end(); ++it)
    {
        const rgbd::ImageConstPtr& rgbd_image = *it;
        try
        {
            const geometry_msgs::msg::TransformStamped t_sensor_pose =
                tf_buffer_.lookupTransform(root_frame_,
                                           rgbd_image->getFrameId(),
                                           rclcpp::Time(static_cast<int64_t>(rgbd_image->getTimestamp() * 1e9)));
            geo::convert(t_sensor_pose.transform, sensor_pose);
        }
        catch (tf2::ExtrapolationException& ex)
        {
            try
            {
                const geometry_msgs::msg::TransformStamped latest_sensor_pose =
                    tf_buffer_.lookupTransform(root_frame_, rgbd_image->getFrameId(), tf2::TimePointZero);
                if (rclcpp::Time(latest_sensor_pose.header.stamp) >
                    rclcpp::Time(static_cast<int64_t>(rgbd_image->getTimestamp() * 1e9)))
                {
                    image_buffer_.erase_after(it, image_buffer_.end());
                    return false;
                }
                (void)ex;
                continue;
            }
            catch (tf2::TransformException&)
            {
                continue;
            }
        }
        catch (tf2::TransformException&)
        {
            continue;
        }

        sensor_pose.R = sensor_pose.R * geo::Matrix3(1, 0, 0, 0, -1, 0, 0, 0, -1);

        {
            const std::scoped_lock lg(recent_image_mutex_);
            recent_image_.first = rgbd_image;
            recent_image_.second = sensor_pose;
        }

        image_buffer_.erase_after(it, image_buffer_.end());

        return true;
    }

    return false;
}

void ImageBuffer::workerThreadFunc(float frequency)
{
    rclcpp::Rate r(frequency);
    while (!shutdown_ && rclcpp::ok())
    {
        getMostRecentImageTF();
        if (!sleepUnlessShutdown(r))
        {
            break;
        }
    }
}

} // namespace rgbd
