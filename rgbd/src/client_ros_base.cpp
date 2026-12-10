#include "rgbd/client_ros.h"
#include "rgbd/image.h"
#include "rgbd/ros/conversions.h"

// ROS message serialization
#include <message_filters/synchronizer.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/Image.h>
#include <image_geometry/pinhole_camera_model.h>

#include <memory>

namespace rgbd {

// ----------------------------------------------------------------------------------------

ClientROSBase::ClientROSBase(ros::NodeHandle nh) : nh_(nh), sync_(nullptr), sub_rgb_sync_(nullptr), sub_depth_sync_(nullptr), image_ptr_(nullptr)
{
}

// ----------------------------------------------------------------------------------------

ClientROSBase::~ClientROSBase()
{
    deinitialize();
}

// ----------------------------------------------------------------------------------------

bool ClientROSBase::initialize(const std::string& rgb_image_topic, const std::string& depth_image_topic, const std::string& cam_info_topic)
{
    sub_cam_info_ = nh_.subscribe(cam_info_topic, 1, &ClientROSBase::camInfoCallback, this);

    sub_rgb_sync_ = std::unique_ptr<message_filters::Subscriber<sensor_msgs::Image> >(new message_filters::Subscriber<sensor_msgs::Image>(nh_, rgb_image_topic, 1));
    sub_depth_sync_ = std::unique_ptr<message_filters::Subscriber<sensor_msgs::Image> >(new message_filters::Subscriber<sensor_msgs::Image>(nh_, depth_image_topic, 1));

    sync_ = std::unique_ptr<message_filters::Synchronizer<RGBDApproxPolicy> >(new message_filters::Synchronizer<RGBDApproxPolicy>(RGBDApproxPolicy(10), *sub_rgb_sync_, *sub_depth_sync_));

    return true;
}

// ----------------------------------------------------------------------------------------

bool ClientROSBase::deinitialize()
{
    nh_.shutdown();
    sync_.reset();
    sub_rgb_sync_.reset();
    sub_depth_sync_.reset();
    cam_model_ = image_geometry::PinholeCameraModel();
    return true;
}

// ----------------------------------------------------------------------------------------

void ClientROSBase::camInfoCallback(const sensor_msgs::CameraInfoConstPtr& cam_info_msg)
{
    if (!cam_model_.initialized())
    {
        cam_model_.fromCameraInfo(cam_info_msg);
        sub_cam_info_.shutdown();
    }
    else
    {
        ROS_ERROR_NAMED("ClientROS", "CameraInfo should unsubsribe after inititializing the camera model");
    }
}

// ----------------------------------------------------------------------------------------

bool ClientROSBase::imageCallback(const sensor_msgs::ImageConstPtr& rgb_image_msg, const sensor_msgs::ImageConstPtr& depth_image_msg)
{
    if (!cam_model_.initialized())
    {
        ROS_ERROR_DELAYED_THROTTLE_NAMED(1, "ClientROS", "ClientROSBase: cam_model not yet initialized");
        return false;
    }
    // A new Image only when the conversion succeeds: image_ptr_ stays as it was otherwise
    std::unique_ptr<Image> fresh;
    Image* image = image_ptr_;
    if (!image)
    {
        fresh.reset(new Image());
        image = fresh.get();
    }
    if (!convert(*rgb_image_msg, *depth_image_msg, cam_model_, *image))
        return false;
    if (fresh)
        // in this case, the pointer will always be wrapped in a shared ptr, so no mem leaks (see nextImage() )
        image_ptr_ = fresh.release();
    new_image_ = true;

    return true;
}

}
