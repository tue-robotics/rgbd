#ifndef RGBD_ROS_CONVERSIONS_H_
#define RGBD_ROS_CONVERSIONS_H_

#include <rgbd_msgs/RGBD.h>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>

#include "rgbd/image.h"

namespace cv { class Mat; }
namespace geo { class DepthCamera; }

namespace rgbd
{

/**
 * @brief Convert either a rgb or depth image, cv::Mat, to an image message
 * @param image image matrix
 * @param image_msg image message to fill
 * @return success
 */
bool convert(const cv::Mat& image, sensor_msgs::Image& image_msg);

/**
 * @brief Convert either a rgb or depth image to image and CameraInfo message. Also rectifies the image.
 * @param image rgb or depth image
 * @param cam_model Camera model
 * @param image_msg Image message
 * @param cam_model_msg CameraInfo message
 * @return
 */
bool convert(const cv::Mat& image, const geo::DepthCamera& cam_model, sensor_msgs::Image& image_msg, sensor_msgs::CameraInfo& cam_model_msg);

/**
 * @brief Convert rgbd message to an Image
 * @param msg pointer to const rgbd message
 * @param image raw pointer to an Image. In case it is a nullptr, a new instance will be created.
 * @return success
 */
bool convert(const rgbd_msgs::RGBDConstPtr& msg, rgbd::Image*& image);

/**
 * @brief Convert a colour and a depth image message, taken together, to an Image: the colour image as BGR8, the depth
 * in metres (16UC1 millimetres become 32FC1 metres; other depth encodings are kept as they are), the camera model, and
 * the colour image's frame and time.
 *
 * Example: an rgb8 image and a 16UC1 depth image of 1500 everywhere -> a BGR8 image and a 32FC1 depth image of 1.5
 *
 * @param rgb_image_msg colour image
 * @param depth_image_msg depth image, registered to the colour image
 * @param cam_model camera model of the images
 * @param image Image to fill; left as it was when an image cannot be converted
 * @return success; false when an image cannot be converted (logged)
 */
bool convert(const sensor_msgs::Image& rgb_image_msg, const sensor_msgs::Image& depth_image_msg,
             const image_geometry::PinholeCameraModel& cam_model, rgbd::Image& image);

}

#endif // RGBD_ROS_CONVERSIONS_H_
