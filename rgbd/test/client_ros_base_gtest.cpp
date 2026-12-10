/**
 * How ClientROSBase turns a colour and a depth image message into an rgbd::Image (its imageCallback), pinned before
 * the conversion became the public rgbd::convert, so that its users (ClientROS, the ros_to_rgbd nodelet) see no change.
 */
#include <rgbd/client_ros_base.h>
#include <rgbd/image.h>
#include <rgbd/ros/conversions.h>

#include <gtest/gtest.h>

#include <image_geometry/pinhole_camera_model.h>
#include <opencv2/core.hpp>
#include <ros/init.h>
#include <ros/node_handle.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

#include <memory>
#include <string>
#include <vector>

namespace
{

sensor_msgs::CameraInfo cameraInfo()
{
    sensor_msgs::CameraInfo info;
    info.width = 4;
    info.height = 2;
    info.K = {500, 0, 2, 0, 500, 1, 0, 0, 1};
    info.P = {500, 0, 2, 0, 0, 500, 1, 0, 0, 0, 1, 0};
    info.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    return info;
}

//! A 4 x 2 image message of one value per pixel, in the encoding's own type
template <typename T>
sensor_msgs::ImagePtr imageMsg(const std::string& encoding, int channels, const std::vector<T>& values)
{
    sensor_msgs::ImagePtr msg(new sensor_msgs::Image);
    msg->header.frame_id = "camera_optical";
    msg->header.stamp = ros::Time(42.5);
    msg->width = 4;
    msg->height = 2;
    msg->encoding = encoding;
    msg->step = 4 * channels * sizeof(T);
    msg->data.resize(msg->step * 2);
    for (std::size_t i = 0; i < 4 * 2 * static_cast<std::size_t>(channels); ++i)
        reinterpret_cast<T*>(msg->data.data())[i] = values[i % values.size()];
    return msg;
}

//! ClientROSBase without its subscriptions, so that a test can give it images
class Client : public rgbd::ClientROSBase
{
public:
    explicit Client(bool calibrated = true) : rgbd::ClientROSBase(ros::NodeHandle())
    {
        if (calibrated)
            cam_model_.fromCameraInfo(cameraInfo());
    }

    ~Client() override { delete image_ptr_; }

    bool give(const sensor_msgs::ImageConstPtr& rgb, const sensor_msgs::ImageConstPtr& depth)
    {
        return imageCallback(rgb, depth);
    }

    const rgbd::Image* image() const { return image_ptr_; }
    bool newImage() const { return new_image_; }
};

}  // namespace

TEST(ClientROSBase, ColourAsBgrDepthInMetresWithTheCameraModelFrameAndStamp)
{
    Client client;
    ASSERT_TRUE(client.give(imageMsg<uint8_t>(sensor_msgs::image_encodings::RGB8, 3, {10, 20, 30}),
                            imageMsg<uint16_t>(sensor_msgs::image_encodings::TYPE_16UC1, 1, {1500})));
    ASSERT_NE(nullptr, client.image());
    EXPECT_TRUE(client.newImage());
    const rgbd::Image& image = *client.image();
    EXPECT_EQ(cv::Vec3b(30, 20, 10), image.getRGBImage().at<cv::Vec3b>(1, 3));  // BGR
    ASSERT_EQ(CV_32FC1, image.getDepthImage().type());
    EXPECT_FLOAT_EQ(1.5f, image.getDepthImage().at<float>(1, 3));  // 1500 mm
    EXPECT_EQ("camera_optical", image.getFrameId());
    EXPECT_DOUBLE_EQ(42.5, image.getTimestamp());
    EXPECT_DOUBLE_EQ(500, image.getCameraModel().fx());
}

TEST(ClientROSBase, DepthInMetresStaysAsItIs)
{
    Client client;
    ASSERT_TRUE(client.give(imageMsg<uint8_t>(sensor_msgs::image_encodings::BGR8, 3, {1, 2, 3}),
                            imageMsg<float>(sensor_msgs::image_encodings::TYPE_32FC1, 1, {2.25f})));
    EXPECT_FLOAT_EQ(2.25f, client.image()->getDepthImage().at<float>(0, 0));
    EXPECT_EQ(cv::Vec3b(1, 2, 3), client.image()->getRGBImage().at<cv::Vec3b>(0, 0));
}

TEST(ClientROSBase, NoImageWhenAnImageCannotBeConverted)
{
    Client client;
    // a depth image as colour: cv_bridge cannot make BGR8 of it
    EXPECT_FALSE(client.give(imageMsg<uint16_t>(sensor_msgs::image_encodings::TYPE_16UC1, 1, {1}),
                             imageMsg<uint16_t>(sensor_msgs::image_encodings::TYPE_16UC1, 1, {1})));
    EXPECT_EQ(nullptr, client.image());
    // an unknown depth encoding
    EXPECT_FALSE(client.give(imageMsg<uint8_t>(sensor_msgs::image_encodings::BGR8, 3, {1}),
                             imageMsg<uint8_t>("no_such_encoding", 1, {1})));
    EXPECT_EQ(nullptr, client.image());
}

TEST(ClientROSBase, NoImageBeforeTheCameraInfo)
{
    Client client(false);
    EXPECT_FALSE(client.give(imageMsg<uint8_t>(sensor_msgs::image_encodings::BGR8, 3, {1}),
                             imageMsg<float>(sensor_msgs::image_encodings::TYPE_32FC1, 1, {1.0f})));
    EXPECT_EQ(nullptr, client.image());
}

TEST(Convert, TheSameAsTheClientAndAFailureLeavesTheImageAsItWas)
{
    image_geometry::PinholeCameraModel cam_model;
    cam_model.fromCameraInfo(cameraInfo());
    rgbd::Image image;
    ASSERT_TRUE(rgbd::convert(*imageMsg<uint8_t>(sensor_msgs::image_encodings::RGB8, 3, {10, 20, 30}),
                              *imageMsg<uint16_t>(sensor_msgs::image_encodings::TYPE_16UC1, 1, {1500}), cam_model, image));
    EXPECT_EQ(cv::Vec3b(30, 20, 10), image.getRGBImage().at<cv::Vec3b>(0, 0));
    EXPECT_FLOAT_EQ(1.5f, image.getDepthImage().at<float>(0, 0));
    EXPECT_EQ("camera_optical", image.getFrameId());

    EXPECT_FALSE(rgbd::convert(*imageMsg<uint8_t>(sensor_msgs::image_encodings::BGR8, 3, {1}),
                               *imageMsg<uint8_t>("no_such_encoding", 1, {1}), cam_model, image));
    EXPECT_FLOAT_EQ(1.5f, image.getDepthImage().at<float>(0, 0));  // unchanged
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "client_ros_base_gtest", ros::init_options::AnonymousName | ros::init_options::NoRosout);
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
