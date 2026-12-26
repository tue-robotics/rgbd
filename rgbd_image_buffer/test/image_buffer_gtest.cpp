#include <gtest/gtest.h>

#include <geolib/datatypes.hpp>

#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include <rgbd/image_buffer/image_buffer.hpp>
#include <rgbd/types.hpp>

#include <chrono>
#include <memory>
#include <thread>

using namespace std::chrono_literals;

/**
 * ROS shuts down (Ctrl-C) while the image buffer and its worker thread are still alive. The worker thread must stop
 * without throwing, which would abort the process.
 */
TEST(ImageBuffer, ShutdownWhileRunning)
{
    rclcpp::init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("image_buffer_test");
        rgbd::ImageBuffer buffer(node);
        buffer.initialize("test", "map", 100);
        std::this_thread::sleep_for(50ms);

        rclcpp::shutdown();
        // Let the worker thread run into the shut down context before the buffer is destroyed
        std::this_thread::sleep_for(50ms);
    }
    SUCCEED();
}

/**
 * Waiting for an image after shutdown returns no image instead of dereferencing a null image.
 */
TEST(ImageBuffer, WaitForRecentImageAfterShutdown)
{
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<rclcpp::Node>("image_buffer_test");
    rgbd::ImageBuffer buffer(node);
    buffer.initialize("test", "map", 100);

    rclcpp::shutdown();

    rgbd::ImageConstPtr image;
    geo::Pose3D sensor_pose;
    EXPECT_FALSE(buffer.waitForRecentImage(image, sensor_pose, 0.1));
    EXPECT_FALSE(image);
}
