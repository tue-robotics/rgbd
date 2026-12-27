#include <gtest/gtest.h>

#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include "rgbd/client.hpp"

#include <chrono>
#include <thread>

namespace
{

/**
 * @brief Initialize a Client, shut ROS down after a delay, then destroy the Client
 * @param delay Time between Client::initialize and rclcpp::shutdown
 *
 * The hosts thread of the Client must survive a shutdown at any point of its life: before it created its executor,
 * while it (re)initializes a client implementation, or while it sleeps.
 */
void shutdownAfter(const std::chrono::milliseconds delay)
{
    rclcpp::init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("client_shutdown_test");
        rgbd::Client client(node);
        ASSERT_TRUE(client.initialize("test"));
        std::this_thread::sleep_for(delay);
        rclcpp::shutdown();
    }
}

} // namespace

TEST(Client, ShutdownRightAfterInitialize)
{
    for (int i = 0; i < 10; ++i)
    {
        shutdownAfter(std::chrono::milliseconds(0));
    }
}

TEST(Client, ShutdownWhileRunning)
{
    for (int i = 0; i < 10; ++i)
    {
        shutdownAfter(std::chrono::milliseconds(10 * i));
    }
}
