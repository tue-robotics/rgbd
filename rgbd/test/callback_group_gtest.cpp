#include <gtest/gtest.h>

#include <rclcpp/callback_group.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include "rgbd/client.hpp"
#include "rgbd/client_rgbd.hpp"
#include "rgbd/client_ros.hpp"

#include <cstddef>
#include <memory>

namespace
{

/**
 * @brief Count the callback groups of a node that an executor spinning the node adds automatically
 * @param node Node to inspect
 * @return Number of callback groups with automatically_add_to_executor_with_node set
 */
std::size_t countAutomaticallyAddedGroups(const rclcpp::Node::SharedPtr& node)
{
    std::size_t count = 0;
    node->get_node_base_interface()->for_each_callback_group(
        [&count](const rclcpp::CallbackGroup::SharedPtr& group)
        {
            if (group->automatically_add_to_executor_with_node())
            {
                ++count;
            }
        });
    return count;
}

} // namespace

/**
 * The clients spin their callback groups with private executors. Such a group must not be added automatically to the
 * executor that spins the node (a component container, an executable's main), otherwise that executor can take it
 * before the private executor does, after which the private add_callback_group throws.
 */
class CallbackGroupTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override
    {
        node_ = std::make_shared<rclcpp::Node>("callback_group_test");
        groups_before_ = countAutomaticallyAddedGroups(node_);
    }

    rclcpp::Node::SharedPtr node_;
    std::size_t groups_before_ = 0;
};

TEST_F(CallbackGroupTest, Client)
{
    rgbd::Client client(node_);
    ASSERT_TRUE(client.initialize("test"));
    EXPECT_EQ(countAutomaticallyAddedGroups(node_), groups_before_);
}

TEST_F(CallbackGroupTest, ClientRGBD)
{
    rgbd::ClientRGBD client(node_);
    ASSERT_TRUE(client.initialize("test"));
    EXPECT_EQ(countAutomaticallyAddedGroups(node_), groups_before_);
}

TEST_F(CallbackGroupTest, ClientROS)
{
    rgbd::ClientROS client(node_);
    ASSERT_TRUE(client.initialize("rgb", "depth", "camera_info"));
    EXPECT_EQ(countAutomaticallyAddedGroups(node_), groups_before_);
}
