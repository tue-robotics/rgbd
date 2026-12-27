#include "rgbd/client.hpp"

#include "rgbd/types.hpp"
#include "rgbd/utility.hpp"
#include <exception>
#include <mutex>
#include <rcl/time.h>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/utilities.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>

namespace rgbd
{

Client::Client(const rclcpp::Node::SharedPtr& node) :
    node_(node ? node : rclcpp::Node::make_shared("rgbd_client")), sub_shm_hosts_(nullptr),
    cb_group_shm_hosts_(nullptr), client_rgbd_(node_), last_time_shm_server_online_(0, 0, RCL_ROS_TIME)

{
    hostname_ = getHostname();
}

Client::~Client()
{
    deinitialize();
}

bool Client::initialize(const std::string& server_name, float)
{
    if (initialized() && server_name_ == server_name)
    {
        return true;
    }
    if (initialized())
    {
        deinitialize();
    }

    // Spun by a private executor (the hosts thread). It must not be added automatically to the executor that spins
    // the node (a component container, an executable's main): that executor could take it first, after which
    // add_callback_group on the private executor throws.
    cb_group_shm_hosts_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    auto sub_options = rclcpp::SubscriptionOptions();
    sub_options.callback_group = cb_group_shm_hosts_;

    sub_shm_hosts_ = node_->create_subscription<std_msgs::msg::String>(
        server_name + "/hosts",
        10,
        [this](const std_msgs::msg::String::ConstSharedPtr& msg) { hostsCallback(msg); },
        sub_options);

    // Before the thread starts: it reads server_name_
    server_name_ = server_name;

    stop_sub_hosts_thread_ = false;
    sub_hosts_thread_ = std::thread(&Client::subHostsThreadFunc, this, 20.0f);

    return true;
}

bool Client::deinitialize()
{
    if (!initialized())
    {
        return true;
    }

    sub_shm_hosts_.reset();
    stop_sub_hosts_thread_ = true;

    if (sub_hosts_thread_.joinable())
    {
        sub_hosts_thread_.join();
    }

    if (client_shm_.initialized())
    {
        client_shm_.deinitialize();
    }
    if (client_rgbd_.initialized())
    {
        client_rgbd_.deinitialize();
    }

    last_time_shm_server_online_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    server_name_.clear();

    return true;
}

bool Client::nextImage(Image& image)
{
    const std::scoped_lock lg(switch_impl_mutex_);
    if (client_impl_mode_ == ClientImplMode::SHM)
    {
        return client_shm_.nextImage(image);
    }
    return client_rgbd_.nextImage(image);
}

ImagePtr Client::nextImage()
{
    const std::scoped_lock lg(switch_impl_mutex_);
    if (client_impl_mode_ == ClientImplMode::SHM)
    {
        return client_shm_.nextImage();
    }
    return client_rgbd_.nextImage();
}

void Client::hostsCallback(const std_msgs::msg::String::ConstSharedPtr& msg)
{
    if (msg->data != hostname_)
    {
        return;
    }

    last_time_shm_server_online_ = node_->now();
    RCLCPP_DEBUG_THROTTLE(
        rclcpp::get_logger("Client"), *node_->get_clock(), 5000, "SHM server online on: %s", hostname_.c_str());
}

void Client::subHostsThreadFunc(float frequency)
{
    try
    {
        subHostsLoop(frequency);
    }
    catch (const std::exception& e)
    {
        // ROS can shut down at any point of this thread. Creating the executor, initializing a client or sleeping then
        // throws ("failed to create guard condition", "context cannot be slept with because it's invalid"). That ends
        // the thread; it isn't an error. An exception while ROS is running is.
        if (rclcpp::ok())
        {
            throw;
        }
        RCLCPP_DEBUG(rclcpp::get_logger("Client"), "Hosts thread stopped by the ROS shutdown: %s", e.what());
    }
}

void Client::subHostsLoop(float frequency)
{
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Rate r(frequency);
    const double timeout = 3.0 / static_cast<double>(frequency);

    executor.add_callback_group(cb_group_shm_hosts_, node_->get_node_base_interface());

    while (rclcpp::ok() && !stop_sub_hosts_thread_)
    {
        executor.spin_some();

        if (node_->now() > (last_time_shm_server_online_ + rclcpp::Duration::from_seconds(timeout)))
        {
            const std::scoped_lock lg(switch_impl_mutex_);
            if (client_shm_.initialized())
            {
                client_shm_.deinitialize();
            }
            if (!client_rgbd_.initialized())
            {
                RCLCPP_DEBUG(rclcpp::get_logger("Client"), "Switching to ClientRGBD");
                client_rgbd_.initialize(server_name_);
            }
            client_impl_mode_ = ClientImplMode::RGBD;
        }
        else
        {
            const std::scoped_lock lg(switch_impl_mutex_);
            if (client_rgbd_.initialized())
            {
                client_rgbd_.deinitialize();
            }
            if (!client_shm_.initialized())
            {
                RCLCPP_DEBUG(rclcpp::get_logger("Client"), "Switching to ClientSHM");
                client_shm_.initialize(server_name_, 0.001);
            }
            client_impl_mode_ = ClientImplMode::SHM;
        }
        r.sleep();
    }
    executor.remove_callback_group(cb_group_shm_hosts_);
}

} // namespace rgbd
