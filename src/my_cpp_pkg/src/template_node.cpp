#include "rclcpp/rclcpp.hpp"

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"

#include "std_msgs/msg/bool.hpp"

#include "std_srvs/srv/set_bool.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

using namespace rcl_interfaces::msg;
using namespace std_msgs::msg;
using namespace std_srvs::srv;

#define DEFAULT_VALUE 0

#define DEFAULT_PERIOD 1

#define DEFAULT_ARG true

class TemplateNode : public rclcpp::Node
{
public:
    TemplateNode() : Node("name")
    {
        auto paramDesc = ParameterDescriptor();
        paramDesc.type = ParameterType::PARAMETER_INTEGER;
        paramDesc.description = "Parameter description";
        this->declare_parameter("use_random", DEFAULT_VALUE, paramDesc);

        // Topics write
        publisher = this->create_publisher<Bool>("topic_write", 10);

        // Topics read
        subscriber = this->create_subscription<Bool>(
            "topic_read", 10,
            bind(&TemplateNode::callbackTopicRead, this, _1));

        // Services give
        server = this->create_service<SetBool>(
            "service_give", bind(&TemplateNode::callbackServiceGive, this, _1, _2));

        // Services take
        clientCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client = this->create_client<SetBool>("service_take", rmw_qos_profile_services_default, clientCallbackGroup);
        while (!client->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for the server...");
        }

        timerCallbackGroup = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer = this->create_wall_timer(std::chrono::seconds(DEFAULT_PERIOD),
                                        bind(&TemplateNode::call, this),
                                        timerCallbackGroup);

        RCLCPP_INFO(this->get_logger(), "CPP version has been started");
    }

private:
    // Topics write
    void publish(bool arg)
    {
        auto msg = Bool();
        msg.data = arg;
        publisher->publish(msg);
    }

    // Topics read
    void callbackTopicRead(const Bool::SharedPtr msg)
    {
    }

    // Services give
    void callbackServiceGive(const SetBool::Request::SharedPtr request,
                             const SetBool::Response::SharedPtr response)
    {
    }

    // Services take
    void call()
    {
        auto request = std::make_shared<SetBool::Request>();
        request->data = DEFAULT_ARG;
        if (client->service_is_ready())
        {
            auto future = client->async_send_request(request);
            try
            {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), response->message.c_str());
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "Service call failed");
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Server not ready");
        }
    }

    rclcpp::Publisher<Bool>::SharedPtr publisher;
    rclcpp::Subscription<Bool>::SharedPtr subscriber;
    rclcpp::Service<SetBool>::SharedPtr server;
    rclcpp::Client<SetBool>::SharedPtr client;
    rclcpp::CallbackGroup::SharedPtr clientCallbackGroup;
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::CallbackGroup::SharedPtr timerCallbackGroup;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TemplateNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    RCLCPP_INFO(node->get_logger(), "Starting node, shut down with CTRL-C");
    executor.spin();
    RCLCPP_INFO(node->get_logger(), "Keyboard interrupt, shutting down");
    rclcpp::shutdown();
    return 0;
}
