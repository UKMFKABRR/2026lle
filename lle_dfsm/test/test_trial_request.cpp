// Trial requests around controller activation. Drives the real controller without Gazebo.
#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lle_dfsm/dfsm_controller.hpp"

using std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;

class TrialRequest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    ASSERT_EQ(controller_.init("dfsm_controller"), controller_interface::return_type::OK);
    auto node = controller_.get_node();
    // Short blend, gait cycle and trial, so that a trial takes well under 1000 updates.
    node->set_parameter({"startup_time", 0.01});
    node->set_parameter({"period", 0.1});
    node->set_parameter({"trial_duration", 0.05});
    ASSERT_EQ(controller_.configure().label(), "inactive");

    // One constant zero per interface: the joints stay still, which is enough to run a trial.
    const auto commands = controller_.command_interface_configuration().names;
    const auto states = controller_.state_interface_configuration().names;
    values_.assign(commands.size() + states.size(), 0.0);
    auto split = [](const std::string & n) {
        const auto i = n.find('/');
        return std::make_pair(n.substr(0, i), n.substr(i + 1));
      };
    double * value = values_.data();
    for (const auto & n : commands) {
      const auto [joint, type] = split(n);
      command_handles_.emplace_back(joint, type, value++);
    }
    for (const auto & n : states) {
      const auto [joint, type] = split(n);
      state_handles_.emplace_back(joint, type, value++);
    }
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (auto & h : command_handles_) {loaned_commands.emplace_back(h);}
    for (auto & h : state_handles_) {loaned_states.emplace_back(h);}
    controller_.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));

    client_ = std::make_shared<rclcpp::Node>("trial_request_test");
    request_ = client_->create_publisher<Float64MultiArray>("/dfsm_controller/trial_request", 10);
    result_ = client_->create_subscription<Float64MultiArray>("/dfsm_controller/trial_result", 10,
        [this](const Float64MultiArray::SharedPtr msg) {finished_.push_back(msg->data.at(0));});
    executor_.add_node(node->get_node_base_interface());
    executor_.add_node(client_);
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (request_->get_subscription_count() == 0 || result_->get_publisher_count() == 0) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "topics did not connect";
      spin(10ms);
    }
  }

  void TearDown() override {controller_.release_interfaces();}

  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  void send(double id)
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Float64MultiArray msg;
    msg.data = {id, 0.0, 0.0, nan, nan, nan, nan};
    request_->publish(msg);
    spin(300ms);  // deliver it to the controller
  }

  void activate() {ASSERT_EQ(controller_.get_node()->activate().label(), "active");}
  void deactivate() {ASSERT_EQ(controller_.get_node()->deactivate().label(), "inactive");}

  // Runs 1 s of controller time (several gait cycles) and collects the finished trials.
  void run()
  {
    for (int i = 0; i < 1000; ++i) {
      ASSERT_EQ(controller_.update(rclcpp::Time(0), rclcpp::Duration(1ms)),
        controller_interface::return_type::OK);
      if (i % 10 == 0) {spin(1ms);}
    }
    spin(300ms);
  }

  lle_dfsm::DfsmController controller_;
  std::vector<double> values_;
  std::vector<hardware_interface::CommandInterface> command_handles_;
  std::vector<hardware_interface::StateInterface> state_handles_;
  rclcpp::Node::SharedPtr client_;
  rclcpp::Publisher<Float64MultiArray>::SharedPtr request_;
  rclcpp::Subscription<Float64MultiArray>::SharedPtr result_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<double> finished_;
};

TEST_F(TrialRequest, SentWhileActiveRuns)
{
  activate();
  send(1.0);
  run();
  EXPECT_EQ(finished_, std::vector<double>{1.0});
}

// The controller used to clear its requests on activation, so this one was lost.
TEST_F(TrialRequest, SentBeforeActivationRuns)
{
  send(2.0);
  activate();
  run();
  EXPECT_EQ(finished_, std::vector<double>{2.0});
}

TEST_F(TrialRequest, FromBeforeDeactivationIsDropped)
{
  activate();
  send(3.0);
  deactivate();
  activate();
  run();
  EXPECT_TRUE(finished_.empty());
}
