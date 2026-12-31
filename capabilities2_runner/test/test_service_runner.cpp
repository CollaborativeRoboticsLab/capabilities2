#include <chrono>
#include <atomic>
#include <cstdlib>
#include <future>
#include <memory>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <capabilities2_msgs/srv/free_capability.hpp>
#include <capabilities2_runner/service_runner.hpp>

namespace
{
using Service = capabilities2_msgs::srv::FreeCapability;
using namespace std::chrono_literals;

class TestServiceRunner : public capabilities2_runner::ServiceRunner<Service>
{
public:
  explicit TestServiceRunner(std::atomic<int>& processed, bool success = true)
    : processed_(processed), success_(success)
  {
  }

  std::future<bool> outcome()
  {
    return outcome_.get_future();
  }

  void gate_request_generation(std::shared_future<void> gate, std::promise<void>& entered)
  {
    generation_gate_ = gate;
    generation_entered_ = &entered;
  }

  bool stopping() const
  {
    return execution_should_stop_.load();
  }

  void start(rclcpp::Node::SharedPtr node, const capabilities2_runner::runner_opts& config, const std::string&) override
  {
    init_service(node, config, "/service_runner_target", "test_service");
  }

protected:
  Service::Request generate_request(capabilities2_events::EventParameters&) override
  {
    if (generation_gate_.valid())
    {
      generation_entered_->set_value();
      generation_gate_.wait();
    }
    return Service::Request();
  }

  void process_response(Service::Response::SharedPtr) override
  {
    ++processed_;
  }

  bool response_is_success() const override
  {
    return success_;
  }

  capabilities2_events::EventParameters param_on_success() override
  {
    outcome_.set_value(true);
    return {};
  }

  capabilities2_events::EventParameters param_on_failure() override
  {
    outcome_.set_value(false);
    return {};
  }

private:
  std::atomic<int>& processed_;
  bool success_;
  std::promise<bool> outcome_;
  std::shared_future<void> generation_gate_;
  std::promise<void>* generation_entered_ = nullptr;
};

void run_free_scenario(bool respond_before_stop)
{
  alarm(12);
  rclcpp::init(0, nullptr);
  auto runner_node = std::make_shared<rclcpp::Node>("service_runner_owner");
  auto target_node = std::make_shared<rclcpp::Node>("service_runner_target");
  auto client_node = std::make_shared<rclcpp::Node>("service_runner_caller");
  std::promise<void> target_entered;
  std::promise<void> release_response;
  auto response_gate = release_response.get_future().share();
  auto target = target_node->create_service<Service>(
      "/service_runner_target",
      [&target_entered, response_gate](const Service::Request::SharedPtr, Service::Response::SharedPtr) {
        target_entered.set_value();
        response_gate.wait();
      });
  std::atomic<int> processed{ 0 };
  auto runner = std::make_unique<TestServiceRunner>(processed);
  capabilities2_runner::runner_opts config{};
  runner->start(runner_node, config, "bond");
  auto free_service = runner_node->create_service<Service>(
      "/service_runner_free", [&runner, &release_response, respond_before_stop](const Service::Request::SharedPtr,
                                                                                Service::Response::SharedPtr) {
        if (respond_before_stop)
          release_response.set_value();
        runner->stop("bond");
        runner.reset();
        if (!respond_before_stop)
          release_response.set_value();
      });
  auto free_client = client_node->create_client<Service>("/service_runner_free");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(runner_node);
  executor.add_node(target_node);
  executor.add_node(client_node);
  std::thread spin_thread([&executor]() { executor.spin(); });
  capabilities2_events::EventParameters parameters;
  runner->trigger(parameters, "bond", "instance");
  if (target_entered.get_future().wait_for(4s) != std::future_status::ready || !free_client->wait_for_service(4s))
    std::_Exit(2);
  auto result = free_client->async_send_request(std::make_shared<Service::Request>());
  if (result.wait_for(4s) != std::future_status::ready)
    std::_Exit(3);
  if (processed.load() != 0)
    std::_Exit(4);
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  std::_Exit(0);
}

TEST(ServiceRunnerTest, FreeCallbackDoesNotDeadlockPendingResponse)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(run_free_scenario(true), ::testing::ExitedWithCode(0), "");
}

TEST(ServiceRunnerTest, StopDoesNotWaitForUnresponsiveService)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(run_free_scenario(false), ::testing::ExitedWithCode(0), "");
}

void run_response_scenarios()
{
  alarm(12);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("service_runner_response_test");
  auto server = node->create_service<Service>("/service_runner_target",
                                              [](const Service::Request::SharedPtr, Service::Response::SharedPtr) {});
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });
  std::atomic<int> processed{ 0 };
  for (const bool success : { true, false })
  {
    TestServiceRunner runner(processed, success);
    capabilities2_runner::runner_opts config{};
    runner.start(node, config, "bond");
    auto outcome = runner.outcome();
    capabilities2_events::EventParameters parameters;
    runner.trigger(parameters, "bond", "instance");
    if (outcome.wait_for(4s) != std::future_status::ready || outcome.get() != success)
      std::_Exit(2);
    runner.stop("bond");
  }
  if (processed.load() != 2)
    std::_Exit(3);
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  std::_Exit(0);
}

TEST(ServiceRunnerTest, ProcessesSuccessfulAndUnsuccessfulResponses)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(run_response_scenarios(), ::testing::ExitedWithCode(0), "");
}

TEST(ServiceRunnerTest, StopPreventsRequestAfterBlockedGeneration)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(
      {
        alarm(12);
        rclcpp::init(0, nullptr);
        auto node = std::make_shared<rclcpp::Node>("service_runner_generation_test");
        std::atomic<int> requests{ 0 };
        auto server = node->create_service<Service>(
            "/service_runner_target",
            [&requests](const Service::Request::SharedPtr, Service::Response::SharedPtr) { ++requests; });
        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(node);
        std::thread spin_thread([&executor]() { executor.spin(); });
        std::atomic<int> processed{ 0 };
        TestServiceRunner runner(processed);
        capabilities2_runner::runner_opts config{};
        runner.start(node, config, "bond");
        std::promise<void> release_generation;
        std::promise<void> generation_entered;
        runner.gate_request_generation(release_generation.get_future().share(), generation_entered);
        capabilities2_events::EventParameters parameters;
        runner.trigger(parameters, "bond", "instance");
        if (generation_entered.get_future().wait_for(4s) != std::future_status::ready)
          std::_Exit(2);
        auto stopped = std::async(std::launch::async, [&runner]() { runner.stop("bond"); });
        const auto deadline = std::chrono::steady_clock::now() + 4s;
        while (!runner.stopping() && std::chrono::steady_clock::now() < deadline)
          std::this_thread::sleep_for(5ms);
        if (!runner.stopping())
          std::_Exit(3);
        release_generation.set_value();
        if (stopped.wait_for(4s) != std::future_status::ready)
          std::_Exit(4);
        stopped.get();
        if (requests.load() != 0 || processed.load() != 0)
          std::_Exit(5);
        executor.cancel();
        spin_thread.join();
        rclcpp::shutdown();
        std::_Exit(0);
      },
      ::testing::ExitedWithCode(0), "");
}
}  // namespace