#pragma once

#include <chrono>
#include <future>

#include <capabilities2_runner/threadtrigger_runner.hpp>

namespace capabilities2_runner
{

/**
 * @brief service runner base class
 *
 * Create an server client to run an service based capability
 */
template <typename ServiceT>
class ServiceRunner : public ThreadTriggerRunner
{
public:
  /**
   * @brief Constructor which needs to be empty due to plugin semantics
   */
  ServiceRunner() : ThreadTriggerRunner()
  {
  }

  ~ServiceRunner()
  {
    stop_execution();
  }

  /**
   * @brief Initializer function for initializing the service runner in place of constructor due to plugin semantics
   *
   * @param node shared pointer to the capabilities node. Allows to use ros node related functionalities
   * @param run_config runner configuration loaded from the yaml file
   * @param service_name fallback service name used when no matching service resource is available in the run config
   * @param service_type service message type used to resolve the remapped service name from the run config
   */
  virtual void init_service(rclcpp::Node::SharedPtr node, const runner_opts& run_config,
                            const std::string& service_name, const std::string& service_type)
  {
    // initialize the runner base by storing node pointer and run config
    init_base(node, run_config);

    std::string resolved_service_name = service_name;
    try
    {
      resolved_service_name = get_service_name_by_type(service_type);
      RCLCPP_INFO(node_->get_logger(), "resolved service name: %s for type: %s", resolved_service_name.c_str(),
                  service_type.c_str());
    }
    catch (const runner_exception&)
    {
      // Fall back to the explicit service name for runners that are not backed by interface resources.
      RCLCPP_ERROR(node_->get_logger(), "failed to resolve service name for type: %s. using fallback service name: %s",
                   service_type.c_str(), resolved_service_name.c_str());
    }

    // create a service client
    service_client_ = node_->create_client<ServiceT>(resolved_service_name);

    // wait for service server
    RCLCPP_INFO(node_->get_logger(), "waiting for service: %s", resolved_service_name.c_str());

    if (!service_client_->wait_for_service(std::chrono::seconds(3)))
    {
      RCLCPP_ERROR(node_->get_logger(), "failed to connect to service: %s", resolved_service_name.c_str());
      throw runner_exception("failed to connect to server");
    }

    RCLCPP_INFO(node_->get_logger(), "connected with service: %s", resolved_service_name.c_str());
  }

  /**
   * @brief stop function to cease functionality and shutdown
   *
   */
  virtual void stop(const std::string& bond_id, const std::string& instance_id = "") override
  {
    // if the node pointer is empty then throw an error
    // this means that the runner was not started and is being used out of order

    if (!node_)
      throw runner_exception("cannot stop runner that was not started");

    // throw an error if the service client is null
    // this can happen if the runner is not able to find the action resource

    if (!service_client_)
      throw runner_exception("cannot stop runner action that was not started");

    stop_execution();

    // emit stopped event
    emit_stopped(bond_id, instance_id, param_on_stopped());

    RCLCPP_INFO(node_->get_logger(), "runner cleaned. stopping..");
  }

protected:
  /**
   * @brief Trigger process to be executed.
   *
   * This method utilizes paramters set via the trigger() function
   *
   * @param parameters pointer to tinyxml2::XMLElement that contains parameters
   * @param thread_id unique identifier for the execution thread
   */
  virtual void execution(capabilities2_events::EventParameters parameters, const std::string& thread_id) override
  {
    if (execution_should_stop_.load())
      return;
    // split thread_id to get bond_id and instance_id (format: "bond_id/instance_id")
    std::string bond_id = ThreadTriggerRunner::bond_from_thread_id(thread_id);
    std::string instance_id = ThreadTriggerRunner::instance_from_thread_id(thread_id);

    // generate a goal from parameters if provided
    auto request_msg = std::make_shared<typename ServiceT::Request>(generate_request(parameters));

    RCLCPP_INFO(node_->get_logger(), "request generated for event :%s", instance_id.c_str());

    std::unique_lock<std::mutex> execution_lock(mutex_);
    if (execution_should_stop_.load())
      return;
    auto result_future = service_client_->async_send_request(request_msg);
    execution_lock.unlock();
    while (result_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
    {
      if (execution_should_stop_.load())
      {
        service_client_->remove_pending_request(result_future);
        RCLCPP_WARN(node_->get_logger(), "Stopped waiting for service response; the request may still be processed.");
        return;
      }
    }
    if (execution_should_stop_.load())
      return;

    try
    {
      std::lock_guard<std::mutex> lock(response_mutex_);
      if (execution_should_stop_.load())
        return;
      response_ = result_future.get();
      RCLCPP_INFO(node_->get_logger(), "get result call succeeded for event :%s", instance_id.c_str());
      process_response(response_);
      if (response_is_success())
        emit_succeeded(bond_id, instance_id, param_on_success());
      else
        emit_failed(bond_id, instance_id, param_on_failure());
    }
    catch (const std::exception& error)
    {
      RCLCPP_ERROR(node_->get_logger(), "get result call failed: %s", error.what());
      emit_failed(bond_id, instance_id, param_on_failure());
    }
    RCLCPP_INFO(node_->get_logger(), "Service request complete. Thread closing.");
  }

protected:
  /**
   * @brief Generate a request from parameters
   *
   * This function is used in conjunction with the trigger function to inject type erased parameters
   * into the typed service
   *
   * A pattern needs to be implemented in the derived class
   *
   * @param parameters
   * @return ServiceT::Request the generated request
   */
  virtual typename ServiceT::Request generate_request(capabilities2_events::EventParameters& parameters) = 0;

  /**
   * @brief Process the reponse and print data as required
   *
   * @param response service reponse message
   * @param trigger_id thread id associated with this response used for logging and event emission
   * @return capabilities2_events::EventParameters containing updated parameters for the on_success event if needed
   *
   * A pattern needs to be implemented in the derived class for processing the response and extracting data if needed,
   * currently does nothing.
   */
  virtual void process_response(typename ServiceT::Response::SharedPtr /*response*/)
  {
  }

  /**
   * @brief Decide whether a completed service response should emit success or failure.
   *
   * Derived runners can override this to treat semantically invalid responses as failures
   * even when the transport-level service call completed successfully.
   *
   * @return True when the response should emit an on_success event.
   */
  virtual bool response_is_success() const
  {
    return true;
  }

  typename rclcpp::Client<ServiceT>::SharedPtr service_client_;
  typename ServiceT::Response::SharedPtr response_;
  std::mutex response_mutex_;
};
}  // namespace capabilities2_runner
