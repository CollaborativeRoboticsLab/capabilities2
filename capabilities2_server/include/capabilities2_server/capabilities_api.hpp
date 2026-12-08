#pragma once

#include <memory>
#include <map>
#include <string>
#include <unordered_set>
#include <vector>
#include <functional>
#include <mutex>
#include <set>
#include <utility>

#include <tinyxml2.h>
#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>

#include <capabilities2_server/db_base.hpp>
#include <capabilities2_server/capabilities_db.hpp>
#include <capabilities2_server/bond_cache.hpp>
#include <capabilities2_server/runner_cache.hpp>

#include <capabilities2_events/uuid_generator.hpp>
#include <capabilities2_events/event_base.hpp>

#include <capabilities2_msgs/msg/remapping.hpp>
#include <capabilities2_msgs/msg/capability.hpp>
#include <capabilities2_msgs/msg/capability_spec.hpp>
#include <capabilities2_msgs/msg/running_capability.hpp>
#include <capabilities2_msgs/msg/runnable_spec.hpp>

#include <capabilities2_msgs/srv/get_remappings.hpp>
#include <capabilities2_msgs/srv/get_runnable_specs.hpp>

namespace capabilities2_server
{

/**
 * @brief capabilities api
 * mapping message based logic of capabilities to database models
 * handles message conversion and db access
 * also tracks cache for bonds and runners
 *
 */
class CapabilitiesAPI
{
public:
  struct AddCapabilityResult
  {
    enum class Status
    {
      Added,
      Exists,
      Deferred,
      Error,
    };

    Status status{ Status::Error };
    std::string capability_name;
    std::string missing_parent;
    std::string error_message;
  };

  CapabilitiesAPI() : event_(nullptr), cap_db_(nullptr), bond_cache_(), runner_cache_(), logging_(nullptr)
  {
  }

  void shutdown_bonds()
  {
    bond_cache_.stop();
  }

  /**
   * @brief connect with the database file
   *
   * @param db_file file path of the database file
   * @param logging pointer to the node logging interface for logging
   */
  void connect(const std::string& db_file, rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr logging)
  {
    // set logger
    logging_ = logging;

    // connect db
    cap_db_ = std::make_unique<CapabilitiesDB>(db_file);

    // log
    RCLCPP_INFO(logging_->get_logger(), "Capabilities API connected to db: %s", db_file.c_str());
  }

  /**
   * @brief Start a capability. Internal function only. Do not used this function externally.
   *
   * @param node ros node pointer of the ros server
   * @param capability capability name to be started
   * @param provider provider of the capability
   * @param bond_id bond_id of the capability instance to be started
   *
   * @return `true` if capability started successfully. else returns `false`
   */
  bool start_capability(rclcpp::Node::SharedPtr node, const std::string& capability, const std::string& provider)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    std::set<std::string> starting;
    return start_capability(node, capability, provider, starting);
  }

private:
  bool start_capability(rclcpp::Node::SharedPtr node, const std::string& capability, const std::string& provider,
                        std::set<std::string>& starting)
  {
    if (failed_stops_.count(capability))
    {
      RCLCPP_ERROR(logging_->get_logger(), "capability %s has an unconfirmed shutdown", capability.c_str());
      return false;
    }
    if (runner_cache_.running(capability))
    {
      const auto config = cap_db_->get_run_config(provider, capability);
      auto existing = runner_configs_.find(capability);
      if (runner_cache_.provider(capability) == provider && existing != runner_configs_.end() &&
          existing->second == YAML::Dump(config.to_yaml()))
      {
        return true;
      }
      RCLCPP_WARN(logging_->get_logger(), "capability %s is already running with a different provider",
                  capability.c_str());
      return false;
    }

    const auto run_config = cap_db_->get_run_config(provider, capability);
    if (!run_config.is_valid())
    {
      RCLCPP_ERROR(logging_->get_logger(), "provider %s cannot run capability %s", provider.c_str(), capability.c_str());
      return false;
    }

    if (!starting.insert(capability).second)
    {
      RCLCPP_ERROR(logging_->get_logger(), "cyclic dependency involving capability %s", capability.c_str());
      return false;
    }
    struct StartingGuard
    {
      std::set<std::string>& starting;
      const std::string& capability;
      ~StartingGuard() { starting.erase(capability); }
    } starting_guard{ starting, capability };

    // return value
    bool value = true;

    // get the running model from the db
    models::running_model_t running = cap_db_->get_running(provider);

    std::vector<std::pair<std::string, std::string>> bound_dependencies;

    try
    {
      // start all dependencies
      // go through the running model and start the necessary dependencies
      for (const auto& run : running.dependencies)
      {
        RCLCPP_INFO(logging_->get_logger(), "found dependency: %s", run.interface.c_str());

        // make an internal 'use' bond for the capability dependency
        bound_dependencies.emplace_back(run.interface, bind_dependency(run.interface));

        // add the runner to the cache
        value = value and start_capability(node, run.interface, run.provider, starting);
        if (!value)
        {
          release_dependencies(bound_dependencies);
          return false;
        }
      }

      // create a new runner, this call implicitly starts the runner
      // create a runner id which is the cap name to uniquely identify the runner
      // this means only one runner per capability name
      //
      // TODO: consider the logic for multiple runners per capability
      const auto serialized_config = YAML::Dump(run_config.to_yaml());
      runner_cache_.add_runner(node, capability, run_config, event_);
      dependency_bonds_[capability] = std::move(bound_dependencies);
      runner_configs_[capability] = serialized_config;

      // log
      RCLCPP_INFO(logging_->get_logger(), "started capability: %s with provider: %s", capability.c_str(),
                  provider.c_str());

      return value and true;
    }
    catch (const capabilities2_runner::runner_unconfirmed_exception& e)
    {
      failed_stops_.insert(capability);
      dependency_bonds_[capability] = std::move(bound_dependencies);
      RCLCPP_WARN(logging_->get_logger(), "startup cleanup is unconfirmed for %s: %s", capability.c_str(), e.what());
      return false;
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN(logging_->get_logger(), "could not start runner: %s", e.what());
      release_dependencies(bound_dependencies);
      return false;
    }
  }

public:
  /**
   * @brief Stop a capability. Internal function only. Do not used this function externally.
   *
   * @param capability capability name to be stopped
   * @param bond_id bond_id of the capability instance to be stopped
   */
  void stop_capability(const std::string& capability)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    // make sure provider exists
    // this can happen if dependencies fail to resolve in the first place
    if (!runner_cache_.running(capability))
    {
      RCLCPP_ERROR(logging_->get_logger(), "could not get provider for: %s", capability.c_str());
      return;
    }

    // remove the runner
    // this will implicitly stop the runner
    try
    {
      runner_cache_.remove_runner(capability);
    }
    catch (const std::exception& e)
    {
      failed_stops_.insert(capability);
      RCLCPP_WARN(logging_->get_logger(), "could not stop runner: %s", e.what());
      return;
    }

    failed_stops_.erase(capability);
    auto dependencies = dependency_bonds_.find(capability);
    runner_configs_.erase(capability);
    if (dependencies != dependency_bonds_.end())
    {
      auto bound_dependencies = std::move(dependencies->second);
      dependency_bonds_.erase(dependencies);
      release_dependencies(bound_dependencies);
    }

    // log
    RCLCPP_INFO(logging_->get_logger(), "stopped capability: %s", capability.c_str());
  }

  /**
   * @brief Free a capability after usage. This will remove the bond and callstop_capability
   * This function can be used externally.
   *
   * @param capability capability name to be freed
   * @param bond_id bond_id of the capability instance to be freed
   */
  void free_capability(const std::string& capability, const std::string& bond_id)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    if (!bond_cache_.exists(capability, bond_id))
    {
      return;
    }
    auto connections = connection_ids_.find(bond_id);
    if (connections != connection_ids_.end())
    {
      auto& entries = connections->second;
      for (auto entry = entries.begin(); entry != entries.end();)
      {
        if (entry->first == capability)
        {
          runner_cache_.remove_connection(entry->first, entry->second);
          entry = entries.erase(entry);
        }
        else
        {
          ++entry;
        }
      }
      if (entries.empty()) connection_ids_.erase(connections);
    }
    // remove bond from cache for capability
    bond_cache_.remove_bond(capability, bond_id);

    // stop the capability if no more bonds
    if (!bond_cache_.exists(capability))
    {
      // stop the capability
      RCLCPP_INFO(logging_->get_logger(), "stopping freed capability: %s", capability.c_str());
      stop_capability(capability);
    }
  }

  /**
   * @brief trigger a capability
   *
   * This is a new function for a capability provider (runner) that is already started but has
   * additional parameters to be triggered. This function can be used externally.
   *
   * @param capability
   * @param parameters
   * @param bond_id
   * @param instance_id
   */
  bool trigger_capability(const std::string& bond_id, const std::string& capability, const std::string& instance_id,
                          capabilities2_events::EventParameters parameters)
  {
    // validate bond
    if (!bond_cache_.exists(capability, bond_id))
    {
      RCLCPP_ERROR(logging_->get_logger(), "this bond: %s is not using capability: %s", bond_id.c_str(),
                   capability.c_str());
      return false;
    }

    // trigger the runner
    try
    {
      runner_cache_.trigger_runner(bond_id, capability, instance_id, parameters);
      return true;
    }
    catch (const capabilities2_runner::runner_exception& e)
    {
      RCLCPP_ERROR(logging_->get_logger(), "could not trigger runner: %s", e.what());
      return false;
    }
  }

  /**
   * @brief Use a capability. This will create a bond id for the requested instance and call start_capability
   * function can be used externally.
   *
   * @param node ros node pointer of the ros server
   * @param capability capability name to be started
   * @param provider provider of the capability
   * @param bond_id bond_id for the capability
   *
   * @return `true` if capability started successfully. else returns `false`
   */
  bool use_capability(rclcpp::Node::SharedPtr node, const std::string& capability, const std::string& provider,
                      const std::string& bond_id)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    const bool already_bound = bond_cache_.exists(capability, bond_id);
    // add bond to cache for capability
    bond_cache_.add_bond(capability, bond_id);

    // start the capability with the provider
    bool started = false;
    try
    {
      started = start_capability(node, capability, provider);
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN(logging_->get_logger(), "could not use capability: %s", e.what());
    }
    if (!started)
    {
      if (!already_bound)
      {
        bond_cache_.remove_bond(capability, bond_id);
      }
      return false;
    }
    return true;
  }

  /**
   * @brief connect RUNNING capabilities together via event type
   *
   * TODO: Allow connections for not-running capabilities by storing connections in the db
   * FIXME: implement new event subsystem
   * Each running capability is a node that can be connected to other capabilities
   * these connections emit events when the capability states change
   */
  bool connect_capability(const std::string& bond_id, const capabilities2_msgs::msg::CapabilityConnection& connection)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    // TODO: implement connection storage for non-running capabilities
    // could also implicitly increment use counts for capabilities with this bond
    // so that the capabilities are started and then connected
    // could also increment use either way (running or not), which would allow tracking connections as 'uses'
    // all of this would require freeing capabilities

    // validate bonds
    if (!bond_cache_.exists(connection.source.capability, bond_id) ||
        !bond_cache_.exists(connection.target.capability, bond_id))
    {
      RCLCPP_ERROR(logging_->get_logger(), "no bond with id: %s exists for these capabilities", bond_id.c_str());
      return false;
    }

    // check if source and target capabilities are running
    if (!runner_cache_.running(connection.source.capability) || !runner_cache_.running(connection.target.capability))
    {
      RCLCPP_ERROR(logging_->get_logger(), "both source and target capabilities must be running to connect");
      return false;
    }

    try
    {
      // create a unique connection id for the connection using the bond_id and instance ids
      //(format: "bond_id/instance_id/target_instance_id")
      const std::string connection_id =
          bond_id + '/' + connection.source.instance_id + '/' + connection.target.instance_id;

      // need to pass event emitter to the runner cache so that it can be set in the runner
      // this allows the runner to emit events on state changes
      // default runner behaviour does not use event subsystem
      runner_cache_.add_connection(connection.source.capability, connection_id, connection, event_);
      connection_ids_[bond_id].emplace_back(connection.source.capability, connection_id);

      // log
      RCLCPP_INFO(logging_->get_logger(), "set 'type %d' connection for runner: %s with id: %s", connection.type.code,
                  connection.source.capability.c_str(), connection_id.c_str());
      return true;
    }
    catch (const capabilities2_runner::runner_exception& e)
    {
      RCLCPP_ERROR(logging_->get_logger(), "could not connect runners: %s", e.what());
      return false;
    }
  }

  // capability api
  /** */
  AddCapabilityResult try_add_capability(const capabilities2_msgs::msg::CapabilitySpec& spec)
  {
    AddCapabilityResult result;

    models::header_model_t header;
    header.from_yaml(YAML::Load(spec.content));
    header.name = spec.package + "/" + header.name;
    result.capability_name = header.name;

    if (spec.type == capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_INTERFACE)
    {
      if (cap_db_->exists<models::interface_model_t>(header.name))
      {
        result.status = AddCapabilityResult::Status::Exists;
        return result;
      }

      models::interface_model_t model;
      try
      {
        model.from_yaml(YAML::Load(spec.content));
      }
      catch (const std::exception& e)
      {
        result.error_message = "failed to convert spec to model: " + std::string(e.what());
        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      model.header.name = spec.package + "/" + model.header.name;
      try
      {
        cap_db_->insert_interface(model);
      }
      catch (const std::exception& e)
      {
        result.error_message = e.what();
        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      result.status = AddCapabilityResult::Status::Added;
      return result;
    }

    if (spec.type == capabilities2_msgs::msg::CapabilitySpec::SEMANTIC_CAPABILITY_INTERFACE)
    {
      if (cap_db_->exists<models::semantic_interface_model_t>(header.name))
      {
        result.status = AddCapabilityResult::Status::Exists;
        return result;
      }

      models::semantic_interface_model_t model;

      try
      {
        model.from_yaml(YAML::Load(spec.content));
      }
      catch (const std::exception& e)
      {
        result.error_message = "failed to convert spec to model: " + std::string(e.what());
        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      model.header.name = spec.package + "/" + model.header.name;
      try
      {
        cap_db_->insert_semantic_interface(model);
      }
      catch (const std::exception& e)
      {
        result.error_message = e.what();
        if (is_foreign_key_violation(result.error_message))
        {
          result.missing_parent = model.redefines;
          result.status = AddCapabilityResult::Status::Deferred;
          return result;
        }

        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      result.status = AddCapabilityResult::Status::Added;
      return result;
    }

    if (spec.type == capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_PROVIDER)
    {
      if (cap_db_->exists<models::provider_model_t>(header.name))
      {
        result.status = AddCapabilityResult::Status::Exists;
        return result;
      }

      models::provider_model_t model;

      try
      {
        model.from_yaml(YAML::Load(spec.content));
      }
      catch (const std::exception& e)
      {
        result.error_message = "failed to convert spec to model: " + std::string(e.what());
        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      model.header.name = spec.package + "/" + model.header.name;
      try
      {
        cap_db_->insert_provider(model);
      }
      catch (const std::exception& e)
      {
        result.error_message = e.what();
        if (is_foreign_key_violation(result.error_message))
        {
          result.missing_parent = model.implements;
          result.status = AddCapabilityResult::Status::Deferred;
          return result;
        }

        result.status = AddCapabilityResult::Status::Error;
        return result;
      }

      result.status = AddCapabilityResult::Status::Added;
      return result;
    }

    result.error_message = "unknown capability type: " + spec.type;
    result.status = AddCapabilityResult::Status::Error;
    return result;
  }

  void add_capability(const capabilities2_msgs::msg::CapabilitySpec& spec)
  {
    const auto result = try_add_capability(spec);

    if (result.status == AddCapabilityResult::Status::Added)
    {
      const char* label = spec.type == capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_INTERFACE ? "interface" :
                          spec.type == capabilities2_msgs::msg::CapabilitySpec::SEMANTIC_CAPABILITY_INTERFACE ? "semant"
                                                                                                                "ic "
                                                                                                                "interf"
                                                                                                                "ace" :
                                                                                                                "provid"
                                                                                                                "er";
      RCLCPP_INFO(logging_->get_logger(), "%s added to db: %s", label, result.capability_name.c_str());
      return;
    }

    if (result.status == AddCapabilityResult::Status::Exists)
    {
      RCLCPP_WARN(logging_->get_logger(), "capability already exists: %s", result.capability_name.c_str());
      return;
    }

    if (result.status == AddCapabilityResult::Status::Deferred)
    {
      RCLCPP_WARN(logging_->get_logger(), "capability deferred due to missing dependency %s: %s",
                  result.missing_parent.c_str(), result.capability_name.c_str());
      return;
    }

    RCLCPP_ERROR(logging_->get_logger(), "%s", result.error_message.c_str());
  }

  // query api
  std::vector<std::string> get_interfaces()
  {
    std::vector<std::string> interfaces;

    for (const auto& interface : cap_db_->get_interfaces())
    {
      interfaces.push_back(interface.header.name);
    }

    return interfaces;
  }

  std::vector<std::string> get_semantic_interfaces(const std::string& interface)
  {
    std::vector<std::string> semantic_interfaces;

    for (const auto& semantic_interface : cap_db_->get_semantic_interfaces_by_interface(interface))
    {
      semantic_interfaces.push_back(semantic_interface.header.name);
    }

    return semantic_interfaces;
  }

  std::vector<std::string> get_providers(const std::string& interface, const bool& include_semantic)
  {
    std::vector<std::string> providers;
    std::unordered_set<std::string> provider_names;

    for (const auto& provider : cap_db_->get_providers_by_interface(interface))
    {
      if (provider_names.insert(provider.header.name).second)
      {
        providers.push_back(provider.header.name);
      }
    }

    if (include_semantic)
    {
      for (auto semantic = cap_db_->get_semantic_interface(interface); !semantic.header.name.empty();
           semantic = cap_db_->get_semantic_interface(semantic.redefines))
      {
        for (const auto& provider : cap_db_->get_providers_by_interface(semantic.redefines))
        {
          if (provider_names.insert(provider.header.name).second)
          {
            providers.push_back(provider.header.name);
          }
        }
      }
    }

    return providers;
  }

  /**
   * @brief Get the capability spec object for a given resource
   * return the spec in yaml string format
   *
   * @param resource
   * @return const capabilities2_msgs::msg::CapabilitySpec
   */
  const capabilities2_msgs::msg::CapabilitySpec get_capability_spec(const std::string& resource)
  {
    capabilities2_msgs::msg::CapabilitySpec msg;

    // search db for resource
    // interfaces
    models::interface_model_t interface = cap_db_->get_interface(resource);

    if (!interface.header.name.empty())
    {
      // package name is first part of name separated by /
      msg.package = interface.header.name.substr(0, interface.header.name.find_first_of('/'));
      msg.type = interface.header.type;
      // get spec convert to yaml then to string
      YAML::Node spec = interface.to_yaml();
      // fix name to remove package name
      spec["name"] = spec["name"].as<std::string>().substr(interface.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
    }

    // semantic interfaces
    models::semantic_interface_model_t semantic_interface = cap_db_->get_semantic_interface(resource);

    if (!semantic_interface.header.name.empty())
    {
      msg.package = semantic_interface.header.name.substr(0, semantic_interface.header.name.find_first_of('/'));
      msg.type = semantic_interface.header.type;
      YAML::Node spec = semantic_interface.to_yaml();
      spec["name"] = spec["name"].as<std::string>().substr(semantic_interface.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
    }

    // providers
    models::provider_model_t provider = cap_db_->get_provider(resource);

    if (!provider.header.name.empty())
    {
      msg.package = provider.header.name.substr(0, provider.header.name.find_first_of('/'));
      msg.type = provider.header.type;
      YAML::Node spec = provider.to_yaml();
      spec["name"] = spec["name"].as<std::string>().substr(provider.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
    }

    return msg;
  }

  std::vector<capabilities2_msgs::msg::CapabilitySpec> get_capability_specs()
  {
    // get all capability specs from db
    std::vector<capabilities2_msgs::msg::CapabilitySpec> specs;

    // interfaces
    for (const auto& interface : cap_db_->get_interfaces())
    {
      capabilities2_msgs::msg::CapabilitySpec msg;
      msg.package = interface.header.name.substr(0, interface.header.name.find_first_of('/'));
      msg.type = interface.header.type;
      YAML::Node spec = interface.to_yaml();
      spec["name"] = spec["name"].as<std::string>().substr(interface.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
      specs.push_back(msg);
    }

    // semantic interfaces
    for (const auto& semantic_interface : cap_db_->get_semantic_interfaces())
    {
      capabilities2_msgs::msg::CapabilitySpec msg;
      msg.package = semantic_interface.header.name.substr(0, semantic_interface.header.name.find_first_of('/'));
      msg.type = semantic_interface.header.type;
      YAML::Node spec = semantic_interface.to_yaml();
      spec["name"] = spec["name"].as<std::string>().substr(semantic_interface.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
      specs.push_back(msg);
    }

    // providers
    for (const auto& provider : cap_db_->get_providers())
    {
      capabilities2_msgs::msg::CapabilitySpec msg;
      msg.package = provider.header.name.substr(0, provider.header.name.find_first_of('/'));
      msg.type = provider.header.type;
      YAML::Node spec = provider.to_yaml();
      spec["name"] = spec["name"].as<std::string>().substr(provider.header.name.find_first_of('/') + 1);
      msg.content = YAML::Dump(spec);
      specs.push_back(msg);
    }

    return specs;
  }

  void get_remappings(const std::string& capability_spec,
                      std::shared_ptr<capabilities2_msgs::srv::GetRemappings::Response> res)
  {
    // get remappings for a capability spec

    // get re-map-able specs from db, these are semantic interfaces and providers
    models::remappable_base_t remappable = cap_db_->get_remappable(capability_spec);

    // get remappings
    for (const auto& topic : remappable.remappings.topics)
    {
      capabilities2_msgs::msg::Remapping msg;
      msg.key = topic.from;
      msg.value = topic.to;
      res->topics.push_back(msg);
    }

    for (const auto& service : remappable.remappings.services)
    {
      capabilities2_msgs::msg::Remapping msg;
      msg.key = service.from;
      msg.value = service.to;
      res->services.push_back(msg);
    }

    for (const auto& action : remappable.remappings.actions)
    {
      capabilities2_msgs::msg::Remapping msg;
      msg.key = action.from;
      msg.value = action.to;
      res->actions.push_back(msg);
    }

    for (const auto& parameter : remappable.remappings.parameters)
    {
      capabilities2_msgs::msg::Remapping msg;
      msg.key = parameter.from;
      msg.value = parameter.to;
      res->parameters.push_back(msg);
    }
  }

  // runner api
  std::vector<capabilities2_msgs::msg::RunningCapability> get_running_capabilities()
  {
    // create message container
    std::vector<capabilities2_msgs::msg::RunningCapability> running_capabilities;

    // get a list of running caps
    std::vector<std::string> caps = runner_cache_.get_running_capabilities();

    // for each cap get the running model from db
    for (const std::string& cap : caps)
    {
      // create a running cap msg
      capabilities2_msgs::msg::RunningCapability rc;

      // get cap provider from runner
      std::string provider = runner_cache_.provider(cap);

      // get running model for provider
      models::running_model_t running = cap_db_->get_running(provider);

      // fill running cap msg
      rc.capability.capability = running.interface;
      rc.capability.provider = running.provider;
      rc.started_by = runner_cache_.started_by(cap);
      rc.pid = atoi(runner_cache_.pid(cap).c_str());

      // get dependencies
      for (auto& dep : running.dependencies)
      {
        capabilities2_msgs::msg::Capability cap_msg;
        cap_msg.capability = dep.interface;
        cap_msg.provider = dep.provider;
        rc.dependent_capabilities.push_back(cap_msg);
      }

      // add running cap msg
      running_capabilities.push_back(rc);
    }

    return running_capabilities;
  }

  std::map<std::string, capabilities2_msgs::msg::RunnableSpec> get_runnable_specs(bool include_generic = false)
  {
    // create message container
    std::map<std::string, capabilities2_msgs::msg::RunnableSpec> runnable_specs;

    auto specs = cap_db_->get_runnable_specs(include_generic);

    // for each cap get the running model from db
    for (const auto& spec : specs)
    {
      YAML::Node spec_node = spec.to_yaml();

      // create a runnable spec msg
      capabilities2_msgs::msg::RunnableSpec rs;

      rs.spec = YAML::Dump(spec_node);

      // add runnable spec msg
      runnable_specs[spec.interface.name + "|" + spec.provider.name] = rs;
    }

    return runnable_specs;
  }

  /** */

  /**
   * @brief get pid of capability
   *
   * @param capability capability of which the pid is requested
   * @return value of pid
   */
  int get_pid(const std::string& capability)
  {
    return atoi(runner_cache_.pid(capability).c_str());
  }

  // bond api
  // establish bond
  const std::string establish_bond(rclcpp::Node::SharedPtr node)
  {
    // create a new unique bond id
    std::string bond_id = capabilities2_events::UUIDGenerator::gen_uuid_str();

    // establish a bond and start liveness functions (on_broken, on_formed)
    // bind the bond id to the callback functions
    bond_cache_.start(bond_id, node, std::bind(&CapabilitiesAPI::on_bond_broken, this, bond_id),
                      std::bind(&CapabilitiesAPI::on_bond_established, this, bond_id));

    // return bond id
    return bond_id;
  }

  void on_bond_established(const std::string& bond_id)
  {
    // log bond established event
    RCLCPP_INFO(logging_->get_logger(), "bond established with id: %s", bond_id.c_str());
  }

  void on_bond_broken(const std::string& bond_id)
  {
    std::lock_guard<std::recursive_mutex> lock(lifecycle_mutex_);
    // log warning
    RCLCPP_WARN(logging_->get_logger(), "bond broken for id: %s", bond_id.c_str());

    // get capabilities requested by the bond
    std::vector<std::string> capabilities = bond_cache_.get_capabilities(bond_id);

    // free capabilities
    for (const auto& capability : capabilities)
    {
      free_capability(capability, bond_id);
    }
  }

private:
  std::string bind_dependency(const std::string& capability)
  {
    std::string bond_id = capabilities2_events::UUIDGenerator::gen_uuid_str();
    bond_cache_.add_bond(capability, bond_id);
    return bond_id;
  }

  void release_dependencies(const std::vector<std::pair<std::string, std::string>>& dependencies)
  {
    for (auto dependency = dependencies.rbegin(); dependency != dependencies.rend(); ++dependency)
    {
      bond_cache_.remove_bond(dependency->first, dependency->second);
      if (!bond_cache_.exists(dependency->first) && !failed_stops_.count(dependency->first) &&
          runner_cache_.running(dependency->first))
      {
        stop_capability(dependency->first);
      }
    }
  }

protected:
  // event api
  std::shared_ptr<capabilities2_events::EventBase> event_;

private:
  // db
  std::unique_ptr<DBBase> cap_db_;

  bool is_foreign_key_violation(const std::string& message) const
  {
    return message.find("FOREIGN KEY constraint failed") != std::string::npos;
  }

  // for internal logging
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr logging_;

  // caches
  BondCache bond_cache_;
  RunnerCache runner_cache_;

  // internal bindings
  std::map<std::string, std::vector<std::pair<std::string, std::string>>> dependency_bonds_;
  std::map<std::string, std::string> runner_configs_;
  std::map<std::string, std::vector<std::pair<std::string, std::string>>> connection_ids_;
  std::set<std::string> failed_stops_;
  std::recursive_mutex lifecycle_mutex_;
};

}  // namespace capabilities2_server
