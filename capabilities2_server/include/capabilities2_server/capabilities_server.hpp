#pragma once

#include <map>
#include <vector>
#include <memory>
#include <string>
#include <fstream>
#include <filesystem>
#include <functional>
#include <stdlib.h>
#include <tinyxml2.h>

#include <rclcpp/rclcpp.hpp>

#include <std_srvs/srv/trigger.hpp>

#include <capabilities2_server/capabilities_api.hpp>

#include <capabilities2_events/published_event.hpp>
#include <capabilities2_events/event_parameters.hpp>

#include <capabilities2_msgs/msg/capability_spec.hpp>
#include <capabilities2_msgs/msg/capability_event_stamped.hpp>
#include <capabilities2_msgs/srv/establish_bond.hpp>
#include <capabilities2_msgs/srv/start_capability.hpp>
#include <capabilities2_msgs/srv/stop_capability.hpp>
#include <capabilities2_msgs/srv/free_capability.hpp>
#include <capabilities2_msgs/srv/trigger_capability.hpp>
#include <capabilities2_msgs/srv/use_capability.hpp>
#include <capabilities2_msgs/srv/register_capability.hpp>
#include <capabilities2_msgs/srv/connect_capability.hpp>
#include <capabilities2_msgs/srv/get_interfaces.hpp>
#include <capabilities2_msgs/srv/get_semantic_interfaces.hpp>
#include <capabilities2_msgs/srv/get_providers.hpp>
#include <capabilities2_msgs/srv/get_capability_spec.hpp>
#include <capabilities2_msgs/srv/get_capability_specs.hpp>
#include <capabilities2_msgs/srv/get_event_snapshot.hpp>
#include <capabilities2_msgs/srv/get_remappings.hpp>
#include <capabilities2_msgs/srv/get_running_capabilities.hpp>

namespace capabilities2_server
{

/** */
std::string expand_tilde(std::string& path)
{
  if (path[0] == '~')
  {
    path = std::string(std::getenv("HOME")) + path.substr(1);
  }
  return path;
}

/**
 * @brief capabilities server
 *
 * Capabilities server node that provides a ROS service capabilities API for managing capabilities.
 * implements the CapabilitiesAPI interface for core capabilities functionality.
 *
 */
class CapabilitiesServer : public rclcpp::Node, public CapabilitiesAPI
{
public:
  CapabilitiesServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("capabilities2", options), CapabilitiesAPI()
  {
    try
    {
      // Only call setup if this object is already owned by a shared_ptr
      if (shared_from_this())
      {
        initialize();
      }
    }
    catch (const std::bad_weak_ptr&)
    {
      // Not yet safe — probably standalone without make_shared
    }
  }

  /**
   * @brief Initializes the capabilities server node.
   *
   */
  void initialize()
  {
    // params interface
    // loop rate
    declare_parameter("loop_rate", 5.0);
    loop_hz_ = get_parameter("loop_rate").as_double();

    // db file
    declare_parameter("db_file", "~/.ros/capabilities/capabilities.sqlite3");
    std::string db_file = get_parameter("db_file").as_string();

    // rebuild db
    declare_parameter("rebuild", false);
    bool rebuild = get_parameter("rebuild").as_bool();

    // package path
    declare_parameter("package_paths", std::vector<std::string>());
    std::vector<std::string> package_paths = get_parameter("package_paths").as_string_array();

    declare_parameter("event_history_size", 100);
    const int event_history_size = get_parameter("event_history_size").as_int();
    const size_t bounded_event_history_size = event_history_size > 0 ? static_cast<size_t>(event_history_size) : 100U;

    declare_parameter("bond.topic", "/capabilities/bond");
    declare_parameter("bond.connect_timeout_sec", 10.0);
    declare_parameter("bond.heartbeat_timeout_sec", 10.0);
    declare_parameter("bond.heartbeat_period_sec", 0.1);

    // get full path of db file
    std::filesystem::path db_path = std::filesystem::absolute(expand_tilde(db_file));
    db_file = db_path.string();

    if (rebuild)
    {
      // remove db file if it exists
      RCLCPP_INFO(get_logger(), "Rebuilding capabilities database");
      if (std::remove(db_file.c_str()) != 0)
      {
        RCLCPP_ERROR(get_logger(), "Error deleting file %s", db_file.c_str());
      }
    }

    // if db file does not exist
    if (!std::filesystem::exists(db_path))
    {
      // create db file path
      std::filesystem::create_directories(db_path.parent_path());
    }

    // init capabilities api
    connect(db_file, get_node_logging_interface());

    // load capabilities from package paths
    for (const auto& package_path : package_paths)
    {
      load_capabilities(package_path);
    }

    // pubs
    event_pub_ = create_publisher<capabilities2_msgs::msg::CapabilityEventStamped>("~/events", 10);
    // event publisher uses event subsystem
    published_event_ = std::make_shared<capabilities2_events::PublishedEvent>(event_pub_, bounded_event_history_size);
    event_ = published_event_;

    RCLCPP_INFO(get_logger(), "Capability event history size configured to %zu", bounded_event_history_size);

    // subs

    // services
    // establish bond
    establish_bond_srv_ = create_service<capabilities2_msgs::srv::EstablishBond>(
        "~/establish_bond",
        std::bind(&CapabilitiesServer::establish_bond_cb, this, std::placeholders::_1, std::placeholders::_2));

    // start capability
    start_capability_srv_ = create_service<capabilities2_msgs::srv::StartCapability>(
        "~/start_capability",
        std::bind(&CapabilitiesServer::start_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // stop capability
    stop_capability_srv_ = create_service<capabilities2_msgs::srv::StopCapability>(
        "~/stop_capability",
        std::bind(&CapabilitiesServer::stop_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // free capability
    free_capability_srv_ = create_service<capabilities2_msgs::srv::FreeCapability>(
        "~/free_capability",
        std::bind(&CapabilitiesServer::free_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // trigger capability
    trigger_capability_srv_ = create_service<capabilities2_msgs::srv::TriggerCapability>(
        "~/trigger_capability",
        std::bind(&CapabilitiesServer::trigger_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // use capability
    use_capability_srv_ = create_service<capabilities2_msgs::srv::UseCapability>(
        "~/use_capability",
        std::bind(&CapabilitiesServer::use_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // connect capabilities to each other
    connect_capability_srv_ = create_service<capabilities2_msgs::srv::ConnectCapability>(
        "~/connect_capability",
        std::bind(&CapabilitiesServer::connect_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // register capability
    register_capability_srv_ = create_service<capabilities2_msgs::srv::RegisterCapability>(
        "~/register_capability",
        std::bind(&CapabilitiesServer::register_capability_cb, this, std::placeholders::_1, std::placeholders::_2));

    // query capabilities
    get_interfaces_srv_ = create_service<capabilities2_msgs::srv::GetInterfaces>(
        "~/get_interfaces",
        std::bind(&CapabilitiesServer::get_interfaces_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_semantic_interfaces_srv_ = create_service<capabilities2_msgs::srv::GetSemanticInterfaces>(
        "~/get_semantic_interfaces",
        std::bind(&CapabilitiesServer::get_semantic_interfaces_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_providers_srv_ = create_service<capabilities2_msgs::srv::GetProviders>(
        "~/get_providers",
        std::bind(&CapabilitiesServer::get_providers_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_capability_spec_srv_ = create_service<capabilities2_msgs::srv::GetCapabilitySpec>(
        "~/get_capability_spec",
        std::bind(&CapabilitiesServer::get_capability_spec_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_capability_specs_srv_ = create_service<capabilities2_msgs::srv::GetCapabilitySpecs>(
        "~/get_capability_specs",
        std::bind(&CapabilitiesServer::get_capability_specs_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_event_snapshot_srv_ = create_service<capabilities2_msgs::srv::GetEventSnapshot>(
        "~/get_event_snapshot",
        std::bind(&CapabilitiesServer::get_event_snapshot_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_remappings_srv_ = create_service<capabilities2_msgs::srv::GetRemappings>(
        "~/get_remappings",
        std::bind(&CapabilitiesServer::get_remappings_cb, this, std::placeholders::_1, std::placeholders::_2));

    get_running_capabilities_srv_ = create_service<capabilities2_msgs::srv::GetRunningCapabilities>(
        "~/get_running_capabilities", std::bind(&CapabilitiesServer::get_running_capabilities_cb, this,
                                                std::placeholders::_1, std::placeholders::_2));

    get_runnable_specs_srv_ = create_service<capabilities2_msgs::srv::GetRunnableSpecs>(
        "~/get_runnable_specs",
        std::bind(&CapabilitiesServer::get_runnable_specs_cb, this, std::placeholders::_1, std::placeholders::_2));

    ready_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/ready", std::bind(&CapabilitiesServer::ready_cb, this, std::placeholders::_1, std::placeholders::_2));

    const auto interface_count = get_interfaces().size();
    const auto runnable_count = get_runnable_specs().size();

    ready_ = true;

    RCLCPP_INFO(get_logger(), "loaded %zu interfaces and %zu runnable capabilities", interface_count, runnable_count);

    // log ready
    RCLCPP_INFO(get_logger(), "capabilities server started");

    // fire/publish ready event
    event_->on_server_ready("capabilities server start up complete");
  }

  // service callbacks
  // establish bond
  void establish_bond_cb(const std::shared_ptr<capabilities2_msgs::srv::EstablishBond::Request> req,
                         std::shared_ptr<capabilities2_msgs::srv::EstablishBond::Response> res)
  {
    // req is empty

    // set bond id to response
    res->bond_id = establish_bond(shared_from_this());
  }

  // start capability
  void start_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::StartCapability::Request> req,
                           std::shared_ptr<capabilities2_msgs::srv::StartCapability::Response> res)
  {
    // log warning about using unsafe start service
    RCLCPP_WARN(get_logger(), "start_capability service is unsafe and intended for internal use only. "
                              "Use use_capability service with established bond instead.");

    // try starting capability
    // TODO: handle errors
    start_capability(shared_from_this(), req->capability, req->preferred_provider);

    // set response
    res->result = capabilities2_msgs::srv::StartCapability::Response::RESULT_SUCCESS;
  }

  // stop capability
  void stop_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::StopCapability::Request> req,
                          std::shared_ptr<capabilities2_msgs::srv::StopCapability::Response> res)
  {
    // log warning about using unsafe stop service
    RCLCPP_WARN(get_logger(), "stop_capability service is unsafe and intended for internal use only. "
                              "Use free_capability service with established bond instead.");

    // try stopping capability
    // TODO: handle errors
    stop_capability(req->capability);

    // set response
    res->successful = true;
  }

  // trigger capability
  // requires a bond to be established
  void trigger_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::TriggerCapability::Request> req,
                             std::shared_ptr<capabilities2_msgs::srv::TriggerCapability::Response> res)
  {
    // make sure capability is not empty
    if (req->capability.capability.empty())
    {
      RCLCPP_ERROR(get_logger(), "trigger_capability: capability is empty");
      res->error_message = "capability is empty";
      return;
    }

    // make sure bond id is provided
    if (req->bond_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "trigger_capability: bond_id is empty");
      res->error_message = "bond_id is empty";
      return;
    }

    // make sure instance id is provided
    if (req->capability.instance_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "trigger_capability: instance_id is empty");
      res->error_message = "instance_id is empty";
      return;
    }

    // try triggering capability
    // TODO: handle errors
    try
    {
      res->successful = trigger_capability(req->bond_id, req->capability.capability, req->capability.instance_id,
                                           capabilities2_events::EventParameters(req->capability));
      if (!res->successful)
        res->error_message = "trigger failed; see server log";
    }
    catch (const std::exception& e)
    {
      res->error_message = e.what();
    }
  }

  // free capability
  // requires bond to be established
  void free_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::FreeCapability::Request> req,
                          std::shared_ptr<capabilities2_msgs::srv::FreeCapability::Response> res)
  {
    // guard empty values
    if (req->capability.empty())
    {
      RCLCPP_ERROR(get_logger(), "free_capability: capability is empty");
      return;
    }

    if (req->bond_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "free_capability: bond_id is empty");
      return;
    }

    // free capability of this bond
    free_capability(req->capability, req->bond_id);

    // response is empty
  }

  // use capability
  // requires bond to be established
  void use_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::UseCapability::Request> req,
                         std::shared_ptr<capabilities2_msgs::srv::UseCapability::Response> res)
  {
    // guard empty values
    if (req->capability.empty())
    {
      RCLCPP_ERROR(get_logger(), "use_capability: capability is empty");
      res->error_message = "capability is empty";
      return;
    }

    if (req->preferred_provider.empty())
    {
      RCLCPP_ERROR(get_logger(), "use_capability: preferred_provider is empty");
      res->error_message = "preferred_provider is empty";
      return;
    }

    if (req->bond_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "use_capability: bond_id is empty");
      res->error_message = "bond_id is empty";
      return;
    }

    // use capability with this bond
    try
    {
      res->successful = use_capability(shared_from_this(), req->capability, req->preferred_provider, req->bond_id);
      if (!res->successful)
        res->error_message = "capability start or reuse failed; see server log";
    }
    catch (const std::exception& e)
    {
      res->error_message = e.what();
    }
  }

  // FIXME: repair this to use new event subsystem
  // connect capability
  // requires bond to be established
  void connect_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::ConnectCapability::Request> req,
                             std::shared_ptr<capabilities2_msgs::srv::ConnectCapability::Response> res)
  {
    // need to have a bond established
    if (req->bond_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "connect_capability: bond_id is empty");
      res->error_message = "bond_id is empty";
      return;
    }

    // need to have a instance id
    if (req->connection.source.instance_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "connect_capability: instance_id is empty");
      res->error_message = "instance_id is empty";
      return;
    }

    // need to have a target instance id
    if (req->connection.target.instance_id.empty())
    {
      RCLCPP_ERROR(get_logger(), "connect_capability: target_instance_id is empty");
      res->error_message = "target_instance_id is empty";
      return;
    }

    // api connect capability
    try
    {
      res->successful = connect_capability(req->bond_id, req->connection);
      if (!res->successful)
        res->error_message = "connection failed; see server log";
    }
    catch (const std::exception& e)
    {
      res->error_message = e.what();
    }
  }

  // register capability
  void register_capability_cb(const std::shared_ptr<capabilities2_msgs::srv::RegisterCapability::Request> req,
                              std::shared_ptr<capabilities2_msgs::srv::RegisterCapability::Response> res)
  {
    // guard empty values
    if (req->capability_spec.package.empty() || req->capability_spec.content.empty())
    {
      RCLCPP_ERROR(get_logger(), "register_capability: package or content is empty");
      return;
    }

    // register capability
    add_capability(req->capability_spec);

    // response is empty
  }

  // query capabilities
  // get interfaces
  void get_interfaces_cb(const std::shared_ptr<capabilities2_msgs::srv::GetInterfaces::Request> req,
                         std::shared_ptr<capabilities2_msgs::srv::GetInterfaces::Response> res)
  {
    // req is empty

    // set response
    // get all interfaces
    res->interfaces = get_interfaces();
  }

  // get semantic interfaces
  void get_semantic_interfaces_cb(const std::shared_ptr<capabilities2_msgs::srv::GetSemanticInterfaces::Request> req,
                                  std::shared_ptr<capabilities2_msgs::srv::GetSemanticInterfaces::Response> res)
  {
    // set response
    // get semantic interfaces for given interface
    res->semantic_interfaces = get_semantic_interfaces(req->interface);
  }

  // get providers
  void get_providers_cb(const std::shared_ptr<capabilities2_msgs::srv::GetProviders::Request> req,
                        std::shared_ptr<capabilities2_msgs::srv::GetProviders::Response> res)
  {
    // set response
    // get providers for given interface
    res->providers = get_providers(req->interface, req->include_semantic);
  }

  // get capability spec
  void get_capability_spec_cb(const std::shared_ptr<capabilities2_msgs::srv::GetCapabilitySpec::Request> req,
                              std::shared_ptr<capabilities2_msgs::srv::GetCapabilitySpec::Response> res)
  {
    // get capability spec for given capability resource
    capabilities2_msgs::msg::CapabilitySpec capability_spec = get_capability_spec(req->capability_spec);

    // if the spec is not empty set response
    if (capability_spec.content.empty())
    {
      RCLCPP_ERROR(get_logger(), "capability spec not found for resource: %s", req->capability_spec.c_str());

      // BUG: throw error causes service to crash, this is a ROS2 bug
      // std::runtime_error("capability spec not found for resource: " + req->capability_spec);
      return;
    }

    // set response
    res->capability_spec = capability_spec;
  }

  // get capability specs
  void get_capability_specs_cb(const std::shared_ptr<capabilities2_msgs::srv::GetCapabilitySpecs::Request> req,
                               std::shared_ptr<capabilities2_msgs::srv::GetCapabilitySpecs::Response> res)
  {
    // req is empty

    // set response
    // get capability specs for given capability resources
    res->capability_specs = get_capability_specs();
  }

  void get_remappings_cb(const std::shared_ptr<capabilities2_msgs::srv::GetRemappings::Request> req,
                         std::shared_ptr<capabilities2_msgs::srv::GetRemappings::Response> res)
  {
    // set response
    // get remappings for given capability
    get_remappings(req->spec, res);
  }

  void get_running_capabilities_cb(const std::shared_ptr<capabilities2_msgs::srv::GetRunningCapabilities::Request> req,
                                   std::shared_ptr<capabilities2_msgs::srv::GetRunningCapabilities::Response> res)
  {
    // req is empty

    // set response
    // get running capabilities
    res->running_capabilities = get_running_capabilities();
  }

  void get_runnable_specs_cb(const std::shared_ptr<capabilities2_msgs::srv::GetRunnableSpecs::Request> req,
                             std::shared_ptr<capabilities2_msgs::srv::GetRunnableSpecs::Response> res)
  {
    // req is empty

    // set response
    // get runnable specs
    auto specs = get_runnable_specs();

    for (const auto& [name, spec] : specs)
    {
      res->index_of_specs.push_back(name);
      res->runnable_specs.push_back(spec);
    }
  }

private:
  void load_capabilities(const std::string& package_path)
  {
    struct PendingCapabilitySpec
    {
      capabilities2_msgs::msg::CapabilitySpec spec;
      std::string spec_label;
      std::string missing_parent;
    };

    std::vector<PendingCapabilitySpec> pending_specs;

    auto process_capability_spec = [&](const capabilities2_msgs::msg::CapabilitySpec& capability_spec,
                                       const std::string& spec_label) {
      const auto result = try_add_capability(capability_spec);

      if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Added)
      {
        const char* label =
            capability_spec.type == capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_INTERFACE ? "interface" :
            capability_spec.type == capabilities2_msgs::msg::CapabilitySpec::SEMANTIC_CAPABILITY_INTERFACE ? "semantic "
                                                                                                             "interfac"
                                                                                                             "e" :
                                                                                                             "provider";
        RCLCPP_INFO(get_logger(), "%s added to db: %s", label, result.capability_name.c_str());
        return;
      }

      if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Exists)
      {
        RCLCPP_WARN(get_logger(), "capability already exists: %s", result.capability_name.c_str());
        return;
      }

      if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Deferred)
      {
        pending_specs.push_back({ capability_spec, spec_label, result.missing_parent });
        RCLCPP_WARN(get_logger(), "deferring capability until a future retry: %s because parent %s is missing",
                    spec_label.c_str(), result.missing_parent.c_str());
        return;
      }

      RCLCPP_ERROR(get_logger(), "failed to load spec file: %s", result.error_message.c_str());
    };

    auto retry_pending_capabilities = [&]() {
      while (!pending_specs.empty())
      {
        RCLCPP_INFO(get_logger(), "retrying %zu deferred capabilities", pending_specs.size());

        bool progress_made = false;
        std::vector<PendingCapabilitySpec> remaining_specs;

        for (const auto& pending_spec : pending_specs)
        {
          const auto result = try_add_capability(pending_spec.spec);

          if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Added)
          {
            progress_made = true;
            const char* label =
                pending_spec.spec.type == capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_INTERFACE ? "interface" :
                pending_spec.spec.type == capabilities2_msgs::msg::CapabilitySpec::SEMANTIC_CAPABILITY_INTERFACE ? "sem"
                                                                                                                   "ant"
                                                                                                                   "ic "
                                                                                                                   "int"
                                                                                                                   "erf"
                                                                                                                   "ac"
                                                                                                                   "e" :
                                                                                                                   "pro"
                                                                                                                   "vid"
                                                                                                                   "er";
            RCLCPP_INFO(get_logger(), "%s added to db from deferred queue: %s", label, result.capability_name.c_str());
            continue;
          }

          if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Exists)
          {
            progress_made = true;
            continue;
          }

          if (result.status == CapabilitiesAPI::AddCapabilityResult::Status::Deferred)
          {
            PendingCapabilitySpec deferred_spec = pending_spec;
            deferred_spec.missing_parent = result.missing_parent;
            remaining_specs.push_back(deferred_spec);
            continue;
          }

          RCLCPP_ERROR(get_logger(), "failed to load spec file: %s", result.error_message.c_str());
        }

        if (!progress_made)
        {
          for (const auto& unresolved_spec : remaining_specs)
          {
            RCLCPP_ERROR(get_logger(), "failed to load deferred capability %s: missing parent %s",
                         unresolved_spec.spec_label.c_str(), unresolved_spec.missing_parent.c_str());
          }
          break;
        }

        pending_specs = remaining_specs;
      }
    };

    auto load_capability_specs_from_exports = [&](const std::string& package, const std::string& spec_base_path,
                                                  tinyxml2::XMLElement* exports) {
      auto get_capability_specs = [&](const std::string& spec_type) {
        for (tinyxml2::XMLElement* spec = exports->FirstChildElement(spec_type.c_str()); spec != nullptr;
             spec = spec->NextSiblingElement(spec_type.c_str()))
        {
          std::string spec_path = spec->GetText();
          spec_path.erase(std::remove_if(spec_path.begin(), spec_path.end(), isspace), spec_path.end());
          if (spec_path[0] == '/')
          {
            spec_path = spec_path.substr(1);
          }

          capabilities2_msgs::msg::CapabilitySpec capability_spec;
          capability_spec.package = package;
          capability_spec.type = spec_type;

          try
          {
            load_spec_content(spec_base_path + "/" + spec_path, capability_spec);
            const std::string spec_label = package + "/" + spec_path;
            RCLCPP_INFO(get_logger(), "adding capability: %s", spec_label.c_str());
            process_capability_spec(capability_spec, spec_label);
          }
          catch (const std::runtime_error& e)
          {
            RCLCPP_ERROR(get_logger(), "failed to load spec file: %s", e.what());
          }
        }
      };

      get_capability_specs(capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_INTERFACE);
      get_capability_specs(capabilities2_msgs::msg::CapabilitySpec::SEMANTIC_CAPABILITY_INTERFACE);
      get_capability_specs(capabilities2_msgs::msg::CapabilitySpec::CAPABILITY_PROVIDER);
    };

    RCLCPP_DEBUG(get_logger(), "Loading capabilities from package path: %s", package_path.c_str());

    // check if path exists
    if (!std::filesystem::exists(package_path))
    {
      RCLCPP_ERROR(get_logger(), "package path does not exist: %s", package_path.c_str());
      return;
    }

    // find packages in path
    std::vector<std::string> packages_root, packages_install;

    for (const auto& entry : std::filesystem::directory_iterator(package_path))
    {
      if (entry.is_directory())
      {
        std::string name(entry.path().filename());

        if (std::filesystem::exists(package_path + "/" + name + "/package.xml"))
        {
          packages_root.push_back(name);
        }
        else if (std::filesystem::exists(package_path + "/" + name + "/share/" + name + "/package.xml"))
        {
          packages_install.push_back(name);
        }
      }
    }

    // load capabilities from packages in /opt/ros/*/share
    for (const auto& package : packages_root)
    {
      RCLCPP_DEBUG(get_logger(), "Loading capabilities from package: %s", package.c_str());

      // package.xml exports
      std::string package_xml = package_path + "/" + package + "/package.xml";

      // check if package.xml exists
      if (!std::filesystem::exists(package_xml))
      {
        RCLCPP_ERROR(get_logger(), "package.xml does not exist: %s", package_xml.c_str());
        continue;
      }

      // parse package.xml
      tinyxml2::XMLDocument doc;

      try
      {
        parse_package_xml(package_xml, doc);
      }
      catch (const std::runtime_error& e)
      {
        RCLCPP_ERROR(get_logger(), "failed to parse package.xml file: %s", e.what());
        continue;
      }

      // get exports
      tinyxml2::XMLElement* exports = doc.FirstChildElement("package")->FirstChildElement("export");

      if (exports == nullptr)
      {
        RCLCPP_ERROR(get_logger(), "No exports found in package.xml file: %s", package_xml.c_str());
        continue;
      }

      load_capability_specs_from_exports(package, package_path + "/" + package, exports);
    }

    // load capabilities from packages in workspace install folder
    for (const auto& package : packages_install)
    {
      RCLCPP_DEBUG(get_logger(), "Loading capabilities from package: %s", package.c_str());

      // package.xml exports
      std::string package_xml = package_path + "/" + package + "/share/" + package + "/package.xml";

      // check if package.xml exists
      if (!std::filesystem::exists(package_xml))
      {
        RCLCPP_ERROR(get_logger(), "package.xml does not exist: %s", package_xml.c_str());
        continue;
      }

      // parse package.xml
      tinyxml2::XMLDocument doc;

      try
      {
        parse_package_xml(package_xml, doc);
      }
      catch (const std::runtime_error& e)
      {
        RCLCPP_ERROR(get_logger(), "failed to parse package.xml file: %s", e.what());
        continue;
      }

      // get exports
      tinyxml2::XMLElement* exports = doc.FirstChildElement("package")->FirstChildElement("export");

      if (exports == nullptr)
      {
        RCLCPP_ERROR(get_logger(), "No exports found in package.xml file: %s", package_xml.c_str());
        continue;
      }

      load_capability_specs_from_exports(package, package_path + "/" + package + "/share/" + package, exports);
    }

    retry_pending_capabilities();
  }

  /**
   * @brief parse package.xml file
   *
   * @param package_xml
   * @param doc
   */
  void parse_package_xml(const std::string& package_xml, tinyxml2::XMLDocument& doc)
  {
    // read package.xml
    std::ifstream package_xml_file(package_xml, std::ifstream::in);

    if (!package_xml_file.is_open())
    {
      throw std::runtime_error("unable to open package.xml file: " + package_xml);
    }

    // read package.xml file into string
    std::string package_xml_string{ std::istreambuf_iterator<char>(package_xml_file),
                                    std::istreambuf_iterator<char>() };
    package_xml_file.close();

    // parse package.xml to xml doc
    if (doc.Parse(package_xml_string.c_str()) != tinyxml2::XML_SUCCESS)
    {
      throw std::runtime_error("failed to parse package.xml file: " + package_xml);
    }
  }

  /**
   * @brief load capability spec content from a file
   *
   * @param spec_file
   * @param capability_spec
   */
  void load_spec_content(const std::string& spec_file, capabilities2_msgs::msg::CapabilitySpec& capability_spec)
  {
    // read spec file
    std::ifstream spec_file_file(spec_file, std::ifstream::in);

    // file failed guard
    if (!spec_file_file.is_open())
    {
      throw std::runtime_error("unable to open capability spec file: " + spec_file);
    }

    // load content into msg
    std::string content{ std::istreambuf_iterator<char>(spec_file_file), std::istreambuf_iterator<char>() };
    capability_spec.content = content;

    spec_file_file.close();
  }

  void ready_cb(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    (void)req;
    res->success = ready_;
    res->message = ready_ ? "capabilities server startup complete" : "capabilities server still loading";
  }

  void get_event_snapshot_cb(const std::shared_ptr<capabilities2_msgs::srv::GetEventSnapshot::Request> req,
                             std::shared_ptr<capabilities2_msgs::srv::GetEventSnapshot::Response> res)
  {
    if (!published_event_)
    {
      res->header.stamp = now();
      res->oldest_sequence = 0;
      res->latest_sequence = 0;
      res->max_events = 0;
      res->truncated = false;
      res->events.clear();
      return;
    }

    const auto snapshot = published_event_->get_event_snapshot(req->after_sequence, req->max_events);
    res->header.stamp = snapshot.stamp;
    res->oldest_sequence = snapshot.oldest_sequence;
    res->latest_sequence = snapshot.latest_sequence;
    res->max_events = snapshot.max_events;
    res->truncated = snapshot.truncated;
    res->events = snapshot.events;
  }

private:
  // loop hz
  double loop_hz_;

  // publishers
  // event publisher
  rclcpp::Publisher<capabilities2_msgs::msg::CapabilityEventStamped>::SharedPtr event_pub_;
  std::shared_ptr<capabilities2_events::PublishedEvent> published_event_;

  // services
  // establish bond
  rclcpp::Service<capabilities2_msgs::srv::EstablishBond>::SharedPtr establish_bond_srv_;
  // start capability
  rclcpp::Service<capabilities2_msgs::srv::StartCapability>::SharedPtr start_capability_srv_;
  // stop capability
  rclcpp::Service<capabilities2_msgs::srv::StopCapability>::SharedPtr stop_capability_srv_;
  // free capability
  rclcpp::Service<capabilities2_msgs::srv::FreeCapability>::SharedPtr free_capability_srv_;
  // connect capability
  rclcpp::Service<capabilities2_msgs::srv::ConnectCapability>::SharedPtr connect_capability_srv_;
  // trigger capability
  rclcpp::Service<capabilities2_msgs::srv::TriggerCapability>::SharedPtr trigger_capability_srv_;
  // use capability
  rclcpp::Service<capabilities2_msgs::srv::UseCapability>::SharedPtr use_capability_srv_;
  // register capability
  rclcpp::Service<capabilities2_msgs::srv::RegisterCapability>::SharedPtr register_capability_srv_;
  // query capabilities
  rclcpp::Service<capabilities2_msgs::srv::GetInterfaces>::SharedPtr get_interfaces_srv_;
  // get semantic interfaces
  rclcpp::Service<capabilities2_msgs::srv::GetSemanticInterfaces>::SharedPtr get_semantic_interfaces_srv_;
  // get providers
  rclcpp::Service<capabilities2_msgs::srv::GetProviders>::SharedPtr get_providers_srv_;
  // get capability spec
  rclcpp::Service<capabilities2_msgs::srv::GetCapabilitySpec>::SharedPtr get_capability_spec_srv_;
  // get capability specs
  rclcpp::Service<capabilities2_msgs::srv::GetCapabilitySpecs>::SharedPtr get_capability_specs_srv_;
  // get event snapshot
  rclcpp::Service<capabilities2_msgs::srv::GetEventSnapshot>::SharedPtr get_event_snapshot_srv_;
  // get remappings
  rclcpp::Service<capabilities2_msgs::srv::GetRemappings>::SharedPtr get_remappings_srv_;
  // get running capabilities
  rclcpp::Service<capabilities2_msgs::srv::GetRunningCapabilities>::SharedPtr get_running_capabilities_srv_;
  // get runnable specs
  rclcpp::Service<capabilities2_msgs::srv::GetRunnableSpecs>::SharedPtr get_runnable_specs_srv_;
  // ready
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_srv_;
  bool ready_ = false;
};

}  // namespace capabilities2_server
