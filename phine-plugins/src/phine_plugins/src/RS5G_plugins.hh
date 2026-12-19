/* Copyright 2025 phine.tech GmbH

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

  http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.*/

#ifndef RS5G_PLUGINS_HH_
#define RS5G_PLUGINS_HH_

// The only required include in the header is this one.
// All others will depend on what your plugin does.
#include <cstdlib>
#include <fstream>
#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <ignition/math/Vector3.hh>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <regex>
#include <sdf/sdf.hh>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

/**
 * @namespace phine_plugins
 * @brief Contains plugins for the RoboSim5G simulation environment.
 *
 * This namespace encapsulates all plugin classes and related functionality
 * for extending and interacting with the RoboSim5G simulation, particularly
 * for 5G network simulation components.
 */
namespace phine_plugins {
// The plugin class inherits from the System class, which provides the
// functionality to load the plugin and interact with the simulation.
// The ISystemConfigure and ISystemPostUpdate interfaces are used to
// configure the plugin and update the simulation, respectively.
class gNB_plugin : public gz::sim::System,
		   public gz::sim::ISystemConfigure,
		   public gz::sim::ISystemPostUpdate {
    /// \brief Constructor
  public:
    gNB_plugin();

    /// \brief Destructor
  public:
    ~gNB_plugin();

    /// \brief Configure the plugin
  public:
    void Configure(const gz::sim::Entity &_entity,
		   const std::shared_ptr<const sdf::Element> &_sdf,
		   gz::sim::EntityComponentManager &_ecm,
		   gz::sim::EventManager & /*_eventMgr*/) override;

    /// \brief Update the plugin at each gazebo iteration
  public:
    void PostUpdate(const gz::sim::UpdateInfo &_info,
		    const gz::sim::EntityComponentManager &_ecm) override;

  private:
    /// \brief Writes the per-gNB configuration and starts (or only creates)
    /// the gNB container. Common to all supported core networks.
    void configureGnb(const std::string &project_path);
    // \brief ROS node
  private:
    rclcpp::Node::SharedPtr node;

  private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;

    // \brief plugin parameters
  public:
    std::string model_name;
    std::string linkName;
    std::string netName;
    std::string ip_gnb;
    std::string ip_amf;
    bool debug_logs{false};
    std::string mnc;
    std::string mcc;
    std::string cn_type;
    // free5gc-specific parameters
    std::string ip_gnb_n3;
    std::string n3_net_name;
    // optional parameters (empty string = not set, template/default is used)
    std::string pci;
    std::string nr_cellid;
    std::string ssb_bitmap;
    std::string gnb_id;
    std::string rfsim_server_ip;
    std::string telnet_port;
    std::string config_template;
    bool autostart{true};
    // image / command line of the container (empty = defaults of the compose
    // file)
    std::string gnb_image;
    std::string gnb_extra_args;
    // positioning (UL-TDoA, NRPPa): this gNB is one TRP of the LMF's TRP set.
    // Setting trp_id turns it on.
    std::string trp_id;
    // Optional host port published for this gNB (default 2020+N for gNB<N>)
    std::string host_port;
    std::string trp_offset; ///< "x y z" in metres, added to the model's world
			    ///< pose to get the TRP position
    bool serving_gnb{false};
    gz::math::Vector3d world_pos; ///< world position of the model
    gz::sim::Model model{gz::sim::kNullEntity};
    gz::sim::Entity linkEntity{gz::sim::kNullEntity};
};

// The UE_plugin class provides functionality for simulating a User Equipment
// (UE) in the RoboSim5G environment. It inherits from the System class and
// implements the ISystemConfigure interface to allow configuration during
// simulation startup.
class UE_plugin : public gz::sim::System, public gz::sim::ISystemConfigure {
  public:
    UE_plugin();

    ~UE_plugin();

    // Configure the plugin with simulation entities and parameters
    void Configure(const gz::sim::Entity &_entity,
		   const std::shared_ptr<const sdf::Element> &_sdf,
		   gz::sim::EntityComponentManager &_ecm,
		   gz::sim::EventManager & /*_eventMgr*/) override;

  private:
    /// \brief Common implementation for all supported core networks.
    void configureUe(const std::string &project_path);

  public:
    std::string robot_container_name;
    std::string robot_id;
    std::string ip_robotUE;
    std::string netName;
    std::string subnet_5G;
    std::string imsi;
    std::string key;
    std::string opc;
    std::string dnn;
    std::string nssai_sst;
    std::string nssai_sd;
    std::string ip_gNB;
    std::string robot_project_path;
    std::string ros_gz_bridge_name;
    std::string robot_project_name;
    std::string execute_robot_launch_file;
    std::string robot_launch_file_name;
    std::string robot_package_name;
    std::string ros_discovery_server;
    std::string cn_type;
    // optional parameters
    std::string carrier_freq_hz; ///< empty = default of the core network type
    std::string config_template;
    bool rfsim_server_mode{false}; ///< UE is the rfsim server (N2 handover)
    bool skip_image_build{false};
    std::string
	robot_image; ///< image of the UE/robot container, empty = "ue_amr"
    std::string ue_extra_args; ///< extra nr-uesoftmodem command line options
    bool debug_logs{false};
};
} // namespace phine_plugins

#endif // RS5G_PLUGINS_HH_
