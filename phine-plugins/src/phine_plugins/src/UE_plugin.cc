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

// Include plugin header and auxiliary functions
#include "RS5G_plugins.hh"
#include "aux_functions.hh"
#include <gz/plugin/RegisterMore.hh>

using namespace phine_plugins;

// Register the plugin with Ignition Gazebo
IGNITION_ADD_PLUGIN(phine_plugins::UE_plugin, gz::sim::System,
		    phine_plugins::UE_plugin::ISystemConfigure)

// Constructor: logs when the plugin is created
UE_plugin::UE_plugin() {
    RoboSimLogger::Log(LogLevel::INFO, "UE_plugin constructor called\n");
}

// Destructor: logs when the plugin is destroyed
UE_plugin::~UE_plugin() {
    RoboSimLogger::Log(LogLevel::INFO, "UE_plugin destructor called\n");
}

// Configure function: called when the plugin is loaded and configured
/**
 * @brief Configures the UE_plugin instance using parameters from the SDF and
 * environment.
 *
 * This method performs the following steps:
 * - Clones the SDF element to safely parse plugin parameters.
 * - Retrieves all required configuration parameters from the SDF; aborts if any
 * are missing.
 * - Parses the debug flag and the optional parameters (cn_type,
 * carrier_freq_hz, rfsim_server_mode, skip_image_build, config_template).
 * - Obtains the PROJECT_PATH environment variable; aborts if not set.
 * - Updates DDS XML interface whitelist addresses and builds the Docker image
 * for the UE robot (unless skip_image_build is set and the image exists).
 * - Writes a UE specific copy of the configuration template with the new
 * values for IMSI, key, OPC, DNN, NSSAI SST and NSSAI SD (the tracked template
 * is never modified).
 * - Composes and runs the Docker container for the UE robot; all parameters
 * are passed to docker compose through environment variables.
 *
 * @param[in] _entity The simulation entity associated with this plugin.
 * @param[in] _sdf Shared pointer to the SDF element containing plugin
 * configuration.
 * @param[in,out] _ecm EntityComponentManager for managing simulation entities
 * and components.
 * @param[in] _eventMgr EventManager for simulation events (unused).
 *
 * @note If any required parameter is missing or PROJECT_PATH is not set, the
 * method aborts early.
 */
void UE_plugin::Configure(const gz::sim::Entity &_entity,
			  const std::shared_ptr<const sdf::Element> &_sdf,
			  gz::sim::EntityComponentManager &_ecm,
			  gz::sim::EventManager & /*_eventMgr*/) {
    RoboSimLogger::Log(LogLevel::INFO, "UE_plugin::Configure called\n");

    // Clone the SDF to parse plugin parameters
    auto sdfClone = _sdf->Clone();

    // Get the CN type from SDF (defaults to "oai" for backward compatibility)
    GetOptionalParamFromSDF(sdfClone, "cn_type", this->cn_type, "oai");

    // Retrieve all required parameters from SDF, abort if any are missing
    if (!GetParamFromSDF(sdfClone, "robot_container_name",
			 this->robot_container_name))
	return;
    if (!GetParamFromSDF(sdfClone, "robot_id", this->robot_id))
	return;
    if (!GetParamFromSDF(sdfClone, "net_name", this->netName))
	return;
    if (!GetParamFromSDF(sdfClone, "ip_robotUE", this->ip_robotUE))
	return;
    if (!GetParamFromSDF(sdfClone, "subnet_5G", this->subnet_5G))
	return;
    if (!GetParamFromSDF(sdfClone, "imsi", this->imsi))
	return;
    if (!GetParamFromSDF(sdfClone, "key", this->key))
	return;
    if (!GetParamFromSDF(sdfClone, "opc", this->opc))
	return;
    if (!GetParamFromSDF(sdfClone, "dnn", this->dnn))
	return;
    if (!GetParamFromSDF(sdfClone, "nssai_sst", this->nssai_sst))
	return;
    GetOptionalParamFromSDF(sdfClone, "nssai_sd", this->nssai_sd, "no");
    if (!GetParamFromSDF(sdfClone, "robot_project_path",
			 this->robot_project_path))
	return;
    if (!GetParamFromSDF(sdfClone, "ip_gnb", this->ip_gNB))
	return;
    if (!GetParamFromSDF(sdfClone, "robot_project_name",
			 this->robot_project_name))
	return;
    if (!GetParamFromSDF(sdfClone, "ros_gz_bridge_name",
			 this->ros_gz_bridge_name))
	return;
    if (!GetParamFromSDF(sdfClone, "robot_launch_file_name",
			 this->robot_launch_file_name))
	return;
    if (!GetParamFromSDF(sdfClone, "robot_package_name",
			 this->robot_package_name))
	return;
    if (!GetParamFromSDF(sdfClone, "execute_robot_launch_file",
			 this->execute_robot_launch_file))
	return;
    if (!GetParamFromSDF(sdfClone, "ros_discovery_server",
			 this->ros_discovery_server))
	return;

    // Get the debug flag from the SDF and convert to bool
    std::string temp_debug;
    if (!GetParamFromSDF(sdfClone, "debug", temp_debug)) {
	return;
    }
    if (!try_string_to_bool(temp_debug, this->debug_logs)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for debug: " + temp_debug);
	return;
    }

    // Optional parameters
    GetOptionalParamIfPresent(sdfClone, "carrier_freq_hz",
			      this->carrier_freq_hz);
    GetOptionalParamIfPresent(sdfClone, "config_template",
			      this->config_template);
    GetOptionalParamIfPresent(sdfClone, "robot_image", this->robot_image);
    GetOptionalParamIfPresent(sdfClone, "ue_extra_args", this->ue_extra_args);
    if (!is_safe_image_name(this->robot_image) ||
	!is_safe_args(this->ue_extra_args)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid robot_image or ue_extra_args");
	return;
    }
    std::string temp_flag;
    if (GetOptionalParamIfPresent(sdfClone, "rfsim_server_mode", temp_flag) &&
	!try_string_to_bool(temp_flag, this->rfsim_server_mode)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for rfsim_server_mode: " +
			       temp_flag);
	return;
    }
    temp_flag.clear();
    if (GetOptionalParamIfPresent(sdfClone, "skip_image_build", temp_flag) &&
	!try_string_to_bool(temp_flag, this->skip_image_build)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for skip_image_build: " +
			       temp_flag);
	return;
    }
    if (!this->carrier_freq_hz.empty() &&
	!is_decimal_string(this->carrier_freq_hz)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid carrier_freq_hz: " + this->carrier_freq_hz);
	return;
    }

    // Get PROJECT_PATH environment variable
    const char *project_path = std::getenv("PROJECT_PATH");
    if (project_path == nullptr) {
	RoboSimLogger::Log(
	    LogLevel::ERR,
	    "Error: PROJECT_PATH environment variable is not set.");
	return;
    }

    if (this->cn_type != "oai" && this->cn_type != "free5gc" &&
	this->cn_type != "open5gs") {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Unknown cn_type: " + this->cn_type +
			       ". Supported values: oai, free5gc, open5gs");
	return;
    }
    configureUe(project_path);
}

void UE_plugin::configureUe(const std::string &project_path) {
    const std::string oai_dir = project_path + "/oai";
    const std::string conf_dir = oai_dir + "/conf";
    const std::string dds_xml = project_path + "/images/ue_amr/dds.xml";
    const std::string image_dir = project_path + "/images/ue_amr";

    // DL carrier of the cell(s): must match the SSB of the gNB template
    // (oai: SSB 641280 = 3619.2 MHz, free5gc/open5gs: SSB 621312 = 3319.68 MHz)
    const std::string carrier =
	!this->carrier_freq_hz.empty()
	    ? this->carrier_freq_hz
	    : (this->cn_type == "oai" ? "3619200000" : "3319680000");

    // Build the UE image unless the caller pre-built it
    const std::string robot_image =
	this->robot_image.empty() ? "ue_amr" : this->robot_image;
    bool build_image = true;
    if (this->skip_image_build || !this->robot_image.empty()) {
	if (run_command({"docker", "image", "inspect", robot_image}, {},
			true) == 0) {
	    RoboSimLogger::Log(LogLevel::INFO,
			       "Image " + robot_image +
				   " exists, skipping its build");
	    build_image = false;
	} else {
	    RoboSimLogger::Log(LogLevel::WARN,
			       "skip_image_build is set but image " +
				   robot_image +
				   " does not exist, building ue_amr");
	}
    }
    if (build_image) {
	// Replace interface whitelist addresses in DDS XML
	replace_interface_whitelist_addresses(this->subnet_5G, dds_xml,
					      this->debug_logs);
	// the SDF usually gives the path as ${PROJECT_PATH}/<project>
	const std::string robot_src = expand_env_vars(this->robot_project_path);
	if (run_command({"cp", "-r", robot_src, image_dir}) != 0) {
	    RoboSimLogger::Log(LogLevel::ERR, "Could not copy " + robot_src +
						  " to " + image_dir +
						  ", not building ue_amr");
	} else if (run_command(
		       {"docker", "build", "--build-arg",
			"ROBOT_PROJECT_NAME=" + this->robot_project_name,
			"--build-arg",
			"ROS_DISCOVERY_SERVER=" + this->ros_discovery_server,
			"-t", "ue_amr", image_dir}) != 0) {
	    RoboSimLogger::Log(LogLevel::ERR, "docker build of ue_amr failed");
	}
    }

    // Per-UE runtime copy of the configuration (the tracked template stays
    // pristine, so no state leaks between runs)
    const std::string tmpl = resolve_template(
	conf_dir, "UE_config", this->cn_type, this->config_template);
    if (tmpl.empty()) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "No UE configuration template found in " + conf_dir);
	return;
    }
    const std::string runtime_rel =
	"runtime/UE_config." + sanitize_name(this->robot_id, true) + ".yaml";
    UeConfigParams ue;
    ue.imsi = this->imsi;
    ue.key = this->key;
    ue.opc = this->opc;
    ue.dnn = this->dnn;
    ue.nssai_sst = this->nssai_sst;
    ue.nssai_sd = this->nssai_sd;
    if (!generate_ue_config(tmpl, conf_dir + "/" + runtime_rel, ue,
			    this->debug_logs)) {
	RoboSimLogger::Log(LogLevel::ERR, "Could not write UE configuration");
	return;
    }

    // The compose file tests for the literal "true"; depending on the sdformat
    // version a boolean-looking SDF value reads back as "1"/"0".
    std::string exec_launch = this->execute_robot_launch_file;
    bool exec_launch_flag = false;
    if (try_string_to_bool(exec_launch, exec_launch_flag)) {
	exec_launch = exec_launch_flag ? "true" : "false";
    }

    // Compose and run Docker container for UE robot
    const std::string id = this->robot_id;
    std::map<std::string, std::string> env = {
	{"NAME_ROBOT_" + id, this->robot_container_name},
	{"IP_GNB", this->ip_gNB},
	{"IP_ROBOT_" + id, this->ip_robotUE},
	{"ROBOT_PACKAGE_NAME_" + id, this->robot_package_name},
	{"ROS_GZ_BRIDGE_NAME_" + id, this->ros_gz_bridge_name},
	{"ROBOT_LAUNCH_FILE_NAME_" + id, this->robot_launch_file_name},
	{"EXECUTE_ROBOT_LAUNCH_FILE_" + id, exec_launch},
	{"ROS_DISCOVERY_SERVER", this->ros_discovery_server},
	{"UE_CARRIER_FREQ", carrier},
	{"UE_RFSIM_MODE", this->rfsim_server_mode ? "server" : "client"},
	{"UE_CONFIG_FILE", runtime_rel},
	{"ROBOT_IMAGE", robot_image},
	{"UE_EXTRA_ARGS", this->ue_extra_args}};
    const int rc = run_command({"docker", "compose", "-f",
				oai_dir + "/docker-compose-ue.yml", "up",
				"robot_" + id, "-d"},
			       env);
    if (rc != 0) {
	RoboSimLogger::Log(
	    LogLevel::ERR,
	    "docker compose for the UE failed with exit status " +
		std::to_string(rc));
    }
}
