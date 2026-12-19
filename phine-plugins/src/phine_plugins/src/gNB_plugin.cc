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

// including header file for the plugin and auxiliary functions
#include "RS5G_plugins.hh"
#include "aux_functions.hh"
// This is required to register the plugin. Make sure the interfaces match
// what's in the header.
IGNITION_ADD_PLUGIN(phine_plugins::gNB_plugin, gz::sim::System,
		    phine_plugins::gNB_plugin::ISystemConfigure,
		    phine_plugins::gNB_plugin::ISystemPostUpdate)

using namespace phine_plugins;

gNB_plugin::gNB_plugin() {
    RoboSimLogger::Log(LogLevel::INFO, "gNB_plugin constructor called\n");
}

gNB_plugin::~gNB_plugin() {
    // Shutdown ROS node and publisher
    if (this->node) {
	this->publisher.reset();
	this->node.reset();
	rclcpp::shutdown();
    }
}

/**
 * @brief Configures the gNB_plugin with parameters from the simulation and SDF.
 *
 * This method initializes the plugin by:
 * - Validating the attached model entity.
 * - Initializing the ROS node and publisher for pose messages.
 * - Parsing the required SDF parameters (link name, network name, IP
 * addresses, MCC, MNC, debug flag) and the optional ones (see below).
 * - Fetching the PROJECT_PATH environment variable to locate configuration
 * files.
 * - Writing a gNB specific copy of the configuration template (the tracked
 * templates are never modified) and starting the gNB container through its own
 * docker compose project, parametrised with environment variables only.
 *
 * Optional SDF parameters: cn_type, pci, nr_cellid, ssb_bitmap, gnb_id,
 * rfsim_server_ip, telnet_port, autostart, config_template.
 *
 * @param[in] _entity The simulation entity to which the plugin is attached.
 * @param[in] _sdf Shared pointer to the SDF element containing plugin
 * parameters.
 * @param[in,out] _ecm The EntityComponentManager for accessing and modifying
 * simulation entities.
 * @param[in,out] _eventMgr The EventManager (unused).
 *
 * @note The method logs errors and returns early if required parameters are
 * missing or if initialization fails.
 * @note The method writes files on disk and launches system commands; use
 * with appropriate permissions.
 */
void gNB_plugin::Configure(const gz::sim::Entity &_entity,
			   const std::shared_ptr<const sdf::Element> &_sdf,
			   gz::sim::EntityComponentManager &_ecm,
			   gz::sim::EventManager & /*_eventMgr*/) {
    RoboSimLogger::Log(LogLevel::INFO, "gNB_plugin::Configure called\n");

    this->model = gz::sim::Model(_entity);

    // Check if the plugin is attached to a model entity
    if (!this->model.Valid(_ecm)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "gNB_plugin plugin should be attached to a model "
			   "entity. Failed to initialize.\n");
	return;
    }

    // Get the model's name (this should be "gNB{i}" with i the number of the
    // gNB as in the SDF definition)
    this->model_name = model.Name(_ecm);
    // Initialize the ROS node and publisher
    if (!rclcpp::ok()) {
	rclcpp::init(0, nullptr);
    }

    this->node = rclcpp::Node::make_shared(this->model_name + "_node");

    // Create a publisher for the String message
    this->publisher = this->node->create_publisher<std_msgs::msg::String>(
	"pose_of_" + this->model_name, 10);

    // Clone the SDF to parse the plugin parameters
    auto sdfClone = _sdf->Clone();

    // Get the CN type from SDF (defaults to "oai" for backward compatibility)
    GetOptionalParamFromSDF(sdfClone, "cn_type", this->cn_type, "oai");

    // Get the link name from the SDF
    if (!GetParamFromSDF(sdfClone, "link_name", this->linkName))
	return;
    //  Get the network name from the SDF
    if (!GetParamFromSDF(sdfClone, "net_name", this->netName))
	return;
    // Get the IP addresses of the AMF from the SDF
    if (!GetParamFromSDF(sdfClone, "IP_AMF", this->ip_amf))
	return;
    // Get the IP addresses of the gNB from the SDF
    if (!GetParamFromSDF(sdfClone, "IP_GNB", this->ip_gnb))
	return;
    // Get the mobile country code from the SDF
    if (!GetParamFromSDF(sdfClone, "mobile_country_code", this->mcc))
	return;
    // Get the mobile network code from the SDF
    if (!GetParamFromSDF(sdfClone, "mobile_network_code", this->mnc))
	return;
    // Get the debug flag from the SDF
    std::string temp_debug;
    if (!GetParamFromSDF(sdfClone, "debug", temp_debug)) {
	return;
    }
    if (!try_string_to_bool(temp_debug, this->debug_logs)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for debug: " + temp_debug);
	return;
    }

    // Parse free5gc-specific parameters when needed
    if (this->cn_type == "free5gc") {
	if (!GetParamFromSDF(sdfClone, "IP_GNB_N3", this->ip_gnb_n3))
	    return;
	if (!GetParamFromSDF(sdfClone, "n3_net_name", this->n3_net_name))
	    return;
    }

    // Optional parameters (needed e.g. for the N2 handover demo with two gNBs)
    GetOptionalParamIfPresent(sdfClone, "pci", this->pci);
    GetOptionalParamIfPresent(sdfClone, "nr_cellid", this->nr_cellid);
    GetOptionalParamIfPresent(sdfClone, "ssb_bitmap", this->ssb_bitmap);
    GetOptionalParamIfPresent(sdfClone, "gnb_id", this->gnb_id);
    GetOptionalParamIfPresent(sdfClone, "rfsim_server_ip",
			      this->rfsim_server_ip);
    GetOptionalParamIfPresent(sdfClone, "telnet_port", this->telnet_port);
    GetOptionalParamIfPresent(sdfClone, "config_template",
			      this->config_template);
    GetOptionalParamIfPresent(sdfClone, "gnb_image", this->gnb_image);
    GetOptionalParamIfPresent(sdfClone, "gnb_extra_args", this->gnb_extra_args);
    GetOptionalParamIfPresent(sdfClone, "trp_id", this->trp_id);
    GetOptionalParamIfPresent(sdfClone, "host_port", this->host_port);
    GetOptionalParamIfPresent(sdfClone, "trp_offset", this->trp_offset);
    std::string temp_serving;
    if (GetOptionalParamIfPresent(sdfClone, "serving_gnb", temp_serving) &&
	!try_string_to_bool(temp_serving, this->serving_gnb)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for serving_gnb: " + temp_serving);
	return;
    }
    // the TRP position is the pose of the model in the world (+ trp_offset)
    this->world_pos = gz::sim::worldPose(_entity, _ecm).Pos();
    std::string temp_autostart;
    if (GetOptionalParamIfPresent(sdfClone, "autostart", temp_autostart) &&
	!try_string_to_bool(temp_autostart, this->autostart)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Invalid boolean for autostart: " + temp_autostart);
	return;
    }

    // These values end up in config files / a shell command line: validate
    if ((!this->pci.empty() && !is_decimal_string(this->pci)) ||
	(!this->nr_cellid.empty() && !is_decimal_string(this->nr_cellid)) ||
	(!this->ssb_bitmap.empty() && !is_number_string(this->ssb_bitmap)) ||
	(!this->gnb_id.empty() && !is_number_string(this->gnb_id)) ||
	(!this->telnet_port.empty() && !is_decimal_string(this->telnet_port)) ||
	(!this->trp_id.empty() && !is_decimal_string(this->trp_id)) ||
	(!this->host_port.empty() && !is_decimal_string(this->host_port)) ||
	!is_safe_image_name(this->gnb_image) ||
	!is_safe_args(this->gnb_extra_args) ||
	(!this->rfsim_server_ip.empty() &&
	 !is_valid_ipv4(this->rfsim_server_ip)) ||
	!is_valid_ipv4(this->ip_gnb)) {
	RoboSimLogger::Log(
	    LogLevel::ERR,
	    "Invalid value in optional gNB parameters (pci, nr_cellid, "
	    "ssb_bitmap, gnb_id, telnet_port, rfsim_server_ip) or IP_GNB. "
	    "Failed to initialize.");
	return;
    }

    // get the value of the PROJECT_PATH environment variable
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
    configureGnb(project_path);
}

void gNB_plugin::configureGnb(const std::string &project_path) {
    const std::string oai_dir = project_path + "/oai";
    const std::string conf_dir = oai_dir + "/conf";
    const std::string compose_file = oai_dir + "/docker-compose-gNB.yml";
    const std::string compose_n3_file =
	oai_dir + "/docker-compose-gNB.free5gc.yml";

    // Per-gNB runtime copy of the configuration. The tracked template is only
    // read, so the git tree stays clean and two gNBs never share a file.
    const std::string tmpl = resolve_template(
	conf_dir, "gNB_config", this->cn_type, this->config_template);
    if (tmpl.empty()) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "No gNB configuration template found in " +
			       conf_dir + " (config_template='" +
			       this->config_template + "', cn_type='" +
			       this->cn_type + "')");
	return;
    }
    const std::string runtime_rel =
	"runtime/gNB_config." + sanitize_name(this->model_name, true) + ".yaml";
    const std::string runtime_cfg = conf_dir + "/" + runtime_rel;

    const bool free5gc = (this->cn_type == "free5gc");
    GnbConfigParams cfg;
    cfg.model_name = this->model_name;
    cfg.gnb_id = this->gnb_id;
    cfg.ip_gnb = this->ip_gnb;
    // free5gc: the user plane (N3) uses a dedicated network
    cfg.ngu_ip = free5gc ? this->ip_gnb_n3 : this->ip_gnb;
    cfg.ip_amf = this->ip_amf;
    cfg.mcc = this->mcc;
    cfg.mnc = this->mnc;
    cfg.pci = this->pci;
    cfg.nr_cellid = this->nr_cellid;
    cfg.ssb_bitmap = this->ssb_bitmap;
    cfg.rfsim_server_ip = this->rfsim_server_ip;
    if (!this->trp_id.empty()) {
	// TRP position = world pose of the model + trp_offset, in millimetres
	double off[3] = {0, 0, 0};
	if (!this->trp_offset.empty()) {
	    std::istringstream is(this->trp_offset);
	    if (!(is >> off[0] >> off[1] >> off[2])) {
		RoboSimLogger::Log(LogLevel::ERR,
				   "Invalid trp_offset '" + this->trp_offset +
				       "', expected \"x y z\" in metres");
		return;
	    }
	}
	const auto mm = [](double v) {
	    return std::to_string(static_cast<long>(std::lround(v * 1000.0)));
	};
	cfg.trp_id = this->trp_id;
	cfg.trp_x_mm = mm(this->world_pos.X() + off[0]);
	cfg.trp_y_mm = mm(this->world_pos.Y() + off[1]);
	cfg.trp_z_mm = mm(this->world_pos.Z() + off[2]);
	cfg.serving_gnb = this->serving_gnb;
	RoboSimLogger::Log(
	    LogLevel::INFO,
	    "TRP " + cfg.trp_id + " at (" + cfg.trp_x_mm + ", " + cfg.trp_y_mm +
		", " + cfg.trp_z_mm +
		") mm, serving gNB: " + (cfg.serving_gnb ? "yes" : "no"));
    }
    RoboSimLogger::Log(LogLevel::INFO, "Using gNB template " + tmpl);
    if (!generate_gnb_config(tmpl, runtime_cfg, cfg, this->debug_logs)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Could not write gNB configuration " + runtime_cfg);
	return;
    }

    // Everything instance specific is passed to docker compose through
    // environment variables (the compose files carry defaults), nothing is
    // edited in the compose files, so gNBs can be configured independently.
    std::map<std::string, std::string> env;
    env["GNB_CONTAINER_NAME"] = "oai-" + this->model_name;
    env["GNB_IP"] = this->ip_gnb;
    env["GNB_NET_NAME"] = this->netName;
    env["GNB_CONFIG_FILE"] = runtime_rel;
    env["GNB_EXTRA_ARGS"] = build_gnb_extra_args(
	this->rfsim_server_ip, this->telnet_port, this->ip_gnb);
    if (!this->gnb_extra_args.empty()) {
	// the array form of the rfsimulator options (--rfsimulator.[0].*) must
	// not be mixed with the plain one: serveraddr has to follow suit
	if (this->gnb_extra_args.find("--rfsimulator.[0].") !=
	    std::string::npos) {
	    const std::string plain = "--rfsimulator.serveraddr";
	    auto pos = env["GNB_EXTRA_ARGS"].find(plain);
	    if (pos != std::string::npos) {
		env["GNB_EXTRA_ARGS"].replace(pos, plain.size(),
					      "--rfsimulator.[0].serveraddr");
	    }
	}
	env["GNB_EXTRA_ARGS"] += " " + this->gnb_extra_args;
    }
    if (!this->gnb_image.empty()) {
	env["GNB_IMAGE"] = this->gnb_image;
    }
    // the compose file publishes a host port per gNB: keep gNB<N> on 2020+N
    // (gNB1 -> 2021 as before) so several gNBs do not collide
    const std::string hex_id = extractAndConvertToHex(this->model_name);
    if (!this->host_port.empty()) {
	env["GNB_HOST_PORT"] = this->host_port;
    } else if (!hex_id.empty()) {
	const unsigned long n = std::stoul(hex_id, nullptr, 16);
	if (n < 40000) {
	    env["GNB_HOST_PORT"] = std::to_string(2020 + n);
	}
    }
    if (free5gc) {
	env["GNB_N3_IP"] = this->ip_gnb_n3;
	env["GNB_N3_NET_NAME"] = this->n3_net_name;
    }

    std::vector<std::string> cmd = {
	"docker", "compose",
	"-p",	  "robosim-gnb-" + sanitize_name(this->model_name),
	"-f",	  compose_file};
    if (free5gc) {
	cmd.push_back("-f");
	cmd.push_back(compose_n3_file);
    }
    cmd.push_back("up");
    cmd.push_back(this->autostart ? "-d" : "--no-start");

    const int rc = run_command(cmd, env);
    if (rc != 0) {
	RoboSimLogger::Log(LogLevel::ERR, "docker compose for " +
					      this->model_name +
					      " failed with exit status " +
					      std::to_string(rc));
    }
}

// Here we implement the PostUpdate function, which is called at every
// iteration after the physics updates the world
/**
 * @brief Called after each simulation update to publish the pose of the gNB
 * link.
 *
 * This method ensures that ROS is initialized, locates the specified link
 * entity if it has not already been found, retrieves its world pose, formats
 * the pose information into a string, and publishes it as a ROS message.
 *
 * @param[in] _info Simulation update information.
 * @param[in] _ecm Entity-component manager providing access to simulation
 * entities.
 */
void gNB_plugin::PostUpdate(const gz::sim::UpdateInfo &_info,
			    const gz::sim::EntityComponentManager &_ecm) {
    // Ensure ROS is initialized
    if (!rclcpp::ok()) {
	rclcpp::init(0, nullptr);
    }

    // If the link entity is not yet initialized, find it by name
    if (this->linkEntity == ignition::gazebo::v6::kNullEntity) {
	this->linkEntity = this->model.LinkByName(_ecm, this->linkName);
    }

    // If the link entity is still invalid, exit the function
    if (this->linkEntity == ignition::gazebo::v6::kNullEntity)
	return;

    // Get the world pose of the link entity
    const gz::math::Pose3d rawPose = worldPose(this->linkEntity, _ecm);

    // Create a ROS message to publish the pose
    auto msg = std_msgs::msg::String();

    // Format the pose data into a string
    std::ostringstream oss;
    oss << "Position: [" << rawPose.Pos().X() << ", " << rawPose.Pos().Y()
	<< ", " << rawPose.Pos().Z() << "], "
	<< "Orientation: [" << rawPose.Rot().Roll() << ", "
	<< rawPose.Rot().Pitch() << ", " << rawPose.Rot().Yaw() << "]";
    std::string poseStr = oss.str();

    // Assign the formatted pose string to the message
    msg.data = poseStr;

    // Publish the message
    this->publisher->publish(msg);
}
