/* Copyright 2025 phine.tech GmbH

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in wrSiting, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.*/

#ifndef AUX_FUNCTIONS_HH
#define AUX_FUNCTIONS_HH

#include <algorithm>
#include <arpa/inet.h>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <regex>
#include <sdf/sdf.hh>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

// Enum for log levels
enum class LogLevel { DEBUG, WARN, ERR, INFO };

/**
 * @class RoboSimLogger
 * @brief Provides static logging utilities for RoboSim with support for log
 * levels and colored output.
 *
 * This class offers static methods to log messages at various log levels,
 * convert log levels to their string representations, and retrieve color codes
 * for enhanced terminal output.
 *
 * @method Log
 * @brief Logs a message with the specified log level.
 * @param level The log level to use for the message.
 * @param message The message to be logged.
 *
 * @method LogLevelToString
 * @brief Converts a LogLevel enum value to its corresponding string
 * representation.
 * @param level The log level to convert.
 * @return The string representation of the log level.
 *
 * @method GetColorCode
 * @brief Retrieves the color code associated with a specific log level.
 * @param level The log level for which to get the color code.
 * @return The color code string for the specified log level.
 */
class RoboSimLogger {
  public:
    // Static method to log messages with the given log level
    static void Log(LogLevel level, const std::string &message);

  private:
    // Helper method to convert enum LogLevel to string
    static std::string LogLevelToString(LogLevel level);

    // Helper method to get the color code for the log level
    static std::string GetColorCode(LogLevel level);
};

/**
 * @brief Modifies the value associated with a given key in a Docker
 * configuration file.
 *
 * This function searches for the specified key in the Docker configuration file
 * located at `file_path` and updates its value to `new_value`. Optionally,
 * debug information can be printed if `debug` is set to true.
 *
 * @param file_path The path to the Docker configuration file to be modified.
 * @param key The key in the configuration file whose value should be updated.
 * @param new_value The new value to assign to the specified key.
 * @param debug If true, enables debug output for tracing the modification
 * process.
 */
void modify_service_name(const std::string &file_path,
			 const std::string &old_key, const std::string &new_key,
			 bool debug);

/**
 * @brief Modifies the value associated with a specified key in a Docker
 * configuration file.
 *
 * This function searches for the given key in the specified file and updates
 * its value to the provided new_value. Optionally, debug information can be
 * printed during the operation.
 *
 * @param file_path The path to the Docker configuration file to be modified.
 * @param key The key whose value should be updated in the configuration file.
 * @param new_value The new value to assign to the specified key.
 * @param debug If true, enables debug output for tracing the modification
 * process.
 */
void modify_dockerC(const std::string &file_path, const std::string &key,
		    const std::string &new_value, bool debug);

/**
 * @brief Modifies or comments a YAML configuration line based on the value.
 *
 * This function handles conditional commenting of YAML configuration lines:
 * - If new_value is "no", the line containing the key is commented out with
 * '#'.
 * - If new_value is not "no", the line is uncommented (if needed) and the value
 * is set.
 *
 * @param file_path The path to the Docker configuration file to be modified.
 * @param key The key whose value should be updated or commented in the
 * configuration file.
 * @param new_value The new value to assign to the specified key, or "no" to
 * comment the line.
 * @param debug If true, enables debug output for tracing the modification
 * process.
 */
void modify_or_comment_dockerC(const std::string &file_path,
			       const std::string &key,
			       const std::string &new_value, bool debug);

/**
 * @brief Modifies the value associated with a specified key in a gNb
 * configuration file.
 *
 * This function searches for the given key in the specified gNb configuration
 * file and updates its value to the provided new_value. Optionally, debug
 * information can be printed during the operation.
 *
 * @param file_path The path to the gNb configuration file to be modified.
 * @param key The key whose value should be updated in the configuration file.
 * @param new_value The new value to assign to the specified key.
 * @param debug If true, enables debug output for tracing the modification
 * process.
 */
void modify_conf(const std::string &file_path, const std::string &key,
		 const std::string &new_value, bool debug);

// Function to retrieve parameters from SDF
/**
 * @brief Retrieves the value of a specified parameter from an SDF element.
 *
 * This function searches for a parameter with the given name within the
 * provided SDF element. If the parameter is found, its value is assigned to
 * paramValue.
 *
 * @param sdfClone      Pointer to the SDF element to search within.
 * @param paramName     Name of the parameter to retrieve.
 * @param paramValue    Reference to a string where the parameter value will be
 * stored if found.
 * @return true if the parameter was found and its value retrieved; false
 * otherwise.
 */
bool GetParamFromSDF(sdf::ElementPtr sdfClone, const std::string &paramName,
		     std::string &paramValue);

/**
 * @brief Converts a string representation to a boolean value.
 *
 * This function interprets the input string and returns its boolean equivalent.
 * Common true values are "true", "1", "yes", "on" (case-insensitive).
 * Common false values are "false", "0", "no", "off" (case-insensitive).
 * Behavior for unrecognized strings is implementation-defined.
 *
 * @param str The input string to convert.
 * @return true if the string represents a true value, false otherwise.
 */
bool string_to_bool(const std::string &str);

// function that takes the gNB name extraxt its number and converts it to
// hexadecimal to generate the gNB ID
/**
 * @brief Extracts a specific part of the input string and converts it to a
 * hexadecimal representation.
 *
 * This function processes the provided input string, extracts the relevant
 * portion (the extraction logic depends on the implementation), and returns its
 * hexadecimal representation as a std::string.
 *
 * @param input The input string to be processed and converted.
 * @return std::string The hexadecimal representation of the extracted part of
 * the input.
 */
std::string extractAndConvertToHex(const std::string &input);

/**
 * @brief Generates a list of IP addresses from a given subnet.
 *
 * This function takes a subnet in CIDR notation (e.g., "192.168.1.0/24")
 * and returns a vector containing all possible IP addresses within that subnet.
 *
 * @param subnet The subnet in CIDR notation as a string.
 * @return std::vector<std::string> A vector of IP addresses as strings.
 *
 * @note The function does not validate the subnet format. Invalid input may
 * result in undefined behavior.
 */
std::vector<std::string> generate_ips_from_subnet(const std::string &subnet);
/**
 * @brief Replaces the whitelist addresses for network interfaces within a
 * specified subnet.
 *
 * This function updates the whitelist addresses in the given file, ensuring
 * that only addresses within the provided subnet are included. Useful for
 * network configuration and access control.
 *
 * @param subnet The subnet (in CIDR notation) to filter whitelist addresses.
 * @param file_path The path to the file containing interface whitelist
 * addresses.
 * @param debug If true, enables debug output for troubleshooting.
 */
void replace_interface_whitelist_addresses(const std::string &subnet,
					   const std::string &file_path,
					   bool debug);

/**
 * @brief Retrieves an optional parameter value from an SDF element, returning a
 * default if not found.
 *
 * @param sdfClone      Pointer to the SDF element to search within.
 * @param paramName     Name of the parameter to retrieve.
 * @param paramValue    Reference to a string where the parameter value will be
 * stored.
 * @param defaultValue  Default value to use when the parameter is absent.
 * @return true if the parameter was found, false if the default was used.
 */
bool GetOptionalParamFromSDF(sdf::ElementPtr sdfClone,
			     const std::string &paramName,
			     std::string &paramValue,
			     const std::string &defaultValue);

/**
 * @brief Modifies the Nth occurrence of a key-value pair in a YAML/docker
 * compose file.
 *
 * This is useful when multiple sections contain the same key name (e.g.,
 * ipv4_address appearing under different network sections).
 *
 * @param file_path The path to the file to be modified.
 * @param key The key whose Nth occurrence should be updated.
 * @param new_value The new value to assign to the key.
 * @param occurrence The 1-based occurrence number to modify.
 * @param debug If true, enables debug output.
 */
void modify_dockerC_nth(const std::string &file_path, const std::string &key,
			const std::string &new_value, int occurrence,
			bool debug);

/**
 * @brief Modifies the first list item under a specified parent key in a YAML
 * file.
 *
 * Finds a line matching "parent_key:" and replaces the value in the next line
 * that starts with "- ".
 *
 * @param file_path The path to the YAML file to be modified.
 * @param parent_key The parent key whose child list item should be updated.
 * @param new_value The new list item value (without the "- " prefix).
 * @param debug If true, enables debug output.
 */
void modify_yaml_list_entry(const std::string &file_path,
			    const std::string &parent_key,
			    const std::string &new_value, bool debug);

// --- yaml-cpp helpers for YAML file manipulation ---

/**
 * @brief Reads all lines from a file into a vector.
 */
std::vector<std::string> read_file_lines(const std::string &file_path);

/**
 * @brief Writes a vector of lines back to a file.
 */
void write_file_lines(const std::string &file_path,
		      const std::vector<std::string> &lines);

/**
 * @brief Recursively searches a YAML tree for a key and returns its line
 * number.
 *
 * @param node The YAML node to search.
 * @param key The key name to find.
 * @param occurrence Which occurrence to find (1-based). Default is 1.
 * @return The 0-based line number of the key, or -1 if not found.
 */
int find_yaml_key_line(const YAML::Node &node, const std::string &key,
		       int occurrence = 1);

/**
 * @brief Recursively searches a YAML tree for a key and returns the value node.
 *
 * @param node The YAML node to search.
 * @param key The key name to find.
 * @param result Output: the value node associated with the key.
 * @return true if the key was found.
 */
bool find_yaml_value_node(const YAML::Node &node, const std::string &key,
			  YAML::Node &result);

// --- helpers shared by gNB_plugin and UE_plugin (config / compose generation)

/**
 * @brief Runs an external program (no shell involved) and waits for it.
 *
 * The program is looked up in PATH. @p extra_env is added to (and overrides)
 * the environment of the calling process. Standard output / error are
 * inherited unless @p quiet is set.
 *
 * @return The exit status of the program, or -1 if it could not be run or was
 * terminated by a signal.
 */
int run_command(const std::vector<std::string> &argv,
		const std::map<std::string, std::string> &extra_env = {},
		bool quiet = false);

/**
 * @brief Reads an optional SDF parameter without logging a "default used"
 * message when absent.
 * @return true if the parameter is present and not empty.
 */
bool GetOptionalParamIfPresent(sdf::ElementPtr sdfClone,
			       const std::string &paramName,
			       std::string &paramValue);

/// @brief Non-throwing variant of string_to_bool (false: not a boolean).
bool try_string_to_bool(const std::string &str, bool &value);

/**
 * @brief Expands ${VAR} and $VAR references with the environment of the
 * process (unset variables expand to an empty string), like a shell would.
 */
std::string expand_env_vars(const std::string &in);

/// @brief Returns true when @p ip is a valid dotted-quad IPv4 address.
bool is_valid_ipv4(const std::string &ip);

/// @brief Docker image reference made of [A-Za-z0-9_./:@-] only (empty is valid
/// = not set).
bool is_safe_image_name(const std::string &s);

/// @brief Command line options: no shell metacharacters (empty is valid = not
/// set).
bool is_safe_args(const std::string &s);

/// @brief Returns true when @p s is non-empty and consists of decimal digits.
bool is_decimal_string(const std::string &s);

/// @brief Returns true for decimal numbers or 0x-prefixed hexadecimal numbers.
bool is_number_string(const std::string &s);

/**
 * @brief Maps an arbitrary name to a string made only of [a-z0-9_-] (valid as
 * docker compose project name; file-name safe).
 */
std::string sanitize_name(const std::string &name, bool keep_case = false);

/// @brief Copies @p src to @p dst (overwrites, creates parent directories).
bool copy_file(const std::string &src, const std::string &dst);

/**
 * @brief Picks the template file for a runtime configuration.
 *
 * @param conf_dir  Directory containing the templates.
 * @param prefix    File name prefix, e.g. "gNB_config" or "UE_config".
 * @param cn_type   Core network type; "<prefix>.<cn_type>.yaml" is preferred
 *                  over "<prefix>.yaml" when it exists.
 * @param explicit_name  File name given by the user (empty = automatic).
 * @return Absolute path of the template or an empty string if none exists.
 */
std::string resolve_template(const std::string &conf_dir,
			     const std::string &prefix,
			     const std::string &cn_type,
			     const std::string &explicit_name);

/**
 * @brief Sets the scalar value found at @p path (mapping keys, numeric
 * elements are sequence indexes, e.g. {"gNBs","0","nr_cellid"}).
 *
 * Line based edit, comments and formatting of the file are preserved. The
 * scalar must be written as "key : value" on a single line.
 *
 * @param must_exist  Log an error when the path does not exist.
 * @return true if the value was changed.
 */
bool modify_yaml_path(const std::string &file_path,
		      const std::vector<std::string> &path,
		      const std::string &new_value, bool debug,
		      bool must_exist = true);

/**
 * @brief Sets every scalar called @p key (at any depth) to @p new_value.
 * @return number of lines changed.
 */
int modify_yaml_all(const std::string &file_path, const std::string &key,
		    const std::string &new_value, bool debug);

/// @brief Parameters that make a gNB configuration instance specific.
struct GnbConfigParams {
    std::string model_name; ///< gNB_name and Active_gNBs entry
    std::string gnb_id;	    ///< e.g. "0xe00"; empty = derive from model_name
    std::string ip_gnb;	    ///< GNB_IPV4_ADDRESS_FOR_NG_AMF
    std::string ngu_ip;	    ///< GNB_IPV4_ADDRESS_FOR_NGU
    std::string ip_amf;
    std::string mcc;
    std::string mnc;
    std::string pci;		 ///< empty = keep value of the template
    std::string nr_cellid;	 ///< empty = keep value of the template
    std::string ssb_bitmap;	 ///< empty = keep value of the template
    std::string rfsim_server_ip; ///< empty = keep rfsimulator.serveraddr
    // positioning_config of the template (all empty = keep the template).
    // Positions in millimetres.
    std::string trp_id;
    std::string trp_x_mm, trp_y_mm, trp_z_mm;
    bool serving_gnb{false};
};

/// @brief Writes a gNB configuration derived from @p template_path.
bool generate_gnb_config(const std::string &template_path,
			 const std::string &out_path, const GnbConfigParams &p,
			 bool debug);

/// @brief Parameters of the UE subscription.
struct UeConfigParams {
    std::string imsi, key, opc, dnn, nssai_sst, nssai_sd;
};

/// @brief Writes a UE configuration derived from @p template_path.
bool generate_ue_config(const std::string &template_path,
			const std::string &out_path, const UeConfigParams &p,
			bool debug);

/**
 * @brief Builds the extra nr-softmodem command line arguments (exported to the
 * compose file as GNB_EXTRA_ARGS).
 */
std::string build_gnb_extra_args(const std::string &rfsim_server_ip,
				 const std::string &telnet_port,
				 const std::string &ip_gnb);

#endif // AUX_FUNCTIONS_HH