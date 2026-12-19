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

#include "aux_functions.hh"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

// Convert LogLevel enum to string representation
/**
 * @brief Converts a LogLevel enum value to its corresponding string
 * representation.
 *
 * @param level The LogLevel value to convert.
 * @return A string representing the log level ("DEBUG", "WARN", "ERR", "INFO",
 * or "UNKNOWN" for unrecognized values).
 */
std::string RoboSimLogger::LogLevelToString(LogLevel level) {
    switch (level) {
    case LogLevel::DEBUG:
	return "DEBUG";
    case LogLevel::WARN:
	return "WARN";
    case LogLevel::ERR:
	return "ERR";
    case LogLevel::INFO:
	return "INFO";
    default:
	return "UNKNOWN";
    }
}

// Get the color code for each log level
/**
 * Returns the ANSI color code string corresponding to the specified log level.
 *
 * @param level The log level for which to retrieve the color code. Supported
 * values are:
 *              - LogLevel::DEBUG: Blue
 *              - LogLevel::WARN: Yellow
 *              - LogLevel::ERR: Red
 *              - LogLevel::INFO: Green
 * @return A string containing the ANSI escape code for the color associated
 * with the given log level. Returns the default color code ("\033[0m") if the
 * log level is unrecognized.
 */
std::string RoboSimLogger::GetColorCode(LogLevel level) {
    switch (level) {
    case LogLevel::DEBUG:
	return "\033[34m"; // Blue
    case LogLevel::WARN:
	return "\033[33m"; // Yellow
    case LogLevel::ERR:
	return "\033[31m"; // Red
    case LogLevel::INFO:
	return "\033[32m"; // Green
    default:
	return "\033[0m"; // Default color
    }
}

// Log the message with the appropriate level
/**
 * @brief Logs a message with a specified log level, applying color formatting
 * to the output.
 *
 * Outputs the log message to the standard output stream, prefixing it with the
 * log level and applying a color code based on the log level for better
 * readability in the console.
 *
 * @param level The severity level of the log message (e.g., INFO, WARNING,
 * ERROR).
 * @param message The message string to be logged.
 */
void RoboSimLogger::Log(LogLevel level, const std::string &message) {
    std::string level_str = LogLevelToString(level);
    std::string color_code = GetColorCode(level);

    // Output the entire log message with the color code applied to the whole
    // line
    std::cout << color_code << "[RoboSim5g] [" << level_str << "] " << message
	      << "\033[0m" << std::endl;
}

// --- yaml-cpp helper functions ---

std::vector<std::string> read_file_lines(const std::string &file_path) {
    std::vector<std::string> lines;
    std::ifstream file_in(file_path);
    if (!file_in) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error opening file for reading: " + file_path);
	return lines;
    }
    std::string line;
    while (std::getline(file_in, line)) {
	lines.push_back(line);
    }
    file_in.close();
    return lines;
}

void write_file_lines(const std::string &file_path,
		      const std::vector<std::string> &lines) {
    std::ofstream file_out(file_path, std::ios::trunc);
    if (!file_out) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error opening file for writing: " + file_path);
	return;
    }
    for (const auto &l : lines) {
	file_out << l << "\n";
    }
    file_out.close();
}

static int find_yaml_key_line_impl(const YAML::Node &node,
				   const std::string &key, int occurrence,
				   int &count) {
    if (node.IsMap()) {
	for (auto it = node.begin(); it != node.end(); ++it) {
	    std::string node_key;
	    try {
		node_key = it->first.as<std::string>();
	    } catch (...) {
		continue;
	    }
	    if (node_key == key) {
		count++;
		if (count == occurrence) {
		    return it->first.Mark().line;
		}
	    }
	    // Recurse into child value
	    int result =
		find_yaml_key_line_impl(it->second, key, occurrence, count);
	    if (result >= 0) {
		return result;
	    }
	}
    } else if (node.IsSequence()) {
	for (size_t i = 0; i < node.size(); ++i) {
	    int result =
		find_yaml_key_line_impl(node[i], key, occurrence, count);
	    if (result >= 0) {
		return result;
	    }
	}
    }
    return -1;
}

int find_yaml_key_line(const YAML::Node &node, const std::string &key,
		       int occurrence) {
    int count = 0;
    return find_yaml_key_line_impl(node, key, occurrence, count);
}

bool find_yaml_value_node(const YAML::Node &node, const std::string &key,
			  YAML::Node &result) {
    if (node.IsMap()) {
	for (auto it = node.begin(); it != node.end(); ++it) {
	    std::string node_key;
	    try {
		node_key = it->first.as<std::string>();
	    } catch (...) {
		continue;
	    }
	    if (node_key == key) {
		result = it->second;
		return true;
	    }
	    if (find_yaml_value_node(it->second, key, result)) {
		return true;
	    }
	}
    } else if (node.IsSequence()) {
	for (size_t i = 0; i < node.size(); ++i) {
	    if (find_yaml_value_node(node[i], key, result)) {
		return true;
	    }
	}
    }
    return false;
}

/**
 * @brief Modifies the value associated with a specified key in a file.
 *
 * This function uses yaml-cpp to parse the YAML file, find the target key,
 * and then performs a line-based edit to preserve comments and formatting.
 *
 * @param file_path The path to the file to be modified.
 * @param key The key whose value should be modified.
 * @param new_value The new value to assign to the key.
 * @param debug If true, enables debug logging.
 */
void modify_dockerC(const std::string &file_path, const std::string &key,
		    const std::string &new_value, bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return;
    }

    int line_num = find_yaml_key_line(root, key);
    if (line_num < 0) {
	RoboSimLogger::Log(LogLevel::ERR, "Key not found in YAML: " + key +
					      " in file: " + file_path);
	return;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (lines.empty()) {
	return;
    }

    if (line_num >= static_cast<int>(lines.size())) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Line index out of range in file: " + file_path);
	return;
    }

    std::string &target = lines[line_num];
    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + target);
    }

    size_t colon_pos = target.find(':');
    if (colon_pos != std::string::npos) {
	std::string prefix = target.substr(0, colon_pos + 1);
	target = prefix + " " + new_value;
    }

    write_file_lines(file_path, lines);

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

/**
 * @brief Modifies or comments a YAML configuration line based on the value.
 *
 * Uses yaml-cpp to find the key in the YAML tree. If the key exists:
 * - If new_value is "no", the line is commented out with '#'.
 * - If new_value is not "no", the value is updated.
 * If the key doesn't exist (already commented out):
 * - If new_value is not "no", searches for the commented line and uncomments
 * it.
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
			       const std::string &new_value, bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (lines.empty()) {
	return;
    }

    int line_num = find_yaml_key_line(root, key);

    if (line_num >= 0) {
	// Key exists in YAML tree
	if (line_num >= static_cast<int>(lines.size())) {
	    RoboSimLogger::Log(LogLevel::ERR,
			       "Line index out of range in file: " + file_path);
	    return;
	}

	std::string &target = lines[line_num];
	if (debug) {
	    RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + target);
	}

	if (new_value == "no") {
	    // Comment out the line
	    size_t first_non_space = target.find_first_not_of(" \t");
	    if (first_non_space != std::string::npos) {
		target.insert(first_non_space, "# ");
	    }
	    if (debug) {
		RoboSimLogger::Log(LogLevel::DEBUG,
				   "Commenting out line: " + target);
	    }
	} else {
	    // Modify the value
	    size_t colon_pos = target.find(':');
	    if (colon_pos != std::string::npos) {
		std::string prefix = target.substr(0, colon_pos + 1);
		target = prefix + " " + new_value;
	    }
	    if (debug) {
		RoboSimLogger::Log(LogLevel::DEBUG, "Setting value: " + target);
	    }
	}
    } else {
	// Key not found in YAML tree (might be commented out)
	if (new_value != "no") {
	    // Search for a commented line containing the key
	    for (size_t i = 0; i < lines.size(); ++i) {
		const std::string &line = lines[i];
		size_t first_non_space = line.find_first_not_of(" \t");
		if (first_non_space == std::string::npos ||
		    line[first_non_space] != '#') {
		    continue;
		}
		// This is a commented line, check if it contains the key
		std::string after_comment = line.substr(first_non_space + 1);
		size_t key_start = after_comment.find_first_not_of(" \t");
		if (key_start == std::string::npos) {
		    continue;
		}
		std::string key_part = after_comment.substr(key_start);
		if (key_part.find(key) == 0) {
		    // Found the commented key - uncomment and set value
		    std::string indent = line.substr(0, first_non_space);
		    lines[i] = indent + key + " : " + new_value;
		    if (debug) {
			RoboSimLogger::Log(LogLevel::DEBUG,
					   "Uncommenting and setting: " +
					       lines[i]);
		    }
		    break;
		}
	    }
	}
	// If new_value == "no" and key is already commented, nothing to do
    }

    write_file_lines(file_path, lines);

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

/**
 * @brief Modifies the value of a specified key in a configuration file.
 *
 * This function searches for a line in the given file that matches the
 * specified key (in the form "key = value") and replaces its value with the
 * provided new value. The function preserves all other lines and writes the
 * modified content back to the file.
 *
 * @param file_path The path to the configuration file to be modified.
 * @param key The key whose value should be updated.
 * @param new_value The new value to assign to the key.
 * @param debug If true, debug messages will be logged during the operation.
 *
 * @note If the file cannot be opened for reading or writing, an error is logged
 * and the function returns.
 * @note The function overwrites the original file with the modified content.
 */
void modify_conf(const std::string &file_path, const std::string &key,
		 const std::string &new_value, bool debug) {
    // Open the file for reading
    std::ifstream file_in(file_path);
    if (!file_in) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error opening file for reading: " + file_path);
	return;
    }

    std::stringstream modified_content;
    std::string line;

    // Create a regex pattern to match the key followed by an equals sign and
    // its value
    std::string regex_pattern = R"(\b)" + key + R"(\b\s*=\s*\S+)";

    // Iterate through each line of the file
    while (std::getline(file_in, line)) {
	std::regex pattern(regex_pattern);

	// Check if the line matches the pattern
	if (std::regex_search(line, pattern)) {
	    if (debug) {
		RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + line);
	    }

	    std::smatch match;
	    std::string before_value;

	    // Capture the part of the line before the equals sign
	    if (std::regex_search(line, match, std::regex(R"((.*)\s*=\s*)"))) {
		before_value = match.str(1);
		// Replace the key's value with the new value, enclosing it in
		// quotes
		line = before_value + " = " + new_value;
	    }
	}

	// Append the (modified or unmodified) line to the output content
	modified_content << line << "\n";
    }

    file_in.close();

    // Open the file for writing and overwrite it with the modified content
    std::ofstream file_out(file_path, std::ios::trunc);
    if (!file_out) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error opening file for writing: " + file_path);
	return;
    }

    file_out << modified_content.str();
    file_out.close();

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

// Function to modify the service name in docker compose file (key : -> new_key
// :)
/**
 * @brief Modifies a specific key in a file, replacing it with a new key while
 * preserving its value.
 *
 * Uses yaml-cpp to find the key in the YAML tree, then performs a targeted
 * text replacement on the line to rename the key while preserving formatting.
 *
 * @param file_path The path to the file to be modified.
 * @param old_key The key to search for and replace.
 * @param new_key The new key to use as a replacement.
 * @param debug If true, debug messages will be logged during processing.
 */
void modify_service_name(const std::string &file_path,
			 const std::string &old_key, const std::string &new_key,
			 bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return;
    }

    int line_num = find_yaml_key_line(root, old_key);
    if (line_num < 0) {
	RoboSimLogger::Log(LogLevel::ERR, "Key not found in YAML: " + old_key +
					      " in file: " + file_path);
	return;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (lines.empty()) {
	return;
    }

    if (line_num >= static_cast<int>(lines.size())) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Line index out of range in file: " + file_path);
	return;
    }

    std::string &target = lines[line_num];
    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + target);
    }

    // Replace the old key name with the new key name on this line
    size_t key_pos = target.find(old_key);
    if (key_pos != std::string::npos) {
	target.replace(key_pos, old_key.length(), new_key);
    }

    write_file_lines(file_path, lines);

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

// Function to retrieve parameters from SDF
/**
 * @brief Retrieves a parameter value from an SDF element.
 *
 * This function attempts to extract the value of a specified parameter from a
 * given SDF (Simulation Description Format) element. If the parameter is found
 * and its value is not empty, the value is assigned to the output parameter and
 * the function returns true. Otherwise, an error is logged and the function
 * returns false.
 *
 * @param sdfClone      Pointer to the SDF element to search for the parameter.
 * @param paramName     Name of the parameter to retrieve.
 * @param paramValue    Reference to a string where the parameter value will be
 * stored.
 * @return true if the parameter was found and is not empty, false otherwise.
 */
bool GetParamFromSDF(sdf::ElementPtr sdfClone, const std::string &paramName,
		     std::string &paramValue) {
    auto sdfElem = sdfClone->GetElement(paramName);
    if (sdfElem) {
	paramValue = sdfElem->Get<std::string>();
    }

    if (paramValue.empty()) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "gNb_plugin found an empty " + paramName +
			       " parameter. Failed to initialize.");
	return false;
    }

    RoboSimLogger::Log(LogLevel::INFO, paramName + " is: " + paramValue);
    return true;
}

/**
 * @brief Converts a string representation of a boolean value to a bool.
 *
 * Accepts case-insensitive string values: "true", "1", "yes" (returns true),
 * and "false", "0", "no" (returns false). Throws std::invalid_argument for any
 * other input.
 *
 * @param str The input string to convert.
 * @return bool The corresponding boolean value.
 * @throws std::invalid_argument If the input string does not represent a valid
 * boolean.
 */
bool string_to_bool(const std::string &str) {
    std::string lower_str = str;
    std::transform(lower_str.begin(), lower_str.end(), lower_str.begin(),
		   ::tolower);

    if (lower_str == "true" || lower_str == "1" || lower_str == "yes") {
	return true;
    } else if (lower_str == "false" || lower_str == "0" || lower_str == "no") {
	return false;
    }

    throw std::invalid_argument("Invalid string for boolean conversion");
}

/**
 * @brief Extracts the trailing decimal number from the end of the input string
 * and converts it to an uppercase hexadecimal string.
 *
 * This function scans the input string from the end, collects consecutive
 * digits to form a number, converts that number to an integer, and then formats
 * it as a hexadecimal string prefixed with "0x". If no trailing number is
 * found, it returns a message indicating so.
 *
 * @param input The input string potentially ending with a decimal number.
 * @return std::string The hexadecimal representation of the extracted number
 * (e.g., "0x1A3"), or an empty string if no (usable) trailing number exists.
 */
std::string extractAndConvertToHex(const std::string &input) {
    // Start from the end of the string to find the number
    std::string number_str = "";

    // Iterate backwards through the string to find the number
    for (int i = static_cast<int>(input.size()) - 1; i >= 0; --i) {
	if (isdigit(static_cast<unsigned char>(input[i]))) {
	    number_str =
		input[i] + number_str; // Add the digit to the number string
	} else {
	    break; // Stop when a non-digit is found
	}
    }

    // Without a (valid) trailing number there is nothing to derive; the
    // caller keeps the gNB_ID of the template in that case.
    if (number_str.empty() || number_str.size() > 9) {
	return "";
    }

    std::stringstream hex_stream;
    hex_stream << "0x" << std::uppercase << std::hex << std::stoul(number_str);
    return hex_stream.str();
}

/**
 * @brief Generates a list of IP addresses within a given IPv4 subnet (CIDR
 * notation).
 *
 * This function parses the provided subnet string (e.g., "192.168.1.0/24"),
 * calculates the range of valid host IP addresses (excluding network and
 * broadcast addresses), and returns them as a vector of strings.
 *
 * @param subnet The subnet in CIDR notation (e.g., "192.168.1.0/24").
 * @return std::vector<std::string> List of IP addresses within the subnet.
 *
 * @note Returns an empty vector if the input is invalid or if no usable IPs
 * exist.
 */
std::vector<std::string> generate_ips_from_subnet(const std::string &subnet) {
    std::vector<std::string> result;
    size_t slash_pos = subnet.find('/');
    if (slash_pos == std::string::npos)
	return result;

    std::string base_ip = subnet.substr(0, slash_pos);
    const std::string prefix_str = subnet.substr(slash_pos + 1);
    if (!is_decimal_string(prefix_str) || prefix_str.size() > 2)
	return result;
    int prefix = std::stoi(prefix_str);
    // /0 would need a shift by 32 (undefined behaviour); /31, /32 have no
    // usable host addresses
    if (prefix < 1 || prefix > 30)
	return result;

    in_addr addr;
    if (inet_aton(base_ip.c_str(), &addr) == 0)
	return result;

    uint32_t ip = ntohl(addr.s_addr);
    uint32_t mask = (0xFFFFFFFF << (32 - prefix)) & 0xFFFFFFFF;
    uint32_t start = (ip & mask) + 1; // skip network address
    uint32_t end = (ip | ~mask) - 1;  // skip broadcast address

    // Loop through all usable host IPs in the subnet
    for (uint32_t i = start; i <= end; ++i) {
	in_addr current;
	current.s_addr = htonl(i);
	result.push_back(inet_ntoa(current)); // convert to string
    }

    return result;
}

/**
 * @brief Replaces the <interfaceWhiteList> block in an XML file with addresses
 * generated from a given subnet.
 *
 * This function reads the specified file, generates a list of IP addresses from
 * the provided subnet, and replaces the contents of the <interfaceWhiteList>
 * XML block with these addresses, ensuring that "127.0.0.1" is always included.
 * The updated content is then written back to the file.
 *
 * @param subnet The subnet string (e.g., "192.168.1.0/24") from which IP
 * addresses are generated.
 * @param file_path The path to the XML file to be modified.
 * @param debug Optional flag to enable debug logging (default: false).
 *
 * @note Logs errors if the file cannot be opened, the subnet is invalid, or the
 * file cannot be written.
 * @note Uses regex to match and replace the <interfaceWhiteList> block in a
 * multiline-safe manner.
 */
void replace_interface_whitelist_addresses(const std::string &subnet,
					   const std::string &file_path,
					   bool debug = false) {
    (void)debug; // Avoid unused parameter warning

    std::ifstream file_in(file_path);
    if (!file_in) {
	RoboSimLogger::Log(LogLevel::ERR, "Failed to open file: " + file_path);
	return;
    }

    std::stringstream buffer;
    buffer << file_in.rdbuf();
    std::string content = buffer.str();
    file_in.close();

    std::vector<std::string> ips = generate_ips_from_subnet(subnet);
    if (ips.empty()) {
	RoboSimLogger::Log(LogLevel::ERR, "Invalid or empty subnet: " + subnet);
	return;
    }

    std::set<std::string> unique_ips(ips.begin(), ips.end());
    unique_ips.insert("127.0.0.1"); // ensure loopback

    std::stringstream new_block;
    for (const std::string &ip : unique_ips) {
	new_block << "                <address>" << ip << "</address>\n";
    }

    // ✅ Use regex that matches multiline blocks
    std::regex whitelist_block(
	R"(<interfaceWhiteList>[\s\S]*?</interfaceWhiteList>)");
    content = std::regex_replace(content, whitelist_block,
				 "<interfaceWhiteList>\n" + new_block.str() +
				     "            </interfaceWhiteList>");

    std::ofstream file_out(file_path, std::ios::trunc);
    if (!file_out) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Failed to write to file: " + file_path);
	return;
    }

    file_out << content;
    file_out.close();

    RoboSimLogger::Log(
	LogLevel::DEBUG,
	"Successfully updated <interfaceWhiteList> with subnet: " + subnet);
}

bool GetOptionalParamFromSDF(sdf::ElementPtr sdfClone,
			     const std::string &paramName,
			     std::string &paramValue,
			     const std::string &defaultValue) {
    if (sdfClone->HasElement(paramName)) {
	auto sdfElem = sdfClone->GetElement(paramName);
	if (sdfElem) {
	    paramValue = sdfElem->Get<std::string>();
	}
    }

    if (paramValue.empty()) {
	paramValue = defaultValue;
	RoboSimLogger::Log(LogLevel::INFO,
			   paramName +
			       " not set, using default: " + defaultValue);
	return false;
    }

    RoboSimLogger::Log(LogLevel::INFO, paramName + " is: " + paramValue);
    return true;
}

void modify_dockerC_nth(const std::string &file_path, const std::string &key,
			const std::string &new_value, int occurrence,
			bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return;
    }

    int line_num = find_yaml_key_line(root, key, occurrence);
    if (line_num < 0) {
	RoboSimLogger::Log(LogLevel::ERR, "Key not found (occurrence " +
					      std::to_string(occurrence) +
					      "): " + key +
					      " in file: " + file_path);
	return;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (lines.empty()) {
	return;
    }

    if (line_num >= static_cast<int>(lines.size())) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Line index out of range in file: " + file_path);
	return;
    }

    std::string &target = lines[line_num];
    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line (occurrence " +
						std::to_string(occurrence) +
						"): " + target);
    }

    size_t colon_pos = target.find(':');
    if (colon_pos != std::string::npos) {
	std::string prefix = target.substr(0, colon_pos + 1);
	target = prefix + " " + new_value;
    }

    write_file_lines(file_path, lines);

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

void modify_yaml_list_entry(const std::string &file_path,
			    const std::string &parent_key,
			    const std::string &new_value, bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return;
    }

    // Find the value node for the parent key (should be a sequence)
    YAML::Node list_node;
    if (!find_yaml_value_node(root, parent_key, list_node)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Parent key not found: " + parent_key +
			       " in file: " + file_path);
	return;
    }

    if (!list_node.IsSequence() || list_node.size() == 0) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Key " + parent_key +
			       " is not a non-empty sequence in: " + file_path);
	return;
    }

    // Get the line number of the first list element
    int line_num = list_node[0].Mark().line;
    if (line_num < 0) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Could not determine line for list entry under: " +
			       parent_key);
	return;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (lines.empty()) {
	return;
    }

    if (line_num >= static_cast<int>(lines.size())) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Line index out of range in file: " + file_path);
	return;
    }

    std::string &target = lines[line_num];
    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "Replacing list item: " + target);
    }

    // Find the "- " marker and replace the value after it
    size_t dash_pos = target.find("- ");
    if (dash_pos != std::string::npos) {
	target = target.substr(0, dash_pos + 2) + new_value;
    }

    write_file_lines(file_path, lines);

    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "File modified successfully.");
    }
}

// --- helpers shared by gNB_plugin and UE_plugin ---

int run_command(const std::vector<std::string> &argv,
		const std::map<std::string, std::string> &extra_env,
		bool quiet) {
    if (argv.empty()) {
	return -1;
    }

    // argv for execvp
    std::vector<char *> c_argv;
    for (const auto &a : argv) {
	c_argv.push_back(const_cast<char *>(a.c_str()));
    }
    c_argv.push_back(nullptr);

    // environment = current environment with the overrides applied
    std::map<std::string, std::string> env_map;
    for (char **e = environ; e && *e; ++e) {
	const char *eq = std::strchr(*e, '=');
	if (eq) {
	    env_map[std::string(*e, eq - *e)] = std::string(eq + 1);
	}
    }
    for (const auto &kv : extra_env) {
	env_map[kv.first] = kv.second;
    }
    std::vector<std::string> env_strings;
    for (const auto &kv : env_map) {
	env_strings.push_back(kv.first + "=" + kv.second);
    }
    std::vector<char *> c_env;
    for (const auto &e : env_strings) {
	c_env.push_back(const_cast<char *>(e.c_str()));
    }
    c_env.push_back(nullptr);

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    if (quiet) {
	posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/dev/null",
					 O_WRONLY, 0);
	posix_spawn_file_actions_addopen(&actions, STDERR_FILENO, "/dev/null",
					 O_WRONLY, 0);
    }

    pid_t pid;
    int rc = posix_spawnp(&pid, c_argv[0], &actions, nullptr, c_argv.data(),
			  c_env.data());
    posix_spawn_file_actions_destroy(&actions);
    if (rc != 0) {
	RoboSimLogger::Log(LogLevel::ERR, "Could not run '" + argv[0] +
					      "': " + std::strerror(rc));
	return -1;
    }

    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
	if (errno != EINTR) {
	    return -1;
	}
    }
    if (WIFEXITED(status)) {
	return WEXITSTATUS(status);
    }
    return -1;
}

bool is_valid_ipv4(const std::string &ip) {
    in_addr addr;
    return inet_pton(AF_INET, ip.c_str(), &addr) == 1;
}

bool is_safe_image_name(const std::string &s) {
    return std::all_of(s.begin(), s.end(), [](unsigned char c) {
	return std::isalnum(c) != 0 || c == '_' || c == '.' || c == '/' ||
	       c == ':' || c == '@' || c == '-';
    });
}

bool is_safe_args(const std::string &s) {
    return std::all_of(s.begin(), s.end(), [](unsigned char c) {
	return std::isalnum(c) != 0 || c == '_' || c == '.' || c == '/' ||
	       c == ':' || c == '=' || c == '-' || c == ' ' || c == '[' ||
	       c == ']';
    });
}

bool is_decimal_string(const std::string &s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
	return std::isdigit(c) != 0;
    });
}

bool is_number_string(const std::string &s) {
    if (is_decimal_string(s)) {
	return true;
    }
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
	return std::all_of(s.begin() + 2, s.end(), [](unsigned char c) {
	    return std::isxdigit(c) != 0;
	});
    }
    return false;
}

std::string sanitize_name(const std::string &name, bool keep_case) {
    std::string out;
    for (unsigned char c : name) {
	if (std::isalnum(c) || c == '-' || c == '_') {
	    out += static_cast<char>(keep_case ? c : std::tolower(c));
	} else {
	    out += '_';
	}
    }
    return out;
}

bool copy_file(const std::string &src, const std::string &dst) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path dst_path(dst);
    if (dst_path.has_parent_path()) {
	fs::create_directories(dst_path.parent_path(), ec);
	if (ec) {
	    RoboSimLogger::Log(LogLevel::ERR, "Cannot create directory for " +
						  dst + ": " + ec.message());
	    return false;
	}
    }
    // Copy the content (not the inode) so an already bind-mounted file keeps
    // pointing to the new content.
    std::ifstream in(src, std::ios::binary);
    if (!in) {
	RoboSimLogger::Log(LogLevel::ERR, "Cannot read file: " + src);
	return false;
    }
    std::ofstream out(dst, std::ios::binary | std::ios::trunc);
    if (!out) {
	RoboSimLogger::Log(LogLevel::ERR, "Cannot write file: " + dst);
	return false;
    }
    out << in.rdbuf();
    out.close();
    return static_cast<bool>(out);
}

std::string resolve_template(const std::string &conf_dir,
			     const std::string &prefix,
			     const std::string &cn_type,
			     const std::string &explicit_name) {
    namespace fs = std::filesystem;
    std::vector<std::string> candidates;
    if (!explicit_name.empty()) {
	candidates.push_back(explicit_name);
    } else {
	candidates.push_back(prefix + "." + sanitize_name(cn_type, true) +
			     ".yaml");
	candidates.push_back(prefix + ".yaml");
    }
    for (const auto &c : candidates) {
	// the template must live directly in conf_dir
	if (c.find('/') != std::string::npos) {
	    continue;
	}
	const fs::path p = fs::path(conf_dir) / c;
	if (fs::is_regular_file(p)) {
	    return p.string();
	}
    }
    return "";
}

// Finds the child "key" (or numeric index) of a node without creating nodes.
// Returns false if there is none; line receives the line of the key (maps) or
// of the element (sequences).
static bool yaml_child(const YAML::Node &parent, const std::string &key,
		       YAML::Node &child, int &line) {
    if (parent.IsMap()) {
	for (auto it = parent.begin(); it != parent.end(); ++it) {
	    std::string k;
	    try {
		k = it->first.as<std::string>();
	    } catch (...) {
		continue;
	    }
	    if (k == key) {
		child = it->second;
		line = it->first.Mark().line;
		return true;
	    }
	}
    } else if (parent.IsSequence() && is_decimal_string(key)) {
	const size_t idx = std::stoul(key);
	if (idx < parent.size()) {
	    child = parent[idx];
	    line = child.Mark().line;
	    return true;
	}
    }
    return false;
}

bool modify_yaml_path(const std::string &file_path,
		      const std::vector<std::string> &path,
		      const std::string &new_value, bool debug,
		      bool must_exist) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return false;
    }

    std::string path_str;
    YAML::Node node = root;
    int line = -1;
    for (const auto &elem : path) {
	path_str += "/" + elem;
	YAML::Node child;
	if (!yaml_child(node, elem, child, line)) {
	    if (must_exist) {
		RoboSimLogger::Log(LogLevel::ERR,
				   "Path not found in YAML: " + path_str +
				       " in file: " + file_path);
	    }
	    return false;
	}
	node = child;
    }
    // a one-line flow sequence ("[11]") is replaced as a whole, like a scalar
    if (!node.IsScalar() &&
	!(node.IsSequence() && node.Style() == YAML::EmitterStyle::Flow)) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Path is not a scalar in YAML: " + path_str +
			       " in file: " + file_path);
	return false;
    }

    std::vector<std::string> lines = read_file_lines(file_path);
    if (line < 0 || line >= static_cast<int>(lines.size())) {
	return false;
    }
    std::string &target = lines[line];
    const size_t colon_pos = target.find(':');
    if (colon_pos == std::string::npos) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Value of " + path_str +
			       " is not written as 'key: value' on one line"
			       " in file: " +
			       file_path);
	return false;
    }
    if (debug) {
	RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + target);
    }
    target = target.substr(0, colon_pos + 1) + " " + new_value;
    write_file_lines(file_path, lines);
    return true;
}

static void collect_yaml_key_lines(const YAML::Node &node,
				   const std::string &key,
				   std::vector<int> &lines) {
    if (node.IsMap()) {
	for (auto it = node.begin(); it != node.end(); ++it) {
	    try {
		if (it->first.as<std::string>() == key &&
		    it->second.IsScalar()) {
		    lines.push_back(it->first.Mark().line);
		}
	    } catch (...) {
	    }
	    collect_yaml_key_lines(it->second, key, lines);
	}
    } else if (node.IsSequence()) {
	for (size_t i = 0; i < node.size(); ++i) {
	    collect_yaml_key_lines(node[i], key, lines);
	}
    }
}

int modify_yaml_all(const std::string &file_path, const std::string &key,
		    const std::string &new_value, bool debug) {
    YAML::Node root;
    try {
	root = YAML::LoadFile(file_path);
    } catch (const YAML::Exception &e) {
	RoboSimLogger::Log(LogLevel::ERR,
			   "Error parsing YAML file: " + file_path + " - " +
			       std::string(e.what()));
	return 0;
    }
    std::vector<int> key_lines;
    collect_yaml_key_lines(root, key, key_lines);
    if (key_lines.empty()) {
	RoboSimLogger::Log(LogLevel::ERR, "Key not found in YAML: " + key +
					      " in file: " + file_path);
	return 0;
    }
    std::vector<std::string> lines = read_file_lines(file_path);
    int changed = 0;
    for (int l : key_lines) {
	if (l < 0 || l >= static_cast<int>(lines.size())) {
	    continue;
	}
	const size_t colon_pos = lines[l].find(':');
	if (colon_pos == std::string::npos) {
	    continue;
	}
	if (debug) {
	    RoboSimLogger::Log(LogLevel::DEBUG, "Matched Line: " + lines[l]);
	}
	lines[l] = lines[l].substr(0, colon_pos + 1) + " " + new_value;
	++changed;
    }
    write_file_lines(file_path, lines);
    return changed;
}

bool generate_gnb_config(const std::string &template_path,
			 const std::string &out_path, const GnbConfigParams &p,
			 bool debug) {
    if (!copy_file(template_path, out_path)) {
	return false;
    }

    const std::vector<std::string> gnb = {"gNBs", "0"};
    auto in_gnb = [&](std::initializer_list<std::string> tail) {
	std::vector<std::string> v = gnb;
	v.insert(v.end(), tail.begin(), tail.end());
	return v;
    };

    modify_yaml_list_entry(out_path, "Active_gNBs", p.model_name, debug);
    modify_yaml_path(out_path, in_gnb({"gNB_name"}), p.model_name, debug);

    std::string gnb_id = p.gnb_id;
    if (gnb_id.empty()) {
	gnb_id = extractAndConvertToHex(p.model_name);
    }
    if (gnb_id.empty()) {
	RoboSimLogger::Log(LogLevel::WARN,
			   "No gNB_ID derivable from '" + p.model_name +
			       "', keeping the value of the template");
    } else {
	modify_yaml_path(out_path, in_gnb({"gNB_ID"}), gnb_id, debug);
    }

    modify_dockerC(out_path, "GNB_IPV4_ADDRESS_FOR_NG_AMF", p.ip_gnb, debug);
    modify_dockerC(out_path, "GNB_IPV4_ADDRESS_FOR_NGU", p.ngu_ip, debug);
    // every PLMN (own cell and neighbour cells) follows the SDF values
    modify_yaml_all(out_path, "mcc", p.mcc, debug);
    modify_yaml_all(out_path, "mnc", p.mnc, debug);
    modify_dockerC(out_path, "ipv4", p.ip_amf, debug);

    if (!p.pci.empty()) {
	modify_yaml_path(out_path,
			 in_gnb({"servingCellConfigCommon", "0", "physCellId"}),
			 p.pci, debug);
    }
    if (!p.nr_cellid.empty()) {
	modify_yaml_path(out_path, in_gnb({"nr_cellid"}), p.nr_cellid, debug);
    }
    if (!p.ssb_bitmap.empty()) {
	modify_yaml_path(out_path,
			 in_gnb({"servingCellConfigCommon", "0",
				 "ssb_PositionsInBurst_Bitmap"}),
			 p.ssb_bitmap, debug);
    }
    if (!p.rfsim_server_ip.empty()) {
	modify_yaml_path(out_path, {"rfsimulator", "serveraddr"},
			 p.rfsim_server_ip, debug, false);
    }
    if (!p.trp_id.empty()) {
	const auto pos = [&](const std::string &key, const std::string &v) {
	    modify_yaml_path(out_path, {"positioning_config", "0", key},
			     "[" + v + "]", debug);
	};
	pos("TRPIDs", p.trp_id);
	pos("TRPxAxis", p.trp_x_mm);
	pos("TRPyAxis", p.trp_y_mm);
	pos("TRPzAxis", p.trp_z_mm);
	modify_yaml_path(out_path, {"positioning_config", "0", "isServinggNB"},
			 p.serving_gnb ? "1" : "0", debug);
    }
    return true;
}

bool generate_ue_config(const std::string &template_path,
			const std::string &out_path, const UeConfigParams &p,
			bool debug) {
    if (!copy_file(template_path, out_path)) {
	return false;
    }
    modify_dockerC(out_path, "imsi", p.imsi, debug);
    modify_dockerC(out_path, "key", p.key, debug);
    modify_dockerC(out_path, "opc", p.opc, debug);
    modify_dockerC(out_path, "dnn", p.dnn, debug);
    modify_dockerC(out_path, "nssai_sst", p.nssai_sst, debug);
    modify_or_comment_dockerC(out_path, "nssai_sd", p.nssai_sd, debug);
    return true;
}

std::string build_gnb_extra_args(const std::string &rfsim_server_ip,
				 const std::string &telnet_port,
				 const std::string &ip_gnb) {
    std::string args;
    if (!rfsim_server_ip.empty()) {
	args += " --rfsimulator.serveraddr " + rfsim_server_ip;
    }
    if (!telnet_port.empty() && telnet_port != "0") {
	args += " --telnetsrv --telnetsrv.shrmod ci --telnetsrv.listenaddr " +
		ip_gnb + " --telnetsrv.listenport " + telnet_port;
    }
    return args;
}

bool GetOptionalParamIfPresent(sdf::ElementPtr sdfClone,
			       const std::string &paramName,
			       std::string &paramValue) {
    if (!sdfClone->HasElement(paramName)) {
	return false;
    }
    auto sdfElem = sdfClone->GetElement(paramName);
    if (!sdfElem) {
	return false;
    }
    paramValue = sdfElem->Get<std::string>();
    if (paramValue.empty()) {
	return false;
    }
    RoboSimLogger::Log(LogLevel::INFO, paramName + " is: " + paramValue);
    return true;
}

bool try_string_to_bool(const std::string &str, bool &value) {
    try {
	value = string_to_bool(str);
	return true;
    } catch (const std::invalid_argument &) {
	return false;
    }
}

std::string expand_env_vars(const std::string &in) {
    std::string out;
    for (size_t i = 0; i < in.size(); ++i) {
	if (in[i] != '$' || i + 1 >= in.size()) {
	    out += in[i];
	    continue;
	}
	std::string name;
	size_t next = i + 1;
	if (in[next] == '{') {
	    const size_t close = in.find('}', next);
	    if (close == std::string::npos) {
		out += in[i];
		continue;
	    }
	    name = in.substr(next + 1, close - next - 1);
	    next = close + 1;
	} else {
	    while (next < in.size() &&
		   (std::isalnum(static_cast<unsigned char>(in[next])) ||
		    in[next] == '_')) {
		name += in[next++];
	    }
	    if (name.empty()) {
		out += in[i];
		continue;
	    }
	}
	if (const char *v = std::getenv(name.c_str())) {
	    out += v;
	}
	i = next - 1;
    }
    return out;
}
