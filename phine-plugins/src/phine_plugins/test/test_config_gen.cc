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

// Stand-alone test (no Gazebo, no docker) of the config generation helpers used
// by gNB_plugin and UE_plugin.
// Usage: test_config_gen <dir with the oai/conf templates>

#include "../src/aux_functions.hh"
#include <filesystem>
#include <iostream>

static int failures = 0;
#define CHECK(cond)                                                            \
    do {                                                                       \
	if (!(cond)) {                                                         \
	    std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " #cond  \
		      << std::endl;                                            \
	    ++failures;                                                        \
	}                                                                      \
    } while (0)

static std::string slurp(const std::string &p) {
    std::ifstream f(p);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static void test_helpers() {
    CHECK(extractAndConvertToHex("gNB1") == "0x1");
    CHECK(extractAndConvertToHex("gNB26") == "0x1A");
    CHECK(extractAndConvertToHex("gNB").empty());
    CHECK(extractAndConvertToHex("gNB99999999999").empty());
    CHECK(sanitize_name("gNB1") == "gnb1");
    CHECK(sanitize_name("a b/c", true) == "a_b_c");
    CHECK(is_valid_ipv4("192.168.70.160") && !is_valid_ipv4("192.168.70.256") &&
	  !is_valid_ipv4("a;b") && !is_valid_ipv4(""));
    CHECK(is_decimal_string("12") && !is_decimal_string("") &&
	  !is_decimal_string("1a"));
    CHECK(is_safe_image_name("robosim/oai-gnb:pos") && is_safe_image_name("") &&
	  !is_safe_image_name("a;b") && !is_safe_image_name("a b"));
    CHECK(is_safe_args("--telnetsrv --band 78") && is_safe_args("") &&
	  !is_safe_args("a;b") && !is_safe_args("$(x)") &&
	  !is_safe_args("a|b"));
    CHECK(is_number_string("0xe00") && is_number_string("7") &&
	  !is_number_string("0x") && !is_number_string("0xg1"));
    CHECK(generate_ips_from_subnet("10.0.0.0/24").size() == 254);
    CHECK(generate_ips_from_subnet("10.0.0.0/28").size() == 14);
    CHECK(generate_ips_from_subnet("10.0.0.0/0").empty());
    CHECK(generate_ips_from_subnet("10.0.0.0/x").empty());
    CHECK(generate_ips_from_subnet("10.0.0.0").empty());
    setenv("RS5G_X", "/app", 1);
    CHECK(expand_env_vars("${RS5G_X}/nav_stack") == "/app/nav_stack");
    CHECK(expand_env_vars("$RS5G_X/n") == "/app/n");
    CHECK(expand_env_vars("a$").size() == 2 &&
	  expand_env_vars("${nope_x}z") == "z");
    bool b = false;
    CHECK(try_string_to_bool("True", b) && b);
    CHECK(!try_string_to_bool("maybe", b));
    CHECK(build_gnb_extra_args("", "", "1.2.3.4").empty());
    CHECK(build_gnb_extra_args("", "0", "1.2.3.4").empty());
    CHECK(build_gnb_extra_args("192.168.70.150", "9090", "192.168.70.160") ==
	  " --rfsimulator.serveraddr 192.168.70.150 --telnetsrv "
	  "--telnetsrv.shrmod"
	  " ci --telnetsrv.listenaddr 192.168.70.160 --telnetsrv.listenport "
	  "9090");
    // no shell involved, environment is passed, exit status is returned
    CHECK(run_command({"sh", "-c", "test \"$RS5G_T\" = 'a b;c'"},
		      {{"RS5G_T", "a b;c"}}) == 0);
    CHECK(run_command({"sh", "-c", "exit 3"}) == 3);
    CHECK(run_command({"/nonexistent/binary"}, {}, true) != 0);
}

static void test_gnb(const std::string &conf, const std::string &tmp) {
    namespace fs = std::filesystem;
    const std::string ho = conf + "/gNB_config.oai_ho.yaml";
    const std::string before = slurp(ho);

    CHECK(resolve_template(conf, "gNB_config", "oai", "") ==
	  conf + "/gNB_config.oai.yaml");
    CHECK(resolve_template(conf, "gNB_config", "free5gc", "") ==
	  conf + "/gNB_config.yaml");
    CHECK(resolve_template(conf, "gNB_config", "oai",
			   "gNB_config.oai_ho.yaml") == ho);
    CHECK(resolve_template(conf, "gNB_config", "oai", "nope.yaml").empty());
    CHECK(resolve_template(conf, "gNB_config", "oai", "../x.yaml").empty());

    struct Case {
	const char *name, *id, *ip, *pci, *cell, *ssb;
    } cases[] = {{"gNB1", "0xe00", "192.168.70.160", "0", "12345678", "1"},
		 {"gNB2", "0xe01", "192.168.70.161", "1", "11111111", "2"}};
    for (const auto &c : cases) {
	GnbConfigParams p;
	p.model_name = c.name;
	p.gnb_id = c.id;
	p.ip_gnb = p.ngu_ip = c.ip;
	p.ip_amf = "192.168.70.132";
	p.mcc = "001";
	p.mnc = "01";
	p.pci = c.pci;
	p.nr_cellid = c.cell;
	p.ssb_bitmap = c.ssb;
	p.rfsim_server_ip = "192.168.70.150";
	const std::string out = tmp + "/runtime/gNB_config." + c.name + ".yaml";
	CHECK(generate_gnb_config(ho, out, p, false));
	YAML::Node y = YAML::LoadFile(out);
	CHECK(y["Active_gNBs"][0].as<std::string>() == c.name);
	auto g = y["gNBs"][0];
	CHECK(g["gNB_name"].as<std::string>() == c.name);
	CHECK(g["gNB_ID"].as<std::string>() == c.id);
	CHECK(g["nr_cellid"].as<std::string>() == c.cell);
	auto s = g["servingCellConfigCommon"][0];
	CHECK(s["physCellId"].as<std::string>() == c.pci);
	CHECK(s["ssb_PositionsInBurst_Bitmap"].as<std::string>() == c.ssb);
	CHECK(s["absoluteFrequencySSB"].as<std::string>() == "641280");
	CHECK(g["NETWORK_INTERFACES"]["GNB_IPV4_ADDRESS_FOR_NG_AMF"]
		  .as<std::string>() == c.ip);
	CHECK(g["NETWORK_INTERFACES"]["GNB_IPV4_ADDRESS_FOR_NGU"]
		  .as<std::string>() == c.ip);
	CHECK(g["amf_ip_address"][0]["ipv4"].as<std::string>() ==
	      "192.168.70.132");
	CHECK(y["rfsimulator"]["serveraddr"].as<std::string>() ==
	      "192.168.70.150");
	// both neighbour entries survive untouched (own cell id is not
	// overwritten in the neighbour list)
	auto nl = g["neighbour_list"];
	CHECK(nl.size() == 2);
	CHECK(nl[0]["nr_cellid"].as<std::string>() == "12345678");
	CHECK(nl[1]["nr_cellid"].as<std::string>() == "11111111");
	CHECK(nl[0]["neighbour_cell_configuration"][0]["gNB_ID"]
		  .as<std::string>() == "0xe01");
	CHECK(nl[1]["neighbour_cell_configuration"][0]["physical_cellId"]
		  .as<std::string>() == "0");
	CHECK(y["nr_measurement_configuration"]["A3"][0]["offset"]
		  .as<std::string>() == "10");
    }

    // PLMN override reaches the neighbour cells, gNB_ID derived from the name
    GnbConfigParams p;
    p.model_name = "gNB7";
    p.ip_gnb = p.ngu_ip = "10.1.1.1";
    p.ip_amf = "10.1.1.2";
    p.mcc = "208";
    p.mnc = "93";
    const std::string out = tmp + "/runtime/gNB_config.gNB7.yaml";
    CHECK(generate_gnb_config(ho, out, p, false));
    YAML::Node y = YAML::LoadFile(out);
    CHECK(y["gNBs"][0]["gNB_ID"].as<std::string>() == "0x7");
    CHECK(y["gNBs"][0]["plmn_list"][0]["mcc"].as<std::string>() == "208");
    CHECK(y["gNBs"][0]["neighbour_list"][0]["neighbour_cell_configuration"][0]
	   ["plmn"]["mnc"]
	       .as<std::string>() == "93");
    // unset optional values keep the template
    CHECK(y["gNBs"][0]["servingCellConfigCommon"][0]["physCellId"]
	      .as<std::string>() == "0");

    // the template itself is never touched
    CHECK(slurp(ho) == before);

    // every shipped gNB template must still be generated correctly
    for (const char *t : {"gNB_config.yaml", "gNB_config.oai.yaml"}) {
	GnbConfigParams q = p;
	q.model_name = "gNB1";
	q.pci = "3";
	const std::string o = tmp + "/runtime/t." + t;
	CHECK(generate_gnb_config(conf + "/" + t, o, q, false));
	YAML::Node z = YAML::LoadFile(o);
	CHECK(z["gNBs"][0]["servingCellConfigCommon"][0]["physCellId"]
		  .as<std::string>() == "3");
	CHECK(z["gNBs"][0]["plmn_list"][0]["mcc"].as<std::string>() == "208");
    }
    // frequencies: oai template must be the one matching UE -C 3619200000
    CHECK(
	YAML::LoadFile(
	    conf + "/gNB_config.oai.yaml")["gNBs"][0]["servingCellConfigCommon"]
					  [0]["absoluteFrequencySSB"]
					      .as<std::string>() == "641280");
    CHECK(YAML::LoadFile(
	      conf + "/gNB_config.yaml")["gNBs"][0]["servingCellConfigCommon"]
					[0]["absoluteFrequencySSB"]
					    .as<std::string>() == "621312");
}

static void test_ue(const std::string &conf, const std::string &tmp) {
    const std::string tmpl = conf + "/UE_config.yaml";
    const std::string before = slurp(tmpl);
    UeConfigParams p{"001010000000101",
		     "fec86ba6eb707ed08905757b1bb44b8f",
		     "C42449363BBAD02B66D16BC975D77CC1",
		     "oai",
		     "1",
		     "no"};
    const std::string out = tmp + "/runtime/UE_config.1.yaml";
    CHECK(generate_ue_config(tmpl, out, p, false));
    YAML::Node y = YAML::LoadFile(out);
    CHECK(y["uicc0"]["imsi"].as<std::string>() == "001010000000101");
    CHECK(y["uicc0"]["dnn"].as<std::string>() == "oai");
    CHECK(!y["uicc0"]["nssai_sd"]);
    // a second run (sd re-enabled) works from the pristine template
    p.nssai_sd = "66051";
    CHECK(generate_ue_config(tmpl, out, p, false));
    y = YAML::LoadFile(out);
    CHECK(y["uicc0"]["nssai_sd"].as<std::string>() == "66051");
    CHECK(slurp(tmpl) == before);
}

// localization (positioning) templates: TRP id / position / serving flag are
// set per gNB
static void test_loc(const std::string &conf, const std::string &tmp) {
    const std::string gt = conf + "/gNB_config.oai_loc.yaml";
    const std::string ut = conf + "/UE_config.oai_loc.yaml";
    if (!std::filesystem::exists(gt)) {
	return; // the host demo directory has no localization templates
    }
    const std::string before = slurp(gt);
    GnbConfigParams p;
    p.model_name = "gNB3";
    p.gnb_id = "0xe05";
    p.ip_gnb = p.ngu_ip = "192.168.70.156";
    p.ip_amf = "192.168.70.132";
    p.mcc = "208";
    p.mnc = "95";
    p.pci = "2";
    p.nr_cellid = "918785";
    p.ssb_bitmap = "1";
    p.rfsim_server_ip = "192.168.70.150";
    p.trp_id = "13";
    p.trp_x_mm = "12000";
    p.trp_y_mm = "16000";
    p.trp_z_mm = "0";
    p.serving_gnb = false;
    const std::string out = tmp + "/runtime/gNB_config.loc3.yaml";
    CHECK(generate_gnb_config(gt, out, p, false));
    YAML::Node y = YAML::LoadFile(out);
    auto g = y["gNBs"][0];
    CHECK(g["gNB_ID"].as<std::string>() == "0xe05");
    CHECK(g["nr_cellid"].as<std::string>() == "918785");
    CHECK(g["plmn_list"][0]["mcc"].as<std::string>() == "208");
    CHECK(g["do_SRS"].as<std::string>() == "periodic");
    auto pc = y["positioning_config"][0];
    CHECK(pc["TRPIDs"].size() == 1 && pc["TRPIDs"][0].as<int>() == 13);
    CHECK(pc["TRPxAxis"][0].as<int>() == 12000);
    CHECK(pc["TRPyAxis"][0].as<int>() == 16000);
    CHECK(pc["TRPzAxis"][0].as<int>() == 0);
    CHECK(pc["isServinggNB"].as<int>() == 0);
    CHECK(pc["NumTRPs"].as<int>() == 1);
    // rfsim options are command line arguments (the YAML reader crashes on an
    // rfsimulator: block)
    CHECK(!y["rfsimulator"]);
    CHECK(y["channelmod"]["modellist_rfsimu_1"].size() == 2);
    // serving gNB, and no TRP parameters = template untouched
    p.trp_id = "11";
    p.trp_x_mm = p.trp_y_mm = "0";
    p.serving_gnb = true;
    CHECK(generate_gnb_config(gt, out, p, false));
    y = YAML::LoadFile(out);
    CHECK(y["positioning_config"][0]["isServinggNB"].as<int>() == 1);
    CHECK(y["positioning_config"][0]["TRPIDs"][0].as<int>() == 11);
    p.trp_id.clear();
    CHECK(generate_gnb_config(gt, out, p, false));
    CHECK(
	YAML::LoadFile(out)["positioning_config"][0]["TRPxAxis"][0].as<int>() ==
	0);
    CHECK(slurp(gt) == before);

    UeConfigParams u{"208950000000031",
		     "0C0A34601D4F07677303652C0462535B",
		     "63bfa50ee6523365ff14c1f45f88737d",
		     "oai",
		     "1",
		     "no"};
    const std::string uo = tmp + "/runtime/UE_config.loc.yaml";
    CHECK(generate_ue_config(ut, uo, u, false));
    YAML::Node z = YAML::LoadFile(uo);
    CHECK(z["uicc0"]["imsi"].as<std::string>() == "208950000000031");
    CHECK(!z["rfsimulator"]);
    CHECK(z["channelmod"]["modellist_rfsimu_1"].size() == 2);
}

int main(int argc, char **argv) {
    if (argc < 2) {
	std::cerr << "usage: " << argv[0] << " <conf dir>" << std::endl;
	return 2;
    }
    const std::string tmp =
	(std::filesystem::temp_directory_path() / "rs5g_cfg_test").string();
    std::filesystem::remove_all(tmp);
    std::filesystem::create_directories(tmp);
    test_helpers();
    test_gnb(argv[1], tmp);
    test_ue(argv[1], tmp);
    test_loc(argv[1], tmp);
    std::filesystem::remove_all(tmp);
    std::cout << (failures ? "FAILED" : "ALL TESTS PASSED") << std::endl;
    return failures ? 1 : 0;
}
