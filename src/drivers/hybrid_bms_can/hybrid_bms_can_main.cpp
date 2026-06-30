/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "hybrid_bms_can.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>

#include <stdlib.h>
#include <string.h>

static HybridBmsCan *g_hybrid_bms_can = nullptr;

extern "C" __EXPORT int hybrid_bms_can_main(int argc, char *argv[]);

static void usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
CAN FD driver and simulator for the 100S1P hybrid power battery protocol.

The driver has two modes:
- fc: flight-controller side. Receives BMS frames, publishes battery_status, and can send control commands.
- sim: battery simulator side. Replies to control commands and periodically publishes fixed test data.

### Examples
$ hybrid_bms_can start -m fc -d can0
$ hybrid_bms_can start -m sim -d can0
$ hybrid_bms_can control 1 1 0x0f
$ hybrid_bms_can status
$ hybrid_bms_can stop
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hybrid_bms_can", "driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start the module");
	PRINT_MODULE_USAGE_PARAM_STRING('m', "fc", "fc|sim", "Mode", false);
	PRINT_MODULE_USAGE_PARAM_STRING('d', "can0", nullptr, "CAN interface", true);
	PRINT_MODULE_USAGE_PARAM_INT('p', 200, 20, 5000, "Simulator publish period in ms", true);
	PRINT_MODULE_USAGE_COMMAND_DESCR("control", "Send control: control <flight 0|1> <power 0|1> <channel_mask>");
	PRINT_MODULE_USAGE_COMMAND_DESCR("status", "Print status");
	PRINT_MODULE_USAGE_COMMAND_DESCR("stop", "Stop the module");
}

static HybridBmsCan::Mode parse_mode(const char *mode)
{
	if (strcmp(mode, "fc") == 0) {
		return HybridBmsCan::Mode::FlightController;
	}

	if (strcmp(mode, "sim") == 0) {
		return HybridBmsCan::Mode::Simulator;
	}

	return HybridBmsCan::Mode::None;
}

int hybrid_bms_can_main(int argc, char *argv[])
{
	if (argc < 2) {
		usage();
		return 1;
	}

	const char *verb = argv[1];

	if (strcmp(verb, "start") == 0) {
		if (g_hybrid_bms_can != nullptr && g_hybrid_bms_can->is_running()) {
			PX4_WARN("already running");
			return 1;
		}

		const char *mode_string = "fc";
		const char *device = "can0";
		uint32_t sim_period_ms = 200;

		int myoptind = 1;
		int ch;
		const char *myoptarg = nullptr;

		while ((ch = px4_getopt(argc, argv, "m:d:p:", &myoptind, &myoptarg)) != EOF) {
			switch (ch) {
			case 'm':
				mode_string = myoptarg;
				break;

			case 'd':
				device = myoptarg;
				break;

			case 'p':
				sim_period_ms = strtoul(myoptarg, nullptr, 10);
				break;

			default:
				usage();
				return 1;
			}
		}

		const HybridBmsCan::Mode mode = parse_mode(mode_string);

		if (mode == HybridBmsCan::Mode::None) {
			PX4_ERR("invalid mode: %s", mode_string);
			usage();
			return 1;
		}

		if (sim_period_ms < 20 || sim_period_ms > 5000) {
			PX4_ERR("invalid period: %lu ms", static_cast<unsigned long>(sim_period_ms));
			return 1;
		}

		if (g_hybrid_bms_can == nullptr) {
			g_hybrid_bms_can = new HybridBmsCan();

			if (g_hybrid_bms_can == nullptr) {
				PX4_ERR("allocation failed");
				return 1;
			}
		}

		if (g_hybrid_bms_can->start(mode, device, sim_period_ms) != PX4_OK) {
			delete g_hybrid_bms_can;
			g_hybrid_bms_can = nullptr;
			return 1;
		}

		return 0;
	}

	if (strcmp(verb, "control") == 0) {
		if (argc != 5) {
			PX4_ERR("usage: hybrid_bms_can control <flight 0|1> <power 0|1> <channel_mask>");
			return 1;
		}

		if (g_hybrid_bms_can == nullptr || !g_hybrid_bms_can->is_running()) {
			PX4_ERR("not running");
			return 1;
		}

		const bool flight_state = strtoul(argv[2], nullptr, 0) != 0;
		const bool pack_power = strtoul(argv[3], nullptr, 0) != 0;
		const uint8_t channel_mask = static_cast<uint8_t>(strtoul(argv[4], nullptr, 0));
		g_hybrid_bms_can->request_control(flight_state, pack_power, channel_mask);
		return 0;
	}

	if (strcmp(verb, "status") == 0) {
		if (g_hybrid_bms_can == nullptr) {
			PX4_INFO("not created");
			return 1;
		}

		g_hybrid_bms_can->print_status();
		return 0;
	}

	if (strcmp(verb, "stop") == 0) {
		if (g_hybrid_bms_can == nullptr || !g_hybrid_bms_can->is_running()) {
			PX4_WARN("not running");
			return 1;
		}

		g_hybrid_bms_can->stop();
		return 0;
	}

	if (strcmp(verb, "destroy") == 0) {
		delete g_hybrid_bms_can;
		g_hybrid_bms_can = nullptr;
		return 0;
	}

	usage();
	return 1;
}
