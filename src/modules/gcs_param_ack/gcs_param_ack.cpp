#include "gcs_param_ack.hpp"
#include <parameters/param.h>
#include <px4_platform_common/log.h>
#include <inttypes.h>

// Define static parameter whitelist
const char *GcsParamAck::PARAM_WHITELIST_ARRAY[] = {
	"SWARM_GROUP_ID",
	"SWARM_SET_LEADER",
	"SWARM_X_OFFSET",
	"SWARM_Y_OFFSET",
	"SWARM_Z_OFFSET"
};

GcsParamAck::GcsParamAck() : ModuleBase(), ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	// Initialize parameter cache
	for (int i = 0; i < WHITELIST_SIZE; i++) {
		_param_cache[i].param = param_find_no_notification(PARAM_WHITELIST_ARRAY[i]);
		_param_cache[i].initialized = false;
		_param_cache[i].last_value = 0;
	}
}

GcsParamAck::~GcsParamAck()
{
	perf_free(_loop_perf);
}

bool GcsParamAck::init()
{
	ScheduleOnInterval(10000);  // Run at 10 Hz (in microseconds)
	return true;
}

int GcsParamAck::print_status()
{
	perf_print_counter(_loop_perf);
	PX4_INFO("GCS Parameter ACK module running");
	return 0;
}

void GcsParamAck::Run()
{
	perf_begin(_loop_perf);

	// Check for parameter updates
	parameter_update_s param_update;

	if (_param_update_sub.update(&param_update)) {
		// A parameter has been updated, check all parameters in whitelist
		for (int i = 0; i < WHITELIST_SIZE; i++) {
			if (_param_cache[i].param == PARAM_INVALID) {
				continue;  // Parameter doesn't exist
			}

			uint32_t current_value = 0;

			if (get_param_value(PARAM_WHITELIST_ARRAY[i], current_value)) {
				// If this is the first time seeing this parameter, just cache it
				if (!_param_cache[i].initialized) {
					_param_cache[i].last_value = current_value;
					_param_cache[i].initialized = true;
					continue;
				}

				// Check if value has changed
				if (_param_cache[i].last_value != current_value) {
					uint32_t old_value = _param_cache[i].last_value;
					uint32_t new_value = current_value;

					// Update cache
					_param_cache[i].last_value = current_value;

					// Publish acknowledgment and log
					publish_ack(PARAM_WHITELIST_ARRAY[i], old_value, new_value, true);
				}
			}
		}
	}

	perf_end(_loop_perf);
}

bool GcsParamAck::is_param_in_whitelist(const char *param_name)
{
	for (int i = 0; i < WHITELIST_SIZE; i++) {
		if (strcmp(param_name, PARAM_WHITELIST_ARRAY[i]) == 0) {
			return true;
		}
	}
	return false;
}

bool GcsParamAck::get_param_value(const char *param_name, uint32_t &value)
{
	param_t param = param_find_no_notification(param_name);

	if (param == PARAM_INVALID) {
		return false;
	}

	param_type_t type = param_type(param);

	if (type == PARAM_TYPE_INT32) {
		int32_t int_val;
		if (param_get(param, &int_val) == 0) {
			value = static_cast<uint32_t>(int_val);
			return true;
		}
	} else if (type == PARAM_TYPE_FLOAT) {
		float float_val;
		if (param_get(param, &float_val) == 0) {
			// Cast float to uint32_t (preserves bit representation)
			memcpy(&value, &float_val, sizeof(uint32_t));
			return true;
		}
	}

	return false;
}

void GcsParamAck::publish_ack(const char *param_name, uint32_t old_value, uint32_t new_value, bool success)
{
	swarm_operation_ack_s ack{};
	ack.timestamp = hrt_absolute_time();

	// Get MAV_SYS_ID from parameter system
	param_t mav_sysid_param = param_find_no_notification("MAV_SYS_ID");
	if (mav_sysid_param != PARAM_INVALID) {
		int32_t sysid_val;
		if (param_get(mav_sysid_param, &sysid_val) == 0) {
			ack.target_system = static_cast<uint8_t>(sysid_val);
		} else {
			ack.target_system = 1;  // Default fallback
		}
	} else {
		ack.target_system = 1;  // Default fallback
	}

	ack.operation_type = swarm_operation_ack_s::OP_GCS_PARAM_SET;
	ack.result = success ? swarm_operation_ack_s::RESULT_SUCCESS : swarm_operation_ack_s::RESULT_FAILED;
	ack.old_value = old_value;
	ack.new_value = new_value;

	// Copy parameter name
	strncpy(ack.param_name, param_name, sizeof(ack.param_name) - 1);
	ack.param_name[sizeof(ack.param_name) - 1] = '\0';

	_swarm_op_ack_pub.publish(ack);

	// Log to console
	PX4_INFO("[GCS PARAM ACK] 飞机%d: %s 从%" PRIu32 "变更为%" PRIu32,
		 ack.target_system,
		 param_name,
		 old_value,
		 new_value);
}

int GcsParamAck::task_spawn(int argc, char *argv[])
{
	GcsParamAck *instance = new GcsParamAck();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int GcsParamAck::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int GcsParamAck::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
GCS Parameter Acknowledgment module for monitoring and confirming parameter changes from GCS.

Sends acknowledgment messages when specific swarm parameters are changed via MAVLink.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("gcs_param_ack", "template");
	PRINT_MODULE_USAGE_COMMAND("start");

	return 0;
}

extern "C" __EXPORT int gcs_param_ack_main(int argc, char *argv[])
{
	return GcsParamAck::main(argc, argv);
}
