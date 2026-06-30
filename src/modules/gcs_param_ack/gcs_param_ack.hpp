#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/swarm_operation_ack.h>

class GcsParamAck : public ModuleBase<GcsParamAck>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	GcsParamAck();
	~GcsParamAck() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;

	// Check if parameter name is in the whitelist
	bool is_param_in_whitelist(const char *param_name);

	// Get parameter value as uint32_t
	bool get_param_value(const char *param_name, uint32_t &value);

	// Publish acknowledgment message
	void publish_ack(const char *param_name, uint32_t old_value, uint32_t new_value, bool success);

	// List of parameters that require GCS set confirmation (defined in cpp)
	static const char *PARAM_WHITELIST_ARRAY[];

	static constexpr int WHITELIST_SIZE = 5;

	// Subscriptions
	uORB::Subscription _param_update_sub{ORB_ID(parameter_update)};

	// Publications
	uORB::Publication<swarm_operation_ack_s> _swarm_op_ack_pub{ORB_ID(swarm_operation_ack)};

	// State tracking: store cached parameter values to detect changes
	struct ParamCache {
		param_t param;
		uint32_t last_value;
		bool initialized;
	};

	ParamCache _param_cache[WHITELIST_SIZE]{};

	// Performance counter
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
};
