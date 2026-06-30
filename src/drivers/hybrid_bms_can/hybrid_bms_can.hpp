/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/battery_status.h>

#include <math.h>
#include <net/if.h>
#include <netpacket/can.h>
#include <nuttx/can.h>

class HybridBmsCan : public px4::ScheduledWorkItem
{
public:
	enum class Mode {
		None,
		FlightController,
		Simulator
	};

	HybridBmsCan();
	~HybridBmsCan() override;

	int start(Mode mode, const char *device, uint32_t sim_period_ms);
	void stop();
	void print_status();
	bool is_running() const { return _running; }

	void request_control(bool flight_state, bool pack_power, uint8_t channel_mask);

private:
	void Run() override;

	int open_can_socket();
	void close_can_socket();

	void receive_pending_frames();
	void handle_rx_frame(uint32_t can_id, const uint8_t *data, uint8_t len);
	void handle_fc_frame(uint32_t can_id, const uint8_t *data, uint8_t len);
	void handle_sim_frame(uint32_t can_id, const uint8_t *data, uint8_t len);

	int send_fd_frame(uint32_t can_id, const uint8_t *data, uint8_t len);
	void send_control_frames();
	void send_sim_feedback(uint32_t request_id, const uint8_t *data, uint8_t len);
	void send_sim_periodic_frames();

	void parse_mbms_status(const uint8_t *data, uint8_t len);
	void parse_mbms_data(const uint8_t *data, uint8_t len);
	void publish_battery_status();

	static constexpr uint32_t RX_INTERVAL_US = 10000;

	Mode _mode{Mode::None};
	char _device_name[IFNAMSIZ] {"can0"};
	int _can_fd{-1};
	int _ifindex{-1};
	bool _running{false};

	uint32_t _sim_period_ms{200};
	hrt_abstime _last_sim_publish{0};
	uint8_t _sim_life{0};

	bool _control_pending{false};
	bool _flight_state{false};
	bool _pack_power{false};
	uint8_t _channel_mask{0x0f};

	uint64_t _rx_count{0};
	uint64_t _tx_count{0};
	uint64_t _publish_count{0};
	uint64_t _error_count{0};
	hrt_abstime _last_rx_time{0};
	hrt_abstime _last_tx_time{0};

	float _voltage_v{0.0f};
	float _current_a{-1.0f};
	float _temperature_c{NAN};
	uint16_t _max_cell_mv{0};
	uint16_t _min_cell_mv{0};
	uint16_t _warning_level1{0};
	uint16_t _warning_level2{0};
	bool _battery_seen{false};

	uORB::Publication<battery_status_s> _battery_status_pub{ORB_ID(battery_status)};
};
