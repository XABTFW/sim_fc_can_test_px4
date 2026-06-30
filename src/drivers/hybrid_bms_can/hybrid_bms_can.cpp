/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "hybrid_bms_can.hpp"
#include "hybrid_bms_protocol.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>

#include <errno.h>
#include <math.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace hybrid_bms;

HybridBmsCan::HybridBmsCan() :
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::uavcan)
{
}

HybridBmsCan::~HybridBmsCan()
{
	stop();
	close_can_socket();
}

int HybridBmsCan::start(Mode mode, const char *device, uint32_t sim_period_ms)
{
	if (_running) {
		PX4_WARN("already running");
		return PX4_ERROR;
	}

	if (mode == Mode::None || device == nullptr || sim_period_ms == 0) {
		return PX4_ERROR;
	}

	_mode = mode;
	_sim_period_ms = sim_period_ms;

	strncpy(_device_name, device, sizeof(_device_name) - 1);
	_device_name[sizeof(_device_name) - 1] = '\0';

	_rx_count = 0;
	_tx_count = 0;
	_publish_count = 0;
	_error_count = 0;
	_last_rx_time = 0;
	_last_tx_time = 0;
	_last_sim_publish = 0;
	_battery_seen = false;
	_control_pending = false;

	_running = true;
	ScheduleOnInterval(RX_INTERVAL_US);

	PX4_INFO("started in %s mode on %s",
		 _mode == Mode::FlightController ? "fc" : "sim",
		 _device_name);

	return PX4_OK;
}

void HybridBmsCan::stop()
{
	if (!_running) {
		return;
	}

	_running = false;
	ScheduleClear();
	PX4_INFO("stopped");
}

void HybridBmsCan::request_control(bool flight_state, bool pack_power, uint8_t channel_mask)
{
	_flight_state = flight_state;
	_pack_power = pack_power;
	_channel_mask = channel_mask & 0x0f;
	_control_pending = true;
}

int HybridBmsCan::open_can_socket()
{
	_can_fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);

	if (_can_fd < 0) {
		PX4_ERR("socket(%s) failed: %d (%s)", _device_name, errno, strerror(errno));
		return PX4_ERROR;
	}

	_ifindex = if_nametoindex(_device_name);

	if (_ifindex <= 0) {
		PX4_ERR("if_nametoindex(%s) failed: %d (%s)", _device_name, errno, strerror(errno));
		close_can_socket();
		return PX4_ERROR;
	}

	const int on = 1;

	if (setsockopt(_can_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof(on)) < 0) {
		PX4_ERR("CAN FD support missing on %s: %d (%s)", _device_name, errno, strerror(errno));
		close_can_socket();
		return PX4_ERROR;
	}

	const int off = 0;
	(void)setsockopt(_can_fd, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &off, sizeof(off));
	(void)setsockopt(_can_fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &off, sizeof(off));

	struct can_filter filter {};
	filter.can_id = 0;
	filter.can_mask = 0;

	if (setsockopt(_can_fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
		PX4_ERR("CAN_RAW_FILTER failed: %d (%s)", errno, strerror(errno));
		close_can_socket();
		return PX4_ERROR;
	}

	struct sockaddr_can addr {};
	addr.can_family = AF_CAN;
	addr.can_ifindex = _ifindex;

	if (bind(_can_fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
		PX4_ERR("bind(%s) failed: %d (%s)", _device_name, errno, strerror(errno));
		close_can_socket();
		return PX4_ERROR;
	}

	PX4_INFO("CAN FD socket ready on %s ifindex=%d", _device_name, _ifindex);
	return PX4_OK;
}

void HybridBmsCan::close_can_socket()
{
	if (_can_fd >= 0) {
		::close(_can_fd);
		_can_fd = -1;
		_ifindex = -1;
	}
}

void HybridBmsCan::Run()
{
	if (!_running) {
		return;
	}

	if (_can_fd < 0 && open_can_socket() != PX4_OK) {
		_error_count++;
		return;
	}

	receive_pending_frames();

	if (_mode == Mode::FlightController && _control_pending) {
		_control_pending = false;
		send_control_frames();
	}

	if (_mode == Mode::Simulator) {
		const hrt_abstime now = hrt_absolute_time();

		if (_last_sim_publish == 0 || now - _last_sim_publish >= static_cast<hrt_abstime>(_sim_period_ms) * 1000) {
			_last_sim_publish = now;
			send_sim_periodic_frames();
		}
	}
}

void HybridBmsCan::receive_pending_frames()
{
	for (int reads = 0; reads < 20; reads++) {
		struct canfd_frame fd_frame {};
		const ssize_t nbytes = read(_can_fd, &fd_frame, sizeof(fd_frame));

		if (nbytes < 0) {
			if (errno != EAGAIN && errno != EWOULDBLOCK) {
				PX4_ERR("read failed: %d (%s)", errno, strerror(errno));
				_error_count++;
			}

			return;
		}

		if (nbytes != CANFD_MTU && nbytes != CAN_MTU) {
			PX4_WARN("unexpected CAN frame size: %d", static_cast<int>(nbytes));
			_error_count++;
			return;
		}

		uint8_t len = 0;
		uint8_t data[CANFD_MAX_DLEN] {};
		const uint32_t can_id = fd_frame.can_id & CAN_EFF_MASK;

		if (nbytes == CANFD_MTU) {
			len = fd_frame.len;

			if (len > CANFD_MAX_DLEN) {
				_error_count++;
				continue;
			}

			memcpy(data, fd_frame.data, len);

		} else {
			const struct can_frame *classic = reinterpret_cast<const struct can_frame *>(&fd_frame);
			len = classic->can_dlc;

			if (len > CAN_MAX_DLEN) {
				_error_count++;
				continue;
			}

			memcpy(data, classic->data, len);
		}

		_rx_count++;
		_last_rx_time = hrt_absolute_time();
		handle_rx_frame(can_id, data, len);
	}
}

void HybridBmsCan::handle_rx_frame(uint32_t can_id, const uint8_t *data, uint8_t len)
{
	if (_mode == Mode::FlightController) {
		handle_fc_frame(can_id, data, len);

	} else if (_mode == Mode::Simulator) {
		handle_sim_frame(can_id, data, len);
	}
}

void HybridBmsCan::handle_fc_frame(uint32_t can_id, const uint8_t *data, uint8_t len)
{
	switch (can_id) {
	case ID_PACK_CONTROL_RSP:
		if (len >= PACK_CONTROL_LEN) {
			PX4_INFO("pack rsp flight=0x%02x power=0x%02x", data[0], data[1]);
		}

		break;

	case ID_OUTPUT_CONTROL_RSP:
		if (len >= OUTPUT_CONTROL_LEN) {
			PX4_INFO("output rsp ch=%02x %02x %02x %02x", data[0], data[1], data[2], data[3]);
		}

		break;

	case ID_MBMS_STATUS:
		parse_mbms_status(data, len);
		break;

	case ID_MBMS_DATA:
		parse_mbms_data(data, len);
		break;

	default:
		break;
	}
}

void HybridBmsCan::handle_sim_frame(uint32_t can_id, const uint8_t *data, uint8_t len)
{
	if (!is_flight_controller_to_bms(can_id)) {
		return;
	}

	PX4_INFO("sim rx cmd id=0x%08lx len=%u", static_cast<unsigned long>(can_id), len);
	send_sim_feedback(can_id, data, len);
}

int HybridBmsCan::send_fd_frame(uint32_t can_id, const uint8_t *data, uint8_t len)
{
	if (_can_fd < 0 || data == nullptr || len > CANFD_MAX_DLEN) {
		return PX4_ERROR;
	}

	struct canfd_frame frame {};
	frame.can_id = (can_id & CAN_EFF_MASK) | CAN_EFF_FLAG;
	frame.len = len;
	memcpy(frame.data, data, len);

	const ssize_t nbytes = send(_can_fd, &frame, sizeof(frame), MSG_DONTWAIT);

	if (nbytes == sizeof(frame)) {
		_tx_count++;
		_last_tx_time = hrt_absolute_time();
		return PX4_OK;
	}

	PX4_ERR("tx id=0x%08lx failed: %d (%s)", static_cast<unsigned long>(can_id), errno, strerror(errno));
	_error_count++;
	return PX4_ERROR;
}

void HybridBmsCan::send_control_frames()
{
	uint8_t pack_control[PACK_CONTROL_LEN] {};
	pack_control[0] = _flight_state ? STATE_FLIGHT : STATE_GROUND;
	pack_control[1] = _pack_power ? POWER_ON : POWER_OFF;
	send_fd_frame(ID_PACK_CONTROL_CMD, pack_control, sizeof(pack_control));

	uint8_t output_control[OUTPUT_CONTROL_LEN] {};

	for (int i = 0; i < 4; i++) {
		output_control[i] = (_channel_mask & (1u << i)) ? POWER_ON : POWER_OFF;
	}

	send_fd_frame(ID_OUTPUT_CONTROL_CMD, output_control, sizeof(output_control));

	PX4_INFO("control sent flight=%u power=%u channel_mask=0x%02x",
		 _flight_state ? 1 : 0,
		 _pack_power ? 1 : 0,
		 _channel_mask);
}

void HybridBmsCan::send_sim_feedback(uint32_t request_id, const uint8_t *data, uint8_t len)
{
	if (request_id == ID_PACK_CONTROL_CMD && len >= PACK_CONTROL_LEN) {
		send_fd_frame(ID_PACK_CONTROL_RSP, data, PACK_CONTROL_LEN);

	} else if (request_id == ID_OUTPUT_CONTROL_CMD && len >= OUTPUT_CONTROL_LEN) {
		send_fd_frame(ID_OUTPUT_CONTROL_RSP, data, OUTPUT_CONTROL_LEN);
	}
}

void HybridBmsCan::send_sim_periodic_frames()
{
	uint8_t status[MBMS_STATUS_LEN] {};
	put_u16_le(status, 0, 0x001f); // total positive and discharge channels on
	status[6] = (1u << 1); // discharging
	send_fd_frame(ID_MBMS_STATUS, status, sizeof(status));

	uint8_t mbms[MBMS_DATA_LEN] {};
	mbms[0] = _sim_life++;
	put_u16_le(mbms, 1, raw_voltage_0p1(370.0f));
	put_u16_le(mbms, 3, raw_voltage_0p1(369.5f));

	for (int offset = 5; offset <= 21; offset += 2) {
		put_u16_le(mbms, offset, raw_voltage_0p1(369.0f));
	}

	put_u16_le(mbms, 23, raw_current_0p1_offset(20.0f, -200.0f));
	put_u16_le(mbms, 25, raw_current_0p1_offset(5.0f, -150.0f));
	put_u16_le(mbms, 27, raw_current_0p1_offset(5.0f, -150.0f));
	put_u16_le(mbms, 29, raw_current_0p1_offset(5.0f, -150.0f));
	put_u16_le(mbms, 31, raw_current_0p1_offset(5.0f, -150.0f));
	put_u16_le(mbms, 33, raw_current_0p1_offset(3.0f, -50.0f));
	put_u16_le(mbms, 39, 3700);
	mbms[41] = 1;
	mbms[42] = 1;
	put_u16_le(mbms, 43, 3650);
	mbms[45] = 1;
	mbms[46] = 100;
	mbms[47] = raw_temperature_offset(30.0f);
	mbms[48] = 1;
	mbms[49] = 1;
	mbms[50] = raw_temperature_offset(25.0f);
	mbms[51] = 1;
	mbms[52] = 2;
	put_u16_le(mbms, 53, 1000);
	send_fd_frame(ID_MBMS_DATA, mbms, sizeof(mbms));

	uint8_t lv[LV_BATTERY_DATA_LEN] {};
	put_u16_le(lv, 0, raw_voltage_0p1(24.0f));
	put_u16_le(lv, 4, 800); // 80.0%
	put_u16_le(lv, 8, 4100);
	lv[10] = 1;
	put_u16_le(lv, 11, 3900);
	lv[13] = 6;
	lv[14] = raw_temperature_offset(28.0f);
	lv[16] = raw_temperature_offset(24.0f);
	lv[18] = 0x03;
	send_fd_frame(ID_LV_BATTERY_DATA, lv, sizeof(lv));

	uint8_t dcdc[DCDC_DATA_LEN] {};
	put_u16_le(dcdc, 0, raw_voltage_0p1(28.0f));
	put_u16_le(dcdc, 2, raw_current_0p1_offset(3.0f, -500.0f));
	dcdc[4] = 0x00;
	dcdc[5] = raw_temperature_offset(35.0f);
	dcdc[6] = 0;
	dcdc[7] = raw_temperature_offset(34.0f);
	send_fd_frame(ID_DCDC_DATA, dcdc, sizeof(dcdc));
}

void HybridBmsCan::parse_mbms_status(const uint8_t *data, uint8_t len)
{
	if (len < MBMS_STATUS_LEN) {
		_error_count++;
		return;
	}

	_warning_level1 = get_u16_le(data, 7);
	_warning_level2 = get_u16_le(data, 9);
}

void HybridBmsCan::parse_mbms_data(const uint8_t *data, uint8_t len)
{
	if (len < MBMS_DATA_LEN) {
		_error_count++;
		return;
	}

	_voltage_v = static_cast<float>(get_u16_le(data, 1)) * 0.1f;
	_current_a = static_cast<float>(get_u16_le(data, 23)) * 0.1f - 200.0f;
	_max_cell_mv = get_u16_le(data, 39);
	_min_cell_mv = get_u16_le(data, 43);
	_temperature_c = static_cast<float>(data[47]) - 40.0f;
	_battery_seen = true;

	publish_battery_status();
}

void HybridBmsCan::publish_battery_status()
{
	battery_status_s battery {};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	battery.voltage_v = _voltage_v;
	battery.current_a = _current_a;
	battery.current_average_a = _current_a;
	battery.discharged_mah = -1.0f;
	battery.remaining = -1.0f;
	battery.scale = 1.0f;
	battery.time_remaining_s = NAN;
	battery.temperature = _temperature_c;
	battery.cell_count = 100;
	battery.source = battery_status_s::SOURCE_EXTERNAL;
	battery.priority = 0;
	battery.capacity = 20000;
	battery.id = 1;
	battery.warning = battery_status_s::WARNING_NONE;

	if (_warning_level1 != 0) {
		battery.warning = battery_status_s::WARNING_CRITICAL;

	} else if (_warning_level2 != 0) {
		battery.warning = battery_status_s::WARNING_LOW;
	}

	const uint16_t warnings = _warning_level1 | _warning_level2;

	if (warnings & ((1u << 4) | (1u << 5))) {
		battery.faults |= (1u << battery_status_s::FAULT_CELL_FAIL);
	}

	if (warnings & ((1u << 10) | (1u << 11))) {
		battery.faults |= (1u << battery_status_s::FAULT_OVER_CURRENT);
	}

	if (warnings & ((1u << 6) | (1u << 8))) {
		battery.faults |= (1u << battery_status_s::FAULT_OVER_TEMPERATURE);
	}

	if (warnings & ((1u << 7) | (1u << 9))) {
		battery.faults |= (1u << battery_status_s::FAULT_UNDER_TEMPERATURE);
	}

	if (_max_cell_mv > 0 && _min_cell_mv > 0) {
		battery.voltage_cell_v[0] = static_cast<float>(_max_cell_mv) * 0.001f;
		battery.voltage_cell_v[1] = static_cast<float>(_min_cell_mv) * 0.001f;
		battery.max_cell_voltage_delta = static_cast<float>(_max_cell_mv - _min_cell_mv) * 0.001f;
	}

	_battery_status_pub.publish(battery);
	_publish_count++;
}

void HybridBmsCan::print_status()
{
	PX4_INFO("running: %s", _running ? "yes" : "no");
	PX4_INFO("mode: %s", _mode == Mode::FlightController ? "fc" : (_mode == Mode::Simulator ? "sim" : "none"));
	PX4_INFO("device: %s fd=%d ifindex=%d", _device_name, _can_fd, _ifindex);
	PX4_INFO("rx=%llu tx=%llu battery_pub=%llu errors=%llu",
		 _rx_count, _tx_count, _publish_count, _error_count);

	if (_battery_seen) {
		PX4_INFO("battery: %.1f V %.1f A %.1f C warnings=0x%04x/0x%04x",
			 static_cast<double>(_voltage_v),
			 static_cast<double>(_current_a),
			 static_cast<double>(_temperature_c),
			 _warning_level1,
			 _warning_level2);
	}
}
