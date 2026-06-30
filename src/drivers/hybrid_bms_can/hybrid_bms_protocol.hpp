/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <stdint.h>
#include <stddef.h>

namespace hybrid_bms
{

static constexpr uint32_t ID_PACK_CONTROL_CMD = 0x0401F456;
static constexpr uint32_t ID_PACK_CONTROL_RSP = 0x040156F4;
static constexpr uint32_t ID_OUTPUT_CONTROL_CMD = 0x0402F456;
static constexpr uint32_t ID_OUTPUT_CONTROL_RSP = 0x040256F4;
static constexpr uint32_t ID_MBMS_STATUS = 0x041256F4;
static constexpr uint32_t ID_MBMS_DATA = 0x041356F4;
static constexpr uint32_t ID_LV_BATTERY_DATA = 0x042056F4;
static constexpr uint32_t ID_DCDC_DATA = 0x043056F4;

static constexpr uint8_t PACK_CONTROL_LEN = 2;
static constexpr uint8_t OUTPUT_CONTROL_LEN = 4;
static constexpr uint8_t MBMS_STATUS_LEN = 11;
static constexpr uint8_t MBMS_DATA_LEN = 55;
static constexpr uint8_t LV_BATTERY_DATA_LEN = 23;
static constexpr uint8_t DCDC_DATA_LEN = 8;

static constexpr uint8_t STATE_GROUND = 0x00;
static constexpr uint8_t STATE_FLIGHT = 0xff;
static constexpr uint8_t POWER_OFF = 0x00;
static constexpr uint8_t POWER_ON = 0xff;

static inline uint16_t get_u16_le(const uint8_t *data, size_t offset)
{
	return static_cast<uint16_t>(data[offset]) | (static_cast<uint16_t>(data[offset + 1]) << 8);
}

static inline void put_u16_le(uint8_t *data, size_t offset, uint16_t value)
{
	data[offset] = static_cast<uint8_t>(value & 0xff);
	data[offset + 1] = static_cast<uint8_t>((value >> 8) & 0xff);
}

static inline uint16_t raw_voltage_0p1(float voltage_v)
{
	return static_cast<uint16_t>((voltage_v * 10.0f) + 0.5f);
}

static inline uint16_t raw_current_0p1_offset(float current_a, float offset_a)
{
	return static_cast<uint16_t>(((current_a - offset_a) * 10.0f) + 0.5f);
}

static inline uint8_t raw_temperature_offset(float temperature_c)
{
	return static_cast<uint8_t>(temperature_c + 40.0f + 0.5f);
}

static inline bool is_bms_to_flight_controller(uint32_t can_id)
{
	switch (can_id) {
	case ID_PACK_CONTROL_RSP:
	case ID_OUTPUT_CONTROL_RSP:
	case ID_MBMS_STATUS:
	case ID_MBMS_DATA:
	case ID_LV_BATTERY_DATA:
	case ID_DCDC_DATA:
		return true;

	default:
		return false;
	}
}

static inline bool is_flight_controller_to_bms(uint32_t can_id)
{
	return can_id == ID_PACK_CONTROL_CMD || can_id == ID_OUTPUT_CONTROL_CMD;
}

} // namespace hybrid_bms
