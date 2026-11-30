#include "safety_watchdog.h"

#include <stdlib.h>
#include <string.h>

enum {
  FLAG_ESTOP = 1u << 0,
  FLAG_DRIVE = 1u << 1,
  FLAG_STEERING = 1u << 2,
  FLAG_SUPPORT = 1u << 3,
  FLAG_RESET = 1u << 4,
};

uint8_t hk_safety_crc8(const uint8_t *data, uint32_t length) {
  uint8_t value = 0;
  for (uint32_t i = 0; i < length; ++i) {
    value ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      value = (value & 0x80u) ? (uint8_t)((value << 1) ^ 0x07u) : (uint8_t)(value << 1);
    }
  }
  return value;
}

void hk_safety_init(hk_safety_t *state, hk_safety_config_t config, uint32_t now_ms) {
  memset(state, 0, sizeof(*state));
  state->config = config;
  state->last_heartbeat_ms = now_ms;
  state->requested_mode = HK_MODE_FAULT;
  state->fault_mask = HK_FAULT_WATCHDOG;
  state->estop_latched = true;
}

static bool sequence_is_newer(uint16_t current, uint16_t previous) {
  uint16_t difference = (uint16_t)(current - previous);
  return difference != 0u && difference < 0x8000u;
}

bool hk_safety_accept_heartbeat(hk_safety_t *state, const uint8_t payload[8], uint32_t now_ms) {
  if (payload[0] != HK_SAFETY_PROTOCOL_VERSION || hk_safety_crc8(payload, 7) != payload[7]
      || payload[3] > HK_MODE_FAULT) {
    state->fault_mask |= HK_FAULT_PROTOCOL;
    return false;
  }
  uint16_t sequence = (uint16_t)(payload[1] | ((uint16_t)payload[2] << 8));
  if (state->heartbeat_seen && !sequence_is_newer(sequence, state->last_sequence)) {
    state->fault_mask |= HK_FAULT_SEQUENCE;
    return false;
  }
  state->heartbeat_seen = true;
  state->last_sequence = sequence;
  state->last_heartbeat_ms = now_ms;
  state->requested_mode = payload[3];
  state->remote_estop = (payload[4] & FLAG_ESTOP) != 0u;
  state->requested_drive = (payload[4] & FLAG_DRIVE) != 0u;
  state->requested_steering = (payload[4] & FLAG_STEERING) != 0u;
  state->requested_support_motion = (payload[4] & FLAG_SUPPORT) != 0u;
  state->reset_requested = (payload[4] & FLAG_RESET) != 0u;
  if (state->remote_estop) {
    state->estop_latched = true;
    state->fault_mask |= HK_FAULT_REMOTE_ESTOP;
  }
  return true;
}

static bool watchdog_fresh(const hk_safety_t *state, uint32_t now_ms) {
  return state->heartbeat_seen && (uint32_t)(now_ms - state->last_heartbeat_ms) <= state->config.watchdog_timeout_ms;
}

hk_safety_outputs_t hk_safety_step(hk_safety_t *state, hk_safety_inputs_t inputs, uint32_t now_ms) {
  hk_safety_outputs_t outputs = {0};
  bool fresh = watchdog_fresh(state, now_ms);
  if (!fresh) {
    state->fault_mask |= HK_FAULT_WATCHDOG;
    state->estop_latched = true;
  }
  if (!inputs.physical_estop_ok) {
    state->fault_mask |= HK_FAULT_PHYSICAL_ESTOP;
    state->estop_latched = true;
  }
  if (!inputs.drive_ready) state->fault_mask |= HK_FAULT_DRIVE_NOT_READY;
  if (!inputs.steering_ready) state->fault_mask |= HK_FAULT_STEERING_NOT_READY;
  if (state->reset_requested) {
    (void)hk_safety_try_reset(state, inputs, now_ms);
    state->reset_requested = false;
  }

  bool safe = fresh && inputs.physical_estop_ok && !state->estop_latched;
  bool balance_mode = state->requested_mode == HK_MODE_ARMING
                   || state->requested_mode == HK_MODE_BALANCING
                   || state->requested_mode == HK_MODE_LANDING;
  /* ARMING accelerates on deployed support wheels before they are retracted. */
  outputs.drive_enable = safe && inputs.drive_ready && state->requested_drive
                      && (state->requested_mode == HK_MODE_ARMING
                          || state->requested_mode == HK_MODE_BALANCING);
  outputs.steering_enable = safe && inputs.steering_ready && state->requested_steering
                         && balance_mode;
  outputs.support_motion_enable = safe && state->requested_support_motion
                               && state->requested_mode != HK_MODE_BALANCING;

  bool slow = labs((long)inputs.speed_mm_s) <= state->config.support_deploy_max_speed_mm_s;
  outputs.deploy_support_wheels = state->estop_latched && slow && !inputs.support_wheels_deployed;
  outputs.brake_apply = state->estop_latched && inputs.brake_available;
  return outputs;
}

bool hk_safety_try_reset(hk_safety_t *state, hk_safety_inputs_t inputs, uint32_t now_ms) {
  bool stopped = labs((long)inputs.speed_mm_s) <= state->config.support_deploy_max_speed_mm_s;
  bool resettable = watchdog_fresh(state, now_ms) && inputs.physical_estop_ok
                 && inputs.drive_ready && inputs.steering_ready
                 && inputs.support_wheels_deployed && stopped && !state->remote_estop
                 && (state->requested_mode == HK_MODE_IDLE || state->requested_mode == HK_MODE_SUPPORTED);
  if (!resettable) return false;
  state->estop_latched = false;
  state->fault_mask = 0;
  return true;
}

void hk_safety_encode_state(const hk_safety_t *state, hk_safety_inputs_t inputs,
                            hk_safety_outputs_t outputs, uint32_t now_ms, uint8_t payload[8]) {
  bool fresh = watchdog_fresh(state, now_ms);
  bool healthy = fresh && inputs.physical_estop_ok && !state->estop_latched
              && inputs.drive_ready && inputs.steering_ready;
  uint8_t flags = (fresh ? 1u : 0u) | (state->estop_latched ? 2u : 0u)
                | (inputs.physical_estop_ok ? 4u : 0u) | (healthy ? 8u : 0u)
                | (outputs.drive_enable ? 16u : 0u) | (outputs.steering_enable ? 32u : 0u)
                | (outputs.brake_apply ? 64u : 0u)
                | (outputs.support_motion_enable ? 128u : 0u);
  payload[0] = HK_SAFETY_PROTOCOL_VERSION;
  payload[1] = (uint8_t)(state->last_sequence & 0xFFu);
  payload[2] = (uint8_t)(state->last_sequence >> 8);
  payload[3] = flags;
  payload[4] = (uint8_t)(state->fault_mask & 0xFFu);
  payload[5] = (uint8_t)((state->fault_mask >> 8) & 0xFFu);
  payload[6] = (uint8_t)((state->fault_mask >> 16) & 0xFFu);
  payload[7] = hk_safety_crc8(payload, 7);
}
