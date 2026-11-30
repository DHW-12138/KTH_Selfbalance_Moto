#include "safety_watchdog.h"

#include <assert.h>
#include <stdio.h>

static void heartbeat(uint8_t payload[8], uint16_t sequence, uint8_t mode, uint8_t flags) {
  payload[0] = HK_SAFETY_PROTOCOL_VERSION;
  payload[1] = (uint8_t)(sequence & 0xFFu);
  payload[2] = (uint8_t)(sequence >> 8);
  payload[3] = mode;
  payload[4] = flags;
  payload[5] = payload[6] = 0;
  payload[7] = hk_safety_crc8(payload, 7);
}

int main(void) {
  hk_safety_t state;
  hk_safety_config_t config = {.watchdog_timeout_ms = 120, .support_deploy_max_speed_mm_s = 500};
  hk_safety_inputs_t inputs = {.physical_estop_ok = true, .drive_ready = true,
    .steering_ready = true, .support_wheels_deployed = true, .brake_available = true, .speed_mm_s = 0};
  hk_safety_init(&state, config, 0);
  uint8_t frame[8];
  heartbeat(frame, 1, HK_MODE_SUPPORTED, 0);
  assert(hk_safety_accept_heartbeat(&state, frame, 10));
  assert(hk_safety_try_reset(&state, inputs, 10));

  heartbeat(frame, 2, HK_MODE_BALANCING, (1u << 1) | (1u << 2));
  assert(hk_safety_accept_heartbeat(&state, frame, 20));
  hk_safety_outputs_t outputs = hk_safety_step(&state, inputs, 20);
  assert(outputs.drive_enable && outputs.steering_enable && !outputs.brake_apply);

  heartbeat(frame, 3, HK_MODE_ARMING, (1u << 1) | (1u << 2) | (1u << 3));
  assert(hk_safety_accept_heartbeat(&state, frame, 30));
  outputs = hk_safety_step(&state, inputs, 30);
  assert(outputs.drive_enable && outputs.steering_enable && outputs.support_motion_enable);

  outputs = hk_safety_step(&state, inputs, 151);
  assert(!outputs.drive_enable && !outputs.steering_enable && outputs.brake_apply);
  assert(state.estop_latched && (state.fault_mask & HK_FAULT_WATCHDOG));

  inputs.support_wheels_deployed = false;
  outputs = hk_safety_step(&state, inputs, 152);
  assert(outputs.deploy_support_wheels);
  inputs.speed_mm_s = 3000;
  outputs = hk_safety_step(&state, inputs, 153);
  assert(!outputs.deploy_support_wheels);
  puts("safety watchdog tests passed");
  return 0;
}
