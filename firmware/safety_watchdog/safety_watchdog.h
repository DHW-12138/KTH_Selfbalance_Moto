#ifndef HK_SAFETY_WATCHDOG_H
#define HK_SAFETY_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#define HK_SAFETY_PROTOCOL_VERSION 1u
#define HK_SAFETY_HEARTBEAT_CAN_ID 0x080u
#define HK_SAFETY_STATE_CAN_ID 0x081u

enum hk_mode {
  HK_MODE_IDLE = 0,
  HK_MODE_SUPPORTED = 1,
  HK_MODE_ARMING = 2,
  HK_MODE_BALANCING = 3,
  HK_MODE_LANDING = 4,
  HK_MODE_FAULT = 5,
};

enum hk_fault {
  HK_FAULT_WATCHDOG = 1u << 0,
  HK_FAULT_PHYSICAL_ESTOP = 1u << 1,
  HK_FAULT_REMOTE_ESTOP = 1u << 2,
  HK_FAULT_DRIVE_NOT_READY = 1u << 3,
  HK_FAULT_STEERING_NOT_READY = 1u << 4,
  HK_FAULT_SEQUENCE = 1u << 5,
  HK_FAULT_PROTOCOL = 1u << 6,
};

typedef struct {
  uint32_t watchdog_timeout_ms;
  int32_t support_deploy_max_speed_mm_s;
} hk_safety_config_t;

typedef struct {
  bool physical_estop_ok;
  bool drive_ready;
  bool steering_ready;
  bool support_wheels_deployed;
  bool brake_available;
  int32_t speed_mm_s;
} hk_safety_inputs_t;

typedef struct {
  bool drive_enable;
  bool steering_enable;
  bool support_motion_enable;
  bool deploy_support_wheels;
  bool brake_apply;
} hk_safety_outputs_t;

typedef struct {
  hk_safety_config_t config;
  uint32_t last_heartbeat_ms;
  uint16_t last_sequence;
  uint32_t fault_mask;
  uint8_t requested_mode;
  bool heartbeat_seen;
  bool remote_estop;
  bool requested_drive;
  bool requested_steering;
  bool requested_support_motion;
  bool reset_requested;
  bool estop_latched;
} hk_safety_t;

void hk_safety_init(hk_safety_t *state, hk_safety_config_t config, uint32_t now_ms);
bool hk_safety_accept_heartbeat(hk_safety_t *state, const uint8_t payload[8], uint32_t now_ms);
hk_safety_outputs_t hk_safety_step(hk_safety_t *state, hk_safety_inputs_t inputs, uint32_t now_ms);
bool hk_safety_try_reset(hk_safety_t *state, hk_safety_inputs_t inputs, uint32_t now_ms);
void hk_safety_encode_state(const hk_safety_t *state, hk_safety_inputs_t inputs,
                            hk_safety_outputs_t outputs, uint32_t now_ms, uint8_t payload[8]);
uint8_t hk_safety_crc8(const uint8_t *data, uint32_t length);

#endif
