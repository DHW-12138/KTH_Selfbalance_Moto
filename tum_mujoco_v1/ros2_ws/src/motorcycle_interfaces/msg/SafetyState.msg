# MCU-reported safety state. fault_mask is latched until a hardware-safe reset.
std_msgs/Header header
uint32 last_heartbeat_sequence
bool watchdog_alive
bool emergency_stop_latched
bool physical_estop_ok
bool interlocks_healthy
bool drive_enabled
bool steering_enabled
bool support_motion_enabled
bool brake_applied
uint32 fault_mask
# Host send-to-state-acknowledgement time for last_heartbeat_sequence; -1 if unknown.
float64 heartbeat_round_trip_s
