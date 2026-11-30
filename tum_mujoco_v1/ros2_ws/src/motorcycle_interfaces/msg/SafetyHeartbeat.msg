# Repeated host-to-MCU safety lease. The MCU must expire it independently.
uint8 MODE_IDLE=0
uint8 MODE_SUPPORTED=1
uint8 MODE_ARMING=2
uint8 MODE_BALANCING=3
uint8 MODE_LANDING=4
uint8 MODE_FAULT=5

std_msgs/Header header
uint32 sequence
uint8 requested_mode
bool emergency_stop
bool reset_fault
bool drive_enable
bool steering_enable
bool support_wheel_motion_enable
