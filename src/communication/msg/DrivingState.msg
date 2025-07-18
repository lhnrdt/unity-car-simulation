# DrivingState.msg
# State of the driving state machine
uint8 IDLE=0
uint8 FOLLOW_PATH=1
uint8 STOP_AT_TRAFFIC_LIGHT=2
uint8 AVOID_OBSTACLE=3
uint8 EMERGENCY_STOP=4
uint8 ERROR=5

uint8 state
string state_name
bool canDrive 