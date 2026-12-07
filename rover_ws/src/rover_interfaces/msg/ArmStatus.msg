# Published by arm_controller at status_rate_hz.
std_msgs/Header header

uint8 MODE_IDLE=0        # holding position, nothing running
uint8 MODE_JOG=1         # operator is jogging
uint8 MODE_SEQUENCE=2    # running a sequence (dig / dump / neutral / move_to)
uint8 MODE_STOPPED=3     # frozen by stop service

uint8 mode
string sequence          # name of running sequence ("" if none)
int32 step               # current step, 1-based (0 if none)
int32 total_steps

string[] names
float64[] positions      # commanded angle per joint, degrees
