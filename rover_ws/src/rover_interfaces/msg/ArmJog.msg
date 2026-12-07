# Jog request for the arm: move named joints at a fraction of their configured jog speed.
# Must be re-sent continuously while a key is held (arm_controller stops a joint
# when no jog message arrives for jog_timeout_s).
std_msgs/Header header

string[] names        # joint names, e.g. ["shoulder", "wrist"]
float64[] velocity    # -1.0 .. 1.0 per joint (fraction of jog_speed_dps); 0 = hold
