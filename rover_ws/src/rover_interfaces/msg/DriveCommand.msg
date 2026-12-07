# Output of drive_controller: one ESC pulse width per side of the differential drive.
# Hardware-independent: rover_hardware decides which PCA9685 channels get "left" and "right".
std_msgs/Header header

float64 left        # mixed command after ramping, -1.0 (full reverse) .. 1.0 (full forward)
float64 right

float64 left_us     # ESC pulse width in microseconds (e.g. 1000..2000, 1500 = stop)
float64 right_us
