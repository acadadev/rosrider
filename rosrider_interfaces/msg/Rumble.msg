# Vibration request for the operator's joystick, handled by rosrider_joy.
# A robot publishes it on <namespace>/joy_rumble; it is played only while that
# robot is the one being driven. A new request replaces the one playing.

float32 intensity   # 0.0 .. 1.0
uint8 pulses        # number of buzzes; 0 stops any vibration
float32 on_sec      # length of each buzz, at most 5.0
float32 off_sec     # gap between buzzes
