"""Honda modified-EPS (MEPS) package: angle mode on the linear-angle EPS builds and the modified-EPS steering it shares.
angle_profiles.py: each car's vehicle-model row (the same rows as panda honda.h); angle_mode.py: the startup choice and the
angle limits; modified_eps.py: the modified-EPS helpers; cal_status.py / fault_text.py: the 0x6A4 interlock and its fault
text; linear_angle.py (0x6A2), tva_angle.py, carry_18f.py, stock_status.py: the angle and status behind a CAN gateway.
protocol.py is the only place that knows the byte layouts of 0xE4 byte 2-3 and 0x6A4 (layout 4)."""
