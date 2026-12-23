# One hand (or one candidate position) on the shelf grid.
# row 1 = top, col 1 = left, as drawn by LightCurtainMonitor. 0 = unknown.
uint8 hand_id
uint8 row
uint8 col
# Blocked beam span that produced this cell, 1-based raw beam numbers.
uint16 x_first
uint16 x_last
uint16 y_first
uint16 y_last
