# Shelf cells currently entered by hands, from the X (GL-R) and Y (GL-V) curtains.
# NON-SAFETY: derived from monitoring data; never a safety decision.
std_msgs/Header header
bool valid                 # both curtains healthy and recent
bool ambiguous             # crossings cannot be resolved; see candidates
bool multiple_hands        # one-hand rule violated; remove all hands to clear
uint8 hand_count           # confirmed hands
HandCell[] hands           # confirmed hands
HandCell[] candidates      # possible cells while ambiguous or waiting for the other axis
float32 y_minus_x_delay_s  # measured GL-V latency minus GL-R latency, used for ordering
string detail
