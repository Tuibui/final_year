# Camera evidence for one reach, from fusion_node. NON-SAFETY.
std_msgs/Header header
uint32 visit_id          # PickVisit.visit_id
string cell              # cell reported by the curtains
bool hand_seen           # a hand was in the image during the reach (plain AND rule)
bool confirmed           # and it was inside the zone of that cell
string reason            # why it was not confirmed
bool box_seen            # nearest box to the zone, in fractions of the image
float32 box_x
float32 box_y
float32 box_confidence
float32 box_distance
