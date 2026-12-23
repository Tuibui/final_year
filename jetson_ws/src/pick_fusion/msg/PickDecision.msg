# Decisions for one requested cell. NON-SAFETY, recorded only, drives no output.
std_msgs/Header header
uint32 request_id
builtin_interfaces/Time requested_at
string target
bool done                    # every method has decided
string curtain_cell          # first confirmed cell of the reach, empty if none
MethodDecision[] methods
# Hand box nearest to the target while the curtain saw the hand there.
# box_distance is to the zone of the requested cell; 0 means inside.
bool box_seen
float32 box_x
float32 box_y
float32 box_confidence
float32 box_distance
