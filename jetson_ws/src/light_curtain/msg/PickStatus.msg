# Pick verification from shelf_mapper (pick list on /shelf/pick_list). NON-SAFETY.
# The pick list only detects errors: a crossing is never resolved by choosing the
# option that matches the list.
std_msgs/Header header
string state            # IDLE (no list), PICKING, OK (complete), VERIFY, ERROR
uint8 set_number        # 1-10 = random test set, 0 = manual list
PickProgress[] progress # planned quantity and completed reaches per cell
bool finish_requested
string[] expected       # pick list, e.g. "R1C1"
string[] done           # cells picked and confirmed
string[] wrong          # cells known to be outside the list
string[] doubt          # cells of unresolved crossings
PickVisit[] visits      # oldest first
string detail
