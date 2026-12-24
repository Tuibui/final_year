# Times of one correct pick, from fusion_node. Sent once the piece is counted. NON-SAFETY.
std_msgs/Header header
uint32 visit_id                           # PickVisit.visit_id
string cell
builtin_interfaces/Time hand_seen         # first image of the hand that then reached into the cell
builtin_interfaces/Time curtain           # that reach blocked the light curtains
builtin_interfaces/Time confirmed         # camera and curtains agreed on the hand and the cell. Does not wait
                                          # for the hand to come out
