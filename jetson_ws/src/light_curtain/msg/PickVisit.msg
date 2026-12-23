# One hand visit (or two crossed hands) checked against the pick list. NON-SAFETY.
uint32 visit_id
string verdict          # PICKING, OK, ERROR, VERIFY
bool final              # true when the reach has ended
string[] options        # possible cell sets, e.g. "R1C2+R2C3"; one entry when known
string note
string camera           # "" not used, WAITING, CONFIRMED, WITHHELD or MANUAL (accepted by the operator)
