# Snapshot of the mission state machine. Published on /mission/state and sent
# as RunMission feedback, so RViz/Foxglove/a recording can show what the
# mission is doing right now.

# States
string IDLE="IDLE"
string NAVIGATE="NAVIGATE"
string SEARCH="SEARCH"
string APPROACH="APPROACH"
string VERIFY="VERIFY"
string COMPLETE="COMPLETE"
string FAILED="FAILED"
string CANCELLED="CANCELLED"

# Why a mission ended in FAILED or CANCELLED (empty while running or on success)
string REASON_TIMEOUT="TIMEOUT"
string REASON_NAV_FAILED="NAV_FAILED"
string REASON_TARGET_NOT_FOUND="TARGET_NOT_FOUND"
string REASON_TARGET_LOST="TARGET_LOST"
string REASON_APPROACH_FAILED="APPROACH_FAILED"
string REASON_VERIFY_FAILED="VERIFY_FAILED"
string REASON_CANCELLED="CANCELLED"
string REASON_INVALID_REQUEST="INVALID_REQUEST"
string REASON_UNAVAILABLE="UNAVAILABLE"

builtin_interfaces/Time stamp
string mission_id
string state
string previous_state
string target                 # what we're after, e.g. "aruco 5" or "object bottle"
string detail                 # human-readable: what the current state is doing / why it changed
string failure_reason         # one of REASON_*, set once FAILED or CANCELLED
float32 state_elapsed_sec
float32 mission_elapsed_sec
float32 distance_remaining    # from the active Nav2/approach goal; -1 if unknown
uint32 nav_failures           # navigation attempts that failed so far
uint32 reacquire_attempts     # times we went back to SEARCH after losing the target / a failed approach
uint32 ignored_detections     # detections of the wrong ID/label seen so far
uint32 stale_detections       # matching detections rejected as too old
