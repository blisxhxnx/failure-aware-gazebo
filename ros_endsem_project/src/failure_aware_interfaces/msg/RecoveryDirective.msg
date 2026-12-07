# Recovery manager -> supervisor: what to do about a failure event
uint8 ACTION_NONE=0
uint8 ACTION_REPLAN_FROM_CURRENT=1     # deviation / obstacle: stop, replan route + motion from current state
uint8 ACTION_SAFE_ABORT=4              # infeasible / retry limit: stop, release safely, go home
uint8 ACTION_WAIT_AND_RETRY=5          # obstacle still there: hold position, wait, re-check
builtin_interfaces/Time stamp
string event_id
uint8 failure_type
uint8 action
uint32 attempt
uint32 max_attempts
bool stop_immediately
float64 wait_s
string reason
