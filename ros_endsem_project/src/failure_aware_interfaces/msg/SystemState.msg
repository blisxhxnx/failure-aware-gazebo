# System state message indicating supervisor FSM status
uint8 STATE_IDLE=0
uint8 STATE_PERCEPTION=1
uint8 STATE_PLANNING=2
uint8 STATE_EXECUTING=3
uint8 STATE_FAILURE_DETECTED=4
uint8 STATE_REPLANNING=5
uint8 STATE_RECOVERY=6
uint8 STATE_COMPLETED=7
uint8 STATE_ABORTED=8
builtin_interfaces/Time stamp
uint8 current_state
uint8 active_failure_type
uint32 replan_attempt_count
string status_message
uint8 STATE_MONITORING=9        # reserved
uint8 STATE_SAFE_STOP=10
string task_id
string phase                    # perceive / pre_grasp / approach / grasp / lift / transport / place / release / retreat / home
string target_object_id
string held_object_id
string active_event_id
uint32 failure_count
uint32 recovery_count
