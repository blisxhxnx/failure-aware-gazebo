# Failure event message published when an anomaly is detected
uint8 TYPE_NONE=0
uint8 TYPE_TRAJECTORY_DEVIATION=2
uint8 TYPE_DYNAMIC_OBSTACLE=3
uint8 TYPE_EXECUTION_ANOMALY=6  # safety net: controller failure / timeout / unsafe or failed plan;
                                # the kind is the first token of `description` (e.g. "UNSAFE_TRAJECTORY: ...")
builtin_interfaces/Time stamp
uint8 failure_type
float64 error_magnitude
string affected_entity_id      # obstacle id or joint name
string description
uint8 SEVERITY_INFO=0
uint8 SEVERITY_WARNING=1
uint8 SEVERITY_ERROR=2
uint8 SEVERITY_CRITICAL=3
uint8 RECOVERY_PENDING=0
uint8 RECOVERY_IN_PROGRESS=1
uint8 RECOVERY_SUCCEEDED=2
uint8 RECOVERY_FAILED=3
uint8 RECOVERY_ABORTED=4
uint8 RECOVERY_IGNORED=5        # duplicate / out-of-context event
string event_id                 # unique id "<detector>-<seq>"
string source                   # detector node name
uint8 severity
uint8 robot_state               # SystemState.STATE_* at detection time
geometry_msgs/Point location    # world-frame location of the failure (obstacle / EE)
uint8 recovery_status
builtin_interfaces/Time condition_stamp   # when the condition first became true (latency analysis)
