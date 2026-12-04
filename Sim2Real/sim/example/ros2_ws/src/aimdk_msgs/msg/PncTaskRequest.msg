# Wire schema advertised by X2 v1.0.0 coBridge on 2026-09-18.
uint8 TASK_TYPE_NONE                          = 0
uint8 TASK_TYPE_PLANNING_NAVI_TO_GOAL         = 1
uint8 TASK_TYPE_PLANNING_NAVI_TO_POSE_2D      = 2
uint8 TASK_TYPE_LINEAR_NAVI_TO_RELATIVE       = 3
uint8 TASK_TYPE_LINEAR_NAVI_TO_GOAL           = 4
uint8 TASK_TYPE_LINEAR_NAVI_TO_POSE_2D        = 5
uint8 TASK_TYPE_DIRECT_NAVI_TO_RELATIVE_GOAL  = 6
uint8 TASK_TYPE_DIRECT_NAVI_TO_RELATIVE       = 7
uint8 TASK_TYPE_SPIN_TURN_AND_MOVE_FORWARD    = 8
uint8 TASK_TYPE_SPIN_TURN                     = 9
uint8 TASK_TYPE_MOVE_FORWARD                  = 10
uint8 TASK_TYPE_PRECISE_NAVI_TO_GOAL          = 11
uint8 TASK_TYPE_NO_MAP_FOLLOW                 = 12
uint8 TASK_TYPE_AUTO_EXPLORE                  = 13
uint8 TASK_TYPE_VOICE_CONTROL                 = 14
uint8 TASK_TYPE_RELATIVE_TARGET_TRACKING      = 15
uint8 TASK_TYPE_PLANNING_NAVI_WITH_RL         = 16
uint8 TASK_REQUEST_NONE  = 0
uint8 TASK_REQUEST_START = 1
uint8 TASK_REQUEST_STOP  = 2
uint8 TASK_REQUEST_PAUSE = 3
uint8 TASK_REQUEST_RESUME = 4
uint8 TASK_REQUEST_STATUS_INQUIRY = 5
MessageHeader header
uint8 task_type
uint8 task_request
uint64 task_id
uint64 map_id
geometry_msgs/PoseStamped target_pose
geometry_msgs/Pose2D[] reference_line
float64 target_pose_radius
char[64] reserve_info
