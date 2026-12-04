# Wire schema advertised by X2 v1.0.0 coBridge on 2026-09-18.
uint8 TM_MAIN_STATE_IDLE	            = 0
uint8 TM_MAIN_STATE_RELOCALIZATION    = 1
uint8 TM_MAIN_STATE_MAPPING           = 2
uint8 TM_MAIN_STATE_FIX_LINE_INTRO    = 3
uint8 TM_MAIN_STATE_RECORDING_PATH    = 4
uint8 TM_MAIN_STATE_PILOT             = 5
uint8 TM_SUB_STATE_NONE               = 0
uint8 TM_SUB_STATE_RESUME             = 1
uint8 TM_SUB_STATE_PAUSE              = 2
uint8 main_state
uint8 sub_state
uint8 SLAM_STATE_IDLE	             = 0
uint8 SLAM_STATE_RELOCALIZATION    = 1
uint8 SLAM_STATE_MAPPING           = 2
uint8 SLAM_STATE_LOCALIZATION      = 3
uint8 slam_state
uint64 loc_map_id
string loc_map_name
FixLineIntroState fix_line_intro_state
PilotState pilot_state
string reserve_info
