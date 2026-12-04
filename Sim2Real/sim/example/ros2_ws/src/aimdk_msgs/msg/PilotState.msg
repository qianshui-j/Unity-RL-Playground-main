# Wire schema advertised by X2 v1.0.0 coBridge on 2026-09-18.
uint8 TM_PILOT_STATE_NAVI_TO_TARGET	 = 0
uint8 TM_PILOT_STATE_TARGET_ACTIONS  = 1
uint8 TM_PILOT_STATE_NAVI_RETURN     = 2
string target_name
uint64 target_id
string intro_task_name
uint64 intro_task_id
string map_name
uint64 map_id
uint8 pilot_state
