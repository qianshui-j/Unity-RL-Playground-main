# Wire schema advertised by X2 v1.0.0 coBridge on 2026-09-18.
uint8 TM_FIX_LINE_INTRO_STATE_NAVI_TO_NEXT_SITE	  = 0
uint8 TM_FIX_LINE_INTRO_STATE_SITE_ACTIONS        = 1
uint8 TM_FIX_LINE_INTRO_STATE_NAVI_RETURN         = 2
uint8 TM_FIX_LINE_INTRO_STATE_NAVI_TO_TARGET_POI  = 3
uint8 TM_FIX_LINE_INTRO_POI_ACTIONS               = 4
uint64 set_task_id
string set_task_name
string task_name
uint64 task_id
string map_name
uint64 map_id
uint32 rest_site_number
uint8 fix_line_intro_state
uint64 cur_target_id
