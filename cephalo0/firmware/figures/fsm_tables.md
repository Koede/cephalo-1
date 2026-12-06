Transition table (row = state, column = event).  A state name is the next state, `.` means ignored and logged, `x` means refused with a reason.

| state | c_ARM | c_DISARM | c_PROP | c_TAKEOFF | c_LAND | c_STOW | c_LEGS | c_KILL | SELFTEST_OK | SELFTEST_FAIL | STEP_DONE | SPOOL_READY | TOUCHDOWN | SPUN_DOWN | PARKED | STOWED | FAULT_LAND | FAULT_HOLD | FAULT_KILL | ACK_FAULT |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| BOOT | x | x | x | x | x | x | x | KILLED | DISARMED | KILLED | . | . | . | . | . | . | KILLED | KILLED | KILLED | . |
| DISARMED | BALL | . | x | x | x | x | x | KILLED | . | . | . | . | . | . | . | . | . | . | KILLED | . |
| BALL | . | DISARMED | DEPLOY_PROP | x | x | . | DEPLOY_LEGS | KILLED | . | . | . | . | . | . | . | . | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| DEPLOY_PROP | . | x | . | x | x | STOW_PROP | x | KILLED | . | . | PROP_READY | . | . | . | . | . | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| PROP_READY | . | x | . | PROP_SPOOL | . | STOW_PROP | x | KILLED | . | . | . | . | . | . | . | . | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| PROP_SPOOL | . | x | x | . | SPINDOWN | x | x | KILLED | . | . | . | PROP_FLY | . | . | . | . | SPINDOWN | SPINDOWN | KILLED | . |
| PROP_FLY | . | x | x | . | PROP_LAND | x | x | KILLED | . | . | . | . | . | . | . | . | PROP_LAND | PROP_LAND | KILLED | . |
| PROP_LAND | . | x | x | . | . | x | x | KILLED | . | . | . | . | SPINDOWN | . | . | . | . | . | KILLED | . |
| SPINDOWN | . | x | x | x | . | x | x | KILLED | . | . | . | . | . | PARK | . | . | . | . | KILLED | . |
| PARK | . | x | x | x | . | x | x | KILLED | . | . | . | . | . | . | PROP_READY | . | . | . | KILLED | . |
| STOW_PROP | . | x | x | x | x | . | x | KILLED | . | . | . | . | . | . | . | BALL | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| DEPLOY_LEGS | . | x | x | x | x | STOW_LEGS | . | KILLED | . | . | LEGS | . | . | . | . | . | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| LEGS | . | x | x | x | x | STOW_LEGS | . | KILLED | . | . | . | . | . | . | . | . | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| STOW_LEGS | . | x | x | x | x | . | x | KILLED | . | . | . | . | . | . | . | BALL | HOLD_FAULT | HOLD_FAULT | KILLED | . |
| HOLD_FAULT | x | DISARMED | x | x | x | x | x | KILLED | . | . | . | . | . | . | . | . | . | . | KILLED | DISARMED |
| KILLED | x | x | x | x | x | x | x | . | . | . | . | . | . | . | . | . | . | . | . | . |

Fault matrix (row = fault, column = state in the order BOOT DISARMED BALL DEPLOY_PROP PROP_READY PROP_SPOOL PROP_FLY PROP_LAND SPINDOWN PARK STOW_PROP DEPLOY_LEGS LEGS STOW_LEGS HOLD_FAULT KILLED).  N none, L land, H hold, K kill.

| fault | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| BATT_WARN | N | N | N | N | N | L | L | N | N | N | N | N | N | N | N | N |
| BATT_CRIT | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| BMS_ALERT | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| ESC_LINK | N | N | N | N | H | K | K | K | N | N | N | N | N | N | N | N |
| ESC_FAULT | N | N | N | N | H | K | K | K | N | N | N | N | N | N | N | N |
| ESC_WINDING | N | N | N | N | H | L | L | N | N | N | N | N | N | N | N | N |
| IMU_FAIL | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| TILT | N | N | N | H | H | L | K | K | N | N | N | H | N | N | N | N |
| RING_LINK | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| LOCK_MISMATCH | N | N | N | H | H | L | L | L | N | N | H | H | H | H | N | N |
| RADIO_LOSS | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| COMPUTE_LOSS | N | N | N | N | N | N | N | N | N | N | N | N | N | N | N | N |
| FC_TEMP | N | N | H | H | H | L | L | N | N | N | H | H | H | H | N | N |
| SERVO_FAULT | N | N | N | H | N | N | N | N | N | N | H | H | H | H | N | N |
| RANGE_LOSS | N | N | N | N | N | L | L | N | N | N | N | N | N | N | N | N |
| FLOW_LOSS | N | N | N | N | N | L | L | N | N | N | N | N | N | N | N | N |
| BARO_FAIL | N | N | N | N | N | N | N | N | N | N | N | N | N | N | N | N |
| KILL_LINE | K | K | K | K | K | K | K | K | K | K | K | K | K | K | K | N |
| WDG_RESET | K | K | K | K | K | K | K | K | K | K | K | K | K | K | K | N |
