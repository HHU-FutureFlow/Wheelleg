#ifndef CHASSIS_PARK_H
#define CHASSIS_PARK_H

#include "robot_def.h"

#define CHASSIS_PARK_ARRIVAL_M  0.01f /* m，收腿实测容差，待实车验证 */
#define CHASSIS_PARK_TIMEOUT_MS 3000u /* 0.35→0.13 m 默认约 1.1 s，含驻留和跟踪余量 */

typedef enum
{
    CHASSIS_PARK_IDLE = 0,
    CHASSIS_PARK_RETRACTING,
    CHASSIS_PARK_STOPPED
} ChassisParkState_e;

typedef enum
{
    CHASSIS_PARK_RESULT_NONE = 0,
    CHASSIS_PARK_RESULT_REACHED,
    CHASSIS_PARK_RESULT_CANCELLED,
    CHASSIS_PARK_RESULT_TIMEOUT,
    CHASSIS_PARK_RESULT_FEEDBACK,
    CHASSIS_PARK_RESULT_BALANCE_LOST,
    CHASSIS_PARK_RESULT_LINK_LOST,
    CHASSIS_PARK_RESULT_INTERRUPTED,
    CHASSIS_PARK_RESULT_BYPASS
} ChassisParkResult_e;

typedef struct
{
    chassis_park_cmd_e command;
    uint32_t now_ms;
    float length[2]; /* 左、右实测，m */
    uint8_t can_balance;
    uint8_t feedback_ready;
} ChassisParkInput_s;

typedef struct
{
    float length[2]; /* 左、右目标，m */
    float step[2];   /* 本拍增量，用于现有的关节摩擦前馈 */
} ChassisParkReference_s;

extern volatile uint8_t chassis_park_state;  /* EP 读取 ChassisParkState_e */
extern volatile uint8_t chassis_park_result; /* EP 读取最近一次 ChassisParkResult_e */

/* 由 1 kHz 底盘任务调用。仅在收腿态使用输出参考。 */
void ChassisPark_Update(const ChassisParkInput_s *input, ChassisParkReference_s *ref);

/* 零力保持期间保留首次撤力原因，直到收到运行命令且反馈恢复。 */
void ChassisPark_Stop(ChassisParkResult_e result);
void ChassisPark_Resume(void);

#endif
