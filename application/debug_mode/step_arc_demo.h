#ifndef STEP_ARC_DEMO_H
#define STEP_ARC_DEMO_H

#include <stdint.h>

typedef enum
{
    STEP_ARC_DEMO_RUNNING,
    STEP_ARC_DEMO_DONE,
    STEP_ARC_DEMO_INVALID
} StepArcDemoResult_e;

typedef struct
{
    float command_nm[2][2]; /* 左右、前后，电机原始方向 */
    float reference_speed_rad_s[2][2]; /* 左右、前后，供 EP 对照实际关节响应 */
} StepArcDemoDebug_s;

extern volatile StepArcDemoDebug_s step_arc_demo_dbg;

void StepArcDemo_Reset(void);
uint32_t StepArcDemo_TimeoutMs(void);
StepArcDemoResult_e StepArcDemo_Update(const float length[2], const float theta[2], uint8_t start);

#endif
