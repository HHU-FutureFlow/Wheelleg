#include "chassis_park.h"
#include "chassis_recovery.h"
#include <math.h>

#define PARK_MIN_VALID_LENGTH_M 0.05f /* 与起立位形判定共用的实测有效下限 */

volatile uint8_t chassis_park_state = CHASSIS_PARK_IDLE;
volatile uint8_t chassis_park_result = CHASSIS_PARK_RESULT_NONE;

static uint32_t started_ms;
static uint16_t arrival_ticks;
static uint16_t hold_ticks;
static float target_length;
static float retract_step;
static float length_ref[2];

void ChassisPark_Stop(ChassisParkResult_e result)
{
    if (chassis_park_state != CHASSIS_PARK_STOPPED)
    {
        chassis_park_result = result;
        chassis_park_state = CHASSIS_PARK_STOPPED;
    }
}

void ChassisPark_Resume(void)
{
    chassis_park_state = CHASSIS_PARK_IDLE;
}

void ChassisPark_Update(const ChassisParkInput_s *input, ChassisParkReference_s *ref)
{
    if (chassis_park_state == CHASSIS_PARK_STOPPED ||
        (chassis_park_state == CHASSIS_PARK_IDLE && input->command != CHASSIS_PARK_REQUEST))
        return;

    if (!input->feedback_ready || !isfinite(input->length[0]) ||
        !isfinite(input->length[1]) || input->length[0] <= PARK_MIN_VALID_LENGTH_M ||
        input->length[1] <= PARK_MIN_VALID_LENGTH_M)
    {
        ChassisPark_Stop(CHASSIS_PARK_RESULT_FEEDBACK);
        return;
    }

    if (!input->can_balance)
    {
        ChassisPark_Stop(chassis_park_state == CHASSIS_PARK_RETRACTING
                        ? CHASSIS_PARK_RESULT_BALANCE_LOST : CHASSIS_PARK_RESULT_BYPASS);
        return;
    }

    if (input->command == CHASSIS_PARK_RUN)
    {
        chassis_park_result = CHASSIS_PARK_RESULT_CANCELLED;
        ChassisPark_Resume();
        return;
    }

    if (chassis_park_state == CHASSIS_PARK_IDLE)
    {
        target_length = rec_l_low;
        retract_step = rec_lift_rate;
        hold_ticks = rec_hold_ticks;
        if (!isfinite(target_length) || target_length <= PARK_MIN_VALID_LENGTH_M ||
            !isfinite(retract_step) || retract_step <= 0.0f)
        {
            ChassisPark_Stop(CHASSIS_PARK_RESULT_BYPASS);
            return;
        }

        started_ms = input->now_ms;
        arrival_ticks = 0;
        length_ref[0] = input->length[0];
        length_ref[1] = input->length[1];
        chassis_park_result = CHASSIS_PARK_RESULT_NONE;
        chassis_park_state = CHASSIS_PARK_RETRACTING;
    }

    if (input->now_ms - started_ms >= CHASSIS_PARK_TIMEOUT_MS)
    {
        ChassisPark_Stop(CHASSIS_PARK_RESULT_TIMEOUT);
        return;
    }

    const float arrival_length = target_length + CHASSIS_PARK_ARRIVAL_M;
    if (input->length[0] <= arrival_length && input->length[1] <= arrival_length)
    {
        if (++arrival_ticks >= hold_ticks)
        {
            ChassisPark_Stop(CHASSIS_PARK_RESULT_REACHED);
            return;
        }
    }
    else
    {
        arrival_ticks = 0;
    }

    for (unsigned side = 0; side < 2; ++side)
    {
        const float previous = length_ref[side];
        /* 低于停放目标的那一侧也只保持或收短，避免蹲下时伸腿。 */
        if (previous > target_length)
            length_ref[side] = fmaxf(target_length, previous - retract_step);
        ref->length[side] = length_ref[side];
        ref->step[side] = length_ref[side] - previous;
    }
}
