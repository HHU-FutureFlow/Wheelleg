#include "leso.h"
#include "general_def.h"
#include "motor_def.h"

void leso_reset(leso_t *st, const float y[LESO_N])
{
    for (unsigned i = 0; i < LESO_N; i++)
        st->xe[i] = y[i];
    for (unsigned i = LESO_N; i < LESO_E; i++)
        st->xe[i] = 0.0f;
    st->inited = 1u;
}

void leso_update(leso_t *st, const float y[LESO_N], const float u[LESO_M],
                 const float Ae[LESO_E][LESO_E], const float Be[LESO_E][LESO_M],
                 const float L[LESO_E][LESO_N], float d_max)
{
    if (!st->inited)
        leso_reset(st, y);

    float *xe = st->xe;
    float e[LESO_N];
    for (unsigned j = 0; j < LESO_N; j++)
        e[j] = y[j] - xe[j];

    float xn[LESO_E];
    for (unsigned i = 0; i < LESO_E; i++)   /* xn = Ae·xe */
    {
        float acc = 0.0f;
        const float *row = Ae[i];
        for (unsigned j = 0; j < LESO_E; j++)
            acc += row[j] * xe[j];
        xn[i] = acc;
    }
    for (unsigned i = 0; i < LESO_E; i++)   /* += Be·u (u 必须是实际作用力矩) */
    {
        float acc = 0.0f;
        const float *row = Be[i];
        for (unsigned j = 0; j < LESO_M; j++)
            acc += row[j] * u[j];
        xn[i] += acc;
    }
    for (unsigned i = 0; i < LESO_E; i++)   /* += L·e */
    {
        float acc = 0.0f;
        const float *row = L[i];
        for (unsigned j = 0; j < LESO_N; j++)
            acc += row[j] * e[j];
        xn[i] += acc;
    }

    for (unsigned i = 0; i < LESO_E; i++)
        xe[i] = xn[i];
    for (unsigned i = LESO_N; i < LESO_E; i++)  /* d̂ 限幅: 安全护栏 */
        LIMIT_MIN_MAX(xe[i], -d_max, d_max);
}
