#include "foc_cogging.h"
#include "foc_run.h"
#include "encoder.h"
#include <stdio.h>

float g_cogging_lut[COGGING_LUT_SIZE];

static volatile float    s_cal_sum[COGGING_LUT_SIZE];
static volatile uint16_t s_cal_cnt[COGGING_LUT_SIZE];

static volatile int8_t   s_cal_dir = 0;        /* 0=停, +1=正向扫描, -1=反向扫描 */
static volatile uint8_t  s_cal_done = 0U;
static volatile float    s_cal_travel = 0.0f;  /* 本圈已经走过的角度(度) */
static volatile uint8_t  s_cal_dec = 0U;       /* 采样分频计数 */

static uint8_t s_cogging_enabled = 0U;         /* 运行时前馈开关 */

void foc_cogging_init(void)
{
    uint16_t i;

    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        g_cogging_lut[i] = 0.0f;
        s_cal_sum[i] = 0.0f;
        s_cal_cnt[i] = 0U;
    }
    s_cal_dir = 0;
    s_cal_done = 0U;
    s_cal_travel = 0.0f;
    s_cal_dec = 0U;
    s_cogging_enabled = 0U;
}

void foc_cogging_enable(uint8_t en)
{
    s_cogging_enabled = en ? 1U : 0U;
}

uint8_t foc_cogging_is_enabled(void)
{
    return s_cogging_enabled;
}

/**
 * @brief 按对齐后的机械角查表，相邻两点线性插值
 * @param mech_angle_aligned 相对对齐零点的机械角(rad)，[0, 2π)
 * @return 该角度对应的补偿电流(A)
 */
float foc_cogging_get(float mech_angle_aligned)
{
    float pos;
    uint32_t i0;
    uint32_t i1;
    float frac;

    pos = mech_angle_aligned * ((float)COGGING_LUT_SIZE / TWO_PI);
    if (pos < 0.0f)
    {
        pos = 0.0f;
    }
    if (pos >= (float)COGGING_LUT_SIZE)
    {
        pos -= (float)COGGING_LUT_SIZE;
    }

    i0 = (uint32_t)pos;
    frac = pos - (float)i0;
    i1 = (i0 + 1U) % COGGING_LUT_SIZE;

    return g_cogging_lut[i0] + (g_cogging_lut[i1] - g_cogging_lut[i0]) * frac;
}

/* 清空采样累加器 */
static void cal_clear_accum(void)
{
    uint16_t i;

    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        s_cal_sum[i] = 0.0f;
        s_cal_cnt[i] = 0U;
    }
}

/* 把累加器换算成每点平均并存进 LUT
 * reverse_pass = 0：正向，直接覆盖
 * reverse_pass = 1：反向，与已有 LUT 取平均（消摩擦）
 * 返回没采到样点的格数，正常应为 0 */
static uint16_t cal_commit_pass(uint8_t reverse_pass)
{
    uint16_t i;
    uint16_t empty = 0U;

    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        if (s_cal_cnt[i] == 0U)
        {
            empty++;
            continue;
        }

        float avg = s_cal_sum[i] / (float)s_cal_cnt[i];

        if (reverse_pass)
        {
            g_cogging_lut[i] = 0.5f * (g_cogging_lut[i] + avg);
        }
        else
        {
            g_cogging_lut[i] = avg;
        }
    }
    return empty;
}

/* 等本圈扫描结束（60s 兜底超时） */
static uint8_t cal_wait_done(void)
{
    uint32_t t;

    for (t = 0U; t < 60000U; t++)
    {
        if (s_cal_done)
        {
            return 1U;
        }
        HAL_Delay(1U);
    }
    s_cal_dir = 0;
    return 0U;
}

/* 开始一圈：先清累加器，最后再放开方向让中断开始走斜坡 */
static void cal_start_pass(int8_t dir)
{
    cal_clear_accum();
    s_cal_travel = 0.0f;
    s_cal_dec = 0U;
    s_cal_done = 0U;
    __DMB();
    s_cal_dir = dir;
}

/* 位置目标对到当前位置，等转子停稳 */
static void cal_hold_here(uint16_t wait_ms)
{
    s_cal_dir = 0;
    g_foc.pos_target = encoder_get_mech_angle_total(&g_kth7823) * 180.0f / PI;
    g_foc.iq_target = 0.0f;
    HAL_Delay(wait_ms);
}

/**
 * @brief 齿槽保持电流标定：低速匀速正反各扫一圈，按 0.5° 分格平均 iq
 * @return 1 = 成功，0 = 超时失败
 * @note  调用前 TIM2 中断必须已启动、电机已使能、空载；全程用原环路增益
 */
uint8_t foc_cogging_calibrate(void)
{
    uint16_t i;
    uint16_t empty;
    float sum;
    float mean;

    s_cal_dir = 0;
    s_cogging_enabled = 0U;
    g_foc.mode = FOC_MODE_POSITION;

    /* 先锁住当前位置停稳 */
    cal_hold_here(300U);
    printf("Cogging cal start\r\n");

    /* ---------- 正向扫一圈 ---------- */
    cal_start_pass(+1);
    if (!cal_wait_done())
    {
        printf("Cogging timeout F\r\n");
        cal_hold_here(50U);
        return 0U;
    }
    empty = cal_commit_pass(0U);
    printf("Cogging F done, empty=%u\r\n", (unsigned)empty);
    cal_hold_here(200U);

    /* ---------- 反向扫一圈 ---------- */
    cal_start_pass(-1);
    if (!cal_wait_done())
    {
        printf("Cogging timeout R\r\n");
        cal_hold_here(50U);
        return 0U;
    }
    empty = cal_commit_pass(1U);
    printf("Cogging R done, empty=%u\r\n", (unsigned)empty);
    cal_hold_here(200U);

    /* ---------- 减均值 + 限幅 ---------- */
    sum = 0.0f;
    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        sum += g_cogging_lut[i];
    }
    mean = sum / (float)COGGING_LUT_SIZE;

    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        float v = g_cogging_lut[i] - mean;

        if (v > COGGING_LUT_MAX_IQ)  v = COGGING_LUT_MAX_IQ;
        if (v < -COGGING_LUT_MAX_IQ) v = -COGGING_LUT_MAX_IQ;
        g_cogging_lut[i] = v;
    }

    g_foc.iq_target = 0.0f;
    printf("Cogging cal done, mean=%d mA\r\n", (int)(mean * 1000.0f));
    return 1U;
}

/**
 * @brief 标定扫描：在 TIM2 控制中断末尾调用(20kHz)
 *        s_cal_dir = 0 时直接返回，不影响正常运行
 */
void foc_cogging_isr_tick(void)
{
    int8_t dir = s_cal_dir;
    float travel;

    if (dir == 0)
    {
        return;
    }

    /* 位置目标按固定速度走斜坡 */
    g_foc.pos_target += (float)dir * COGGING_CAL_STEP_DEG;
    s_cal_travel += COGGING_CAL_STEP_DEG;
    travel = s_cal_travel;

    /* 去掉前后各 30° 的加减速段，采样段多走 20°(按角度取模)保证 720 格都采到 */
    if ((travel >= COGGING_CAL_MARGIN_DEG) &&
        (travel <  (COGGING_CAL_MARGIN_DEG + COGGING_CAL_SAMPLE_SPAN_DEG)))
    {
        if (++s_cal_dec >= COGGING_CAL_SAMPLE_DIV)
        {
            float aligned;
            uint32_t idx;

            s_cal_dec = 0U;
            aligned = encoder_get_mech_angle_aligned(&g_kth7823);
            idx = (uint32_t)(aligned * ((float)COGGING_LUT_SIZE / TWO_PI) + 0.5f);
            if (idx >= COGGING_LUT_SIZE)
            {
                idx -= COGGING_LUT_SIZE;
            }

            s_cal_sum[idx] += g_foc.iq;
            s_cal_cnt[idx]++;
        }
    }

    if (travel >= (2.0f * COGGING_CAL_MARGIN_DEG + COGGING_CAL_SAMPLE_SPAN_DEG))
    {
        s_cal_dir = 0;
        __DMB();
        s_cal_done = 1U;
    }
}

/* 串口打印整张表：idx, angle_x10, iq_mA */
void foc_cogging_dump(void)
{
    uint16_t i;

    printf("idx,angle_x10,iq_mA\r\n");
    for (i = 0U; i < COGGING_LUT_SIZE; i++)
    {
        printf("%u,%u,%d\r\n",
               (unsigned)i,
               (unsigned)(i * 5U),
               (int)(g_cogging_lut[i] * 1000.0f));
    }
}
