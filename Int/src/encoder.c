#include "encoder.h"

Encoder_t g_kth7823;

/**
 * @brief 把角度归一化为0-2π内
 * @param angle 弧度角度值
 * @return 返回角度弧度值
 */
static float encoder_wrap_0_2pi(float angle)
{
    while (angle < 0.0f)
    {
        angle += TWO_PI;
    }
    while (angle >= TWO_PI)
    {
        angle -= TWO_PI;
    }
    return angle;
}


/**
 * @brief 编码器初始化
 * @param enc 编码器参数结构体实例
 * @param htim 编码器绑定的定时器
 * @param cpr  编码器机械一圈定时器计数值
 * @param pole_pairs 电机极对数
 */
void encoder_init(Encoder_t* enc,TIM_HandleTypeDef* htim,uint16_t cpr,uint8_t pole_pairs)
{
    enc->htim = htim;
    enc->cpr =  cpr;
    enc->pole_pairs = pole_pairs;
    enc->dir = 1;
    enc->zero_offset = 0.0f;
    enc->total = 0;
    enc->delta = 0;
    enc->last = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
    enc->spd_count = 0;
    enc->spd_tick  = 0;
    enc->speed     = 0.0f;
    enc->speed_filt = 0.0f;

    HAL_TIM_Encoder_Start(htim,TIM_CHANNEL_1|TIM_CHANNEL_2);
}

/**
 * @brief 定时读取编码器角度值
 * @param enc 编码器结构体实例
 */
void encoder_update(Encoder_t *enc)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);

    /*
     * 有符号差值：正转为正、反转为负，
     * 并自动处理 16 位计数器 0 <-> 65535 的回绕。
     * 例：65535 - 0 = 65535，强转 int16_t 后为 -1（反转 1 步）
     * 注意：若换成 32 位定时器（TIM2/TIM5），此处改为 (int32_t)
     */
    enc->delta  = (int16_t)(now - enc->last);
    enc->last   = now;
    enc->total += enc->delta;      /* 累计计数，支持多圈、可为负 */

    /* 速度估计：攒够 ENCODER_SPEED_TICKS 个周期再算，避开单周期量化噪声 */
    enc->spd_count += enc->delta;
    if (++enc->spd_tick >= ENCODER_SPEED_TICKS)
    {
        enc->speed = (float)(enc->spd_count * enc->dir)
                   / (float)enc->cpr * TWO_PI
                   / ENCODER_SPEED_DT;
                /* 一阶低通，滤掉测速的高频量化噪声 */
        enc->speed_filt += ENCODER_SPEED_LPF_ALPHA * (enc->speed - enc->speed_filt);
        enc->spd_count = 0;
        enc->spd_tick  = 0;
    }
}

/**
 * @brief 获取上次更新以来的位移增量
 * @param enc 编码器结构体实例
 * @return 计数增量（已按 dir 做方向修正，正=正转，负=反转）
 */
int32_t encoder_get_delta(const Encoder_t *enc)
{
    return (int32_t)enc->delta * enc->dir;
}

/**
 * @brief 获取编码器累计计数
 * @param enc 编码器结构体实例
 * @return 累计计数（已按 dir 做方向修正）
 */
int32_t encoder_get_total(const Encoder_t *enc)
{
    return enc->total * enc->dir;
}

/**
 * @brief 获取当前机械角度(弧度值)
 * @param enc 编码器结构体实例
 * @return 机械角度弧度值
 */
float encoder_get_mech_angle(const Encoder_t *enc)
{
    /* 取一圈内的计数：total 可能为负，C 语言负数取模结果仍为负，需补正 */
    int32_t count = encoder_get_total(enc) % (int32_t)enc->cpr;
    if (count < 0)
    {
        count += enc->cpr;
    }
   return (float)count / (float)enc->cpr * TWO_PI;
}

/**
 * @brief 获取相对对齐零点的机械角(弧度)，归到 [0, 2π)
 * @param enc 编码器结构体实例
 * @return 对齐后的机械角
 */
float encoder_get_mech_angle_aligned(const Encoder_t *enc)
{
    return encoder_wrap_0_2pi(encoder_get_mech_angle(enc) - enc->zero_offset);
}


/**
 * @brief 获取累计走过的机械角度(会超过2π)
 * @param enc 编码器结构体实例
 * @return 累计走过的机械角度
 */
float encoder_get_mech_angle_total(const Encoder_t* enc)
{
    return (float)encoder_get_total(enc) / (float)enc->cpr * TWO_PI;
}

/**
 * @brief 获取当前电角度
 * @param enc 编码器结构体实例
 * @return  返回电角度(归到0-2π)
 */
float encoder_get_elec_angle(const Encoder_t *enc)
{
    float mech = encoder_get_mech_angle(enc) - enc->zero_offset;

    /* 一圈机械角对应 pole_pairs 圈电角度，乘完必须折叠回 [0, 2π) */
    return encoder_wrap_0_2pi(mech * (float)enc->pole_pairs);
}

/**
  * @brief  设置旋转方向修正
  * @param  dir 正数 = 不反向；负数 = 反向
  * @note   用于“编码器计数方向与电机相序相反”的情况，避免改接线
  */
void encoder_set_dir(Encoder_t *enc, int8_t dir)
{
    enc->dir = (dir < 0) ? -1 : 1;
}

/**
  * @brief  把当前机械角记录为电角度零点（强制对齐完成后调用）
  * @param  enc 编码器对象
  */
void encoder_set_zero(Encoder_t *enc)
{
    enc->zero_offset = encoder_get_mech_angle(enc);
}

/**
 * @brief 获取机械角速度
 * @param enc 编码器对象
 * @return 机械角速度(rad/s)，带符号，正 = 正转
 */
float encoder_get_mech_speed(const Encoder_t *enc)
{
    return enc->speed_filt;
}

/// @brief 获取电角度速度
/// @param enc 编码器对象
/// @return     电角度速度rad/s
float encoder_get_elec_speed(const Encoder_t *enc)
{
    return enc->speed_filt * (float)enc->pole_pairs;
}

/**
 * @brief 获取机械转速
 * @param enc 编码器对象
 * @return 机械转速(RPM)，带符号
 */
float encoder_get_speed_rpm(const Encoder_t *enc)
{
    return enc->speed_filt * 60.0f / TWO_PI;
}
