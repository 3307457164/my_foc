#include "vofa.h"
#include <math.h>

//发送结构体实例
static VofaSend_t s_vofa_send;

/// @brief vofa数据处理函数
/// @param  无
static void vofa_data_process(void)
{
    //把要发送的数据复制到byte_data stm32为小端(一个float为4字节 低地址存低位数据高地址存高位数据) vofa也是按照小端解析的
    memcpy(s_vofa_send.byte_data_array,s_vofa_send.send_data_array,DATA_NUM * sizeof(float));
    s_vofa_send.byte_data_array[DATA_LEN-4] = 0x00;
    s_vofa_send.byte_data_array[DATA_LEN-3] = 0x00;
    s_vofa_send.byte_data_array[DATA_LEN-2] = 0x80;
    s_vofa_send.byte_data_array[DATA_LEN-1] = 0x7F;

    HAL_UART_Transmit(&huart2,(uint8_t*)s_vofa_send.byte_data_array,DATA_LEN,10);
}

/// @brief vofa发送函数
/// @param 无 
void vofa_send_task(void)
{
#if 0
    /* 临时3通道：三相电流 */
    s_vofa_send.send_data_array[0] = g_current.iu;   /* U相电流(A) */
    s_vofa_send.send_data_array[1] = g_current.iv;   /* V相电流(A) */
    s_vofa_send.send_data_array[2] = g_current.iw;   /* W相电流(A) */
#endif

#if 1
    /* 无感影子运行验证：观测器/PLL 与编码器对照 */
    float elec_enc_deg = encoder_get_elec_angle(&g_kth7823) * 180.0f / PI;
    float elec_pll_deg = g_pll.theta * 180.0f / PI;
    float elec_err_deg = elec_pll_deg - elec_enc_deg;
    if (elec_err_deg > 180.0f)       elec_err_deg -= 360.0f;
    else if (elec_err_deg < -180.0f) elec_err_deg += 360.0f;

    float emf_hat = sqrtf(g_emf_obs.e_hat_alpha * g_emf_obs.e_hat_alpha
                        + g_emf_obs.e_hat_beta  * g_emf_obs.e_hat_beta);
    float emf_theory = EMF_KE * fabsf(encoder_get_mech_speed(&g_kth7823));

    s_vofa_send.send_data_array[0]  = elec_enc_deg;                         /* 编码器电角度(°) */
    s_vofa_send.send_data_array[1]  = elec_pll_deg;                         /* PLL电角度(°) */
    s_vofa_send.send_data_array[2]  = elec_err_deg;                         /* 角度差 PLL-编码器(°) */
    s_vofa_send.send_data_array[3]  = emf_hat;                              /* 观测反电动势幅值(V) */
    s_vofa_send.send_data_array[4]  = emf_theory;                           /* 理论反电动势(V) */
    s_vofa_send.send_data_array[5]  = encoder_get_speed_rpm(&g_kth7823);    /* 编码器转速(rpm) */
    s_vofa_send.send_data_array[6]  = g_pll.omega_filt * 60.0f / (TWO_PI * MOTOR_POLE_PAIRS); /* PLL转速(rpm) */
    s_vofa_send.send_data_array[7]  = (float)g_pll.locked;                  /* PLL锁定标志 */
    s_vofa_send.send_data_array[8]  = g_emf_obs.omega * 60.0f / (TWO_PI * MOTOR_POLE_PAIRS);  /* 幅值法转速(rpm) */
    s_vofa_send.send_data_array[9]  = g_current.iu;                             /* 实际iq(A) */
    s_vofa_send.send_data_array[10] = g_current.iv;                             /* vq(V) */
    s_vofa_send.send_data_array[11] = g_current.iw;                       /* 母线电压(V) */
#endif

    vofa_data_process();
}
