#include "vofa.h"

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
/*     //填需要发送的数据 需要观察的变量等
    s_vofa_send.send_data_array[0]  = g_foc.iq;
    s_vofa_send.send_data_array[1]  = g_foc.iq_target;
    s_vofa_send.send_data_array[2]  = g_foc.id_target;
    s_vofa_send.send_data_array[3]  = g_current.iu;
    s_vofa_send.send_data_array[4]  = encoder_get_mech_angle_aligned(&g_kth7823) * 180.0f / PI;
    s_vofa_send.send_data_array[5]  = encoder_get_speed_rpm(&g_kth7823);
    s_vofa_send.send_data_array[6]  = g_foc.rpm_target;
    s_vofa_send.send_data_array[7]  = g_foc.id;
    s_vofa_send.send_data_array[8]  = g_foc.vq;
    s_vofa_send.send_data_array[9]  = g_foc.vd;
    s_vofa_send.send_data_array[10] = g_current.vbus;
    s_vofa_send.send_data_array[11] = g_foc.theta; */
        float pos_target_deg = g_profile.theta_target * 180.0f / PI;
    float pos_actual_deg = encoder_get_mech_angle_total(&g_kth7823) * 180.0f / PI;

    s_vofa_send.send_data_array[0]  = pos_target_deg;                       /* 规划位置(°) */
    s_vofa_send.send_data_array[1]  = pos_actual_deg;                       /* 实际位置(°) */
    s_vofa_send.send_data_array[2]  = pos_target_deg - pos_actual_deg;      /* 位置误差(°) */
    s_vofa_send.send_data_array[3]  = g_foc.rpm_ramp;                       /* 速度给定(rpm) */
    s_vofa_send.send_data_array[4]  = encoder_get_speed_rpm(&g_kth7823);    /* 实际转速(rpm) */
    s_vofa_send.send_data_array[5]  = g_pid_pos.output;                     /* 位置环输出(rpm) */
    s_vofa_send.send_data_array[6]  = g_foc.iq_target;                      /* 速度环输出(A) */
    s_vofa_send.send_data_array[7]  = g_foc.iq_ref;                         /* iq总给定(含前馈) */
    s_vofa_send.send_data_array[8]  = g_foc.iq;                             /* 实际iq */
    s_vofa_send.send_data_array[9]  = g_foc.id;
    s_vofa_send.send_data_array[10] = g_foc.vq;
    s_vofa_send.send_data_array[11] = g_current.vbus;


    vofa_data_process();
}