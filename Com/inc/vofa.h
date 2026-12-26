#ifndef __VOFA_H__
#define __VOFA_H__

#include "main.h"
#include "string.h"
#include "usart.h"
#include "foc_param.h"
#include "foc_run.h"
#include "current_sense.h"
#include "encoder.h"

#define DATA_NUM 12 //发送数据数量（12通道：观测器/PLL影子验证；3通道电流代码见vofa.c注释）
#define DATA_LEN (DATA_NUM * 4 + 4)//发送数据长度(每个数据为一个float四字节 还要加4个字节协议帧尾)

typedef struct 
{
    float   send_data_array[DATA_NUM];
    uint8_t byte_data_array[DATA_LEN];
}VofaSend_t;

void vofa_send_task(void);

#endif
