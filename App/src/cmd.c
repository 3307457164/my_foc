#include <stdio.h>
#include <string.h>
#include "cmd.h"
#include "usart.h"
#include "foc_run.h"
#include "motor_driver.h"
#include "encoder.h"

static uint8_t s_cmd_rx_buffer[CMD_RX_MAX_LEN + 1];
static volatile uint8_t s_cmd_rx_size;
static volatile uint8_t s_cmd_rx_ready;

/* 用来拼接一条完整命令 */
static uint8_t s_cmd_line[CMD_LINE_MAX];
static uint8_t s_cmd_line_len;
static uint8_t s_cmd_line_overflow; /* 溢出标志位 */

static void cmd_start_receive(void)
{
    HAL_UARTEx_ReceiveToIdle_IT(&huart3, s_cmd_rx_buffer, CMD_RX_MAX_LEN);
}

void cmd_init(void)
{
    s_cmd_rx_size       = 0;
    s_cmd_rx_ready      = 0;
    s_cmd_line_len      = 0;
    s_cmd_line_overflow = 0;
    cmd_start_receive();
}

/**
 * @brief stop 命令：撤力 + 关功率级，电机自由滑行
 */
static void cmd_handle_stop(const Cmd_t *cmd)
{
    (void)cmd;
    g_foc.rpm_target = 0.0f;
    g_foc.iq_target  = 0.0f;
    g_foc.id_target  = 0.0f;
    g_foc.rpm_ramp   = 0.0f;
    g_foc.vd         = 0.0f;
    g_foc.vq         = 0.0f;
    g_foc.mode       = FOC_MODE_STOP;
    pid_reset(&g_pid_id);
    pid_reset(&g_pid_iq);
    pid_reset(&g_pid_speed);
    pid_reset(&g_pid_pos);
    profile_stop(&g_profile);
    motor_driver_disable();
    printf("ok\r\n");
}

/**
 * @brief rpm 命令：速度模式，目标转速按 PROFILE_AMAX_RPM_S 斜坡推进
 */
static void cmd_handle_rpm(const Cmd_t *cmd)
{
    if ((cmd->rpm < -CMD_RPM_LIMIT) || (cmd->rpm > CMD_RPM_LIMIT))
    {
        printf("error\r\n");
        return;
    }
    if (cmd->rpm == 0)
    {
        cmd_handle_stop(cmd);
        return;
    }
    if (g_current.vbus < VBUS_MIN_RUN)
    {
        printf("error vbus\r\n");
        return;
    }

    /* 从别的模式切进速度模式：清积分，斜坡起点取当前实际转速，避免掉速 */
    if (g_foc.mode != FOC_MODE_SPEED)
    {
        pid_reset(&g_pid_speed);
        pid_reset(&g_pid_iq);
        pid_reset(&g_pid_id);
        g_foc.rpm_ramp = encoder_get_speed_rpm(&g_kth7823);
    }

    g_foc.rpm_target = (float)cmd->rpm;
    g_foc.mode       = FOC_MODE_SPEED;
    motor_driver_enable();
    printf("ok\r\n");
}

/**
 * @brief pos 命令：相对当前位置走 N 度，走完停在目标位置
 */
static void cmd_handle_pos(const Cmd_t *cmd)
{
    if ((cmd->pos_deg < -CMD_POS_LIMIT_DEG) || (cmd->pos_deg > CMD_POS_LIMIT_DEG))
    {
        printf("error\r\n");
        return;
    }
    if (g_current.vbus < VBUS_MIN_RUN)
    {
        printf("error vbus\r\n");
        return;
    }

    /* 新一段轨迹：清掉上一段留下的积分和规划残留 */
    pid_reset(&g_pid_pos);
    pid_reset(&g_pid_speed);
    g_profile.omega_target = 0.0f;
    g_profile.alpha_target = 0.0f;

    /* 只登记一笔请求，真正 start 交给位置环中断去做，免得和它抢结构体 */
    g_foc.mode = FOC_MODE_POSITION;
    g_profile.start_delta   = (float)cmd->pos_deg * TWO_PI / 360.0f;
    g_profile.start_request = 1;
    motor_driver_enable();
    printf("ok\r\n");
}

/**
 * @brief help 命令：打印可用命令格式
 */
static void cmd_handle_help(const Cmd_t *cmd)
{
    (void)cmd;
    printf("rpm=<n> pos=<deg> stop help\r\n");
}

/* 命令处理函数统一类型 */
typedef void (*CmdHandler_t)(const Cmd_t *cmd);

/* 命令编号与处理函数的映射 */
typedef struct
{
    CmdId_t id;
    CmdHandler_t handler;
} CmdItem_t;

/* 新增命令时，在这里增加一行 */
static const CmdItem_t s_cmd_table[] =
{
    { CMD_ID_STOP, cmd_handle_stop },
    { CMD_ID_RPM,  cmd_handle_rpm  },
    { CMD_ID_POS,  cmd_handle_pos  },
    { CMD_ID_HELP, cmd_handle_help },
};

/**
 * @brief 根据命令编号查找并执行处理函数
 */
static void cmd_dispatch(char *line)
{
    Cmd_t cmd;
    uint32_t i;

    if (!cmd_parser_parse(line, &cmd))
    {
        printf("error\r\n");
        return;
    }

    for (i = 0U; i < (sizeof(s_cmd_table) / sizeof(s_cmd_table[0])); i++)
    {
        if (cmd.id == s_cmd_table[i].id)
        {
            s_cmd_table[i].handler(&cmd);
            return;
        }
    }
    printf("error\r\n");
}

void cmd_task(void)
{
    uint16_t size;
    uint8_t rx_chunk[CMD_RX_MAX_LEN];

    /* 没有接收到数据直接返回 */
    if (!s_cmd_rx_ready) return;

    /* 接收中断回调可能会打断复制数组，关闭中断 */
    __disable_irq();

    size = s_cmd_rx_size;
    if (size > CMD_RX_MAX_LEN) size = CMD_RX_MAX_LEN;
    memcpy(rx_chunk, s_cmd_rx_buffer, size);
    s_cmd_rx_ready = 0; /* 数据已经从缓冲区取出 */

    __enable_irq();

    /* 逐字节拼成完整命令行 */
    for (uint16_t i = 0; i < size; i++)
    {
        if ((rx_chunk[i] == '\r') || (rx_chunk[i] == '\n'))
        {
            if (s_cmd_line_overflow) printf("error\r\n");
            else if (s_cmd_line_len > 0)
            {
                s_cmd_line[s_cmd_line_len] = '\0';
                cmd_dispatch((char *)s_cmd_line);
            }
            s_cmd_line_len      = 0;
            s_cmd_line_overflow = 0;
            continue;
        }

        if (s_cmd_line_len < (CMD_LINE_MAX - 1))
        {
            s_cmd_line[s_cmd_line_len] = rx_chunk[i];
            s_cmd_line_len++;
        }
        else s_cmd_line_overflow = 1;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART3)
    {
        s_cmd_rx_size  = Size;
        s_cmd_rx_ready = 1;
        cmd_start_receive();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        /* 出现溢出或帧错误后恢复接收 */
        cmd_start_receive();
    }
}
