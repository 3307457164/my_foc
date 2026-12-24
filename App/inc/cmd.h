#ifndef __CMD_H__
#define __CMD_H__

#include "main.h"
#include "cmd_parser.h"

#define CMD_RX_MAX_LEN     32
#define CMD_LINE_MAX       32
#define CMD_RPM_LIMIT      1800     /* 速度命令限幅(rpm) */
#define CMD_POS_LIMIT_DEG  3600     /* 位置命令单次最多走 10 圈 */

/* 命令执行结果 */
typedef enum
{
    CMD_RES_OK = 0,
    CMD_RES_ERR
} CmdRes_t;

void cmd_init(void);
void cmd_task(void);
CmdRes_t cmd_execute(const Cmd_t *cmd);

#endif
