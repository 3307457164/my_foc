#ifndef __CMD_PARSER_H__
#define __CMD_PARSER_H__

#include <stdint.h>

/* 当前支持的命令编号 */
typedef enum
{
    CMD_ID_NONE = 0,
    CMD_ID_CLEAR,
    CMD_ID_STOP,
    CMD_ID_RPM,
    CMD_ID_POS,
    CMD_ID_ENC,
    CMD_ID_FAULT,
    CMD_ID_HELP
} CmdId_t;

/* 解析后的一条命令 */
typedef struct
{
    CmdId_t id;      /* 命令类型 */
    int32_t rpm;     /* rpm= 命令携带的数值 */
    int32_t pos_deg; /* pos= 命令携带的角度(度)，带符号，相对当前位置 */
    int32_t enc;     /* enc= 命令：1=有感 0=无感 */
} Cmd_t;

/**
 * @brief 严格解析一条命令
 * @param line 完整命令行
 * @param cmd  解析结果
 * @return 1:格式正确 0:格式错误
 */
uint8_t cmd_parser_parse(const char *line, Cmd_t *cmd);

#endif
