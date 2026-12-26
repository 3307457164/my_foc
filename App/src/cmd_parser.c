#include "cmd_parser.h"
#include <string.h>

/**
 * @brief 严格解析有符号十进制整数
 * @param text  输入字符串
 * @param value 解析结果
 * @return 1:格式正确 0:格式错误
 */
static uint8_t cmd_parser_parse_i32(const char *text, int32_t *value)
{
    const char *cursor = text;
    uint8_t negative = 0U;
    uint32_t result = 0U;

    if ((text == NULL) || (value == NULL)) return 0U;
    /* 只允许负号出现在第一个字符 */
    if (*cursor == '-')
    {
        negative = 1U;
        cursor++;
    }
    /* 负号后必须至少有一个数字 */
    if (*cursor == '\0') return 0U;

    while (*cursor != '\0')
    {
        uint32_t digit;
        if ((*cursor < '0') || (*cursor > '9')) return 0U;
        digit = (uint32_t)(*cursor - '0');
        /* 防止解析时发生整数溢出 */
        if (result > ((2147483647U - digit) / 10U)) return 0U;
        /* 从字符组装为数值 */
        result = (result * 10U) + digit;
        cursor++;
    }
    /* 如果有负号就把数字取负 */
    if (negative) *value = -(int32_t)result;
    else          *value = (int32_t)result;

    return 1U;
}

/**
 * @brief 严格解析一条完整命令
 * @param line 完整命令行
 * @param cmd  解析结果
 * @return 1:格式正确 0:格式错误
 */
uint8_t cmd_parser_parse(const char *line, Cmd_t *cmd)
{
    if ((line == NULL) || (cmd == NULL)) return 0U;
    cmd->id  = CMD_ID_NONE;
    cmd->rpm = 0;
    cmd->pos_deg = 0;
    cmd->enc = 0;

    /* stop/help/clear/fault 必须完全一致 */
    if (strcmp(line, "stop") == 0)
    {
        cmd->id = CMD_ID_STOP;
        return 1U;
    }
    if (strcmp(line, "help") == 0)
    {
        cmd->id = CMD_ID_HELP;
        return 1U;
    }
    if (strcmp(line, "clear") == 0)
    {
        cmd->id = CMD_ID_CLEAR;
        return 1U;
    }
    if (strcmp(line, "fault") == 0)
    {
        cmd->id = CMD_ID_FAULT;
        return 1U;
    }
    /* rpm= 后面必须直接跟十进制整数 */
    if (strncmp(line, "rpm=", 4U) == 0)
    {
        if (!cmd_parser_parse_i32(&line[4], &cmd->rpm)) return 0U;
        cmd->id = CMD_ID_RPM;
        return 1U;
    }
    /* pos= 后面必须直接跟十进制整数(单位:度，相对当前位置) */
    if (strncmp(line, "pos=", 4U) == 0)
    {
        if (!cmd_parser_parse_i32(&line[4], &cmd->pos_deg)) return 0U;
        cmd->id = CMD_ID_POS;
        return 1U;
    }
    /* enc= 后面必须直接跟 0(无感) 或 1(有感) */
    if (strncmp(line, "enc=", 4U) == 0)
    {
        if (!cmd_parser_parse_i32(&line[4], &cmd->enc)) return 0U;
        cmd->id = CMD_ID_ENC;
        return 1U;
    }
    return 0U;
}
