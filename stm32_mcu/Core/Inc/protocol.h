#ifndef __PROTOCOL_H
#define __PROTOCOL_H

/* 帧头 / 帧尾 */
#define FRAME_HEAD 0xAA
#define FRAME_TAIL 0x55

/* 下行命令：ESP32 -> STM32 */
#define CMD_MOTOR    0x01  /* 电机测试：0停，1开，2关 */
#define CMD_LED      0x02  /* LED 测试 */
#define CMD_CURTAIN  0x03  /* 窗帘控制 */
#define CMD_QUERY    0x04  /* 查询状态 */

/* 上行状态：STM32 -> ESP32 */
#define CMD_STATUS   0x81  /* 状态上报：DATA 为状态码 */
#define CMD_FAULT    0x82  /* 故障上报 */

/* 窗帘控制数据（用于 CMD_CURTAIN 的 DATA） */
#define CURTAIN_STOP   0x00
#define CURTAIN_OPEN   0x01
#define CURTAIN_CLOSE  0x02

/* 校验：帧头 ^ 指令 ^ 数据 */
#define CALC_CHECK(cmd, data) ((FRAME_HEAD) ^ (cmd) ^ (data))

#endif /* __PROTOCOL_H */