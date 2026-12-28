#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#define FRAME_HEAD 0xAA // 帧头
#define FRAME_TAIL 0x55 // 帧尾

// 命令字定义
#define CMD_MOTOR 0x01 // 电机控制命令
#define CMD_LED 0x02   // LED 控制命令

// 校验和计算：帧头 ^ 命令字 ^ 数据
#define CALC_CHECK(cmd, data) (FRAME_HEAD ^ (cmd) ^ (data))

#endif