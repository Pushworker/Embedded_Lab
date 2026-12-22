#ifndef __PROTOCOL_H
#define __PROTOCOL_H

/*
 * 帧格式（固定 5 字节）：
 * [0] 帧头 FRAME_HEAD
 * [1] 指令 CMD
 * [2] 数据 DATA
 * [3] 校验 CHECK = FRAME_HEAD ^ CMD ^ DATA
 * [4] 帧尾 FRAME_TAIL
 *
 * 示例：打开窗帘
 * AA 03 01 A8 55
 */

#define FRAME_HEAD 0xAA   /* 帧头 */
#define FRAME_TAIL 0x55   /* 帧尾 */

/* ===== 下行命令：ESP32 -> STM32 ===== */
#define CMD_MOTOR    0x01 /* 电机测试：DATA 为 0 停止，1~100 速度 */
#define CMD_LED      0x02 /* LED 测试：DATA=1 翻转 PA5 */
#define CMD_CURTAIN  0x03 /* 窗帘控制：DATA 见下方 CURTAIN_xxx */
#define CMD_QUERY    0x04 /* 查询当前状态 */

/* ===== 上行状态：STM32 -> ESP32 ===== */
#define CMD_STATUS   0x81 /* 状态上报：DATA 为当前开合度 0~100 */
#define CMD_FAULT    0x82 /* 故障上报：DATA 为故障码 */

/* ===== 窗帘控制数据 ===== */
#define CURTAIN_STOP   0x00 /* 停止 */
#define CURTAIN_OPEN   0x01 /* 打开 */
#define CURTAIN_CLOSE  0x02 /* 关闭 */

/* 校验计算：帧头 ^ 指令 ^ 数据 */
#define CALC_CHECK(cmd, data) ((FRAME_HEAD) ^ (cmd) ^ (data))

#endif /* __PROTOCOL_H */