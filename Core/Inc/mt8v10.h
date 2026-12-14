/**
  ******************************************************************************
  * @file    mt8v10.h
  * @brief   MT8V10 磁编码器 —— 寄存器语义层（设备层）
  *
  *  本文件把 MT8V10 手册里的寄存器地址和取值翻译成有意义的函数，
  *  不关心帧/CRC/DE 时序（那是 modbus_rtu 层的事）。
  *
  *  寄存器表（Modbus 16 位寄存器地址，十进制）：
  *    1        当前角度值    只读  0~65535
  *    2        多圈计数      只读  有符号 16 位
  *    10       保存/设零点   写 1=保存所有参数；写 3=设零点并保存
  *    101/102  波特率        32 位值横跨两个寄存器（高字在 101）
  *    104      设备站号      1~247
  *    105      零点偏移      16 位
  *
  *  改完波特率/站号后必须：写 10=保存 + 重新上电才生效。
  ******************************************************************************
  */
#ifndef MT8V10_H
#define MT8V10_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "modbus_rtu.h"

/* ============================== 寄存器地址 ============================== */
#define MT_REG_ANGLE       0x0001U   /* 当前角度 0~65535 */
#define MT_REG_TURNS       0x0002U   /* 多圈计数（有符号） */
#define MT_REG_SAVE        0x000AU   /* 写 1=保存；写 3=设零点并保存 */
#define MT_REG_BAUD        0x0065U   /* 波特率 32 位：高字 0x65，低字 0x66 */
#define MT_REG_ADDRESS     0x0068U   /* 设备站号（104） */
#define MT_REG_ZERO_OFFSET 0x0069U   /* 零点偏移（105） */

/* 一次读角度+多圈时的寄存器个数 */
#define MT_ANGLE_COUNT     2U

/* ============================== 接口 ============================== */

/* 读当前角度（寄存器 1），raw 0~65535 对应 0~360° */
mb_status_t MT8V10_ReadAngle(mb_bus_t bus, uint8_t slave, uint16_t *raw,
                             uint32_t timeout_ms);

/* 读角度 + 多圈计数（寄存器 1~2）：raw、turns、绝对位置 abs = turns*65536+raw */
mb_status_t MT8V10_ReadPos(mb_bus_t bus, uint8_t slave, uint16_t *raw,
                           int16_t *turns, int32_t *abs_pos, uint32_t timeout_ms);

/* 保存所有参数（寄存器 10 写 1）—— 改完站号/波特率/零点后必须调一次 */
mb_status_t MT8V10_Save(mb_bus_t bus, uint8_t slave, uint32_t timeout_ms);

/* 设当前角度为零点并保存（寄存器 10 写 3） */
mb_status_t MT8V10_SetZero(mb_bus_t bus, uint8_t slave, uint32_t timeout_ms);

/* 改站号（寄存器 104）：写入 + 自动保存；生效需重新上电 */
mb_status_t MT8V10_WriteAddress(mb_bus_t bus, uint8_t slave, uint8_t new_addr,
                                uint32_t timeout_ms);

/* 改波特率（寄存器 101/102，32 位十进制值）+ 自动保存；生效需重新上电 */
mb_status_t MT8V10_WriteBaud(mb_bus_t bus, uint8_t slave, uint32_t baud,
                             uint32_t timeout_ms);

/* 写零点偏移（寄存器 105） */
mb_status_t MT8V10_WriteZeroOffset(mb_bus_t bus, uint8_t slave, uint16_t offset,
                                   uint32_t timeout_ms);

/* 角度码值换算成度（0~360 浮点） */
float MT8V10_RawToDeg(uint16_t raw);

#ifdef __cplusplus
}
#endif

#endif /* MT8V10_H */
