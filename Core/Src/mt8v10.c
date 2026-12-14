/**
  ******************************************************************************
  * @file    mt8v10.c
  * @brief   MT8V10 磁编码器 —— 寄存器语义层实现
  *
  *  全部是 modbus_rtu 层的薄封装：一个函数 = 一条手册指令。
  *  这样上层（encoder 轮询 / diag 命令）看到的是"读角度 / 改站号"，
  *  而不是"发 8 个字节收 7 个字节"。
  ******************************************************************************
  */
#include "mt8v10.h"

/**
  * @brief  读当前角度（寄存器 1）
  */
mb_status_t MT8V10_ReadAngle(mb_bus_t bus, uint8_t slave, uint16_t *raw,
                             uint32_t timeout_ms)
{
  uint16_t v[1];
  mb_status_t st;

  if (raw == NULL)
  {
    return MB_ERR_PARAM;
  }
  st = MB_ReadRegisters(bus, slave, MT_REG_ANGLE, 1U, v, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  *raw = v[0];
  return MB_OK;
}

/**
  * @brief  读角度 + 多圈计数（寄存器 1~2，一次事务读两个寄存器）
  * @param  abs_pos  turns*65536 + raw：跨 0/360 界的连续位置
  * @note   多圈计数是设备上电后累计的，掉电清零；绝对位置不要跨掉电比较。
  */
mb_status_t MT8V10_ReadPos(mb_bus_t bus, uint8_t slave, uint16_t *raw,
                           int16_t *turns, int32_t *abs_pos, uint32_t timeout_ms)
{
  uint16_t v[2];
  mb_status_t st;

  if (raw == NULL)
  {
    return MB_ERR_PARAM;
  }
  st = MB_ReadRegisters(bus, slave, MT_REG_ANGLE, MT_ANGLE_COUNT, v, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  *raw = v[0];
  if (turns != NULL)
  {
    *turns = (int16_t)v[1];
  }
  if (abs_pos != NULL)
  {
    *abs_pos = (int32_t)v[1] * 65536 + (int32_t)v[0];
  }
  return MB_OK;
}

/**
  * @brief  保存所有参数（寄存器 10 写 1）
  */
mb_status_t MT8V10_Save(mb_bus_t bus, uint8_t slave, uint32_t timeout_ms)
{
  return MB_WriteSingle(bus, slave, MT_REG_SAVE, 1U, timeout_ms);
}

/**
  * @brief  设当前角度为零点并保存（寄存器 10 写 3）
  */
mb_status_t MT8V10_SetZero(mb_bus_t bus, uint8_t slave, uint32_t timeout_ms)
{
  return MB_WriteSingle(bus, slave, MT_REG_SAVE, 3U, timeout_ms);
}

/**
  * @brief  改站号（寄存器 104）+ 自动保存
  * @note   站号写入后模块需重新上电才以新站号应答。
  */
mb_status_t MT8V10_WriteAddress(mb_bus_t bus, uint8_t slave, uint8_t new_addr,
                                uint32_t timeout_ms)
{
  mb_status_t st;

  if (new_addr == 0U || new_addr > 247U)
  {
    return MB_ERR_PARAM;
  }
  st = MB_WriteSingle(bus, slave, MT_REG_ADDRESS, new_addr, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  return MT8V10_Save(bus, slave, timeout_ms);
}

/**
  * @brief  改波特率（寄存器 101/102 = 32 位十进制值）+ 自动保存
  * @param  baud  如 115200；写入后模块需重新上电才生效
  * @note   32 位值横跨两个寄存器：高字在前。用功能码 10H 一次写两个。
  *         例：115200 = 0x0001C200 -> reg101=0x0001, reg102=0xC200
  */
mb_status_t MT8V10_WriteBaud(mb_bus_t bus, uint8_t slave, uint32_t baud,
                             uint32_t timeout_ms)
{
  uint16_t v[2];
  mb_status_t st;

  v[0] = (uint16_t)(baud >> 16);          /* 高字 -> 寄存器 101 */
  v[1] = (uint16_t)(baud & 0xFFFFU);      /* 低字 -> 寄存器 102 */
  st = MB_WriteMultiple(bus, slave, MT_REG_BAUD, v, 2U, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  return MT8V10_Save(bus, slave, timeout_ms);
}

/**
  * @brief  写零点偏移（寄存器 105）
  */
mb_status_t MT8V10_WriteZeroOffset(mb_bus_t bus, uint8_t slave, uint16_t offset,
                                   uint32_t timeout_ms)
{
  mb_status_t st;

  st = MB_WriteSingle(bus, slave, MT_REG_ZERO_OFFSET, offset, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  return MT8V10_Save(bus, slave, timeout_ms);
}

/**
  * @brief  角度码值 -> 度
  */
float MT8V10_RawToDeg(uint16_t raw)
{
  return (float)raw * 360.0f / 65536.0f;
}
