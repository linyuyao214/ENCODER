/**
  ******************************************************************************
  * @file    modbus_rtu.h
  * @brief   Modbus RTU 主站（RS485 半双工 + DE 方向控制）—— 纯协议层
  *
  *  硬件形态：5 条 RS485 总线（b0~b4），每条 = 1 个 USART + 1 个 DE 方向脚。
  *    b0 = USART1  DE=PB5
  *    b1 = USART3  DE=PB12   （USART3 是重映射引脚 PD8/PD9）
  *    b2 = UART4   DE=PD0
  *    b3 = UART5   DE=PD1
  *    b4 = USART6  DE=PD15
  *
  *  收发策略（裸机阻塞式，无 DMA / 无中断依赖）：
  *    发送：DE 拉高 -> HAL_UART_Transmit -> 等 TC 标志（最后一位移出总线）-> DE 拉低
  *    接收：Modbus 应答长度可以事先算出，直接按"预期长度"阻塞收取，
  *          超时返回 MB_ERR_TIMEOUT；不再需要 IDLE 判帧。
  *
  *  调用层次：
  *    MT8V10 / encoder 层
  *      └── MB_ReadRegisters / MB_WriteSingle / MB_WriteMultiple ...
  *            └── mb_xfer（DE 时序 + 定长接收 + 脏字节清理）
  ******************************************************************************
  */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f4xx_hal.h"

/* ============================== 总线编号 ============================== */
/* 编号即槽位分组：BUS_0 -> 槽位 0..4，BUS_1 -> 槽位 5..9，依此类推 */
typedef enum
{
  MB_BUS_0 = 0,     /* USART1  DE=PB5  */
  MB_BUS_1,         /* USART3  DE=PB12 (PD8/PD9) */
  MB_BUS_2,         /* UART4   DE=PD0  */
  MB_BUS_3,         /* UART5   DE=PD1  */
  MB_BUS_4,         /* USART6  DE=PD15 */
  MB_BUS_COUNT
} mb_bus_t;

/* ============================== 状态码 ============================== */
/* 注意：负值是错误，>0 都算失败——判断统一写 st == MB_OK 或 st != MB_OK */
typedef enum
{
  MB_OK          = 0,    /* 成功 */
  MB_ERR_TIMEOUT = -1,   /* 超时（总线上没人应答 / 应答不完整） */
  MB_ERR_CRC     = -2,   /* 收到帧但 CRC / 内容校验失败 */
  MB_ERR_PARAM   = -3,   /* 参数非法（总线号、指针等） */
  MB_ERR_BUSY    = -4,   /* 串口重初始化失败 */
} mb_status_t;

/* ============================== 硬件绑定 ============================== */
typedef struct
{
  UART_HandleTypeDef *huart;      /* 该总线使用的串口句柄 */
  GPIO_TypeDef       *de_port;    /* DE 方向脚端口 */
  uint16_t            de_pin;     /* DE 方向脚引脚 */
} mb_bus_cfg_t;

/* b0..b4 的硬件绑定表，MB_HwInit() 之后有效 */
extern mb_bus_cfg_t g_mb_bus[MB_BUS_COUNT];

/* ============================== 默认超时 ============================== */
#define MB_RESP_TIMEOUT_MS   50U   /* 默认应答超时：配置类操作用 */
#define MB_POLL_TIMEOUT_MS   12U   /* 轮询用：在线设备 ~2ms 应答，掉线 12ms 快速失败 */
#define MB_SCAN_TIMEOUT_MS   25U   /* 扫描用：对不存在地址快速放弃 */
#define MB_MAX_FRAME         260U  /* 一帧最大长度（0x10 写满载 + 余量） */

/* ============================== 接口 ============================== */

/* 硬件初始化：修正 GPIO（CubeMX 生成的是单工模式）+ 全双工重配 + 启用 DWT。
   必须最先调用一次；函数幂等。 */
void MB_HwInit(void);

/* 读保持寄存器（03H）：count 个 16 位寄存器，大端返回到 out[] */
mb_status_t MB_ReadRegisters(mb_bus_t bus, uint8_t slave, uint16_t reg,
                             uint16_t count, uint16_t *out, uint32_t timeout_ms);

/* 写单个寄存器（06H）：应答为原样回显 8 字节 */
mb_status_t MB_WriteSingle(mb_bus_t bus, uint8_t slave, uint16_t reg,
                           uint16_t value, uint32_t timeout_ms);

/* 写多个寄存器（10H）：用于 32 位参数（如波特率占 101/102 两个连续寄存器） */
mb_status_t MB_WriteMultiple(mb_bus_t bus, uint8_t slave, uint16_t reg,
                             const uint16_t *values, uint16_t count,
                             uint32_t timeout_ms);

/* 广播写（06H 站号 0）：不应答，只确认发送完成 */
void MB_WriteBroadcast(mb_bus_t bus, uint16_t reg, uint16_t value);

/* 运行期改波特率（重新 HAL_UART_Init，GPIO 随后由本模块修正） */
mb_status_t MB_SetBaud(mb_bus_t bus, uint32_t baud);
uint32_t    MB_GetBaud(mb_bus_t bus);

/* 裸嗅探：切到指定波特率，发一条读寄存器请求（03H reg1 x1），
 * DE 放开后逐字节裸收 ~350ms，收到的字节（含乱码/坏帧）全部回报。
 * errflags = HAL UART 错误位累计（0x01 PE / 0x02 NE / 0x04 FE / 0x08 ORE）。
 * 调用后总线停在 baud 上，由调用方自行恢复工作波特率。 */
mb_status_t MB_SniffRaw(mb_bus_t bus, uint32_t baud, uint8_t slave,
                        uint8_t *rx, uint16_t rxmax,
                        uint16_t *rxn, uint32_t *errflags);

/* CRC16（多项式 0xA001，初值 0xFFFF，低字节在前）—— encoder 层校验 X 流也用它 */
uint16_t MB_Crc16(const uint8_t *p, uint16_t len);

const char *MB_StatusStr(mb_status_t st);

/* 时间基准：DWT 周期计数（168MHz 下 25.6s 回绕，无符号相减天然处理回绕） */
uint32_t MB_NowCycles(void);
uint32_t MB_CyclesToUs(uint32_t cycles);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_H */
