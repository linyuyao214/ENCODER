/**
  ******************************************************************************
  * @file    modbus_rtu.c
  * @brief   Modbus RTU 主站实现 —— 裸机阻塞式（无 DMA / 无中断依赖）
  *
  *  为什么不用 DMA + IDLE（同事 RTOS 版的方案）：
  *   那套是为"每总线一个 FreeRTOS 任务并行轮询"设计的。本工程是裸机大循环、
  *   总线间本来就是轮流做事务，阻塞式收发反而最简单、最不容易出隐蔽 bug：
  *     - 发送：DE 拉高 -> HAL_UART_Transmit（阻塞）-> 等 TC -> DE 拉低
  *     - 接收：应答长度事先可算，HAL_UART_Receive 定长阻塞收取，超时即失败
  *     - 脏字节：RXNE 标志零成本清空，不吃掉应答首字节
  *
  *  硬件注意（本板特有）：
  *   CubeMX 里这些串口被配成了单工模式（HAL_HalfDuplex_Init + TX 引脚 AF_OD），
  *   而实际电路是标准收发器接线（TX->DI，RX<-RO，DE 控方向）。
  *   MB_HwInit() 会把模式重配为 UART_MODE_TX_RX、引脚重配为 AF_PP + 上拉，
  *   并清掉 CR3 的 HDEN 位。CubeMX 重新生成代码后本模块依然自洽。
  ******************************************************************************
  */
#include "modbus_rtu.h"

#include "main.h"

/* 串口句柄定义在 main.c，这里自备声明（不依赖 main.h 是否补了 extern） */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart6;

/* ================================ 通道定义 ================================ */

/* 引脚表：TX / RX / AF / DE 端口 / DE 引脚（与板上丝印 RS485_x 对应） */
typedef struct
{
  GPIO_TypeDef       *tx_port;  uint16_t tx_pin;
  GPIO_TypeDef       *rx_port;  uint16_t rx_pin;
  uint32_t            af;
  GPIO_TypeDef       *de_port;  uint16_t de_pin;
} mb_pin_def_t;

static const mb_pin_def_t s_pins[MB_BUS_COUNT] =
{
  /* b0 USART1: PA9/PA10,  DE=PB5  */
  { GPIOA, GPIO_PIN_9,  GPIOA, GPIO_PIN_10, GPIO_AF7_USART1, GPIOB, GPIO_PIN_5  },
  /* b1 USART3: PD8/PD9 (重映射), DE=PB12 */
  { GPIOD, GPIO_PIN_8,  GPIOD, GPIO_PIN_9,  GPIO_AF7_USART3, GPIOB, GPIO_PIN_12 },
  /* b2 UART4:  PA0/PA1,   DE=PD0  */
  { GPIOA, GPIO_PIN_0,  GPIOA, GPIO_PIN_1,  GPIO_AF8_UART4,  GPIOD, GPIO_PIN_0  },
  /* b3 UART5:  PC12/PD2,  DE=PD1  */
  { GPIOC, GPIO_PIN_12, GPIOD, GPIO_PIN_2,  GPIO_AF8_UART5,  GPIOD, GPIO_PIN_1  },
  /* b4 USART6: PC6/PC7,   DE=PD15 */
  { GPIOC, GPIO_PIN_6,  GPIOC, GPIO_PIN_7,  GPIO_AF8_USART6, GPIOD, GPIO_PIN_15 },
};

mb_bus_cfg_t g_mb_bus[MB_BUS_COUNT] =
{
  { &huart1, GPIOB, GPIO_PIN_5  },
  { &huart3, GPIOB, GPIO_PIN_12 },
  { &huart4, GPIOD, GPIO_PIN_0  },
  { &huart5, GPIOD, GPIO_PIN_1  },
  { &huart6, GPIOD, GPIO_PIN_15 },
};

static uint8_t s_dwt_ready = 0U;    /* DWT 周期计数器是否已启用 */

/* ================================ 内部工具 ================================ */

/**
  * @brief  启用 DWT 周期计数器（微秒级计时）
  * @note   HAL_GetTick 只有 1ms 粒度，测不了 115200 下的帧间隔。
  */
static void mb_dwt_init(void)
{
  if (s_dwt_ready != 0U)
  {
    return;
  }
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  s_dwt_ready = 1U;
}

/**
  * @brief  重配一路串口的 TX/RX 引脚为 AF_PP + 上拉
  * @note   CubeMX 单工模式只配了 TX（且是开漏），RX 引脚根本没配——
  *         这就是"板上收不到应答"的坑。这里 TX/RX 都按推挽复用 + 上拉配齐。
  */
static void mb_gpio_init(mb_bus_t bus)
{
  GPIO_InitTypeDef io;

  /* GPIO 时钟：A/B/C/D 全打开（简单可靠，几条总线分散在这四个端口） */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  const mb_pin_def_t *p = &s_pins[bus];

  io.Mode = GPIO_MODE_AF_PP;
  io.Pull = GPIO_PULLUP;                    /* RO 空闲态为高，上拉保证帧间稳定 */
  io.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

  io.Pin = p->tx_pin;
  io.Alternate = p->af;
  HAL_GPIO_Init(p->tx_port, &io);

  io.Pin = p->rx_pin;
  HAL_GPIO_Init(p->rx_port, &io);

  /* DE 引脚默认输出低 = 接收态 */
  io.Pin = p->de_pin;
  io.Mode = GPIO_MODE_OUTPUT_PP;
  io.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(p->de_port, &io);
  HAL_GPIO_WritePin(p->de_port, p->de_pin, GPIO_PIN_RESET);
}

/**
  * @brief  控制某一路 RS485 的 DE 引脚
  * @note   DE 高 = 发送；发送完必须立即拉低，否则从站应答被本地驱动器压住。
  */
static inline void mb_de_write(mb_bus_t bus, bool tx)
{
  HAL_GPIO_WritePin(g_mb_bus[bus].de_port, g_mb_bus[bus].de_pin,
                    tx ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ================================ 接口实现 ================================ */

/**
  * @brief  硬件初始化：修正模式 / 引脚 / DWT
  * @note   幂等：重复调用无副作用。必须在任何读写事务之前调用。
  */
void MB_HwInit(void)
{
  mb_dwt_init();

  for (uint8_t b = 0U; b < (uint8_t)MB_BUS_COUNT; b++)
  {
    UART_HandleTypeDef *hu = g_mb_bus[b].huart;

    mb_de_write((mb_bus_t)b, false);        /* 先进接收态 */

    /* 从 CubeMX 的单工模式重配为全双工 TX_RX（本板收发器是 TX/RX 分线） */
    if (hu->gState != HAL_UART_STATE_RESET)
    {
      (void)HAL_UART_DeInit(hu);
    }
    hu->Init.Mode = UART_MODE_TX_RX;
    if (HAL_UART_Init(hu) != HAL_OK)
    {
      continue;
    }
    /* 清掉单工模式的 HDEN 位（HAL_UART_Init 不会动它） */
    hu->Instance->CR3 &= ~USART_CR3_HDSEL;

    mb_gpio_init((mb_bus_t)b);              /* MspInit 配的是 AF_OD/TX-only，这里修正 */
  }
}

/**
  * @brief  运行期修改某一路波特率
  * @note   DeInit -> 改 BaudRate -> Init -> 重配引脚（MspInit 又会配成单工，需修正）。
  */
mb_status_t MB_SetBaud(mb_bus_t bus, uint32_t baud)
{
  UART_HandleTypeDef *hu;

  if ((uint8_t)bus >= (uint8_t)MB_BUS_COUNT)
  {
    return MB_ERR_PARAM;
  }
  hu = g_mb_bus[bus].huart;
  if (hu == NULL)
  {
    return MB_ERR_PARAM;
  }

  (void)HAL_UART_DeInit(hu);
  hu->Init.BaudRate = baud;
  hu->Init.Mode = UART_MODE_TX_RX;
  if (HAL_UART_Init(hu) != HAL_OK)
  {
    return MB_ERR_BUSY;
  }
  hu->Instance->CR3 &= ~USART_CR3_HDSEL;
  mb_gpio_init(bus);

  return MB_OK;
}

uint32_t MB_GetBaud(mb_bus_t bus)
{
  if ((uint8_t)bus >= (uint8_t)MB_BUS_COUNT)
  {
    return 0U;
  }
  return g_mb_bus[bus].huart->Init.BaudRate;
}

static void mb_flush_rx(UART_HandleTypeDef *hu);   /* 前向声明：定义在 MB_xfer 区 */

/**
  * @brief  裸嗅探：切波特率 -> 发一条 03H 读请求 -> DE 放开 -> 逐字节裸收 ~350ms
  * @note   不做任何协议校验，收到的字节（含乱码/坏帧）原样回报，
  *         用于判别"线死 / 波特率不符(乱码+FE) / 协议层问题(完整帧)"。
  *         返回后总线停在 baud 上，调用方自行恢复工作波特率。
  */
mb_status_t MB_SniffRaw(mb_bus_t bus, uint32_t baud, uint8_t slave,
                        uint8_t *rx, uint16_t rxmax,
                        uint16_t *rxn, uint32_t *errflags)
{
  UART_HandleTypeDef *hu;
  uint8_t  tx[8];
  uint16_t crc;
  uint32_t t0;
  uint16_t n = 0U;

  if ((uint8_t)bus >= (uint8_t)MB_BUS_COUNT || rx == NULL ||
      rxn == NULL || errflags == NULL || rxmax == 0U)
  {
    return MB_ERR_PARAM;
  }
  if (MB_SetBaud(bus, baud) != MB_OK)
  {
    return MB_ERR_BUSY;
  }
  hu = g_mb_bus[bus].huart;

  /* 请求帧：[slave][03][regH][regL][cntH][cntL][CRC lo][CRC hi]，reg=1,count=1 */
  tx[0] = slave;
  tx[1] = 0x03U;
  tx[2] = 0x00U;
  tx[3] = 0x01U;
  tx[4] = 0x00U;
  tx[5] = 0x01U;
  crc = MB_Crc16(tx, 6U);
  tx[6] = (uint8_t)(crc & 0xFFU);
  tx[7] = (uint8_t)(crc >> 8);

  mb_flush_rx(hu);
  __HAL_UART_CLEAR_OREFLAG(hu);
  __HAL_UART_CLEAR_FEFLAG(hu);
  __HAL_UART_CLEAR_NEFLAG(hu);
  hu->ErrorCode = HAL_UART_ERROR_NONE;

  /* 发送（DE 时序与 mb_xfer 一致） */
  mb_de_write(bus, true);
  if (HAL_UART_Transmit(hu, tx, 8U, 100U) != HAL_OK)
  {
    mb_de_write(bus, false);
    *rxn = 0U;
    *errflags = hu->ErrorCode;
    return MB_ERR_TIMEOUT;
  }
  t0 = MB_NowCycles();
  while (!__HAL_UART_GET_FLAG(hu, UART_FLAG_TC))
  {
    if (MB_CyclesToUs(MB_NowCycles() - t0) > 50000U)
    {
      break;
    }
  }
  mb_de_write(bus, false);

  /* 裸收：总窗口 ~350ms，单字节 20ms 超时；出错字节也抓回来 */
  t0 = HAL_GetTick();
  while (n < rxmax)
  {
    if ((HAL_GetTick() - t0) > 350U)
    {
      break;
    }
    if (HAL_UART_Receive(hu, &rx[n], 1U, 20U) == HAL_OK)
    {
      n++;
    }
    else
    {
      /* 超时或带错误：RXNE 还挂着就把字节捞出来（FE/NE 时字节是坏的但真实存在） */
      if (__HAL_UART_GET_FLAG(hu, UART_FLAG_RXNE))
      {
        rx[n] = (uint8_t)(hu->Instance->DR & 0xFFU);
        n++;
      }
      __HAL_UART_CLEAR_OREFLAG(hu);
      __HAL_UART_CLEAR_FEFLAG(hu);
      __HAL_UART_CLEAR_NEFLAG(hu);
    }
  }

  *rxn = n;
  *errflags = hu->ErrorCode;
  return MB_OK;
}

/**
  * @brief  清空 RX FIFO 里的脏字节（零阻塞：只在 RXNE 置位时读 DR）
  * @note   上一次事务校验失败留下的尾巴会污染下一次定长接收，事务开头清一次。
  */
static void mb_flush_rx(UART_HandleTypeDef *hu)
{
  uint8_t junk;
  while (__HAL_UART_GET_FLAG(hu, UART_FLAG_RXNE))
  {
    junk = (uint8_t)(hu->Instance->DR & 0xFFU);
    (void)junk;
  }
}

/**
  * @brief  一次完整的收发事务（发送 + DE 时序 + 定长接收）
  * @param  rxexpect  预期应答字节数；0 表示不需要应答（广播写）
  */
static mb_status_t mb_xfer(mb_bus_t bus, const uint8_t *tx, uint16_t txlen,
                           uint8_t *rx, uint16_t rxexpect, uint32_t timeout_ms)
{
  UART_HandleTypeDef *hu;
  uint32_t t0;

  if ((uint8_t)bus >= (uint8_t)MB_BUS_COUNT || tx == NULL || txlen == 0U)
  {
    return MB_ERR_PARAM;
  }
  hu = g_mb_bus[bus].huart;

  mb_flush_rx(hu);

  /* ---- 发送：DE 高 -> 发 -> 等 TC（最后一位真正移出总线）-> DE 低 ---- */
  mb_de_write(bus, true);
  if (HAL_UART_Transmit(hu, (uint8_t *)tx, txlen, 100U) != HAL_OK)
  {
    mb_de_write(bus, false);
    return MB_ERR_TIMEOUT;
  }
  t0 = MB_NowCycles();
  while (!__HAL_UART_GET_FLAG(hu, UART_FLAG_TC))
  {
    if (MB_CyclesToUs(MB_NowCycles() - t0) > 50000U)   /* 50ms 兜底，防卡死 */
    {
      break;
    }
  }
  mb_de_write(bus, false);

  if (rxexpect == 0U)
  {
    return MB_OK;                                       /* 广播写：到此为止 */
  }

  /* ---- 接收：按预期长度阻塞收取 ---- */
  if (HAL_UART_Receive(hu, rx, rxexpect, timeout_ms) != HAL_OK)
  {
    return MB_ERR_TIMEOUT;
  }
  return MB_OK;
}

/**
  * @brief  读保持寄存器（03H）
  * @note   应答帧：[slave][03][字节数][数据...][CRC]，长度 = 5 + 2*count
  */
mb_status_t MB_ReadRegisters(mb_bus_t bus, uint8_t slave, uint16_t reg,
                             uint16_t count, uint16_t *out, uint32_t timeout_ms)
{
  uint8_t  tx[8];
  uint8_t  rx[MB_MAX_FRAME];
  uint16_t rxexpect;
  uint16_t crc;
  mb_status_t st;

  if (out == NULL || count == 0U || count > 120U || slave == 0U || slave > 247U)
  {
    return MB_ERR_PARAM;
  }

  tx[0] = slave;
  tx[1] = 0x03U;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFU);
  tx[4] = (uint8_t)(count >> 8);
  tx[5] = (uint8_t)(count & 0xFFU);
  crc = MB_Crc16(tx, 6U);
  tx[6] = (uint8_t)(crc & 0xFFU);          /* CRC 低字节在前 */
  tx[7] = (uint8_t)(crc >> 8);

  rxexpect = (uint16_t)(5U + 2U * count);
  st = mb_xfer(bus, tx, 8U, rx, rxexpect, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }

  /* 校验：站号 / 功能码 / 字节数 / CRC */
  crc = MB_Crc16(rx, (uint16_t)(rxexpect - 2U));
  if (rx[0] != slave || rx[1] != 0x03U || rx[2] != (uint8_t)(2U * count) ||
      crc != (uint16_t)(rx[rxexpect - 2U] | (uint16_t)(rx[rxexpect - 1U] << 8)))
  {
    return MB_ERR_CRC;
  }

  /* 大端寄存器值转 16 位 */
  for (uint16_t i = 0U; i < count; i++)
  {
    out[i] = (uint16_t)((uint16_t)rx[3U + i * 2U] << 8 | rx[4U + i * 2U]);
  }
  return MB_OK;
}

/**
  * @brief  写单个寄存器（06H），应答原样回显
  */
mb_status_t MB_WriteSingle(mb_bus_t bus, uint8_t slave, uint16_t reg,
                           uint16_t value, uint32_t timeout_ms)
{
  uint8_t  tx[8];
  uint8_t  rx[8];
  uint16_t crc;
  mb_status_t st;

  if (slave == 0U || slave > 247U)
  {
    return MB_ERR_PARAM;
  }

  tx[0] = slave;
  tx[1] = 0x06U;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFU);
  tx[4] = (uint8_t)(value >> 8);
  tx[5] = (uint8_t)(value & 0xFFU);
  crc = MB_Crc16(tx, 6U);
  tx[6] = (uint8_t)(crc & 0xFFU);
  tx[7] = (uint8_t)(crc >> 8);

  st = mb_xfer(bus, tx, 8U, rx, 8U, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }

  crc = MB_Crc16(rx, 6U);
  if (crc != (uint16_t)(rx[6] | (uint16_t)(rx[7] << 8)))
  {
    return MB_ERR_CRC;
  }
  return MB_OK;                            /* 回显内容 = 请求本身，不必逐字段比对 */
}

/**
  * @brief  写多个寄存器（10H）
  * @note   应答：[slave][10][regH][regL][cntH][cntL][CRC]，长度 8
  */
mb_status_t MB_WriteMultiple(mb_bus_t bus, uint8_t slave, uint16_t reg,
                             const uint16_t *values, uint16_t count,
                             uint32_t timeout_ms)
{
  uint8_t  tx[MB_MAX_FRAME];
  uint8_t  rx[8];
  uint16_t txlen, crc;
  mb_status_t st;

  if (values == NULL || count == 0U || count > 120U || slave == 0U || slave > 247U)
  {
    return MB_ERR_PARAM;
  }

  txlen = (uint16_t)(9U + 2U * count);
  tx[0] = slave;
  tx[1] = 0x10U;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFU);
  tx[4] = (uint8_t)(count >> 8);
  tx[5] = (uint8_t)(count & 0xFFU);
  tx[6] = (uint8_t)(2U * count);
  for (uint16_t i = 0U; i < count; i++)
  {
    tx[7U + i * 2U]     = (uint8_t)(values[i] >> 8);      /* 数据大端 */
    tx[8U + i * 2U]     = (uint8_t)(values[i] & 0xFFU);
  }
  crc = MB_Crc16(tx, txlen - 2U);
  tx[txlen - 2U] = (uint8_t)(crc & 0xFFU);
  tx[txlen - 1U] = (uint8_t)(crc >> 8);

  st = mb_xfer(bus, tx, txlen, rx, 8U, timeout_ms);
  if (st != MB_OK)
  {
    return st;
  }
  crc = MB_Crc16(rx, 6U);
  if (crc != (uint16_t)(rx[6] | (uint16_t)(rx[7] << 8)))
  {
    return MB_ERR_CRC;
  }
  return MB_OK;
}

/**
  * @brief  广播写（站号 0）：总线只挂一台设备时用于盲改配置
  */
void MB_WriteBroadcast(mb_bus_t bus, uint16_t reg, uint16_t value)
{
  uint8_t  tx[8];
  uint16_t crc;

  tx[0] = 0x00U;
  tx[1] = 0x06U;
  tx[2] = (uint8_t)(reg >> 8);
  tx[3] = (uint8_t)(reg & 0xFFU);
  tx[4] = (uint8_t)(value >> 8);
  tx[5] = (uint8_t)(value & 0xFFU);
  crc = MB_Crc16(tx, 6U);
  tx[6] = (uint8_t)(crc & 0xFFU);
  tx[7] = (uint8_t)(crc >> 8);

  (void)mb_xfer(bus, tx, 8U, NULL, 0U, 0U);
}

/* ================================ 工具函数 ================================ */

/**
  * @brief  Modbus CRC16（多项式 0xA001 反射，初值 0xFFFF）
  * @note   查表版更快，但每次算 8 次移位的位循环在 168MHz 下也只花几微秒，
  *         省掉 256 项表的可读性成本。
  */
uint16_t MB_Crc16(const uint8_t *p, uint16_t len)
{
  uint16_t crc = 0xFFFFU;

  if (p == NULL)
  {
    return 0U;
  }
  while (len-- != 0U)
  {
    crc ^= (uint16_t)(*p++);
    for (uint8_t i = 0U; i < 8U; i++)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1) ^ 0xA001U);
      }
      else
      {
        crc = (uint16_t)(crc >> 1);
      }
    }
  }
  return crc;
}

const char *MB_StatusStr(mb_status_t st)
{
  switch (st)
  {
    case MB_OK:          return "OK";
    case MB_ERR_TIMEOUT: return "TIMEOUT";
    case MB_ERR_CRC:     return "CRC";
    case MB_ERR_PARAM:   return "PARAM";
    case MB_ERR_BUSY:    return "BUSY";
    default:             return "?";
  }
}

/* ================================ 时间基准 ================================ */

uint32_t MB_NowCycles(void)
{
  if (s_dwt_ready == 0U)
  {
    return HAL_GetTick() * (SystemCoreClock / 1000U);
  }
  return DWT->CYCCNT;
}

uint32_t MB_CyclesToUs(uint32_t cycles)
{
  uint32_t per_us = SystemCoreClock / 1000000U;

  if (per_us == 0U)
  {
    return 0U;
  }
  return cycles / per_us;
}
