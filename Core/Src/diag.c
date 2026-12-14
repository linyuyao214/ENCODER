/**
  ******************************************************************************
  * @file    diag.c
  * @brief   USB CDC 诊断通道实现 —— RX 单字符命令 + TX 环形缓冲
  *
  *  关键点：
  *    1. CDC_Transmit_FS 是异步的：调用返回后 USB 栈还在中断里读缓冲，
  *       所以 TX 环一次只放行一个"在途块"，发送完成回调 DIAG_TxDone()
  *       里才推进 tail。绝不能发完立刻动 tail，否则数据会被覆盖。
  *    2. USB 未连接（pClassData == NULL）时 CDC_Transmit_FS 会解引用空指针，
  *       FlushTx 里必须先挡掉：此时直接丢弃 TX 环内容。
  *    3. X 流 20ms 一帧 182B = 9.1KB/s，TX 环 4KB + 每轮 FlushTx 兜底，
  *       主循环即使偶尔卡一下也不会打爆。
  *    4. 'I' 重扫 / 'F' 迁移是阻塞命令，执行期间主循环不喂 ENC_Poll，
  *       X 流暂停、环里不会堆积新帧——命令发完一次性吐出来。
  ******************************************************************************
  */
#include "diag.h"
#include "encoder.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

#include <string.h>
#include <stdio.h>

/* usb_device.h 里没给声明，这里补 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ============================== 环形缓冲 ============================== */
#define DIAG_TX_SIZE   4096U
#define DIAG_RX_SIZE   128U
#define DIAG_CHUNK_MAX 512U     /* 单个在途块上限（USB FS 一次 64B 包，栈自动分包） */

static uint8_t  s_tx[DIAG_TX_SIZE];
static volatile uint16_t s_tx_head = 0U;   /* 写入位置（生产者） */
static volatile uint16_t s_tx_tail = 0U;   /* 下一个待发位置（TX 完成后推进） */
static volatile uint16_t s_tx_pending = 0U; /* 在途块长度，0 = 空闲 */

static uint8_t  s_rx[DIAG_RX_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

/* ============================== 对外：推数据 ============================== */

void DIAG_TxPush(const uint8_t *p, uint16_t len)
{
  uint16_t head = s_tx_head;
  uint16_t tail = s_tx_tail;
  uint16_t free_cnt = (uint16_t)((head >= tail) ? (DIAG_TX_SIZE - head + tail - 1U)
                                                : (tail - head - 1U));

  if (len > free_cnt)
  {
    return;                                  /* 环满：整帧丢弃，不写半个 */
  }
  for (uint16_t i = 0U; i < len; i++)
  {
    s_tx[head] = p[i];
    head = (uint16_t)((head + 1U) % DIAG_TX_SIZE);
  }
  s_tx_head = head;
}

void DIAG_Text(const char *s)
{
  DIAG_TxPush((const uint8_t *)s, (uint16_t)strlen(s));
}

/* ============================== 对外：CDC 接口 ============================== */

void DIAG_Init(void)
{
  s_tx_head = s_tx_tail = s_tx_pending = 0U;
  s_rx_head = s_rx_tail = 0U;

  DIAG_Text("\r\nENC diag V2.0 (bare-metal, 5xRS485)\r\n"
            "H=help M=bus S=slot T=stats R=reset A=auto I=rescan F=mig X=stream N=addr1\r\n");
}

void DIAG_RxPush(const uint8_t *data, uint32_t len)
{
  for (uint32_t i = 0U; i < len; i++)
  {
    uint16_t next = (uint16_t)((s_rx_head + 1U) % DIAG_RX_SIZE);
    if (next == s_rx_tail)
    {
      return;                                /* RX 环满：丢新字节（命令是单字符，丢得掉） */
    }
    s_rx[s_rx_head] = data[i];
    s_rx_head = next;
  }
}

void DIAG_TxDone(void)
{
  uint16_t tail = s_tx_tail;

  tail = (uint16_t)((tail + s_tx_pending) % DIAG_TX_SIZE);
  s_tx_tail = tail;
  s_tx_pending = 0U;
}

void DIAG_FlushTx(void)
{
  uint16_t head, tail, len;

  /* USB 未连接/未配置：清空 TX 环，避免堆积与空指针 */
  if (hUsbDeviceFS.pClassData == NULL)
  {
    s_tx_tail = s_tx_head;
    s_tx_pending = 0U;
    return;
  }

  if (s_tx_pending != 0U)
  {
    return;                                  /* 上一块还在途，等 TxDone 放行 */
  }

  head = s_tx_head;
  tail = s_tx_tail;
  if (head == tail)
  {
    return;
  }
  len = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(DIAG_TX_SIZE - tail);
  if (len > DIAG_CHUNK_MAX)
  {
    len = DIAG_CHUNK_MAX;
  }

  if (CDC_Transmit_FS(&s_tx[tail], len) == USBD_OK)
  {
    s_tx_pending = len;                      /* 发送完成后 TxDone 才推进 tail */
  }
  /* USBD_BUSY：上一块还没发完，下一轮主循环再试 */
}

/* ============================== 命令处理 ============================== */

/* 度数格式化辅助：135.4 -> "135.4" 用的两个整数 */
static void deg_split(float deg, unsigned *int_part, unsigned *frac_part)
{
  if (deg < 0.0f)    { deg = 0.0f; }
  if (deg >= 360.0f) { deg = 359.9f; }
  *int_part  = (unsigned)deg;
  *frac_part = (unsigned)(deg * 10.0f) % 10U;
}

static void cmd_menu(void)
{
  char line[160];

  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    int n = snprintf(line, sizeof(line), "b%u %lu:", b,
                     (unsigned long)MB_GetBaud((mb_bus_t)b));
    for (uint8_t s = 0U; s < ENC_SLOTS_PER_BUS; s++)
    {
      const enc_slot_t *e = &g_enc[b * ENC_SLOTS_PER_BUS + s];
      if (e->addr == 0U)
      {
        n += snprintf(line + n, (size_t)(sizeof(line) - n), " [-]");
      }
      else
      {
        n += snprintf(line + n, (size_t)(sizeof(line) - n), " a%u:%s raw%u",
                      e->addr, e->online ? "on" : "off", e->raw);
      }
    }
    DIAG_Text(line);
    DIAG_Text("\r\n");
  }
}

static void cmd_slots(void)
{
  char line[96];
  uint8_t shown = 0U;

  for (uint8_t i = 0U; i < ENC_COUNT; i++)
  {
    const enc_slot_t *e = &g_enc[i];
    unsigned d, f;

    if (e->addr == 0U)
    {
      continue;
    }
    deg_split(MT8V10_RawToDeg(e->raw), &d, &f);
    snprintf(line, sizeof(line), "S%u b%u a%u %s raw%u %u.%udeg\r\n",
             i, e->bus, e->addr, e->online ? "on" : "off", e->raw, d, f);
    DIAG_Text(line);
    shown++;
  }
  if (shown == 0U)
  {
    DIAG_Text("S: no devices (send I to rescan)\r\n");
  }
}

static void cmd_rescan(void)
{
  char line[224];

  DIAG_Text("rescan...\r\n");
  (void)ENC_Rescan();

  /* found=%u/%u/%u/%u/%u（各总线命中数），随后逐台列出（老固件同格式） */
  int n = snprintf(line, sizeof(line), "found=%u/%u/%u/%u/%u",
                   g_rescan_found[0], g_rescan_found[1], g_rescan_found[2],
                   g_rescan_found[3], g_rescan_found[4]);
  for (uint8_t i = 0U; i < ENC_COUNT; i++)
  {
    const enc_slot_t *e = &g_enc[i];
    unsigned d, f;

    if (e->addr == 0U)
    {
      continue;
    }
    deg_split(MT8V10_RawToDeg(e->raw), &d, &f);
    if (n < (int)sizeof(line))
    {
      n += snprintf(line + n, (size_t)(sizeof(line) - n),
                    "|S%u(b%u a%u on raw%u ang%u.%u)",
                    i, e->bus, e->addr, e->raw, d, f);
    }
  }
  if (n < (int)sizeof(line))
  {
    n += snprintf(line + n, (size_t)(sizeof(line) - n), "\r\n");
  }
  DIAG_Text(line);
}

static void cmd_stats(void)
{
  char line[288];

  (void)ENC_StatsText(line, (int)sizeof(line));
  DIAG_Text(line);
  DIAG_Text("\r\n");
}

static void cmd_auto(void)
{
  g_enc_stream_on = (uint8_t)(g_enc_stream_on ? 0U : 1U);
  DIAG_Text(g_enc_stream_on ? "auto ON\r\n" : "auto OFF\r\n");
}

static void cmd_stream(void)
{
  g_enc_stream_on = (uint8_t)(g_enc_stream_on ? 0U : 1U);
  DIAG_Text(g_enc_stream_on ? "X: stream ON\r\n" : "X: stream OFF\r\n");
}

static void cmd_help(void)
{
  DIAG_Text("M=bus list  S=slot detail  T=stats  R=reset stats\r\n"
            "A=auto  X=x stream  I=rescan  F=migrate 38400->115200  N=all addr=1\r\n");
}

void DIAG_Poll(void)
{
  while (s_rx_tail != s_rx_head)
  {
    char c = (char)s_rx[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % DIAG_RX_SIZE);

    switch (c)
    {
      case '\r':
      case '\n':
      case ' ':
      case '\t':
        break;                               /* 忽略空白 */
      case 'M':
      case 'm':
        cmd_menu();
        break;
      case 'S':
      case 's':
        cmd_slots();
        break;
      case 'T':
      case 't':
        cmd_stats();
        break;
      case 'R':
      case 'r':
        ENC_ResetStats();
        DIAG_Text("stats cleared\r\n");
        break;
      case 'A':
      case 'a':
        cmd_auto();
        break;
      case 'X':
      case 'x':
        cmd_stream();
        break;
      case 'I':
      case 'i':
        cmd_rescan();
        break;
      case 'F':
      case 'f':
        (void)ENC_MigrateTo115200();
        break;
      case 'N':
      case 'n':
        (void)ENC_SetAllAddrOne();
        break;
      case 'H':
      case 'h':
      case '?':
        cmd_help();
        break;
      default:
        DIAG_Text("unknown cmd, H=help\r\n");
        break;
    }
  }
}
