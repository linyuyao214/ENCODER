/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   编码器轮询引擎实现 —— 25 槽位 + X 流 v2
  *
  *  轮询节奏（对照老固件实测行为设计）：
  *    - 一轮 = 把 25 个槽位里"到期"的都各采一次；在线槽位每轮必采，
  *      离线槽位每 1s 重试一次（错开，不会把整轮拖死）。
  *    - 每个事务 ~2ms（115200 下 TX+应答），8 台在线约 16~18ms < 20ms 周期。
  *      若某轮被离线重试拖长，下一轮自动顺延——周期字段会如实反映。
  *    - 失败分类：TIMEOUT（没人应答）/ CRC（帧坏了）/ 其他，分开计数；
  *      在线设备失败后当轮立即重试一次，救回则记 r、不计 fail（老固件同口径）。
  *
  *  X 流 v2 帧（182 字节，与既有 PC 工具 t1_static / t_v2_analyze / 报告生成器全兼容）：
  *    A5 5A | ms u32(LE) | 25 x [raw u16(LE), addr u8, flags u8, per u16(LE), age u8] | sum u8
  *    flags: 0x03=在线新鲜  0x01=注册过但离线  0x00=槽位未分配
  *    age  : 距上次成功采样的轮数（0=本轮有新鲜值）
  ******************************************************************************
  */
#include "encoder.h"
#include "mt8v10.h"
#include "diag.h"

#include <string.h>
#include <stdio.h>

/* ============================== 运行时数据 ============================== */
enc_slot_t      g_enc[ENC_COUNT];
enc_bus_stats_t g_enc_stats[ENC_BUS_COUNT];
uint32_t g_enc_skew_us     = 0U;
uint32_t g_enc_skew_max_us = 0U;
uint32_t g_enc_rounds      = 0U;
uint8_t  g_enc_stream_on   = 1U;

/* 各总线扫描结果（'I' 重扫后有效），PC 端 / diag 打印用 */
uint8_t g_rescan_found[ENC_BUS_COUNT];

/* ---- 调度状态 ---- */
static uint16_t s_cursor = ENC_COUNT;      /* 本轮处理到哪个槽位 */
static uint32_t s_round_start_ms = 0U;
static uint32_t s_first_ok_cyc = 0U;       /* 本轮第一个成功采样的 DWT 戳 */
static uint32_t s_last_ok_cyc = 0U;        /* 本轮最后一个成功采样的 DWT 戳 */
static uint8_t  s_round_any_ok = 0U;
static uint8_t  s_xframe[ENC_COUNT * 7U + 6U + 1U];   /* 182 字节 */

/* ============================== 内部工具 ============================== */

/**
  * @brief  把字节流推给 USB CDC（diag 层的 TX 环形缓冲统一发送）
  */
static void enc_tx(const uint8_t *p, uint16_t len)
{
  DIAG_TxPush(p, len);
}

/**
  * @brief  一个槽位的一次采样事务（含同轮重试）
  * @param  e        槽位
  * @param  now      当前 HAL_GetTick
  * @note   老固件口径：在线设备失败后当轮重试一次；救回 -> r++ 不计 fail，
  *         重试也失败 -> 分类计入 t/c/o 并 fail++。第一次掉线只在本轮记失败。
  */
static void enc_poll_slot(enc_slot_t *e, uint32_t now)
{
  uint16_t raw = 0U;
  uint32_t c0 = MB_NowCycles();
  mb_status_t st;
  uint8_t  was_online = e->online;
  uint32_t timeout = was_online ? MB_POLL_TIMEOUT_MS : MB_SCAN_TIMEOUT_MS;

  e->last_try_ms = now;
  st = MT8V10_ReadAngle((mb_bus_t)e->bus, e->addr, &raw, timeout);

  /* ---- 在线设备的首败：当轮立即重试一次 ---- */
  if (st != MB_OK && was_online)
  {
    mb_status_t st2 = MT8V10_ReadAngle((mb_bus_t)e->bus, e->addr, &raw,
                                       MB_POLL_TIMEOUT_MS);
    if (st2 == MB_OK)
    {
      st = MB_OK;
      g_enc_stats[e->bus].r++;              /* 重试救回 */
    }
  }

  if (st == MB_OK)
  {
    uint32_t per_us = 0U;

    /* 周期：距上次成功的真实间隔（用 DWT，1us 分辨率） */
    if (e->last_ok_ms != 0U)
    {
      per_us = MB_CyclesToUs(c0 - e->period_ref_cyc);
      if (per_us > ENC_RETRY_MAX_MS)
      {
        per_us = ENC_RETRY_MAX_MS;
      }
      if (per_us < g_enc_stats[e->bus].period_min_us || g_enc_stats[e->bus].period_min_us == 0U)
      {
        g_enc_stats[e->bus].period_min_us = per_us;
      }
      if (per_us > g_enc_stats[e->bus].period_max_us)
      {
        g_enc_stats[e->bus].period_max_us = per_us;
      }
    }
    e->period_ref_cyc = c0;
    e->period_us = per_us;

    e->raw = raw;
    e->last_ok_ms = now;
    e->ok++;
    g_enc_stats[e->bus].ok++;
    e->age = 0U;
    e->err_streak = 0U;
    if (!was_online)
    {
      e->online = 1U;                       /* 复活 */
    }

    s_last_ok_cyc = MB_NowCycles();
    if (!s_round_any_ok)
    {
      s_first_ok_cyc = s_last_ok_cyc;
      s_round_any_ok = 1U;
    }
  }
  else
  {
    /* ---- 失败分类 ---- */
    if (st == MB_ERR_TIMEOUT)      { g_enc_stats[e->bus].t++; }
    else if (st == MB_ERR_CRC)     { g_enc_stats[e->bus].c++; }
    else                           { g_enc_stats[e->bus].o++; }

    e->err_streak++;
    if (was_online && e->err_streak >= ENC_ERR_STREAK_OFFLINE)
    {
      e->online = 0U;                       /* 判离线 */
    }
    if (!was_online || e->err_streak > 1U)
    {
      /* 只有"真正的失败"才计 fail（当轮重试救回的不算） */
      e->fail++;
      g_enc_stats[e->bus].fail++;
    }
  }
}

/**
  * @brief  一轮结束：更新 age / skew / 轮数，组 X 流帧并推给 CDC
  */
static void enc_finish_round(void)
{
  enc_slot_t *e;
  uint32_t ms = HAL_GetTick();
  uint8_t  sum = 0U;

  /* skew：本轮首末成功采样的时间差（us） */
  if (s_round_any_ok)
  {
    g_enc_skew_us = MB_CyclesToUs(s_last_ok_cyc - s_first_ok_cyc);
    if (g_enc_skew_us > g_enc_skew_max_us)
    {
      g_enc_skew_max_us = g_enc_skew_us;
    }
  }

  /* age：在线清零，离线逐轮 +1 */
  for (uint8_t i = 0U; i < ENC_COUNT; i++)
  {
    e = &g_enc[i];
    if (e->addr == 0U)              { e->age = 0U; }
    else if (e->online)             { e->age = 0U; }
    else if (e->age < 255U)         { e->age++; }
  }
  g_enc_rounds++;

  /* ---- 组 X 流 v2 帧 ---- */
  memset(s_xframe, 0, sizeof(s_xframe));
  s_xframe[0] = 0xA5U;
  s_xframe[1] = 0x5AU;
  s_xframe[2] = (uint8_t)(ms & 0xFFU);            /* ms，小端 */
  s_xframe[3] = (uint8_t)((ms >> 8) & 0xFFU);
  s_xframe[4] = (uint8_t)((ms >> 16) & 0xFFU);
  s_xframe[5] = (uint8_t)((ms >> 24) & 0xFFU);

  for (uint8_t i = 0U; i < ENC_COUNT; i++)
  {
    e = &g_enc[i];
    uint16_t off = (uint16_t)(6U + i * 7U);
    uint16_t raw = (e->addr != 0U) ? e->raw : 0U;
    uint8_t  flags = (e->addr == 0U) ? 0x00U : (e->online ? 0x03U : 0x01U);
    uint32_t per = (e->addr != 0U) ? e->period_us : 0U;

    s_xframe[off]      = (uint8_t)(raw & 0xFFU);
    s_xframe[off + 1U] = (uint8_t)(raw >> 8);
    s_xframe[off + 2U] = e->addr;
    s_xframe[off + 3U] = flags;
    s_xframe[off + 4U] = (uint8_t)(per & 0xFFU);
    s_xframe[off + 5U] = (uint8_t)((per >> 8) & 0xFFU);
    s_xframe[off + 6U] = e->age;
  }

  /* 校验和：除最后一字节外全加，取低 8 位 */
  for (uint16_t i = 0U; i < (uint16_t)(sizeof(s_xframe) - 1U); i++)
  {
    sum += s_xframe[i];
  }
  s_xframe[sizeof(s_xframe) - 1U] = sum;

  if (g_enc_stream_on)
  {
    enc_tx(s_xframe, (uint16_t)sizeof(s_xframe));

    /* 每 50 轮（1s）随流推一行 ST 统计——老固件行为，PC 端采集脚本依赖 */
    if ((g_enc_rounds % 50U) == 0U)
    {
      char line[288];
      (void)ENC_StatsText(line, (int)sizeof(line));
      DIAG_Text(line);
      DIAG_Text("\r\n");
    }
  }
}

/**
  * @brief  开新的一轮
  */
static void enc_start_round(uint32_t now)
{
  s_round_start_ms = now;
  s_cursor = 0U;
  s_round_any_ok = 0U;
}

/* ============================== 接口实现 ============================== */

void ENC_Init(void)
{
  memset(g_enc, 0, sizeof(g_enc));
  memset(g_enc_stats, 0, sizeof(g_enc_stats));
  memset(g_rescan_found, 0, sizeof(g_rescan_found));
  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    for (uint8_t s = 0U; s < ENC_SLOTS_PER_BUS; s++)
    {
      g_enc[b * ENC_SLOTS_PER_BUS + s].bus = b;
    }
  }
  s_cursor = ENC_COUNT;
  s_round_start_ms = HAL_GetTick();
  g_enc_stream_on = 1U;
}

void ENC_Poll(void)
{
  uint32_t now = HAL_GetTick();

  if (s_cursor >= ENC_COUNT)
  {
    /* 本轮槽位已全部处理：等 20ms 到期再开下一轮 */
    if ((now - s_round_start_ms) >= ENC_POLL_PERIOD_MS)
    {
      enc_finish_round();
      enc_start_round(now);
    }
    return;
  }

  /* 找下一个到期槽位并采样（每次调用最多一个阻塞事务） */
  while (s_cursor < ENC_COUNT)
  {
    enc_slot_t *e = &g_enc[s_cursor];
    bool due;

    s_cursor++;
    due = (e->addr != 0U) &&
          (e->online || ((now - e->last_try_ms) >= ENC_RESCAN_MS));
    if (due)
    {
      enc_poll_slot(e, now);
      break;
    }
  }
}

uint8_t ENC_Rescan(void)
{
  uint8_t total = 0U;
  uint32_t now = HAL_GetTick();

  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    uint8_t found = 0U;

    /* 清掉本总线旧槽位 */
    for (uint8_t s = 0U; s < ENC_SLOTS_PER_BUS; s++)
    {
      enc_slot_t *e = &g_enc[b * ENC_SLOTS_PER_BUS + s];
      e->addr = 0U;
      e->online = 0U;
      e->err_streak = 0U;
      e->age = 0U;
      e->raw = 0U;
      e->period_us = 0U;
      e->last_ok_ms = 0U;
      e->period_ref_cyc = 0U;
    }

    /* 枚举站号 1..8：应答即占槽位（总线 x 5 + 序号） */
    for (uint8_t addr = ENC_ADDR_MIN; addr <= ENC_ADDR_MAX; addr++)
    {
      uint16_t raw = 0U;

      if (MT8V10_ReadAngle((mb_bus_t)b, addr, &raw, MB_SCAN_TIMEOUT_MS) == MB_OK)
      {
        enc_slot_t *e = &g_enc[b * ENC_SLOTS_PER_BUS + found];
        e->addr = addr;
        e->online = 1U;
        e->raw = raw;
        e->age = 0U;
        e->err_streak = 0U;
        e->last_ok_ms = now;
        found++;
        total++;
        if (found >= ENC_SLOTS_PER_BUS)
        {
          break;                            /* 该总线满了 */
        }
      }
    }
    g_rescan_found[b] = found;
  }

  /* 重扫后从头开一轮 */
  s_cursor = ENC_COUNT;
  s_round_start_ms = HAL_GetTick();
  return total;
}

int ENC_StatsText(char *buf, int size)
{
  int n = 0;

  n += snprintf(buf + n, (size_t)(size - n),
                "ST sk=%lu/%lu tr=%lu",
                (unsigned long)g_enc_skew_us,
                (unsigned long)g_enc_skew_max_us,
                (unsigned long)g_enc_rounds);
  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    enc_bus_stats_t *st = &g_enc_stats[b];
    n += snprintf(buf + n, (size_t)(size - n),
                  " | b%u %lu/%lu t=%lu c=%lu o=%lu r=%lu %lu~%lu",
                  b,
                  (unsigned long)st->ok, (unsigned long)st->fail,
                  (unsigned long)st->t, (unsigned long)st->c,
                  (unsigned long)st->o, (unsigned long)st->r,
                  (unsigned long)st->period_min_us,
                  (unsigned long)st->period_max_us);
    if (n >= size)
    {
      break;
    }
  }
  if (n < size)
  {
    n += snprintf(buf + n, (size_t)(size - n), " |");
  }
  return n;
}

void ENC_ResetStats(void)
{
  memset(g_enc_stats, 0, sizeof(g_enc_stats));
  g_enc_skew_us = 0U;
  g_enc_skew_max_us = 0U;
  for (uint8_t i = 0U; i < ENC_COUNT; i++)
  {
    g_enc[i].ok = 0U;
    g_enc[i].fail = 0U;
  }
}

uint8_t ENC_MigrateTo115200(void)
{
  char line[96];
  uint8_t ok_count = 0U;
  uint8_t fail_count = 0U;

  DIAG_Text("F: set baud=115200 on all scanned devices...\r\n");

  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    /* 总线先降到 38400 探测：还跑在出厂 38400 的设备才能应答 */
    if (MB_SetBaud((mb_bus_t)b, 38400U) != MB_OK)
    {
      continue;
    }
    for (uint8_t addr = ENC_ADDR_MIN; addr <= ENC_ADDR_MAX; addr++)
    {
      uint16_t raw = 0U;

      if (MT8V10_ReadAngle((mb_bus_t)b, addr, &raw, MB_SCAN_TIMEOUT_MS) == MB_OK)
      {
        /* 改波特率 + 自动保存；设备重新上电后才切到 115200，
           所以下一轮探测它仍以 38400 应答，不会漏扫 */
        mb_status_t st = MT8V10_WriteBaud((mb_bus_t)b, addr, 115200U,
                                          MB_RESP_TIMEOUT_MS);
        snprintf(line, sizeof(line), "b%u a%u -> 115200: %s\r\n",
                 b, addr, (st == MB_OK) ? "OK" : "FAIL");
        DIAG_Text(line);
        if (st == MB_OK) { ok_count++; }
        else             { fail_count++; }
      }
    }
    /* 总线恢复 115200：已断电重启的设备从这里开始正常应答 */
    (void)MB_SetBaud((mb_bus_t)b, 115200U);
  }

  snprintf(line, sizeof(line), "F done: ok=%u fail=%u\r\n", ok_count, fail_count);
  DIAG_Text(line);
  return ok_count;
}

/* N 编号：全部应答设备站号改写为 1（当前波特率下探测）。 */
uint8_t ENC_SetAllAddrOne(void)
{
  char line[96];
  uint8_t ok_count = 0U;
  uint8_t fail_count = 0U;

  DIAG_Text("N: set addr=1 on all scanned devices...\r\n");

  for (uint8_t b = 0U; b < ENC_BUS_COUNT; b++)
  {
    uint8_t found = 0U;

    for (uint8_t addr = ENC_ADDR_MIN; addr <= ENC_ADDR_MAX; addr++)
    {
      uint16_t raw = 0U;

      if (MT8V10_ReadAngle((mb_bus_t)b, addr, &raw, MB_SCAN_TIMEOUT_MS) == MB_OK)
      {
        mb_status_t st = MT8V10_WriteAddress((mb_bus_t)b, addr, 1U,
                                             MB_RESP_TIMEOUT_MS);
        snprintf(line, sizeof(line), "b%u a%u -> 1: %s\r\n",
                 b, addr, (st == MB_OK) ? "OK" : "FAIL");
        DIAG_Text(line);
        if (st == MB_OK) { ok_count++; }
        else             { fail_count++; }
        found++;
      }
    }
    if (found > 1U)
    {
      snprintf(line, sizeof(line),
               "b%u warn: %u devices all set to 1 -> bus conflict!\r\n",
               b, found);
      DIAG_Text(line);
    }
  }

  snprintf(line, sizeof(line),
           "N done: ok=%u fail=%u (power-cycle devices to apply)\r\n",
           ok_count, fail_count);
  DIAG_Text(line);
  return ok_count;
}
