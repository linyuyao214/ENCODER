/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   编码器轮询引擎 —— 25 槽位（5 总线 x 5）+ X 流 v2 输出
  *
  *  职责：
  *    1. 站号扫描（I 命令 / 上电）：对每条总线枚举站号 1..8，命中即占槽位
  *    2. 轮询：20ms 一轮，逐槽位读角度；在线设备每轮一采，离线设备 1s 重试
  *    3. 失败分类与同轮重试：超时/CRC 分开计数，在线设备失败当轮重试一次
  *    4. X 流 v2：每轮结束组一帧 182 字节推给 USB CDC（与既有 PC 工具全兼容）
  *       帧结构：A5 5A | ms u32 | 25 x (raw u16, addr u8, flags u8, per u16, age u8) | sum u8
  *    5. 统计：每总线 ok/fail/t(超时)/c(CRC)/o(其他)/r(重试恢复)、周期、时间错位
  *
  *  主循环调用约定：
  *    while(1) { DIAG_Poll(); ENC_Poll(); DIAG_FlushTx(); }
  *    ENC_Poll() 每次最多做一个阻塞事务（~2ms），不会饿死命令处理。
  ******************************************************************************
  */
#ifndef ENCODER_ENCODER_H
#define ENCODER_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "modbus_rtu.h"

/* ============================== 容量参数 ============================== */
#define ENC_BUS_COUNT       5U     /* RS485 总线数 */
#define ENC_SLOTS_PER_BUS   5U     /* 每总线最多挂几台 */
#define ENC_COUNT           (ENC_BUS_COUNT * ENC_SLOTS_PER_BUS)  /* 总槽位 = 25 */
#define ENC_ADDR_MAX        8U     /* 站号枚举上限：现场规划 1~8 */
#define ENC_ADDR_MIN        1U

/* ============================== 时序参数 ============================== */
#define ENC_POLL_PERIOD_MS  20U    /* 轮询周期：20ms = 50Hz/总线 */
#define ENC_RESCAN_MS       1000U  /* 离线槽位重试周期 */
#define ENC_ERR_STREAK_OFFLINE 3U  /* 连续失败 N 次判离线 */
#define ENC_RETRY_MAX_MS    30000U /* X 流 per 字段饱和值（us） */

/* ============================== 数据结构 ============================== */
typedef struct
{
  uint8_t  bus;          /* 所在总线 0..4 */
  uint8_t  addr;         /* 站号，0 = 该槽位未分配 */
  uint8_t  online;       /* 1 = 正常应答 */
  uint8_t  age;          /* 距上次成功采样的轮数（0 = 本轮新鲜） */
  uint8_t  err_streak;   /* 连续失败次数 */
  uint16_t raw;          /* 最近一次成功采样的角度码值 */
  uint32_t ok;           /* 成功计数 */
  uint32_t fail;         /* 失败计数（不含当轮重试成功被救回的） */
  uint32_t last_ok_ms;   /* 最近一次成功采样时刻（HAL_GetTick） */
  uint32_t last_try_ms;  /* 最近一次尝试时刻（离线重试节流用） */
  uint32_t period_us;    /* 距上次成功的间隔（us，饱和 ENC_RETRY_MAX_MS） */
  uint32_t period_ref_cyc; /* 上次成功采样时刻的 DWT 周期戳（周期计算基准） */
} enc_slot_t;

typedef struct
{
  uint32_t ok;              /* 成功事务数 */
  uint32_t fail;            /* 失败事务数（分类计入 t/c/o 之一后累加） */
  uint32_t t;               /* 超时次数 */
  uint32_t c;               /* CRC/校验失败次数 */
  uint32_t o;               /* 其他失败次数 */
  uint32_t r;               /* 当轮重试救回次数 */
  uint32_t period_min_us;   /* 槽位采样周期最小值 */
  uint32_t period_max_us;
  uint32_t round_ms;        /* 本轮开始时刻（HAL_GetTick） */
} enc_bus_stats_t;

extern enc_slot_t     g_enc[ENC_COUNT];
extern enc_bus_stats_t g_enc_stats[ENC_BUS_COUNT];
extern uint8_t        g_rescan_found[ENC_BUS_COUNT];  /* 各总线最近一次扫描命中数 */
extern uint32_t       g_enc_skew_us;        /* 最近一轮成功采样的时间错位（首末成功槽位之差） */
extern uint32_t       g_enc_skew_max_us;
extern uint32_t       g_enc_rounds;         /* 完成的轮数 */

/* X 流开关（'X' 命令）：关闭后不组帧不发流，只保留内部统计 */
extern uint8_t g_enc_stream_on;

/* ============================== 接口 ============================== */

/* 初始化：清槽位表（不扫总线；扫描用 ENC_Rescan / 'I' 命令） */
void ENC_Init(void);

/* 主循环轮询入口：非阻塞调度，每次最多做一个事务 */
void ENC_Poll(void);

/* 全总线重新扫描：枚举 1..8，命中即按 总线x5+序号 占槽位。阻塞约 1s。
   返回找到的设备总数；结果通过 DIAG 层打印。 */
uint8_t ENC_Rescan(void);

/* F 迁移：对每条总线在 38400 下探测，应答者改写为 115200 并保存。
   返回转换成功台数（转换失败/无应答均不计）。 */
uint8_t ENC_MigrateTo115200(void);

/* N 编号：对每条总线在当前波特率下探测，应答者一律改写站号=1 并自动保存。
   写入后设备需重新上电才以新站号应答；同一总线多台同设 1 会冲突，会打印告警。
   返回改写成功台数。 */
uint8_t ENC_SetAllAddrOne(void);

/* 统计文本行（ST 行，一行 5 总线汇总），写入 buf，返回长度 */
int ENC_StatsText(char *buf, int size);

/* 复位所有统计计数 */
void ENC_ResetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_ENCODER_H */
