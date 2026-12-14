/**
  ******************************************************************************
  * @file    diag.h
  * @brief   USB CDC 诊断/调试通道 —— 命令解析 + TX 环形缓冲
  *
  *  数据流：
  *    PC -> CDC_Receive_FS -> DIAG_RxPush（USB 中断上下文，环形缓冲）
    主循环 -> DIAG_Poll（解析单字符命令，可阻塞：I/F 较慢）
    各模块 -> DIAG_TxPush / DIAG_Text（统一送 TX 环）
    主循环 -> DIAG_FlushTx（一次一个在途块，完成后 CDC_TransmitCplt 回调放行）
  *
  *  命令集（单字符，\r \n 空格忽略）：
  *    M = 总线/波特率/槽位列表
  *    S = 槽位详情（每台设备一行）
  *    T = 统计行（ST 行，与老固件/PC 工具同格式）
  *    R = 统计清零
  *    A = 自动上报开关（auto ON/OFF）
  *    I = 全总线重扫（阻塞约 1s）
  *    F = 38400 -> 115200 迁移（阻塞数秒）
  *    X = X 流开关
  *    H = 帮助
  ******************************************************************************
  */
#ifndef ENCODER_DIAG_H
#define ENCODER_DIAG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 初始化：清空收发环 */
void DIAG_Init(void);

/* CDC_Receive_FS 回调里调用（USB 中断上下文）：把收到的字节塞进 RX 环 */
void DIAG_RxPush(const uint8_t *data, uint32_t len);

/* 主循环：处理 RX 环里的待执行命令（I/F 命令会阻塞数秒） */
void DIAG_Poll(void);

/* 主循环：把 TX 环往 CDC 推（一次最多一个在途块，发完回调放行下一块） */
void DIAG_FlushTx(void);

/* 发送完成回调（usbd_cdc_if.c 的 CDC_TransmitCplt_FS 里调用）：放行下一块 */
void DIAG_TxDone(void);

/* 推一段原始字节进 TX 环（X 流二进制帧用）；满了就丢弃 */
void DIAG_TxPush(const uint8_t *p, uint16_t len);

/* 推一个以 \0 结尾的字符串进 TX 环 */
void DIAG_Text(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_DIAG_H */
