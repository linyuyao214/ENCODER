//
// Created by admin on 2026/11/13.
//
#ifndef ENCODER_MODBUS_RTU_H
#define ENCODER_MODBUS_RTU_H
#include <stdint.h>
#include "stm32f4xx_hal.h"
struct modbus_rtu_MOSI;


struct modbus_rtu_MISO;


struct mb_bus_t;


typedef  struct {
    uint8_t  slave_id;//站号id
    uint8_t func_code;//功能码
    uint16_t reg_addr;//寄存器地址
    uint16_t reg_cnt;//寄存器个数
}mb_request_t;

typedef  struct  {             /* 设备站号 */
    uint8_t  func_code;                /* 功能码（bit7=1 表示异常） */
    uint8_t  byte_count;          /* 数据字节数 */
    uint8_t  data[64];            /* 数据区，最多 32 个寄存器 */
    uint16_t total_len;           /* 本帧实际总长度，含 CRC */
} mb_response_t;

typedef struct {
    UART_HandleTypeDef *huart;
    GPIO_TypeDef       *de_port;    /* GPIOB */
    uint16_t            de_pin;     /* USART1_CRL_Pin */
    uint32_t            timeout_ms; /* 5 */
} mb_bus_t;

typedef enum  {
    MB_OK=0,
    MB_ERR_TIMEOUT=1,
    MB_ERR_RCR=2,
    MB_ERR_EXCEPTION=3,
    MB_ERR_UART =4,
    MB_ERR_FRAME =5,
}mb_status_t;






#endif //ENCODER_MODBUS_RTU_H






