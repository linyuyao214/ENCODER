//
// Created by admin on 2026/11/13.
//
#include <stdint.h>
#include  "main.h"

#define  EN  GPIO_PIN_RESET
#define  DEEN  GPIO_PIN_SET





uint16_t mb_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;              /* 初值 */
    while (len--) {
        crc ^= *buf++;                  /* 异或进低字节 */
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;   /* 反射多项式 */
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}



/*
 *HAL_OK：发送成功。

HAL_BUSY：UART 正忙于其他传输（并发冲突）。

HAL_TIMEOUT：操作超时。

HAL_ERROR：发生错误（如外设使能失败）。

HAL_INVALID_PARAM：传入了无效参数。

HAL_UART本身就是阻塞式的

*/



static mb_status_t mb_send(mb_bus_t *bus,uint8_t *buf,uint8_t len) {
    //接管DE，但是状态先不确定
    HAL_GPIO_WritePin(bus->de_port, bus->de_pin, EN);
    //阻塞发,可能是这个函数本身就是去阻塞的一个函数
    if (HAL_UART_Transmit(bus->huart, (uint8_t *)buf, len, 100) != HAL_OK) {
        HAL_GPIO_WritePin(bus->de_port, bus->de_pin, DEEN);  /* 失败也要撤 DE！ */
        return MB_ERR_UART;
    }
    while (__HAL_UART_GET_FLAG(bus->huart, UART_FLAG_TC) == RESET) { }

    /* 4. 释放总线：DE 拉低，听对方说 */
    HAL_GPIO_WritePin(bus->de_port, bus->de_pin, GPIO_PIN_RESET);
    return MB_OK;



}

