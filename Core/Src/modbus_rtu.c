//
// Created by admin on 2026/11/13.
//
#include <stdint.h>
#include  "main.h"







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

static uint16_t expected_resp_len(uint8_t func_code, uint16_t reg_cnt)
{
    switch (func_code) {
        case MB_FC_READ_REGS:
            return 3 + reg_cnt * 2 + 2;
        case MB_FC_WRITE_REG:
        case MB_FC_WRITE_REGS:
            return 8;
        default:
            return 5;   /* 异常响应 */
    }
}



mb_status_t mb_read_regs(mb_bus_t *bus,uint8_t slave_id,
                         uint16_t reg_addr, uint16_t reg_cnt, mb_response_t *resp)
{
    mb_request_t req;
    req.slave_id = slave_id;
    req.func_code = MB_FC_READ_REGS;
    req.reg_addr = reg_addr;
    req.reg_cnt = reg_cnt;
    return mb_read(bus, &req, resp);
}

















