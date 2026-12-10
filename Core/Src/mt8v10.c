#include <stdint.h>
#include "main.h"
//
// Created by admin on 2026/11/13.
//
//这个地方应该是编写发送和接收的
//主机发送
#define MT_REG_jiaodu 1  //只读
#define MT_REG_duoquanjishu 2  //1是保存参数，3是设置零点  //只读
#define MT_REG_shezhilingdian 10  //读写
#define MT_REG_botelv1 101  //读写
#define MT_REG_botelv2 102  //读写
#define MT_REG_slave_id 104 //读写
#define MT_REG_lingdianpianyi 105   //读写


static uint16_t read_reg(uint16_t a) {
    switch (a) {
        case MT_REG_jiaodu: return 0;
        case MT_REG_duoquanjishu: return 0;
        case MT_REG_shezhilingdian: return 0;
        case MT_REG_botelv1: return 0;
        case MT_REG_botelv2: return 0;
        case MT_REG_slave_id: return 0;
        case MT_REG_lingdianpianyi: return 0;
        default :return 0;
    }
}

static uint16_t write_reg(uint16_t a, uint16_t v) {
    switch (a) {
        case MT_REG_shezhilingdian:
            if (v==1){};
            if (v==3){};
        case MT_REG_botelv1:{};
        case MT_REG_botelv2:{};
        case MT_REG_slave_id:{};
        case MT_REG_lingdianpianyi:{};
    }

}








