# enc_system — 编码器系统（STM32 板端 + PC 上位机）

## 架构

```
MT8V10 xN ──RS485──> STM32F407（ENCODER 板）
                      │  b0=USART1/PB5  b1=USART3/PB12  b2=UART4/PD0
                      │  b3=UART5/PD1   b4=USART6/PD15
                      │  板端只做 Modbus RTU 主站轮询 + 转发，业务逻辑在 PC
                      ▼
                    USB CDC 虚拟串口
                      ▼
              PC: enc_host.py（上位机）
```

分层（Core/Src/）：
- `modbus_rtu.c` 纯协议层：5 总线 DE 时序、阻塞式定长收发、CRC16
- `mt8v10.c` 设备层：角度/多圈/站号/波特率/零点寄存器语义
- `encoder.c` 轮询引擎：25 槽位调度（5 总线 x 5）、失败分类 t/c/o、同轮重试 r、X 流 v2
- `diag.c` 诊断通道：CDC 命令 M/S/T/R/A/I/F/X/H + TX 环

## X 流 v2（182B，每 20ms 一帧）

`A5 5A | ms u32 LE | 25 x [raw u16 LE, addr u8, flags u8, per u16 LE, age u8] | sum u8`

- flags：0x03 在线 / 0x01 注册但离线 / 0x00 未分配
- per：距上次成功的采样周期（us，饱和 30000）
- age：距上次成功采样的轮数（0 = 新鲜）
- 槽位号 = 总线 x 5 + 序号（如 S10 = b2 上扫到的第 1 台）

每 50 帧（1s）随流附带一行 ST 统计文本。

## PC 端使用

```bash
pip install pyserial
python enc_host.py COM12          # 连板（USB CDC 波特率随便）
enc> I                            # 重扫，如 found=0/1/0/1/0
enc> stat                         # 看实时槽位表
enc> rec dyn2                     # 录制 -> dyn2_raw.bin + dyn2_st.txt
enc> stop
enc> quit
```

录制产物直接喂既有分析链（在 exos/hand_exos/编码器/）：

```bash
python t_v2_analyze.py dyn2
python gen_dyn_report.py ...      # 动态报告
```

## 板端诊断命令（串口终端直连也可以）

| 命令 | 作用 |
|------|------|
| M  | 总线/波特率/槽位列表 |
| S  | 每台设备一行详情 |
| T  | 立即输出一行 ST 统计 |
| R  | 统计清零 |
| A  | 自动上报开关（auto ON/OFF） |
| X  | X 流开关（同 A） |
| I  | 全总线重扫（阻塞约 1s，扫站号 1..8） |
| F  | 38400 -> 115200 迁移（写 101/102 + 保存，设备断电重启生效） |
| H  | 帮助 |

## 编译

CLion 打开工程根目录（CubeMX CMake 工程，工具链文件 cmake/gcc-arm-none-eabi.cmake），
或命令行：

```bash
cmake -G Ninja -B build_gcc -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build_gcc
```

注意：
- `.ioc` 里 UART 配的是单工模式（HAL_HalfDuplex_Init + TX-only GPIO），`MB_HwInit()`
  会在运行时重配为 TX_RX 全双工并给 RX 引脚加上拉——不要去掉这步，否则收不到数据。
- 波特率/站号改完必须设备断电重启才生效（MT8V10 特性）。
