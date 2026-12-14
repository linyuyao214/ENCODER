# -*- coding: utf-8 -*-
"""
enc_host.py — 编码器系统 PC 上位机（对接 ENCODER 板端固件 V2.0）

链路：PC --USB CDC(虚拟串口)--> STM32 --5 路 RS485--> MT8V10 编码器
板上职责：Modbus 轮询 + X 流转发；业务逻辑全部在这里（PC 端）。

用法：
  python enc_host.py                    # 进入交互命令行
  python enc_host.py COM12              # 直接连上并进入交互命令行
  python enc_host.py COM12 rec dyn2     # 连上后直接开始录制 dyn2_raw.bin

交互命令：
  ports                 列出本机可用串口
  open <COMx> [baud]    打开串口（USB CDC 波特率只是占位，随便填）
  close                 关闭串口
  rec <名字>            开始录制 -> <名字>_raw.bin（X 流原始字节）+ <名字>_st.txt（文本行）
  stop                  停止录制
  stat                  打印一次当前槽位表（从最新 X 帧解析，实时数据）
  mon                   持续滚动显示槽位表，按回车退出
  M / S / T / R / A / I / F / X / H   原样转发给板端诊断命令
  quit                  退出

录制产物与既有分析工具完全兼容：
  <名字>_raw.bin  -> t_v2_analyze.py / gen_dyn_report.py 直接可用
  <名字>_st.txt   -> 采集期间收到的 ST 行（替代旧的 live.json）

X 流 v2 帧（182 字节，小端）：
  A5 5A | ms u32 | 25 x [raw u16, addr u8, flags u8, per u16, age u8] | sum u8
  flags: 0x03=在线  0x01=注册但离线  0x00=未分配
"""
import os
import re
import sys
import time
import threading

try:
    import serial
except ImportError:
    print("缺依赖: pip install pyserial")
    sys.exit(1)

SLOTS = 25
FRAME_V2 = 6 + SLOTS * 7 + 1       # 182
BUS_COUNT = 5
BUS_WIDTH = SLOTS // BUS_COUNT     # 每总线 5 槽位

ST_RE = re.compile(rb"ST sk=\d+/\d+ tr=\d+.*?\|\r?\n")


class Host:
    def __init__(self):
        self.ser = None
        self.port_name = None
        self.running = False       # 读线程开关
        self.recording = False
        self.rec_f = None
        self.rec_name = ""
        self.lock = threading.Lock()
        self.frames = {}           # slot -> dict（最新帧解析结果）
        self.last_frame_ms = 0
        self.frame_count = 0
        self.text_lines = []       # 采集期间收到的 ST 行
        self.reader_thread = None

    # ---------------- 串口管理 ----------------
    def list_ports(self):
        from serial.tools import list_ports
        return [p.device for p in list_ports.comports()]

    def open(self, port, baud=2000000):
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.port_name = port
        self.start_reader()
        print(f"[ok] {port} @ {baud}（USB CDC 波特率不参与实际速率）")

    def close(self):
        self.stop_rec()
        self.running = False
        if self.reader_thread:
            self.reader_thread.join(timeout=1)
            self.reader_thread = None
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = None
        print("[ok] 串口已关闭")

    def start_reader(self):
        self.running = True
        self.reader_thread = threading.Thread(target=self.reader, daemon=True)
        self.reader_thread.start()

    # ---------------- 读线程：X 帧解析 + 文本行收集 ----------------
    def reader(self):
        buf = bytearray()
        st_buf = bytearray()
        while self.running:
            try:
                data = self.ser.read(512)
            except (serial.SerialException, OSError):
                break
            if not data:
                continue

            # 文本行提取（ST 行等）——在进帧扫描前顺手做
            st_buf.extend(data)
            while True:
                nl = st_buf.find(b"\n")
                if nl < 0:
                    del st_buf[:max(0, len(st_buf) - 400)]  # 防无限增长
                    break
                line = bytes(st_buf[:nl]).strip()
                del st_buf[:nl + 1]
                # 可打印 ASCII 行 = 板端文本输出（ST 行 / 命令回显）
                if line and all(32 <= c < 127 for c in line):
                    txt = line.decode("ascii")
                    with self.lock:
                        self.text_lines.append(txt)
                        if self.recording:
                            self.rec_st.write(txt + "\n")

            # 原始录制（原样落盘，分析工具自己扫 A5 5A）
            if self.recording:
                self.rec_f.write(data)

            # X 帧扫描
            buf.extend(data)
            if len(buf) > 8192:
                del buf[:len(buf) - 8192]
            self.scan_frames(buf)

    def scan_frames(self, buf):
        n = len(buf)
        i = 0
        while True:
            i = buf.find(b"\xA5\x5A", i)
            if i < 0 or i + FRAME_V2 > n:
                break
            f = bytes(buf[i:i + FRAME_V2])
            if sum(f[:-1]) & 0xFF == f[-1]:
                self.parse_frame(f)
                i += FRAME_V2
            else:
                i += 1
        # 吃掉已解析的前缀，留尾部余量
        if i > 0:
            del buf[:max(0, i - FRAME_V2)]

    def parse_frame(self, f):
        ms = int.from_bytes(f[2:6], "little")
        with self.lock:
            self.frame_count += 1
            self.last_frame_ms = ms
            for s in range(SLOTS):
                o = 6 + s * 7
                raw = f[o] | (f[o + 1] << 8)
                addr = f[o + 2]
                flags = f[o + 3]
                per = f[o + 4] | (f[o + 5] << 8)
                age = f[o + 6]
                if flags == 0x00:
                    self.frames.pop(s, None)
                    continue
                self.frames[s] = {
                    "raw": raw, "addr": addr, "flags": flags,
                    "per_us": per if per else None, "age": age,
                    "deg": raw * 360.0 / 65536.0,
                    "online": bool(flags & 0x02),
                    "bus": s // BUS_WIDTH, "slot": s,
                    "t": time.time(),
                }

    # ---------------- 录制 ----------------
    def rec(self, name):
        if not (self.ser and self.ser.is_open):
            print("[err] 先 open 串口")
            return
        self.stop_rec()
        self.rec_name = name
        self.rec_f = open(f"{name}_raw.bin", "wb")
        self.rec_st = open(f"{name}_st.txt", "w", encoding="utf-8")
        with self.lock:
            self.text_lines = []
        self.recording = True
        print(f"[ok] 录制中: {name}_raw.bin + {name}_st.txt  （Ctrl 想停就敲 stop）")

    def stop_rec(self):
        if self.recording:
            self.recording = False
            self.rec_f.close()
            self.rec_st.close()
            n = self.frame_count
            print(f"[ok] 录制完成: {self.rec_name}_raw.bin（累计 {n} 帧）"
                  f" + {self.rec_name}_st.txt（{len(self.text_lines)} 行文本）")
            self.rec_f = None
            self.rec_st = None

    # ---------------- 显示 ----------------
    def show_slots(self):
        with self.lock:
            rows = sorted(self.frames.values(), key=lambda d: d["slot"])
        if not rows:
            print("（尚无 X 帧——确认板上 auto ON（发 A），或先发 I 重扫）")
            return
        print(f"{'slot':>4} {'bus':>3} {'addr':>4} {'state':>5} "
              f"{'raw':>6} {'deg':>8} {'per_us':>7} {'age':>3}")
        for r in rows:
            per = r["per_us"] if r["per_us"] is not None else "-"
            print(f"{r['slot']:>4} {r['bus']:>3} {r['addr']:>4} "
                  f"{'on' if r['online'] else 'off':>5} "
                  f"{r['raw']:>6} {r['deg']:>8.2f} {per:>7} {r['age']:>3}")

    def monitor(self):
        print("实时监视中，按回车退出...")
        while True:
            if _key_pressed():
                break
            os.system("cls" if os.name == "nt" else "clear")
            print(f"=== {self.port_name}  frames={self.frame_count}  "
                  f"ms={self.last_frame_ms} ===")
            self.show_slots()
            time.sleep(0.25)
        print()

    def send(self, cmd):
        """单字符命令原样转发板端；阻塞型命令（I/F）会卡几秒，等板端回包"""
        if not (self.ser and self.ser.is_open):
            print("[err] 先 open 串口")
            return
        self.ser.write(cmd.encode())
        time.sleep(0.2)
        # 把缓冲里的新文本吐出来（读线程已入库）
        time.sleep(1.0 if cmd.upper() in ("I", "F") else 0.3)
        with self.lock:
            lines = self.text_lines[:]
            self.text_lines = []
        for ln in lines:
            print(f"  {ln}")

    def passthrough_loop(self, cmd):
        """阻塞型命令（I/F）专用：持续把板端回包打到屏幕，直到静默"""
        if not (self.ser and self.ser.is_open):
            print("[err] 先 open 串口")
            return
        self.ser.write(cmd.encode())
        last = time.time()
        seen = set()
        while time.time() - last < 8.0:      # 8s 静默即认为命令结束
            with self.lock:
                lines = self.text_lines[:]
                self.text_lines = []
            for ln in lines:
                if ln not in seen:
                    seen.add(ln)
                    print(f"  {ln}")
                    last = time.time()
            time.sleep(0.1)


def _key_pressed():
    if os.name == "nt":
        import msvcrt
        return msvcrt.kbhit()
    import select
    return select.select([sys.stdin], [], [], 0)[0]


# ---------------- 交互主循环 ----------------
HELP = """
ports                 列出串口
open <COMx> [baud]    打开串口
close                 关闭串口
rec <名字> / stop     录制 X 流 -> <名字>_raw.bin + <名字>_st.txt
stat                  打印一次槽位表
mon                   滚动实时槽位表（回车退出）
M/S/T/R/A/I/F/X/H     转发板端诊断命令（I/F 会等回包）
quit                  退出
"""


def main():
    args = sys.argv[1:]
    h = Host()

    if args:
        h.open(args[0], int(args[1]) if len(args) > 1 else 2000000)
        if len(args) > 2:
            h.rec(args[2])
            print("录制中，敲 stop 停止。")
    else:
        print(HELP)

    while True:
        try:
            line = input("enc> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()

        try:
            if cmd == "quit" or cmd == "q":
                break
            elif cmd == "help" or cmd == "?":
                print(HELP)
            elif cmd == "ports":
                print("可用串口:", ", ".join(h.list_ports()) or "（无）")
            elif cmd == "open":
                if len(parts) < 2:
                    print("用法: open <COMx> [baud]")
                else:
                    h.open(parts[1], int(parts[2]) if len(parts) > 2 else 2000000)
            elif cmd == "close":
                h.close()
            elif cmd == "rec":
                if len(parts) < 2:
                    print("用法: rec <名字>")
                else:
                    h.rec(parts[1])
            elif cmd == "stop":
                h.stop_rec()
            elif cmd == "stat":
                h.show_slots()
            elif cmd == "mon":
                h.monitor()
            elif len(cmd) == 1 and cmd in "mstr anifxhw".replace(" ", ""):
                if cmd.upper() in ("I", "F", "N"):
                    h.passthrough_loop(cmd)
                else:
                    h.send(cmd)
            else:
                print("未知命令，help 查看帮助")
        except Exception as e:
            print(f"[err] {e}")

    h.stop_rec()
    h.close()
    print("bye")


if __name__ == "__main__":
    main()
