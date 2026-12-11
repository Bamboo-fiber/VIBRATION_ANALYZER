#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""IMU Studio —— ESP32-S3 六轴 IMU 实时波形 + 设备配置界面

配套工程：VIBRATION_ANALYZER（ESP-IDF v5.4.5 / esp32s3_imu_daq）

三块功能
--------
1. 实时波形：Wi-Fi UDP / USB 串口 / 模拟数据三种来源，加速度三轴 + 角速度
   三轴同屏滚动，带帧率、丢帧、CRC 错统计，可边看边存 CSV。
2. 设备配置：直接读写工程里的 sdkconfig（采样率 ODR、量程、SPI 引脚、
   Wi-Fi SSID/密码、目标 IP、UDP 端口、每包帧数……），写入前自动备份；
   可一键调用 WSL 里的 ESP-IDF 构建 / 烧写。
3. 串口控制台：发送固件命令（status / stream usb on / start rec.bin …）。

帧格式（固件 components/data_pipeline/include/imu_packet.h）
USB 实时流是紧凑包：16 字节头（0xA5 0x5A、样本数、起始时间、采样周期）
后面每样本 12 字节 int16 陀螺 xyz + 加速度 xyz。Flash / UDP 仍是 32 字节帧：
    0   magic    2B   0xAA 0x55
    2   seq      2B   滚动序号
    4   ts_us    8B   esp_timer 时间戳
    12  gyro     6B   int16 x3（原始）
    18  accel    6B   int16 x3（原始）
    24  flags    2B
    26  crc16    2B   对前 26 字节做 CRC16-CCITT
    28  reserved 4B
    共 32 字节，小端。

依赖：Python 3.9+ / tkinter / matplotlib；pyserial 可选（没有也能用 USB-CDC
串口，Baud 对 USB-CDC 无效）。构建/烧写需要 WSL 里的 ESP-IDF。
"""

import csv
import collections
import glob
import os
import queue
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np

# ---------------------------------------------------------------- 帧协议 --

FRAME_SIZE = 32
MAGIC = b"\xAA\x55"
USB_MAGIC = b"\xA5\x5A"
USB_HDR_SIZE = 16
USB_SAMPLE_BYTES = 12
USB_MAX_COUNT = (2048 - USB_HDR_SIZE) // USB_SAMPLE_BYTES
FRAME_FMT = "<2sHQhhh hhhHHI".replace(" ", "")   # 32 字节

# 量程 → LSB（LSM6DS 系列手册值）
ACCEL_LSB_MG = {2: 0.061, 4: 0.122, 8: 0.244, 16: 0.488}
GYRO_LSB_MDPS = {250: 8.75, 500: 17.5, 1000: 35.0, 2000: 70.0}

CH_KEYS = ("ax", "ay", "az", "gx", "gy", "gz")
AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")     # X 红 / Y 绿 / Z 蓝


def _crc_table():
    tab = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        tab.append(c)
    return tab


_CRC_TAB = _crc_table()


def crc16_ccitt(data):
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) ^ _CRC_TAB[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


def parse_frame(raw):
    """32 字节 → (seq, ts_us, accel3, gyro3, flags)；校验不过返回 None。"""
    if len(raw) != FRAME_SIZE or raw[:2] != MAGIC:
        return None
    _, seq, ts, gx, gy, gz, ax, ay, az, flags, crc, _res = \
        struct.unpack(FRAME_FMT, raw)
    if crc16_ccitt(raw[:26]) != crc:
        return None
    return seq, ts, (ax, ay, az), (gx, gy, gz), flags


def parse_buffer(buf):
    """从字节流里抠出所有合法帧，返回 (frames, 剩余未成帧的尾部)。"""
    frames = []
    while True:
        i = buf.find(MAGIC)
        if i < 0:
            # 只留最后 1 字节，AA 可能被切开
            return frames, (buf[-1:] if buf[-1:] == b"\xAA" else b"")
        if i > 0:
            buf = buf[i:]
        if len(buf) < FRAME_SIZE:
            return frames, buf
        f = parse_frame(bytes(buf[:FRAME_SIZE]))
        if f is not None:
            frames.append(f)
            buf = buf[FRAME_SIZE:]
        else:
            buf = buf[2:]          # 假帧头，跳过继续找


def parse_stream(buf, seq):
    """USB 紧凑包和旧 32 字节帧都能解。紧凑包没有序号，用 seq 连续编号。"""
    frames = []
    buf = bytes(buf)
    while buf:
        i_old = buf.find(MAGIC)
        i_new = buf.find(USB_MAGIC)
        if i_old < 0 and i_new < 0:
            tail = buf[-1:] if buf[-1:] in (b"\xAA", b"\xA5") else b""
            return frames, tail, seq
        if i_new >= 0 and (i_old < 0 or i_new <= i_old):
            if i_new:
                buf = buf[i_new:]
            if len(buf) < USB_HDR_SIZE:
                return frames, buf, seq
            count, t0, period = struct.unpack_from("<HQI", buf, 2)
            if count == 0 or count > USB_MAX_COUNT:
                buf = buf[2:]
                continue
            need = USB_HDR_SIZE + count * USB_SAMPLE_BYTES
            if len(buf) < need:
                return frames, buf, seq
            payload = buf[USB_HDR_SIZE:need]
            for i in range(count):
                gx, gy, gz, ax, ay, az = struct.unpack_from("<6h", payload, i * USB_SAMPLE_BYTES)
                frames.append((((seq + i) & 0xFFFF), t0 + i * period,
                               (ax, ay, az), (gx, gy, gz), 0))
            seq = (seq + count) & 0xFFFF
            buf = buf[need:]
        else:
            if i_old:
                buf = buf[i_old:]
            if len(buf) < FRAME_SIZE:
                return frames, buf, seq
            f = parse_frame(buf[:FRAME_SIZE])
            if f is None:
                buf = buf[2:]
                continue
            frames.append(f)
            buf = buf[FRAME_SIZE:]
    return frames, b"", seq


# ------------------------------------------------------------ 工程与配置 --

DEFAULT_PROJECT = (
    r"\\wsl.localhost\Ubuntu\home\zxw122929\projects\VIBRATION_ANALYZER"
    if os.name == "nt"
    else "/home/zxw122929/projects/VIBRATION_ANALYZER"
)


def to_posix_path(p):
    """Windows 侧路径 → WSL 里的路径（构建命令要用）。"""
    p = p.replace("\\", "/")
    low = p.lower()
    if low.startswith("//wsl.localhost/") or low.startswith("//wsl$/"):
        parts = p.split("/", 4)
        if len(parts) > 4:
            return "/" + parts[4]
        return p
    m = re.match(r"^([A-Za-z]):/(.*)$", p)
    if m:
        return "/mnt/%s/%s" % (m.group(1).lower(), m.group(2))
    return p


class SdkConfig:
    """sdkconfig 的读写：按 key 原位替换，写入前备份。"""

    def __init__(self, path):
        self.path = path
        self.text = ""
        if os.path.isfile(path):
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                self.text = f.read()
        self.norm = self.text.replace("\r\n", "\n")

    # -- 读 --
    def get(self, key):
        m = re.search(r"^CONFIG_%s=(.*)$" % re.escape(key), self.norm, re.M)
        if m:
            v = m.group(1).strip()
            if len(v) >= 2 and v[0] == '"' and v[-1] == '"':
                v = v[1:-1]
            return v
        if re.search(r"^# CONFIG_%s is not set$" % re.escape(key),
                     self.norm, re.M):
            return None
        return None

    def get_int(self, key, default=0):
        v = self.get(key)
        try:
            return int(v)
        except (TypeError, ValueError):
            return default

    def get_bool(self, key):
        return self.get(key) == "y"

    # -- 写 --
    def set_many(self, kv):
        """kv: {KEY: 值}；值为 None 写 "# CONFIG_KEY is not set"，
        值为 "y" 写 "CONFIG_KEY=y"，其余写成字面量（字符串要自己带引号）。"""
        lines = self.norm.split("\n")
        out, used = [], set()
        for line in lines:
            m = re.match(r"^CONFIG_([A-Za-z0-9_]+)=|^# CONFIG_([A-Za-z0-9_]+) is not set",
                         line)
            k = (m.group(1) or m.group(2)) if m else None
            if k and k in kv:
                out.append(self._line(k, kv[k]))
                used.add(k)
            else:
                out.append(line)
        for k, v in kv.items():
            if k not in used:
                out.append(self._line(k, v))
        self.norm = "\n".join(out)

    @staticmethod
    def _line(k, v):
        if v is None:
            return "# CONFIG_%s is not set" % k
        if v is True or v == "y":
            return "CONFIG_%s=y" % k
        return "CONFIG_%s=%s" % (k, v)

    def save(self, backup=True):
        if not self.norm.endswith("\n"):
            self.norm += "\n"
        bak = None
        if backup and os.path.isfile(self.path):
            bak = self.path + ".bak_" + time.strftime("%Y%m%d_%H%M%S")
            shutil.copy2(self.path, bak)
        data = self.norm.replace("\n", "\r\n") if "\r\n" in self.text else self.norm
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="") as f:
            f.write(data)
        os.replace(tmp, self.path)
        return bak


# ---------------------------------------------------------------- 传输层 --

def list_serial_ports():
    try:
        import serial.tools.list_ports as lp
        return [p.device for p in lp.comports()]
    except Exception:                                   # noqa: BLE001
        pass
    if os.name == "nt":
        import winreg
        out = []
        try:
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                                 r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    _n, val, _t = winreg.EnumValue(key, i)
                except OSError:
                    break
                out.append(str(val))
                i += 1
        except OSError:
            pass
        return sorted(set(out))
    return sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))


def local_ipv4():
    """本机 IPv4 候选（用来填设备推流的目标 IP）。

    多网卡时优先家用/办公常见的 192.168.x，其次 10.x；WSL、Hyper-V、
    Docker 常用的 172.16~31 和 169.254 链路本地地址排到最后。
    """
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))          # 不真的发包，只为拿到出口网卡地址
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass

    def rank(ip):
        if ip.startswith("169.254."):
            return 5
        m = re.match(r"^172\.(\d+)\.", ip)
        if m and 16 <= int(m.group(1)) <= 31:
            return 4
        if ip.startswith("192.168."):
            return 0
        if ip.startswith("10."):
            return 1
        return 2

    return sorted((i for i in ips if not i.startswith("127.")), key=rank)


class RawSerial:
    """不依赖 pyserial 的串口：Windows 用 \\\\.\\COMx，Linux 用 termios。

    本工程的 USB 是 ESP32-S3 原生 USB Serial/JTAG，波特率对吞吐无影响。
    读操作是非阻塞的，有多少字节就取多少，避免高频时等满一包才刷新。
    """

    def __init__(self, port, baud=921600):
        self.port = port
        self.baud = int(baud)
        if os.name == "nt":
            p = port if port.startswith("\\\\") else "\\\\.\\" + port
            self.fd = os.open(p, os.O_RDWR | getattr(os, "O_BINARY", 0))
        else:
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
            self._set_termios()

    def _set_termios(self):
        try:
            import termios
            speed = getattr(termios, "B%d" % self.baud, termios.B115200)
            attr = termios.tcgetattr(self.fd)
            attr[0] = 0
            attr[1] = 0
            attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attr[3] = 0
            attr[4] = speed
            attr[5] = speed
            attr[6][termios.VMIN] = 0
            attr[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
        except Exception:                               # noqa: BLE001
            pass

    def read(self, n=1024):
        try:
            return os.read(self.fd, n)
        except OSError:
            return b""

    def write(self, data):
        if isinstance(data, str):
            data = data.encode("utf-8")
        os.write(self.fd, data)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


def open_serial(port, baud):
    try:
        import serial                                   # pyserial 优先
        return serial.Serial(port, int(baud), timeout=0.02)
    except ImportError:
        return RawSerial(port, baud)


# ---------------------------------------------------------------- 数据源 --

class Source(threading.Thread):
    """采集线程基类：把帧交给 sink，把文本日志交给 text_out。"""

    daemon = True

    def __init__(self, sink, text_out=None):
        super().__init__(daemon=True)
        self.sink = sink
        self.text_out = text_out
        self._stop = threading.Event()
        self.error = None
        self.stats = {"frames": 0, "bad": 0}

    def stop(self):
        self._stop.set()

    @property
    def stopped(self):
        return self._stop.is_set()

    def deliver(self, frames, bad=0):
        self.stats["frames"] += len(frames)
        self.stats["bad"] += bad
        if frames:
            self.sink(frames)


class UdpSource(Source):
    def __init__(self, port, sink, text_out=None):
        super().__init__(sink, text_out)
        self.port = int(port)

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", self.port))
            sock.settimeout(0.3)
        except OSError as e:
            self.error = "无法监听 UDP %d：%s" % (self.port, e)
            sock.close()
            return
        while not self.stopped:
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError as e:
                self.error = "UDP 接收出错：%s" % e
                break
            frames, _rest = parse_buffer(bytearray(data))
            bad = max(0, len(data) // FRAME_SIZE - len(frames))
            self.deliver(frames, bad)
        sock.close()


class SerialSource(Source):
    """串口既收二进制帧，也把可读文本送去控制台。"""

    def __init__(self, link, sink, text_out=None):
        super().__init__(sink, text_out)
        self.link = link
        self._seq = 0

    def run(self):
        buf = bytearray()
        txt = ""
        while not self.stopped:
            n = 4096
            waiting = getattr(self.link, "in_waiting", None)
            if waiting is not None:
                n = waiting if waiting > 0 else 1
            chunk = self.link.read(n)
            if not chunk:
                time.sleep(0.005)       # COM 句柄无超时，空读不能忙等
                continue
            buf.extend(chunk)
            frames, rest, self._seq = parse_stream(buf, self._seq)
            buf = bytearray(rest)
            self.deliver(frames)
            # 二进制采样里偶发可打印字节，只有大半是文本才送给控制台
            textish = sum(1 for b in chunk if b in (9, 10, 13) or 32 <= b < 127)
            if textish * 4 < len(chunk) * 3:
                continue
            try:
                s = chunk.decode("utf-8", "ignore")
            except Exception:                           # noqa: BLE001
                s = ""
            s = "".join(ch for ch in s if ch in "\r\n\t" or 32 <= ord(ch) < 127)
            if s.strip():
                txt += s
                if "\n" in txt and self.text_out:
                    self.text_out(txt)
                    txt = ""


class DemoSource(Source):
    """没有硬件时自检用：按设定帧率生成六轴正弦 + 噪声（按时间补帧）。"""

    def __init__(self, rate_hz, sink):
        super().__init__(sink)
        self.rate = max(1, int(rate_hz))

    def run(self):
        period = 1.0 / self.rate
        t0 = time.time()
        n = 0
        rng = np.random.default_rng(7)
        while not self.stopped:
            now = time.time() - t0
            want = int(now * self.rate)          # 到现在"应该"已经产生多少帧
            produce = min(max(0, want - n), max(8, self.rate // 5))
            if produce <= 0:
                time.sleep(0.01)
                continue
            idx = np.arange(n, n + produce)
            tt = idx * period
            acc = np.stack([600 * np.sin(2 * np.pi * 0.4 * tt + i)
                            for i in range(3)], axis=1)
            gyr = np.stack([400 * np.sin(2 * np.pi * 0.2 * tt + i)
                            for i in range(3)], axis=1)
            acc += rng.normal(0, 12, acc.shape)
            gyr += rng.normal(0, 8, gyr.shape)
            ts = (idx * period * 1e6).astype(np.int64)
            frames = [((n + i) & 0xFFFF, int(ts[i]),
                       tuple(int(v) for v in acc[i]),
                       tuple(int(v) for v in gyr[i]), 1)
                      for i in range(produce)]
            n += produce
            self.deliver(frames)


# ---------------------------------------------------------------- 主界面 --

class ImuStudio(tk.Tk):
    REDRAW_MS = 40
    CAP = 60000          # 每通道环形缓冲点数
    MAX_PLOT = 4000      # 单次最多画多少点（超出抽稀）

    def __init__(self):
        super().__init__()
        self.title("IMU Studio · ESP32-S3 六轴实时采集")
        self.geometry("1320x880")
        self.minsize(1080, 720)

        # ---- 采集状态 ----
        self.lock = threading.Lock()
        self.t_buf = collections.deque(maxlen=self.CAP)
        self.v_buf = {k: collections.deque(maxlen=self.CAP) for k in CH_KEYS}
        self._t0 = None
        self._t_last = 0.0
        self._last_seq = None
        self.total = 0
        self.drops = 0
        self.bad_crc = 0
        self.collecting = False
        self.source = None
        self.serial_link = None
        self.serial_worker = None
        self.recording = False
        self._csv_fh = None
        self._csv_w = None
        self._last_rate_t = time.time()
        self._last_rate_n = 0
        self.rate_hz = 0.0
        self.console_q = queue.Queue()

        # ---- 配置 ----
        self.project = tk.StringVar(value=DEFAULT_PROJECT)
        self.udp_port = tk.StringVar(value="5005")
        self.transport = tk.StringVar(value="Wi-Fi UDP")
        self.serial_port = tk.StringVar(value="")
        self.baud = tk.StringVar(value="921600")
        self.window_s = tk.StringVar(value="5")
        self.accel_fs = tk.IntVar(value=8)
        self.gyro_fs = tk.IntVar(value=2000)
        self.odr = tk.IntVar(value=416)
        self.target_ip = tk.StringVar(value="")
        self.status_msg = tk.StringVar(value="就绪")
        self.stat_run = tk.StringVar(value="—")
        self.stat_pkt = tk.StringVar(value="—")
        self.stat_err = tk.StringVar(value="—")
        self.readout = {k: tk.StringVar(value="--") for k in CH_KEYS}

        matplotlib.rcParams["font.sans-serif"] = [
            "Microsoft YaHei", "SimHei", "PingFang SC", "DejaVu Sans"]
        matplotlib.rcParams["axes.unicode_minus"] = False

        self._build_ui()
        self._load_config(silent=True)
        self.after(self.REDRAW_MS, self._tick)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------ 界面 --

    def _build_ui(self):
        top = ttk.Frame(self, padding=(10, 8, 10, 4))
        top.pack(fill="x")
        ttk.Label(top, text="工程目录").pack(side="left")
        ttk.Entry(top, textvariable=self.project, width=72).pack(
            side="left", padx=6)
        ttk.Button(top, text="读取配置", command=self._load_config).pack(side="left")
        ttk.Button(top, text="打开目录", command=self._open_project).pack(
            side="left", padx=4)
        ttk.Label(top, textvariable=self.status_msg,
                  foreground="#666").pack(side="left", padx=12)

        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=10, pady=(0, 6))
        self.tab_live = ttk.Frame(self.nb)
        self.tab_conf = ttk.Frame(self.nb)
        self.tab_cons = ttk.Frame(self.nb)
        self.nb.add(self.tab_live, text="  实时波形  ")
        self.nb.add(self.tab_conf, text="  设备配置  ")
        self.nb.add(self.tab_cons, text="  串口控制台  ")

        self._build_live_tab()
        self._build_conf_tab()
        self._build_console_tab()

        bar = ttk.Frame(self, padding=(10, 0, 10, 6))
        bar.pack(fill="x")
        ttk.Label(bar, textvariable=self.stat_run).pack(side="left", padx=(0, 16))
        ttk.Label(bar, textvariable=self.stat_pkt).pack(side="left", padx=(0, 16))
        ttk.Label(bar, textvariable=self.stat_err).pack(side="left")

    def _build_live_tab(self):
        f = self.tab_live
        ctl = ttk.Frame(f, padding=(10, 8))
        ctl.pack(fill="x")

        ttk.Label(ctl, text="通道").pack(side="left")
        cb = ttk.Combobox(ctl, textvariable=self.transport, width=11, state="readonly",
                          values=("Wi-Fi UDP", "USB 串口", "模拟数据"))
        cb.pack(side="left", padx=(4, 12))
        cb.bind("<<ComboboxSelected>>", lambda e: self._sync_source_widgets())

        # 传输参数按通道切换：UDP 用端口，串口用设备 + 波特率
        self.tail = ttk.Frame(ctl)
        self.udp_box = ttk.Frame(ctl)
        ttk.Label(self.udp_box, text="UDP 端口").pack(side="left")
        ttk.Spinbox(self.udp_box, from_=1, to=65535, width=7,
                    textvariable=self.udp_port).pack(side="left", padx=(4, 12))

        self.ser_box = ttk.Frame(ctl)
        ttk.Label(self.ser_box, text="串口").pack(side="left")
        self.cb_dev = ttk.Combobox(self.ser_box, textvariable=self.serial_port,
                                   width=9, values=list_serial_ports())
        self.cb_dev.pack(side="left", padx=(4, 4))
        ttk.Button(self.ser_box, text="刷新", width=5,
                   command=self._refresh_ports).pack(side="left", padx=(0, 10))
        ttk.Label(self.ser_box, text="波特率").pack(side="left")
        ttk.Combobox(self.ser_box, textvariable=self.baud, width=8,
                     values=("115200", "460800", "921600", "1500000")).pack(
            side="left", padx=(4, 12))

        ttk.Label(self.tail, text="时间窗").pack(side="left")
        ttk.Spinbox(self.tail, from_=1, to=120, width=5,
                    textvariable=self.window_s).pack(side="left", padx=(4, 12))

        self.btn_start = ttk.Button(self.tail, text="开始采集", command=self._start)
        self.btn_start.pack(side="left", padx=(4, 4))
        self.btn_stop = ttk.Button(self.tail, text="停止", command=self._stop,
                                   state="disabled")
        self.btn_stop.pack(side="left", padx=4)
        ttk.Button(self.tail, text="清空", command=self._clear).pack(side="left", padx=4)
        self.btn_rec = ttk.Button(self.tail, text="存 CSV…", command=self._toggle_record)
        self.btn_rec.pack(side="left", padx=4)
        self.tail.pack(side="left")
        self.udp_box.pack(side="left", before=self.tail)

        # 量程（决定 raw → 物理量的换算）
        rng = ttk.Frame(f, padding=(10, 0))
        rng.pack(fill="x")
        ttk.Label(rng, text="加速度量程").pack(side="left")
        ttk.Combobox(rng, textvariable=self.accel_fs, width=5, state="readonly",
                     values=(2, 4, 8, 16)).pack(side="left", padx=(4, 12))
        ttk.Label(rng, text="g").pack(side="left", padx=(0, 16))
        ttk.Label(rng, text="陀螺量程").pack(side="left")
        ttk.Combobox(rng, textvariable=self.gyro_fs, width=6, state="readonly",
                     values=(250, 500, 1000, 2000)).pack(side="left", padx=(4, 4))
        ttk.Label(rng, text="°/s").pack(side="left", padx=(0, 16))
        ttk.Label(rng, textvariable=self.target_ip,
                  foreground="#0969da").pack(side="left", padx=8)

        # 图
        self.fig = Figure(figsize=(11.6, 5.6), dpi=100, facecolor="white")
        self.ax_a = self.fig.add_subplot(211)
        self.ax_g = self.fig.add_subplot(212, sharex=self.ax_a)
        self.lines = {}
        for ax, keys, title, unit in (
                (self.ax_a, ("ax", "ay", "az"), "加速度", "g"),
                (self.ax_g, ("gx", "gy", "gz"), "角速度", "°/s")):
            for i, k in enumerate(keys):
                self.lines[k], = ax.plot([], [], lw=1.0, color=AXIS_COLORS[i],
                                         label=k[1].upper())
            ax.set_ylabel("%s (%s)" % (title, unit), fontsize=9)
            ax.grid(True, ls=":", color="#cccccc", lw=0.6)
            ax.legend(loc="upper right", ncols=3, fontsize=8, frameon=False)
            ax.tick_params(labelsize=8)
        self.ax_g.set_xlabel("时间 (s)", fontsize=9)
        self.fig.subplots_adjust(left=0.07, right=0.99, top=0.97, bottom=0.09,
                                 hspace=0.22)
        self.canvas = FigureCanvasTkAgg(self.fig, master=f)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=(2, 4))

        # 数值面板
        vals = ttk.Frame(f, padding=(10, 0, 10, 8))
        vals.pack(fill="x")
        for i, k in enumerate(CH_KEYS):
            frm = ttk.Frame(vals)
            frm.pack(side="left", padx=(0, 18))
            ttk.Label(frm, text=k.upper(), foreground=AXIS_COLORS[i % 3],
                      font=("Segoe UI", 9, "bold")).pack(side="left")
            ttk.Label(frm, textvariable=self.readout[k], width=12,
                      font=("Consolas", 11)).pack(side="left", padx=4)

    def _build_conf_tab(self):
        f = self.tab_conf
        wrap = ttk.Frame(f, padding=10)
        wrap.pack(fill="both", expand=True)

        box1 = ttk.LabelFrame(wrap, text=" IMU / 采样 ", padding=10)
        box1.grid(row=0, column=0, sticky="nsew", padx=(0, 10), pady=(0, 8))
        self.cb_chip = ttk.Combobox(box1, width=20, state="readonly",
                                    values=("LSM6DSO (0x6C)", "LSM6DS3 (0x69)",
                                            "LSM6DSV (0x70)"))
        self.cb_odr = ttk.Combobox(box1, width=10, state="readonly",
                                   values=(104, 208, 416, 833, 1666, 3332, 6664))
        self.cb_afs = ttk.Combobox(box1, width=10, state="readonly",
                                   values=(2, 4, 8, 16))
        self.cb_gfs = ttk.Combobox(box1, width=10, state="readonly",
                                   values=(250, 500, 1000, 2000))
        self.sp_clk = ttk.Spinbox(box1, from_=1, to=10, width=10)
        self.sp_int1 = ttk.Spinbox(box1, from_=-1, to=48, width=10)
        rows = [("芯片型号", self.cb_chip), ("采样率 ODR (Hz)", self.cb_odr),
                ("加速度量程 (g)", self.cb_afs), ("陀螺量程 (°/s)", self.cb_gfs),
                ("SPI 时钟 (MHz)", self.sp_clk), ("INT1 (DRDY) GPIO", self.sp_int1)]
        for r, (lab, w) in enumerate(rows):
            ttk.Label(box1, text=lab).grid(row=r, column=0, sticky="w", pady=3)
            w.grid(row=r, column=1, sticky="w", padx=8, pady=3)

        box2 = ttk.LabelFrame(wrap, text=" Wi-Fi / UDP 实时传输 ", padding=10)
        box2.grid(row=0, column=1, sticky="nsew", pady=(0, 8))
        self.var_wifi = tk.BooleanVar(value=True)
        self.sp_ssid = ttk.Entry(box2, width=26)
        self.sp_pw = ttk.Entry(box2, width=26, show="*")
        self.sp_ip = ttk.Entry(box2, width=26)
        self.sp_tport = ttk.Spinbox(box2, from_=1, to=65535, width=12)
        self.sp_batch = ttk.Spinbox(box2, from_=1, to=40, width=12)
        ttk.Checkbutton(box2, text="启用 Wi-Fi UDP 推流", variable=self.var_wifi).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))
        for r, (lab, w) in enumerate([
                ("SSID", self.sp_ssid), ("密码", self.sp_pw),
                ("目标主机 IP", self.sp_ip), ("目标端口", self.sp_tport),
                ("每包帧数", self.sp_batch)], start=1):
            ttk.Label(box2, text=lab).grid(row=r, column=0, sticky="w", pady=3)
            w.grid(row=r, column=1, sticky="w", padx=8, pady=3)
        ttk.Button(box2, text="用本机 IP", width=9,
                   command=self._fill_local_ip).grid(row=3, column=2,
                                                     sticky="w", padx=(0, 4))
        self.lbl_local_ip = ttk.Label(box2, text="", foreground="#666")
        self.lbl_local_ip.grid(row=6, column=0, columnspan=3, sticky="w",
                               pady=(4, 0))

        box3 = ttk.LabelFrame(wrap, text=" USB 与本地存储 ", padding=10)
        box3.grid(row=1, column=0, sticky="nsew", padx=(0, 10))
        self.var_usb = tk.BooleanVar(value=False)
        self.sp_mount = ttk.Entry(box3, width=20)
        self.sp_flush = ttk.Spinbox(box3, from_=512, to=16384, increment=512,
                                    width=12)
        ttk.Checkbutton(box3, text="上电默认开 USB 数据流", variable=self.var_usb).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))
        for r, (lab, w) in enumerate([("挂载点", self.sp_mount),
                                      ("刷盘阈值 (B)", self.sp_flush)], start=1):
            ttk.Label(box3, text=lab).grid(row=r, column=0, sticky="w", pady=3)
            w.grid(row=r, column=1, sticky="w", padx=8, pady=3)

        box4 = ttk.LabelFrame(wrap, text=" 写入 sdkconfig ", padding=10)
        box4.grid(row=1, column=1, sticky="nsew")
        ttk.Label(box4, text="采样率、端口都是编译期配置：\n"
                             "写入后需「构建 + 烧写」才生效。\n"
                             "写入前会自动备份 sdkconfig。",
                  foreground="#444", justify="left").pack(anchor="w")
        rowb = ttk.Frame(box4)
        rowb.pack(anchor="w", pady=8)
        ttk.Button(rowb, text="读取当前配置",
                   command=self._load_config).pack(side="left", padx=(0, 6))
        ttk.Button(rowb, text="写入 sdkconfig",
                   command=self._apply_config).pack(side="left")

        box5 = ttk.LabelFrame(wrap, text=" 构建 / 烧写（调用 WSL 里的 ESP-IDF） ",
                             padding=10)
        box5.grid(row=2, column=0, columnspan=2, sticky="nsew")
        self.wsl_port = tk.StringVar(value="/dev/ttyACM0")
        r1 = ttk.Frame(box5)
        r1.pack(fill="x")
        ttk.Label(r1, text="烧写串口").pack(side="left")
        ttk.Entry(r1, textvariable=self.wsl_port, width=18).pack(side="left", padx=6)
        self.btn_build = ttk.Button(r1, text="构建", command=lambda: self._idf("build"))
        self.btn_build.pack(side="left", padx=4)
        self.btn_flash = ttk.Button(r1, text="烧写",
                                    command=lambda: self._idf("flash"))
        self.btn_flash.pack(side="left", padx=4)
        self.btn_bf = ttk.Button(r1, text="构建 + 烧写",
                                 command=lambda: self._idf("build_flash"))
        self.btn_bf.pack(side="left", padx=4)
        ttk.Button(r1, text="清空日志",
                   command=lambda: self.log_txt.delete("1.0", "end")).pack(
            side="left", padx=8)

        self.log_txt = tk.Text(box5, height=11, bg="#111417", fg="#d6deeb",
                               insertbackground="#d6deeb", font=("Consolas", 9),
                               wrap="none")
        self.log_txt.pack(fill="both", expand=True, pady=(8, 0))
        wrap.columnconfigure(0, weight=1)
        wrap.columnconfigure(1, weight=1)
        wrap.rowconfigure(2, weight=1)

    def _build_console_tab(self):
        f = self.tab_cons
        top = ttk.Frame(f, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="串口").pack(side="left")
        _ports = list_serial_ports()
        self.cons_port = ttk.Combobox(top, width=10, values=_ports)
        if _ports:
            self.cons_port.set(_ports[0])
        self.cons_port.pack(side="left", padx=6)
        ttk.Button(top, text="刷新", width=5, command=self._refresh_ports).pack(side="left")
        ttk.Button(top, text="连接", command=self._console_connect).pack(
            side="left", padx=6)
        ttk.Button(top, text="断开", command=self._console_disconnect).pack(side="left")
        ttk.Label(top, text="（Wi-Fi UDP 没有回传通道，控制台只能用串口）",
                  foreground="#666").pack(side="left", padx=12)

        out = ttk.Frame(f, padding=(10, 0))
        out.pack(fill="both", expand=True)
        self.cons_txt = tk.Text(out, bg="#0f1216", fg="#c8d3e0", height=18,
                                font=("Consolas", 9), wrap="word")
        self.cons_txt.pack(fill="both", expand=True)
        self.cons_txt.configure(state="disabled")

        row = ttk.Frame(f, padding=10)
        row.pack(fill="x")
        self.cmd_var = tk.StringVar()
        e = ttk.Entry(row, textvariable=self.cmd_var)
        e.pack(side="left", fill="x", expand=True)
        e.bind("<Return>", lambda _e: self._send_cmd())
        ttk.Button(row, text="发送", command=self._send_cmd).pack(side="left", padx=6)

        quick = ttk.Frame(f, padding=(10, 0, 10, 10))
        quick.pack(fill="x")
        for txt in ("status", "stream usb on", "stream usb off",
                    "stream wifi on", "stream wifi off", "start rec.bin",
                    "stop", "ls", "help"):
            ttk.Button(quick, text=txt, width=max(8, len(txt) + 2),
                       command=lambda t=txt: self._send_cmd(t)).pack(
                side="left", padx=2)

    # -------------------------------------------------------- 数据流 --

    def _sink(self, frames):
        """采集线程 → 缓冲（加锁）。"""
        if not self.collecting:
            return
        asc = ACCEL_LSB_MG.get(self.accel_fs.get(), 0.244) / 1000.0
        gsc = GYRO_LSB_MDPS.get(self.gyro_fs.get(), 70.0) / 1000.0
        with self.lock:
            for seq, ts, acc, gyr, _flags in frames:
                t = ts / 1e6
                if self._t0 is None:
                    self._t0 = t
                t -= self._t0
                if t < self._t_last - 0.5:      # 设备重启，时间戳归零
                    self._t0 = ts / 1e6
                    t = 0.0
                self._t_last = t
                self.t_buf.append(t)
                for i, k in enumerate(("ax", "ay", "az")):
                    self.v_buf[k].append(acc[i] * asc)
                for i, k in enumerate(("gx", "gy", "gz")):
                    self.v_buf[k].append(gyr[i] * gsc)
                if self._last_seq is not None:
                    d = (seq - self._last_seq - 1) & 0xFFFF
                    if 0 < d < 2000:
                        self.drops += d
                self._last_seq = seq
                self.total += 1
                if self.recording and self._csv_w is not None:
                    self._csv_w.writerow(
                        [seq, ts,
                         acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2],
                         round(acc[0] * asc, 5), round(acc[1] * asc, 5),
                         round(acc[2] * asc, 5), round(gyr[0] * gsc, 4),
                         round(gyr[1] * gsc, 4), round(gyr[2] * gsc, 4)])

    def _tick(self):
        if self.collecting:
            self._redraw()
            self._update_stats()
        if self.source is not None and self.source.error:
            err = self.source.error
            self.source.error = None
            self._stop()
            messagebox.showerror("采集出错", err)
        self._drain_console()
        self.after(self.REDRAW_MS, self._tick)

    def _redraw(self):
        with self.lock:
            if not self.t_buf:
                return
            t = np.fromiter(self.t_buf, float, len(self.t_buf))
            data = {k: np.fromiter(self.v_buf[k], float, len(self.v_buf[k]))
                    for k in CH_KEYS}
            last = {k: (self.v_buf[k][-1] if self.v_buf[k] else 0.0)
                    for k in CH_KEYS}
        try:
            win = max(1.0, float(self.window_s.get()))
        except ValueError:
            win = 5.0
        mask = t >= (t[-1] - win)
        tt = t[mask]
        if tt.size > self.MAX_PLOT:
            step = int(np.ceil(tt.size / self.MAX_PLOT))
            tt = tt[::step]
            sl = slice(None, None, step)
        else:
            sl = slice(None)
        for k in CH_KEYS:
            self.lines[k].set_data(tt, data[k][mask][sl])
        afs = float(self.accel_fs.get() or 8)
        gfs = float(self.gyro_fs.get() or 2000)
        self.ax_a.set_xlim(float(tt[0]), float(max(tt[-1], tt[0] + 1e-3)))
        self.ax_a.set_ylim(-afs * 1.05, afs * 1.05)
        self.ax_g.set_ylim(-gfs * 1.05, gfs * 1.05)
        self.canvas.draw_idle()

        for k in CH_KEYS:
            unit = "g" if k[0] == "a" else "°/s"
            self.readout[k].set("%+.3f %s" % (last[k], unit))

    def _update_stats(self):
        now = time.time()
        dt = now - self._last_rate_t
        if dt >= 1.0:
            self.rate_hz = (self.total - self._last_rate_n) / dt
            self._last_rate_t, self._last_rate_n = now, self.total
        self.stat_run.set("帧率 %.1f Hz（设定 ODR %d Hz）"
                          % (self.rate_hz, self.odr.get()))
        self.stat_pkt.set("累计 %d 帧 · 丢帧 %d" % (self.total, self.drops))
        self.stat_err.set("CRC 错 %d%s" % (self.bad_crc,
                                           " · 正在存 CSV" if self.recording else ""))

    # -------------------------------------------------------- 采集控制 --

    def _sync_source_widgets(self):
        """通道切换时替换传输参数控件（UDP 端口 / 串口设备）。"""
        for w in (self.udp_box, self.ser_box):
            w.pack_forget()
        if self.transport.get() == "Wi-Fi UDP":
            self.udp_box.pack(side="left", before=self.tail)
        elif self.transport.get() == "USB 串口":
            vals = list_serial_ports()
            if vals:
                self.cb_dev["values"] = vals
                if not self.serial_port.get():
                    self.serial_port.set(vals[0])
            self.ser_box.pack(side="left", before=self.tail)

    def _refresh_ports(self):
        ports = list_serial_ports()
        self.cb_dev["values"] = ports
        self.cons_port["values"] = ports
        if ports and not self.serial_port.get():
            self.serial_port.set(ports[0])
        self.status_msg.set("串口：%s" % (", ".join(ports) if ports else "未发现"))

    def _start(self):
        mode = self.transport.get()
        self._clear()
        self.collecting = True
        self._last_rate_t = time.time()
        self._last_rate_n = 0
        try:
            if mode == "Wi-Fi UDP":
                self.source = UdpSource(self.udp_port.get(), self._sink)
            elif mode == "USB 串口":
                port = self.serial_port.get().strip()
                if not port:
                    raise RuntimeError("请先选择串口")
                self._ensure_serial(port, self.baud.get())
                if self.serial_worker is None or not self.serial_worker.is_alive():
                    self.serial_worker = SerialSource(self.serial_link, self._sink,
                                                      self._console_in)
                    self.serial_worker.start()
                self.source = None
            else:
                self.source = DemoSource(self.odr.get(), self._sink)
            if self.source is not None:
                self.source.start()
        except Exception as e:                          # noqa: BLE001
            self.collecting = False
            messagebox.showerror("无法开始采集", str(e))
            return
        self.btn_start.configure(state="disabled")
        self.btn_stop.configure(state="normal")
        self.status_msg.set("正在采集 · %s" % mode)

    def _stop(self):
        self.collecting = False
        if self.source is not None:
            self.source.stop()
            self.source = None
        self.btn_start.configure(state="normal")
        self.btn_stop.configure(state="disabled")
        self.status_msg.set("已停止")

    def _clear(self):
        with self.lock:
            self.t_buf.clear()
            for k in CH_KEYS:
                self.v_buf[k].clear()
            self._t0 = None
            self._t_last = 0.0
            self._last_seq = None
            self.total = 0
            self.drops = 0
            self.bad_crc = 0
        for k in CH_KEYS:
            self.lines[k].set_data([], [])
            self.readout[k].set("--")
        self.canvas.draw_idle()

    def _toggle_record(self):
        if self.recording:
            self.recording = False
            with self.lock:
                if self._csv_fh:
                    try:
                        self._csv_fh.close()
                    except Exception:                   # noqa: BLE001
                        pass
                self._csv_fh = None
                self._csv_w = None
            self.btn_rec.configure(text="存 CSV…")
            self.status_msg.set("已保存 CSV")
            return
        path = filedialog.asksaveasfilename(
            title="保存采集数据", defaultextension=".csv",
            filetypes=[("CSV", "*.csv")],
            initialfile="imu_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
        if not path:
            return
        with self.lock:
            self._csv_fh = open(path, "w", newline="", encoding="utf-8")
            self._csv_w = csv.writer(self._csv_fh)
            self._csv_w.writerow(["seq", "ts_us",
                                  "ax_raw", "ay_raw", "az_raw",
                                  "gx_raw", "gy_raw", "gz_raw",
                                  "ax_g", "ay_g", "az_g",
                                  "gx_dps", "gy_dps", "gz_dps"])
        self.recording = True
        self.btn_rec.configure(text="停止保存")
        self.status_msg.set("正在写入 %s" % os.path.basename(path))

    # -------------------------------------------------------- 串口 --

    def _ensure_serial(self, port, baud):
        if self.serial_link is not None:
            return self.serial_link
        self.serial_link = open_serial(port, baud)
        return self.serial_link

    def _console_in(self, text):
        self.console_q.put(text)

    def _console_connect(self):
        port = self.cons_port.get().strip() or self.serial_port.get().strip()
        if not port:
            messagebox.showinfo("串口", "请先选择串口（可点「刷新」）")
            return
        try:
            self._ensure_serial(port, self.baud.get())
        except Exception as e:                          # noqa: BLE001
            messagebox.showerror("串口打开失败", str(e))
            return
        if self.serial_worker is None or not self.serial_worker.is_alive():
            self.serial_worker = SerialSource(self.serial_link, self._sink,
                                              self._console_in)
            self.serial_worker.start()
        self._console_append("[已连接 %s]\n" % port)

    def _console_disconnect(self):
        if self.serial_worker is not None:
            self.serial_worker.stop()
            self.serial_worker = None
        if self.serial_link is not None:
            try:
                self.serial_link.close()
            except Exception:                           # noqa: BLE001
                pass
            self.serial_link = None
        self._console_append("[已断开]\n")

    def _send_cmd(self, text=None):
        cmd = text if isinstance(text, str) else self.cmd_var.get()
        if not cmd.strip():
            return
        if self.serial_link is None:
            self._console_connect()
            if self.serial_link is None:
                return
        try:
            self.serial_link.write(cmd.strip() + "\r\n")
            self._console_append("> %s\n" % cmd.strip())
        except Exception as e:                          # noqa: BLE001
            self._console_append("[发送失败] %s\n" % e)
        if not isinstance(text, str):
            self.cmd_var.set("")

    def _console_append(self, s):
        self.cons_txt.configure(state="normal")
        self.cons_txt.insert("end", s)
        self.cons_txt.see("end")
        self.cons_txt.configure(state="disabled")

    def _drain_console(self):
        n = 0
        while n < 40:
            try:
                s = self.console_q.get_nowait()
            except queue.Empty:
                break
            self._console_append(s)
            n += 1

    # -------------------------------------------------------- 配置 --

    def _project_dir(self):
        return self.project.get().strip().rstrip("\\/")

    def _sdk_path(self):
        return os.path.join(self._project_dir(), "sdkconfig")

    def _open_project(self):
        p = self._project_dir()
        try:
            if os.name == "nt":
                os.startfile(p)                         # noqa: S606
            else:
                subprocess.Popen(["xdg-open", p])
        except Exception as e:                          # noqa: BLE001
            messagebox.showerror("打开目录", str(e))

    def _load_config(self, silent=False):
        path = self._sdk_path()
        if not os.path.isfile(path):
            if not silent:
                messagebox.showwarning("配置", "找不到 sdkconfig：\n%s" % path)
            self.status_msg.set("未找到 sdkconfig")
            return
        cfg = SdkConfig(path)
        chip = ("LSM6DS3 (0x69)" if cfg.get_bool("IMU_CHIP_LSM6DS3") else
                "LSM6DSV (0x70)" if cfg.get_bool("IMU_CHIP_LSM6DSV") else
                "LSM6DSO (0x6C)")
        self.cb_chip.set(chip)
        odr = cfg.get_int("IMU_ODR_HZ", 416)
        self.odr.set(odr)
        self.cb_odr.set(str(odr))
        afs = cfg.get_int("IMU_ACCEL_FS_G", 8)
        self.accel_fs.set(afs if afs in ACCEL_LSB_MG else 8)
        self.cb_afs.set(str(self.accel_fs.get()))
        gfs = cfg.get_int("IMU_GYRO_FS_DPS", 2000)
        self.gyro_fs.set(gfs if gfs in GYRO_LSB_MDPS else 2000)
        self.cb_gfs.set(str(self.gyro_fs.get()))
        self.sp_clk.delete(0, "end")
        self.sp_clk.insert(0, str(cfg.get_int("IMU_SPI_CLOCK_MHZ", 10)))
        self.sp_int1.delete(0, "end")
        self.sp_int1.insert(0, str(cfg.get_int("IMU_INT1_GPIO", 14)))

        self.var_wifi.set(cfg.get_bool("IMU_WIFI_ENABLE"))
        self.sp_ssid.delete(0, "end")
        self.sp_ssid.insert(0, cfg.get("IMU_WIFI_SSID") or "")
        self.sp_pw.delete(0, "end")
        self.sp_pw.insert(0, cfg.get("IMU_WIFI_PASSWORD") or "")
        self.sp_ip.delete(0, "end")
        self.sp_ip.insert(0, cfg.get("IMU_UDP_TARGET_IP") or "")
        port = cfg.get_int("IMU_UDP_TARGET_PORT", 5005)
        self.sp_tport.delete(0, "end")
        self.sp_tport.insert(0, str(port))
        self.sp_batch.delete(0, "end")
        self.sp_batch.insert(0, str(cfg.get_int("IMU_UDP_BATCH_FRAMES", 20)))

        self.var_usb.set(cfg.get_bool("IMU_USB_STREAM_DEFAULT_ON"))
        self.sp_mount.delete(0, "end")
        self.sp_mount.insert(0, cfg.get("IMU_STORAGE_MOUNT_POINT") or "/storage")
        self.sp_flush.delete(0, "end")
        self.sp_flush.insert(0, str(cfg.get_int("IMU_STORAGE_FLUSH_BYTES", 4096)))

        # 实时页同步：UDP 端口、目标提示
        self.udp_port.set(str(port))
        self._update_ip_hint()
        self.status_msg.set("已读取配置 · ODR %d Hz" % odr)

    def _fill_local_ip(self):
        ips = local_ipv4()
        if not ips:
            messagebox.showinfo("本机 IP", "没取到本机 IPv4，请手动填写")
            return
        self.sp_ip.delete(0, "end")
        self.sp_ip.insert(0, ips[0])
        self._update_ip_hint()

    def _update_ip_hint(self):
        ips = local_ipv4()
        try:
            self.lbl_local_ip.configure(
                text="本机 IP：%s　（设备的「目标主机 IP」要填这里）"
                     % ("、".join(ips) if ips else "未取到"))
        except Exception:                               # noqa: BLE001
            pass
        self.target_ip.set("设备 → %s:%s　本机 %s"
                           % (self.sp_ip.get().strip() or "?",
                              self.sp_tport.get(), ips[0] if ips else "?"))

    def _apply_config(self):
        path = self._sdk_path()
        if not os.path.isfile(path):
            messagebox.showwarning("配置", "找不到 sdkconfig：\n%s" % path)
            return
        try:
            odr = int(self.cb_odr.get())
            afs = int(self.cb_afs.get())
            gfs = int(self.cb_gfs.get())
            clk = int(self.sp_clk.get())
            int1 = int(self.sp_int1.get())
            tport = int(self.sp_tport.get())
            batch = int(self.sp_batch.get())
            flush = int(self.sp_flush.get())
        except ValueError:
            messagebox.showerror("配置", "有数值项不是整数，请检查")
            return
        if odr not in (104, 208, 416, 833, 1666, 3332, 6664):
            messagebox.showerror("配置", "ODR 只支持 104 / 208 / 416 / 833 / 1666 / 3332 / 6664")
            return
        if not (1 <= tport <= 65535 and 1 <= batch <= 40 and 1 <= clk <= 10
                and -1 <= int1 <= 48 and 512 <= flush <= 16384):
            messagebox.showerror("配置", "端口 / 每包帧数 / SPI 时钟 / GPIO 超出范围")
            return

        chip = self.cb_chip.get()
        kv = {
            "IMU_ODR_HZ": odr,
            "IMU_ACCEL_FS_G": afs,
            "IMU_GYRO_FS_DPS": gfs,
            "IMU_SPI_CLOCK_MHZ": clk,
            "IMU_INT1_GPIO": int1,
            "IMU_WIFI_ENABLE": "y" if self.var_wifi.get() else None,
            "IMU_WIFI_SSID": '"%s"' % self.sp_ssid.get(),
            "IMU_WIFI_PASSWORD": '"%s"' % self.sp_pw.get(),
            "IMU_UDP_TARGET_IP": '"%s"' % self.sp_ip.get().strip(),
            "IMU_UDP_TARGET_PORT": tport,
            "IMU_UDP_BATCH_FRAMES": batch,
            "IMU_USB_STREAM_DEFAULT_ON": "y" if self.var_usb.get() else None,
            "IMU_STORAGE_MOUNT_POINT": '"%s"' % (self.sp_mount.get() or "/storage"),
            "IMU_STORAGE_FLUSH_BYTES": flush,
            "IMU_CHIP_LSM6DSO": "y" if chip.startswith("LSM6DSO") else None,
            "IMU_CHIP_LSM6DS3": "y" if chip.startswith("LSM6DS3") else None,
            "IMU_CHIP_LSM6DSV": "y" if chip.startswith("LSM6DSV") else None,
        }
        cfg = SdkConfig(path)
        cfg.set_many(kv)
        try:
            bak = cfg.save()
        except Exception as e:                          # noqa: BLE001
            messagebox.showerror("写入失败", str(e))
            return
        self.udp_port.set(str(tport))
        self.accel_fs.set(afs)
        self.gyro_fs.set(gfs)
        self.odr.set(odr)
        self._update_ip_hint()
        self._log("[配置] 已写入 sdkconfig（备份：%s）" %
                  (os.path.basename(bak) if bak else "无"))
        self._log("[配置] ODR=%d Hz  accel=±%dg  gyro=±%d°/s  UDP %s:%d  每包 %d 帧"
                  % (odr, afs, gfs, self.sp_ip.get().strip(), tport, batch))
        self.status_msg.set("配置已写入 · 需构建+烧写生效")
        messagebox.showinfo("配置已写入",
                            "已更新 sdkconfig。\n\n采样率与端口是编译期配置，"
                            "需点「构建 + 烧写」后才会生效。")

    # -------------------------------------------------------- 构建 --

    def _log(self, s):
        self.log_txt.insert("end", s.rstrip() + "\n")
        self.log_txt.see("end")

    def _idf(self, action):
        proj = to_posix_path(self._project_dir())
        if os.name == "nt":
            base = ["wsl.exe", "-d", "Ubuntu", "-e", "bash", "-lc"]
        else:
            base = ["bash", "-lc"]
        # 激活 ESP-IDF：优先 EIM 生成的 activate_idf_*.sh，再退回标准 export.sh
        export = (
            'for f in ~/.espressif/tools/activate_idf_*.sh; do '
            '[ -f "$f" ] && . "$f" >/dev/null 2>&1 && command -v idf.py >/dev/null && break; done; '
            'if ! command -v idf.py >/dev/null 2>&1; then '
            'for f in ~/.espressif/*/esp-idf/export.sh ~/esp/esp-idf/export.sh; do '
            '[ -f "$f" ] && . "$f" >/dev/null 2>&1 && command -v idf.py >/dev/null && break; '
            'done; fi')
        steps = {
            "build": "idf.py build",
            "flash": "idf.py -p %s flash" % self.wsl_port.get().strip(),
            "build_flash": "idf.py -p %s flash" % self.wsl_port.get().strip(),
        }[action]
        script = "%s; cd %s && %s" % (export, proj, steps)
        self._log("\n$ %s" % steps)
        for b in (self.btn_build, self.btn_flash, self.btn_bf):
            b.configure(state="disabled")
        threading.Thread(target=self._run_idf, args=(base, script), daemon=True).start()

    def _run_idf(self, base, script):
        try:
            proc = subprocess.Popen(base + [script], stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True,
                                    encoding="utf-8", errors="replace", bufsize=1)
            for line in proc.stdout:
                self.log_txt.after(0, lambda l=line: self._log(l))
            code = proc.wait()
            self.log_txt.after(0, lambda: self._log(
                "\n[eim] 结束，退出码 %d" % code))
        except Exception as e:                          # noqa: BLE001
            self.log_txt.after(0, lambda: self._log("[eim] 启动失败：%s" % e))
        finally:
            for b in (self.btn_build, self.btn_flash, self.btn_bf):
                self.log_txt.after(0, lambda x=b: x.configure(state="normal"))

    # -------------------------------------------------------- 收尾 --

    def _on_close(self):
        try:
            self._stop()
            self._console_disconnect()
            with self.lock:
                if self._csv_fh:
                    self._csv_fh.close()
        except Exception:                               # noqa: BLE001
            pass
        self.destroy()


def main():
    if os.name == "nt":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:                               # noqa: BLE001
            pass
    app = ImuStudio()
    app.mainloop()


if __name__ == "__main__":
    main()
