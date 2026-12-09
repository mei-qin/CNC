#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/verify_hw_sim.py — 手轮模拟 (HWSIM, RPC 0x0095-0x0099) 端到端验证

被测对象: 主程序加载后以"手轮跟随"方式运行 — 转动手轮 (SMC_MpgInject → wheel_counts)
机器沿程序路径走, 顺时针前进、逆时针原路倒退, 可停在段中间; 轴真动但 M 段不入队。
参考实现: LinuxCNC 2.9 reverse_run (虚拟时间倒走 + 历史环回退)。

场景:
  1. detent_floor      每格行程精确 (10 格 x0.1 = +1.0mm), 原路退回; 会话起点即倒退地面
                       (事件 0x0072 去抖), 返回地面再报一次; 开始/结束事件
  2. retrace_xy        折线 + 多轴: 前进/倒退所有采样点都落在程序路径上, 速度 <= 程序 F
  3. reverse_midrun    段中途反向: 速度过零、位置连续、回到起点
  4. speed_cap         最高速度可配 (5mm/s), 实际峰值不超过
  5. micro_segments    1000 个 0.01mm 微段: 自动前进/后退, 历史环计数
  6. m_codes_off       含 M3/M4/M5/M6/M7/M8/M9 的程序: 不等 M、输出全 0 (CSV)
  7. park_backup_stop  到 M30 停在终点, 可倒退, 关闭后正常收尾, 可重新启动
  8. stop_midrun       运行中关闭 = 程序 Stop: 不换向、不前冲, 可再次开始
  9. m0_ignored        M0 不暂停
  10. feedhold         进给保持期间格数被吞, 恢复后不补走
  11. guards           普通运行中开始被拒; 会话中 Run/Jog/Home/模式位写入被拒
  12. lease            自动前进 500ms 租约到期自停
  13. alarm            会话中轴故障: 运动冻结, 复位后不自行恢复
  14. full_queue_stop  程序段数 > 队列深度且手轮不动时, 关闭模拟必须能退出

贯穿判据: 所有场景事件窗口内禁止出现 0x0062 越程 trip。

sim 动力学 (kernel_init): X/Y max_speed=50mm/s max_acc=200mm/s^2;
  a_eff = 规划 acc × mpg_accel_frac(0.5) = 100mm/s^2, F600 = 10mm/s。

用法 (必须在 WSL2 内执行, 与其它 verify_*.py 串行):
    cd /mnt/d/code/CNC && python3 scripts/verify_hw_sim.py [场景号...]
"""
import glob
import json
import os
import socket
import struct
import subprocess
import sys
import time

HOST = "127.0.0.1"
PORT = 9527
PUSH_PORT = 9528
BIN = "/mnt/d/code/CNC/rpc_server"
PROJECT = "/mnt/d/code/CNC"
NC_DIR = PROJECT + "/tests/gcode"
CSV_GLOB = PROJECT + "/cnc_trace_log_*.csv"
EVT_GLOB = PROJECT + "/event_logs/event_log_*.bin"
OUT_DIR = PROJECT + "/tests/output/hwsim"
# 服务端日志放 gitignored 输出区: WSL2 空闲重启会清空 /tmp
LOG = OUT_DIR + "/rpc_server.log"

os.makedirs(OUT_DIR, exist_ok=True)
# 程序根目录: server 的 LoadProgram 需要对它可写 (临时 NC 也放这里)
os.environ.setdefault("SMC_PROGRAM_DIR", OUT_DIR + "/progdir")
PROG_DIR = os.environ["SMC_PROGRAM_DIR"]
os.makedirs(PROG_DIR, exist_ok=True)

# ---------------- RPC cmd ----------------
CMD_CLOSE               = 0x0002
CMD_CONFIG_SOFT_LIMIT   = 0x0011
CMD_INJECT_AXIS_FAULT   = 0x0018
CMD_CLEAR_ALARM         = 0x002F
CMD_LOAD_PROGRAM        = 0x002C
CMD_RUN_LOADED_PROGRAM  = 0x002D
CMD_SET_OVERRIDE        = 0x0034
CMD_GET_OVERRIDE        = 0x0035
CMD_PAUSE_PROCESSING    = 0x0041
CMD_RESUME_PROCESSING   = 0x0042
CMD_HOMING_TRIGGER      = 0x005D
CMD_JOG_START           = 0x0060
CMD_JOG_STOP            = 0x0061
CMD_MPG_INJECT          = 0x008F
CMD_MPG_CONFIG          = 0x0090
CMD_HWV_START           = 0x0095
CMD_HWV_STOP            = 0x0096
CMD_HWV_RUN             = 0x0097
CMD_HWV_CONFIG          = 0x0098
CMD_HWV_STATUS          = 0x0099

# ---------------- snapshot v7 布局 ----------------
SNAP_MAGIC   = 0x534E4150
ACK_MAGIC    = 0x534E414B
CMD_SUBSCRIBE = 0x002A
OFF_MACHINE_POS = 92

# ---------------- 状态 / 事件码 ----------------
ST_OFF, ST_WAIT, ST_FWD, ST_REV, ST_ENDING = 0, 1, 2, 3, 4
FLAG_AT_END, FLAG_TRUNC, FLAG_CAPPED = 0x01, 0x02, 0x04
EVT_START   = 0x0070
EVT_END     = 0x0071
EVT_FLOOR   = 0x0072
EVT_TRUNC   = 0x0073
EVT_STUCK   = 0x0074
EVT_OVERTRAVEL = 0x0062

TOL = 1e-6
CTX = {"marker": 0}


# ================= 基础 RPC =================
def recvn(s, n):
    buf = b""
    while len(buf) < n:
        c = s.recv(n - len(buf))
        if not c:
            raise ConnectionError("socket closed")
        buf += c
    return buf


def rpc(cmd, payload=b"", timeout=10.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    s.connect((HOST, PORT))
    s.sendall(struct.pack("<HH", cmd, len(payload)) + payload)
    hdr = recvn(s, 8)
    err, dl = struct.unpack("<iI", hdr)
    resp = recvn(s, dl) if dl > 0 else b""
    s.close()
    return err, resp


def rpc_int(cmd, payload=b""):
    try:
        err, resp = rpc(cmd, payload)
    except Exception:
        return -999, None
    if err != 0:
        return err, None
    if len(resp) < 4:
        return -998, None
    return 0, struct.unpack("<i", resp[:4])[0]


def mpg_inject(axis, delta, scale, enable=1):
    """虚拟手轮格数 (delta 可为负 = 逆时针)。会话中喂给沿程序路径的手轮模拟。"""
    payload = struct.pack("<2B2xid", ord(axis), enable, delta, scale)
    return rpc_int(CMD_MPG_INJECT, payload)


def mpg_config(vel_mode, frac, enable):
    payload = struct.pack("<2B2xd", vel_mode, enable, frac)
    return rpc_int(CMD_MPG_CONFIG, payload)


def config_soft_limit(axis, enable, neg, pos):
    payload = struct.pack("<cidd", axis.encode("ascii")[0:1], enable, neg, pos)
    return rpc_int(CMD_CONFIG_SOFT_LIMIT, payload)


def load_program(nc_path):
    payload = nc_path.encode("utf-8")[:255].ljust(256, b"\0")
    return rpc_int(CMD_LOAD_PROGRAM, payload)


def run_loaded():
    return rpc_int(CMD_RUN_LOADED_PROGRAM)


def jog_start(axis, direction, speed):
    payload = struct.pack("<c3sid", axis.encode("ascii")[0:1], b"\x00\x00\x00",
                          direction, speed)
    return rpc_int(CMD_JOG_START, payload)


def jog_stop(axis=None):
    z1 = axis.encode("ascii")[0:1] if axis else b"*"
    return rpc_int(CMD_JOG_STOP, z1 + b"\x00\x00\x00")


def homing_trigger(axis=""):
    z1 = axis.encode("ascii")[0:1] if axis else b"\0"
    return rpc_int(CMD_HOMING_TRIGGER, z1 + b"\x00\x00\x00")


def inject_fault(axis, sub=0):
    return rpc_int(CMD_INJECT_AXIS_FAULT, struct.pack("<cB", axis.encode("ascii")[0:1], sub))


def clear_alarm():
    return rpc_int(CMD_CLEAR_ALARM)


def pause_processing():
    return rpc_int(CMD_PAUSE_PROCESSING)


def resume_processing():
    return rpc_int(CMD_RESUME_PROCESSING)


def set_override(feed=-1, rapid=-1, spindle=-1, mask=0, value=0):
    """返回 ret_code (传输失败 -999)。mask=0 只改倍率。"""
    try:
        err, resp = rpc(CMD_SET_OVERRIDE, struct.pack("<iiiHH", feed, rapid, spindle,
                                                       mask, value))
    except Exception:
        return -999
    if err != 0 or len(resp) < 4:
        return err if err else -998
    return struct.unpack("<i", resp[:4])[0]


def get_override_mode():
    """SMC_GET_OVERRIDE (0x0035): feed/rapid/spindle 各 4B, mode_flags 在偏移 12。"""
    try:
        err, resp = rpc(CMD_GET_OVERRIDE)
    except Exception:
        return None
    if err != 0 or len(resp) < 14:
        return None
    return struct.unpack("<H", resp[12:14])[0]


# ================= 手轮模拟专用 RPC =================
def hwv_start():
    return rpc_int(CMD_HWV_START)


def hwv_stop():
    return rpc_int(CMD_HWV_STOP)


def hwv_run(direction, speed):
    return rpc_int(CMD_HWV_RUN, struct.pack("<id", direction, speed))


def hwv_config(max_speed):
    return rpc_int(CMD_HWV_CONFIG, struct.pack("<d", max_speed))


def hwv_status():
    """返回 dict 或 None。布局 = SmcHwVerifyStatusRes pack(1) 68B。"""
    try:
        err, resp = rpc(CMD_HWV_STATUS)
    except Exception:
        return None
    if err != 0 or len(resp) < 68:
        return None
    (ret, active, state, parked, _p, flags, direction, detents, hist, _p2,
     path_pos, target, speed, max_speed, seg_id) = struct.unpack("<iBBBBIiiii4dQ", resp[:68])
    return {"ret": ret, "active": active, "state": state, "parked": parked,
            "flags": flags, "direction": direction, "detents": detents,
            "hist_count": hist, "path_pos": path_pos, "target": target,
            "speed": speed, "max_speed": max_speed, "seg_id": seg_id}


# ================= 9528 push 客户端 =================
class SnapSub:
    def __init__(self, freq=50):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(5.0)
        self.sock.connect((HOST, PUSH_PORT))
        self.sock.sendall(struct.pack("<HH", CMD_SUBSCRIBE, 4) + struct.pack("<i", freq))
        hdr = recvn(self.sock, 16)
        magic, ver, plen, _crc = struct.unpack("<IIII", hdr)
        assert magic == ACK_MAGIC, f"push ack magic={magic:#x}"
        self.last = None

    def drain(self):
        while True:
            try:
                self.sock.settimeout(0.02)
                hdr = recvn(self.sock, 16)
            except Exception:
                self.sock.settimeout(2.0)
                break
            magic, ver, plen, _crc = struct.unpack("<IIII", hdr)
            self.sock.settimeout(2.0)
            payload = recvn(self.sock, plen) if plen else b""
            self.last = {"magic": magic, "ver": ver, "plen": plen, "payload": payload}

    def read_fresh(self, timeout=2.0):
        """排干积压后阻塞等下一帧 — 保证读到的是"当前"状态。"""
        self.drain()
        self.sock.settimeout(timeout)
        hdr = recvn(self.sock, 16)
        magic, ver, plen, _crc = struct.unpack("<IIII", hdr)
        self.sock.settimeout(2.0)
        payload = recvn(self.sock, plen) if plen else b""
        self.last = {"magic": magic, "ver": ver, "plen": plen, "payload": payload}
        return self.last

    def pos(self, axis_idx=0):
        if not self.last:
            return None
        return struct.unpack_from("<5d", self.last["payload"], OFF_MACHINE_POS)[axis_idx]

    def uptime(self):
        """帧内 RT 周期计数 (ms, 偏移 32): 推送帧到达可能延迟, 采样时间以它为准。"""
        if not self.last:
            return None
        return struct.unpack_from("<d", self.last["payload"], 32)[0]

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


# ================= server 生命周期 =================
def stop_server():
    subprocess.run(["pkill", "-9", "rpc_server"], stderr=subprocess.DEVNULL)
    time.sleep(1.0)


def start_server():
    stop_server()
    with open(LOG, "w") as f:
        subprocess.Popen(["nohup", BIN, "sim"], stdout=f, stderr=subprocess.STDOUT,
                         start_new_session=True, cwd=PROJECT)
    for _ in range(60):
        try:
            s = socket.socket()
            s.settimeout(1.0)
            s.connect((HOST, PORT))
            s.close()
            time.sleep(1.0)   # InitAndStart + RT 稳定
            return True
        except Exception:
            time.sleep(0.5)
    return False


def graceful_close():
    # SMC_CLOSE 后服务器按设计退出进程 ("Close 即退出"), 读响应可能连接复位 — 非故障
    try:
        return rpc(CMD_CLOSE, b"", timeout=30.0)[0]
    except Exception:
        return -1


# ================= 事件日志 =================
EVT_HDR = struct.Struct("<IIIIQQ")
EVT_REC = struct.Struct("<QQBBHi64s")


def _newest_evt():
    cs = glob.glob(EVT_GLOB)
    return max(cs, key=os.path.getmtime) if cs else None


def event_marker():
    """取当前最大事件 seq, 之后的断言只看 seq > marker 的条目。"""
    p = _newest_evt()
    if not p:
        return 0
    raw = open(p, "rb").read()
    if len(raw) < EVT_HDR.size:
        return 0
    cap = EVT_HDR.unpack_from(raw, 0)[2]
    top = 0
    for k in range(cap):
        off = EVT_HDR.size + EVT_REC.size * k
        if off + EVT_REC.size > len(raw):
            break
        seq = EVT_REC.unpack_from(raw, off)[1]
        if seq > top:
            top = seq
    return top


def events_after(marker):
    p = _newest_evt()
    if not p:
        return []
    raw = open(p, "rb").read()
    if len(raw) < EVT_HDR.size:
        return []
    cap = EVT_HDR.unpack_from(raw, 0)[2]
    out = []
    for k in range(cap):
        off = EVT_HDR.size + EVT_REC.size * k
        if off + EVT_REC.size > len(raw):
            break
        ts, seq, sev, src, code, val, msg = EVT_REC.unpack_from(raw, off)
        if seq <= marker or seq == 0:
            continue
        out.append((seq, sev, code, val, msg.split(b"\0", 1)[0].decode("utf-8", "replace")))
    out.sort(key=lambda e: e[0])
    return out


def codes_in(evs, code):
    return [e for e in evs if e[2] == code]


# ================= CSV (sim_engine 采集) =================
def csv_session(before):
    """本次 server 生命周期内新建 CSV 的工艺输出列最大值 + X 最大值。"""
    cs = [c for c in glob.glob(CSV_GLOB) if c not in before]
    if not cs:
        return None
    path = max(cs, key=os.path.getmtime)
    with open(path) as f:
        lines = f.read().splitlines()
    if not lines:
        return None
    col = {n: i for i, n in enumerate(lines[0].strip().split(","))}
    need = ["spindle_mode", "spindle_rpm", "coolant", "tool_id", "laser_enable",
            "laser_shutter", "laser_power_w", "gas_select", "gas_pressure_bar"]
    if any(n not in col for n in need):
        return {"error": "CSV 缺列", "header": list(col)[:40]}
    mx = {n: 0.0 for n in need}
    rows = 0
    xmax = None
    for line in lines[1:]:
        p = line.strip().split(",")
        if len(p) <= max(col[n] for n in need):
            continue
        try:
            for n in need:
                v = abs(float(p[col[n]]))
                if v > mx[n]:
                    mx[n] = v
            x = float(p[col["X"]])
            xmax = x if xmax is None else max(xmax, x)
            rows += 1
        except Exception:
            continue
    return {"max": mx, "rows": rows, "X_max": xmax, "path": path}


# ================= 场景公共编排 =================
def setup(nc=None, soft=1000.0, axes=("X", "Y", "Z")):
    """每场景: 起服务 + 软限位放宽 + 手轮位置模式使能 + (可选) 加载程序。
    同时取事件 marker (CTX["marker"])。"""
    fails = []
    if not start_server():
        return ["rpc_server sim 启动失败"]
    for ax in axes:
        err, ret = config_soft_limit(ax, 1, -soft, soft)
        if err != 0 or ret != 0:
            fails.append(f"soft_limit {ax} 配置失败 err={err} ret={ret}")
    err, ret = mpg_config(0, 0.5, 1)
    if err != 0 or ret != 0:
        fails.append(f"mpg_config 失败 err={err} ret={ret}")
    if nc:
        err, ret = load_program(nc)
        if err != 0 or ret != 0:
            fails.append(f"load_program 失败 err={err} ret={ret} ({nc})")
        time.sleep(1.2)          # 等预览解析完成
    CTX["marker"] = event_marker()
    return fails


def begin_session(d, key="start"):
    err, ret = hwv_start()
    d[key] = (err, ret)
    if err != 0 or ret != 0:
        return [f"HwVerifyStart 失败 err={err} ret={ret}"]
    deadline = time.time() + 2.0
    while time.time() < deadline:
        st = hwv_status()
        if st and st["active"]:
            return []
        time.sleep(0.02)
    d[key + "_status"] = hwv_status()
    return ["HwVerifyStart 后模式位未置 (active=0)"]


def wait_inactive(timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        st = hwv_status()
        if st and not st["active"]:
            return st
        time.sleep(0.02)
    return hwv_status()


def wait_idle(timeout=10.0, quiet=8, sub=None, collect=None, reach=True):
    """等手轮律静止: 速度 0 且 (reach=True 时) 目标已到达, 连续 quiet 拍。
    可选收集 (x, y, speed, state) 采样。返回最终 status 或 None (超时)。"""
    quiet_n = 0
    last = None
    deadline = time.time() + timeout
    while time.time() < deadline:
        st = hwv_status()
        if st:
            last = st
            if sub is not None:
                try:
                    sub.read_fresh(timeout=0.2)
                except Exception:
                    pass
                if collect is not None:
                    collect.append((sub.pos(0), sub.pos(1), st["speed"], st["state"],
                                    sub.uptime()))
            still = abs(st["speed"]) < 1e-9
            if reach:
                still = still and abs(st["target"] - st["path_pos"]) < 1e-7
            quiet_n = quiet_n + 1 if still else 0
            if quiet_n >= quiet:
                return st
        time.sleep(0.02)
    return last


def end_session():
    try:
        st = hwv_status()
        if st and st["active"]:
            hwv_stop()
            wait_inactive(6.0)
    except Exception:
        pass


def run_until(direction, speed, pred, timeout, refresh=0.1):
    """自动前进/后退并周期续租, 直到 pred(status) 为真或超时。返回 (status, 耗时 s)。"""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        hwv_run(direction, speed)
        tend = time.monotonic() + refresh
        while time.monotonic() < tend:
            st = hwv_status()
            if st and pred(st):
                return st, time.monotonic() - t0
            time.sleep(0.02)
    return None, time.monotonic() - t0


def write_nc(name, text):
    path = os.path.join(PROG_DIR, name)
    with open(path, "w") as f:
        f.write(text)
    return path


def near(a, b, tol=TOL):
    return a is not None and b is not None and abs(a - b) <= tol


def fmt(v, n=6):
    return None if v is None else round(v, n)


def sample_dt(seq, i, default=0.05):
    """相邻采样的间隔 (s), 以帧内 RT 周期计数为准 (推送帧到达会延迟)。"""
    u0, u1 = seq[i][4], seq[i + 1][4]
    if u0 is None or u1 is None or u1 <= u0:
        return default
    return (u1 - u0) / 1000.0


# ================= 场景 =================
def s1_detent_floor():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    d["x0"] = fmt(x0)
    # 会话起点即倒退地面: 逆时针不动, 事件只报一次
    inj = d.setdefault("injects", [])
    inj.append(mpg_inject("X", -50, 0.1, 1))
    time.sleep(0.4)
    inj.append(mpg_inject("X", -50, 0.1, 1))
    time.sleep(0.4)
    sub.read_fresh()
    d["x_floor"] = fmt(sub.pos(0))
    d["st_floor"] = hwv_status()
    if any(e != 0 or r != 0 for e, r in inj):
        fails.append(f"会话中手轮注入被拒: {inj}")
    d["x_floor"] = fmt(sub.pos(0))
    if not near(sub.pos(0), x0):
        fails.append(f"倒退地面处逆时针产生了运动: {x0} -> {sub.pos(0)}")
    evs = events_after(CTX["marker"])
    d["floor_evt_1"] = len(codes_in(evs, EVT_FLOOR))
    if d["floor_evt_1"] != 1:
        fails.append(f"地面事件应 1 次 (去抖), 实际 {d['floor_evt_1']}")
    n_start = len(codes_in(evs, EVT_START))
    if n_start != 1:
        fails.append(f"会话开始事件 0x0070 应 1 次, 实际 {n_start}")

    # 顺时针 10 格 x 0.1mm = +1.0mm
    mpg_inject("X", 10, 0.1, 1)
    time.sleep(0.04)
    st = hwv_status()
    d["state_moving"] = st["state"] if st else None
    st = wait_idle()
    sub.read_fresh()
    x1 = sub.pos(0)
    d["x_after_plus10"] = fmt(x1)
    d["st_after_plus10"] = st
    if st is None:
        fails.append("前进 10 格后未静止 (超时)")
    else:
        if d["state_moving"] != ST_FWD:
            fails.append(f"前进中状态应为 FORWARD(2), 实际 {d['state_moving']}")
        if st["state"] != ST_WAIT:
            fails.append(f"静止后状态应为 WAITING(1), 实际 {st['state']}")
    if not near(x1 - x0, 1.0):
        fails.append(f"10 格 x0.1mm 应前进 1.0mm, 实际 {fmt(x1 - x0, 9)}")
    # 逆时针 10 格: 原路回到起点 (再触地面 → 第二次事件)
    mpg_inject("X", -10, 0.1, 1)
    wait_idle()
    sub.read_fresh()
    d["x_after_minus10"] = fmt(sub.pos(0))
    if not near(sub.pos(0), x0):
        fails.append(f"退回 10 格应回到起点, 实际 {fmt(sub.pos(0), 9)} (起点 {x0})")
    evs = events_after(CTX["marker"])
    d["floor_evt_2"] = len(codes_in(evs, EVT_FLOOR))
    if d["floor_evt_2"] != 2:
        fails.append(f"返回地面应再报一次 (共 2), 实际 {d['floor_evt_2']}")
    # 5 格 + 5 格 = 1.0mm, 累计格数可读
    mpg_inject("X", 5, 0.1, 1)
    wait_idle()
    mpg_inject("X", 5, 0.1, 1)
    st = wait_idle()
    sub.read_fresh()
    d["x_after_5_5"] = fmt(sub.pos(0))
    if not near(sub.pos(0) - x0, 1.0):
        fails.append(f"5+5 格应前进 1.0mm, 实际 {fmt(sub.pos(0) - x0, 9)}")
    d["detents"] = st["detents"] if st else None
    if st and st["detents"] != -90:      # -50 -50 +10 -10 +5 +5
        fails.append(f"累计格数应为 -90, 实际 {st['detents']}")
    sub.close()
    end_session()
    st = wait_inactive()
    time.sleep(0.5)          # 事件落盘线程 100ms 周期, 等结束事件写盘
    evs = events_after(CTX["marker"])
    d["end_evt"] = len(codes_in(evs, EVT_END))
    d["hwsim_events"] = [(hex(e[2]), e[3]) for e in evs if 0x0070 <= e[2] <= 0x0074]
    if not st or st["active"]:
        fails.append("HwVerifyStop 后会话未结束")
    if d["end_evt"] < 1:
        fails.append("会话结束事件 0x0071 缺失")
    return fails, d


def s2_retrace_xy():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_06_xy_linear.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0, y0 = sub.pos(0), sub.pos(1)
    # +60mm: X 0→40 (40mm), 然后 Y 0→20
    samples_f = []
    mpg_inject("X", 600, 0.1, 1)
    st = wait_idle(timeout=25.0, sub=sub, collect=samples_f)
    sub.read_fresh()
    xf, yf = sub.pos(0), sub.pos(1)
    d["fwd_end"] = (fmt(xf), fmt(yf))
    if st is None:
        fails.append("前进 60mm 未静止 (超时)")
    if not (near(xf, x0 + 40.0, 1e-5) and near(yf, y0 + 20.0, 1e-5)):
        fails.append(f"前进 60mm 应到 (40, 20), 实际 ({xf}, {yf}) 起点 ({x0}, {y0})")
    samples_r = []
    mpg_inject("X", -600, 0.1, 1)
    wait_idle(timeout=25.0, sub=sub, collect=samples_r)
    sub.read_fresh()
    d["rev_end"] = (fmt(sub.pos(0)), fmt(sub.pos(1)))
    if not (near(sub.pos(0), x0, 1e-5) and near(sub.pos(1), y0, 1e-5)):
        fails.append(f"退回 60mm 应回到起点, 实际 ({sub.pos(0)}, {sub.pos(1)})")
    sub.close()

    def on_path(samples):
        bad, peak, rev_seen = [], 0.0, False
        for x, y, v, state, _t in samples:
            dx, dy = x - x0, y - y0
            leg1 = abs(dy) < 1e-6 and -1e-6 <= dx <= 40.0 + 1e-6
            leg2 = abs(dx - 40.0) < 1e-6 and -1e-6 <= dy <= 20.0 + 1e-6
            if not (leg1 or leg2):
                bad.append((x, y))
            peak = max(peak, abs(v))
            rev_seen = rev_seen or state == ST_REV
        return bad, peak, rev_seen

    bad_f, peak_f, _ = on_path(samples_f)
    bad_r, peak_r, rev_seen = on_path(samples_r)
    d["fwd_bad"] = bad_f[:3]
    d["rev_bad"] = bad_r[:3]
    d["peak_speed"] = (fmt(peak_f, 3), fmt(peak_r, 3))
    d["rev_state_seen"] = rev_seen
    d["samples"] = (len(samples_f), len(samples_r))
    if bad_f:
        fails.append(f"前进采样点离开程序路径: {bad_f[:3]}")
    if bad_r:
        fails.append(f"倒退采样点未原路返回: {bad_r[:3]}")
    # F600 = 10mm/s: 实际速度不得超过程序段规划速度
    if peak_f > 10.5 or peak_r > 10.5:
        fails.append(f"速度超过程序规划速度 10mm/s: fwd={peak_f} rev={peak_r}")
    if not rev_seen:
        fails.append("倒退期间未见 REVERSE(3) 状态")
    end_session()
    return fails, d


def s3_reverse_midrun():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    mpg_inject("X", 300, 0.1, 1)        # +30mm
    t0 = time.monotonic()
    st = None
    while time.monotonic() - t0 < 3.0:
        st = hwv_status()
        if st and st["speed"] > 6.0:
            break
        time.sleep(0.01)
    sub.read_fresh()
    d["x_at_flip"] = fmt(sub.pos(0))
    d["v_at_flip"] = fmt(st["speed"] if st else None, 3)
    if not st or st["speed"] <= 6.0:
        fails.append(f"反向前未达到运行速度: {d['v_at_flip']}")
    mpg_inject("X", -300, 0.1, 1)       # 净目标 = 起点
    seq = []
    st = wait_idle(timeout=10.0, sub=sub, collect=seq)
    sub.read_fresh()
    d["x_back"] = fmt(sub.pos(0), 9)
    sub.close()
    if st is None:
        fails.append("反向后未静止 (超时)")
    if not near(sub.pos(0), x0):
        fails.append(f"段中反向后应回到起点, 实际 {fmt(sub.pos(0), 9)} (起点 {x0})")
    vels = [s[2] for s in seq]
    xs = [s[0] for s in seq]
    d["samples"] = len(seq)
    d["v_first_last"] = (fmt(vels[0], 3) if vels else None, fmt(vels[-1], 3) if vels else None)
    if not vels or not (vels[0] > 0.0):
        fails.append(f"反向指令后首个采样应为正速度 (仍在减速), 实际 {d['v_first_last']}")
    neg = [i for i, v in enumerate(vels) if v < 0.0]
    if not neg:
        fails.append("反向指令后未出现倒退 (速度始终 >= 0)")
    else:
        i_neg = neg[0]
        pos_idx = [i for i in range(i_neg) if vels[i] > 0.0]
        i_pos = pos_idx[-1] if pos_idx else -1
        # 过零判据按加速度算: 相邻采样间隔受调度抖动影响, 不要求恰好采到 0 附近
        i_prev = max(i_pos, i_neg - 1)
        dt_cross = sample_dt(seq, i_prev)
        a_cross = abs(vels[i_neg] - vels[i_prev]) / dt_cross
        vmin = min(abs(v) for v in vels[i_pos + 1:i_neg + 1]) if i_pos + 1 <= i_neg else 99.0
        d["v_at_zero_cross"] = fmt(vmin, 3)
        d["a_cross"] = fmt(a_cross, 1)
        if a_cross > 400.0:
            fails.append(f"换向瞬间速度阶跃 (折算加速度 {a_cross:.0f} mm/s^2 > 400), 未经过零")
    # 连续性: 按相邻采样的 RT 周期间隔折算 (sample_dt), 不应出现阶跃。
    # 加速度上限取 400mm/s^2 (规划 200 的两倍余量), 速度上限取程序速度 10mm/s。
    dv_rate, dx_rate = 0.0, 0.0
    for i in range(len(seq) - 1):
        dt = sample_dt(seq, i)
        dv_rate = max(dv_rate, (abs(vels[i + 1] - vels[i]) - 1.0) / dt)
        dx_rate = max(dx_rate, (abs(xs[i + 1] - xs[i]) - 0.02) / dt)
    d["dv_rate"] = fmt(dv_rate, 1)
    d["dx_rate"] = fmt(dx_rate, 2)
    if dv_rate > 400.0:
        fails.append(f"速度出现阶跃 (折算加速度 {dv_rate:.0f} mm/s^2 > 400)")
    if dx_rate > 10.5:
        fails.append(f"位置出现跳变 (折算速度 {dx_rate:.2f} mm/s > 程序速度 10)")
    if not any(s[3] == ST_REV for s in seq):
        fails.append("反向过程未见 REVERSE(3) 状态")
    end_session()
    return fails, d


def s4_speed_cap():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    err, ret = hwv_config(5.0)
    d["config"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"HwVerifyConfig(5.0) 失败 err={err} ret={ret}")
    samples = []
    mpg_inject("X", 200, 0.1, 1)        # +20mm
    wait_idle(timeout=20.0, sub=sub, collect=samples)
    sub.read_fresh()
    d["x_end"] = fmt(sub.pos(0))
    sub.close()
    if not near(sub.pos(0), 20.0, 1e-5):
        fails.append(f"200 格应到 X=20, 实际 {sub.pos(0)}")
    peak = max([abs(s[2]) for s in samples] or [0.0])
    d["peak_speed"] = fmt(peak, 3)
    if peak > 5.5:
        fails.append(f"最高速度 5mm/s 时峰值 {peak:.3f} 超限")
    if peak < 4.5:
        fails.append(f"最高速度 5mm/s 时峰值 {peak:.3f} 未达到 (行程 20mm 足够加速)")
    err, ret = hwv_config(25.0)
    if err != 0 or ret != 0:
        fails.append("恢复最高速度 25 失败")
    err, ret = hwv_config(0.0)
    d["config_bad"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"非法最高速度 0 应被拒, 实际 err={err} ret={ret}")
    end_session()
    return fails, d


def s5_micro_segments():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "h1_microseg.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0, z0 = sub.pos(0), sub.pos(2)
    # 路径: G00 X0 Y0 Z5 (Z 走 5mm) → 1000 个 0.01mm 微段 (X 0→10), 全程 15mm。
    # 微段的规划速度只有 ~1mm/s (短段物理钳制), 比自动速度低 — 正好验证"不积压行程":
    # 松手后应很快停下 (最多一个制动距离), 而不是按积压继续爬。
    t0 = time.monotonic()
    st, _ = run_until(1, 8.0, lambda s: s["path_pos"] > 8.0, timeout=25.0)
    t_rel = time.monotonic()
    hwv_run(0, 10)
    st = wait_idle(timeout=8.0)
    sub.read_fresh()
    d["path_fwd"] = fmt(st["path_pos"], 4) if st else None
    d["hist_count"] = st["hist_count"] if st else None
    d["x_fwd"] = fmt(sub.pos(0), 5)
    d["z_fwd"] = fmt(sub.pos(2), 5)
    d["settle_s"] = round(time.monotonic() - t_rel, 2)
    if st is None:
        fails.append("微段程序前进后松手未停下 (超时)")
    else:
        if not (8.0 < st["path_pos"] < 9.0):
            fails.append(f"自动前进应在松手后很快停下 (路径 8~9mm), 实际 {fmt(st['path_pos'])}")
        if st["hist_count"] < 300:
            fails.append(f"历史环记录段数过少 (微段应数百段): {st['hist_count']}")
        if not near(sub.pos(2), z0 + 5.0 if z0 is not None else None, 1e-5):
            fails.append(f"首段 Z 应走满 5mm, 实际 Z={sub.pos(2)} (起点 {z0})")
    # 倒退: 自动后退直到回到地面 (路径起点); 沿途记录 (路径位置, X) 以核对两者一致
    samples_r = []
    t0 = time.monotonic()
    at_floor = False
    st = None
    while time.monotonic() - t0 < 40.0:
        hwv_run(2, 8.0)
        tend = time.monotonic() + 0.1
        while time.monotonic() < tend:
            st = hwv_status()
            if st and st["path_pos"] <= 1e-9:
                at_floor = True
                break
            time.sleep(0.02)
        if at_floor:
            break
    d["at_floor"] = at_floor
    d["rev_elapsed_s"] = round(time.monotonic() - t0, 2)
    hwv_run(0, 10)
    st = wait_idle(timeout=8.0, sub=sub, collect=samples_r)
    sub.read_fresh()
    d["path_rev"] = fmt(st["path_pos"], 6) if st else None
    d["x_rev"] = fmt(sub.pos(0), 9)
    d["z_rev"] = fmt(sub.pos(2), 9)
    if st is None or not near(st["path_pos"], 0.0, 1e-6):
        fails.append(f"自动后退后应回到路径起点, 实际 path_pos={d['path_rev']}")
    if not (near(sub.pos(0), x0, 1e-6) and near(sub.pos(2), z0, 1e-6)):
        fails.append(f"后退到地面后位置应回到起点, 实际 X={sub.pos(0)} Z={sub.pos(2)} (起点 {x0}, {z0})")
    xs_r = [s[0] for s in samples_r]
    if any(xs_r[i + 1] > xs_r[i] + 1e-9 for i in range(len(xs_r) - 1)):
        fails.append("倒退期间 X 出现回升 (未严格原路返回)")
    # 再次前进: 先重做历史段, 再越过上次的最远位置一直走到路径末端 (15mm) 并停放
    st, _ = run_until(1, 8.0, lambda s: s["parked"] == 1, timeout=40.0)
    hwv_run(0, 10)
    st = wait_idle(timeout=8.0)
    sub.read_fresh()
    d["path_fwd2"] = fmt(st["path_pos"], 5) if st else None
    d["x_fwd2"] = fmt(sub.pos(0), 5)
    if st is None or not (st["path_pos"] > 14.9):
        fails.append(f"再次前进应越过上次位置走到路径末端, 实际 path_pos={d['path_fwd2']}")
    elif not near(sub.pos(0), x0 + 10.0 if x0 is not None else None, 1e-4):
        fails.append(f"路径末端 X 应为 10, 实际 {sub.pos(0)}")
    sub.close()
    end_session()
    return fails, d


def s6_m_codes_off():
    fails, d = [], {}
    csv_before = set(glob.glob(CSV_GLOB))
    fails += setup(os.path.join(NC_DIR, "test_m_codes_basic.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    st, el = run_until(1, 25.0, lambda s: s["parked"] == 1, timeout=25.0)
    hwv_run(0, 10)
    d["elapsed_s"] = round(el, 2)
    d["parked"] = st["parked"] if st else None
    d["flags"] = st["flags"] if st else None
    if st is None:
        fails.append(f"含 M 指令的程序 {el:.1f}s 内未到末尾停放 (M 等待未跳过?)")
    else:
        if not (st["flags"] & FLAG_AT_END):
            fails.append(f"到路径末端应置 AT_END 标志, 实际 flags={st['flags']}")
        # 路径 ≈ Z5 + X40 @F500(8.3mm/s) ≈ 5.5s; M 等待合计 12.5s — 不应等 M
        if el > 9.0:
            fails.append(f"到末尾耗时 {el:.1f}s, 疑似仍在等 M 指令")
    wait_idle(timeout=5.0)
    sub.read_fresh()
    d["end_pos"] = (fmt(sub.pos(0)), fmt(sub.pos(1)), fmt(sub.pos(2)))
    if not near(sub.pos(0), 40.0, 1e-5):
        fails.append(f"末端 X 应为 40, 实际 {sub.pos(0)}")
    sub.close()
    end_session()
    st = wait_inactive()
    if not st or st["active"]:
        fails.append("末尾停放后 HwVerifyStop 未结束会话")
    # CSV 在进程退出后读 (stdout/文件全缓冲)
    graceful_close()
    stop_server()
    time.sleep(0.5)
    csv = csv_session(csv_before)
    d["csv"] = csv
    if not csv or "max" not in csv:
        fails.append(f"CSV 不可读: {csv}")
    else:
        bad = {k: v for k, v in csv["max"].items() if v != 0.0}
        if bad:
            fails.append(f"模拟期间工艺输出非零: {bad}")
        if not csv["rows"]:
            fails.append("CSV 无数据行")
    return fails, d


def s7_park_backup_stop():
    fails, d = [], {}
    nc = write_nc("hwsim_park.nc", "G90 G17 G54 G94\nG01 X10 F600\nG01 X20 F1200\nM30\n")
    fails += setup(nc)
    fails += begin_session(d)
    sub = SnapSub()
    st, el = run_until(1, 25.0, lambda s: s["parked"] == 1, timeout=10.0)
    hwv_run(0, 10)
    d["park_elapsed_s"] = round(el, 2)
    d["parked"] = st["parked"] if st else None
    if st is None:
        fails.append("自动前进未到 M30 停放")
    wait_idle(timeout=5.0)
    sub.read_fresh()
    x_end = sub.pos(0)
    d["x_end"] = fmt(x_end)
    if not near(x_end, 20.0, 1e-5):
        fails.append(f"终点 X 应为 20, 实际 {x_end}")
    # 停放期间仍可倒退回看
    mpg_inject("X", -30, 0.1, 1)
    wait_idle(timeout=5.0)
    sub.read_fresh()
    d["x_backup"] = fmt(sub.pos(0))
    if not near(sub.pos(0), 17.0, 1e-5):
        fails.append(f"停放期间倒退 3mm 应到 X=17, 实际 {sub.pos(0)}")
    sub.close()
    err, ret = hwv_stop()
    d["stop"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"末尾停放时 HwVerifyStop 应返回 0, 实际 err={err} ret={ret}")
    st = wait_inactive()
    if not st or st["active"]:
        fails.append("HwVerifyStop 后会话未结束")
    err, ret = hwv_stop()
    d["stop_again"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"无会话时 HwVerifyStop 应返回 -1, 实际 err={err} ret={ret}")
    time.sleep(0.6)          # 等 M30 正常收尾
    err, ret = run_loaded()
    d["rerun"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"模拟结束后应可正常启动加工程序, 实际 err={err} ret={ret}")
    else:
        time.sleep(0.6)
        sub = SnapSub()
        sub.read_fresh()
        d["x_rerun"] = fmt(sub.pos(0))
        if not (sub.pos(0) is not None and sub.pos(0) > 0.3):
            fails.append(f"重新启动后机床未按正常速度运行, X={sub.pos(0)}")
        sub.close()
    return fails, d


def s8_stop_midrun():
    fails, d = [], {}
    nc = write_nc("hwsim_long.nc", "G90 G17 G54 G94\nG01 X80 F6000\nM30\n")
    fails += setup(nc)
    fails += begin_session(d)
    sub = SnapSub()
    st, _ = run_until(1, 25.0, lambda s: s["speed"] > 15.0, timeout=5.0)
    if st is None:
        fails.append("自动前进未达到运行速度")
    sub.read_fresh()
    d["x_at_stop"] = fmt(sub.pos(0))
    err, ret = hwv_stop()
    d["stop"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"运行中 HwVerifyStop 应返回 0, 实际 err={err} ret={ret}")
    xs, vs, act = [], [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0:
        st = hwv_status()
        try:
            sub.read_fresh(timeout=0.2)
            xs.append(sub.pos(0))
        except Exception:
            pass
        if st:
            vs.append(st["speed"])
            act.append(st["active"])
            if not st["active"] and abs(st["speed"]) < 1e-9:
                break
        time.sleep(0.02)
    sub.read_fresh()
    x_stop = sub.pos(0)
    sub.close()
    d["x_stopped"] = fmt(x_stop)
    d["v_max_after_stop"] = fmt(max([abs(v) for v in vs] or [0.0]), 3)
    d["t_inactive"] = round(time.monotonic() - t0, 2)
    if any(xs[i + 1] < xs[i] - 1e-9 for i in range(len(xs) - 1)):
        fails.append("Stop 后位置反向 (换向)")
    if x_stop is None or not (0.0 < x_stop < 79.0):
        fails.append(f"Stop 应停在路径中途, 实际 X={x_stop}")
    if not vs or abs(vs[-1]) > 1e-6:
        fails.append(f"Stop 后速度未归零: {vs[-3:]}")
    st = wait_inactive()
    if not st or st["active"]:
        fails.append("Stop 后会话未结束")
    sub = SnapSub()
    sub.read_fresh()
    d["x_settled"] = fmt(sub.pos(0))
    if not near(sub.pos(0), x_stop, 1e-6):
        fails.append(f"Stop 收尾后位置发生漂移: {x_stop} -> {sub.pos(0)}")
    sub.close()
    time.sleep(0.5)
    fails += [f"Stop 后重新开始手轮模拟失败: {f}" for f in begin_session(d, key="restart")]
    return fails, d


def s9_m0_ignored():
    fails, d = [], {}
    nc = write_nc("hwsim_m0.nc", "G90 G17 G54 G94\nG01 X5 F600\nM0\nG01 X15 F600\nM30\n")
    fails += setup(nc)
    fails += begin_session(d)
    sub = SnapSub()
    st, el = run_until(1, 25.0, lambda s: s["parked"] == 1, timeout=10.0)
    hwv_run(0, 10)
    wait_idle(timeout=5.0)
    sub.read_fresh()
    d["elapsed_s"] = round(el, 2)
    d["x_end"] = fmt(sub.pos(0))
    sub.close()
    if st is None:
        fails.append(f"M0 程序 {el:.1f}s 内未到末尾 (M0 是否暂停了?)")
    elif el > 6.0:
        fails.append(f"到末尾耗时 {el:.1f}s 过长")
    if not near(d["x_end"], 15.0, 1e-4):
        fails.append(f"末端 X 应为 15, 实际 {d['x_end']}")
    end_session()
    return fails, d


def s10_feedhold():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    mpg_inject("X", 100, 0.1, 1)        # +10mm
    t0 = time.monotonic()
    st = None
    while time.monotonic() - t0 < 3.0:
        st = hwv_status()
        if st and st["speed"] > 3.0:
            break
        time.sleep(0.01)
    if not st or st["speed"] <= 3.0:
        fails.append("进给保持前未达到运行速度")
    pause_processing()
    wait_idle(timeout=4.0, sub=sub, reach=False)
    sub.read_fresh()
    x1 = sub.pos(0)
    d["x_paused"] = fmt(x1)
    mpg_inject("X", 100, 0.1, 1)        # 暂停中再转 10mm → 应被吞
    time.sleep(0.5)
    sub.read_fresh()
    d["x_while_paused"] = fmt(sub.pos(0))
    if not near(sub.pos(0), x1):
        fails.append(f"进给保持期间产生了运动: {x1} -> {sub.pos(0)}")
    resume_processing()
    wait_idle(timeout=5.0, sub=sub)
    sub.read_fresh()
    x3 = sub.pos(0)
    d["x_after_resume"] = fmt(x3)
    if x3 is None or not (x1 - 1e-9 <= x3 <= x1 + 1.0):
        fails.append(f"恢复后不应补走暂停期间的格数: 暂停 {x1} → 恢复 {x3}")
    mpg_inject("X", 50, 0.1, 1)
    wait_idle(timeout=5.0, sub=sub)
    sub.read_fresh()
    d["x_after_50"] = fmt(sub.pos(0))
    if not near(sub.pos(0) - x3, 5.0, 1e-5):
        fails.append(f"恢复后 50 格应前进 5mm, 实际 {fmt(sub.pos(0) - x3)}")
    sub.close()
    end_session()
    return fails, d


def s11_guards():
    fails, d = [], {}
    nc = write_nc("hwsim_verylong.nc", "G90 G17 G54 G94\nG01 X600 F6000\nM30\n")
    fails += setup(nc)
    sub = SnapSub()
    # (a) 普通加工运行中: 开始手轮模拟被拒
    err, ret = run_loaded()
    if err != 0 or ret != 0:
        fails.append(f"普通运行启动失败 err={err} ret={ret}")
    time.sleep(0.4)
    err, ret = hwv_start()
    d["start_during_run"] = (err, ret)
    if not (err != 0 or ret == -2):
        fails.append(f"普通加工运行中 HwVerifyStart 应被拒 (-2), 实际 err={err} ret={ret}")
    # 等普通运行走完 (100mm/s × 600mm ≈ 6s)
    px, stable = None, 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15.0:
        try:
            sub.read_fresh(timeout=0.5)
            x = sub.pos(0)
        except Exception:
            continue
        stable = stable + 1 if (x is not None and near(x, px, 1e-9)) else 0
        px = x
        if stable >= 5 and x is not None and x > 599.0:
            break
    d["x_normal_run_end"] = fmt(px, 3)
    time.sleep(0.8)          # M30 收尾
    # (b) 会话中: 普通启动 / 点动 / 回零 / 模式位写入全拒
    fails += begin_session(d)
    err, ret = run_loaded()
    d["run_in_session"] = (err, ret)
    if not (err != 0 or ret == -2):
        fails.append(f"会话中 RunLoadedProgram 应被拒 (-2), 实际 err={err} ret={ret}")
    err, ret = jog_start("X", 1, 20.0)
    d["jog_in_session"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"会话中 JOG 应被拒, 实际 err={err} ret={ret}")
    jog_stop("X")
    time.sleep(0.3)
    err, ret = homing_trigger("X")
    d["home_in_session"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"会话中回零应被拒, 实际 err={err} ret={ret}")
    mode0 = get_override_mode()
    d["mode_in_session"] = mode0
    if mode0 is None or not (mode0 & 0x0040):
        fails.append(f"会话中 mode_flags 应含 HW_VERIFY 位, 实际 {mode0}")
    ret = set_override(mask=0x0001, value=1)
    d["mode_write"] = ret
    if ret != -1:
        fails.append(f"会话中模式位写入应被拒 (-1), 实际 {ret}")
    ret = set_override(feed=50)
    d["feed_write"] = ret
    if ret != 0:
        fails.append(f"会话中倍率旋钮应可写 (0), 实际 {ret}")
    mode1 = get_override_mode()
    if mode1 is None or (mode1 & 0x0001) or not (mode1 & 0x0040):
        fails.append(f"模式位不应被写入/清除, 实际 {mode1:#x}")
    set_override(feed=100)
    sub.close()
    end_session()
    mode2 = get_override_mode()
    d["mode_after"] = mode2
    if mode2 is not None and (mode2 & 0x0040):
        fails.append(f"会话结束后 HW_VERIFY 位应清除, 实际 {mode2:#x}")
    return fails, d


def s12_lease():
    fails, d = [], {}
    fails += setup(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    err, ret = hwv_run(1, 10.0)         # 只调一次, 不续租
    d["run"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"HwVerifyRun 失败 err={err} ret={ret}")
    xs, ts = [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.8:
        try:
            sub.read_fresh(timeout=0.2)
            xs.append(sub.pos(0))
            ts.append(time.monotonic() - t0)
        except Exception:
            pass
    sub.read_fresh()
    x_end = sub.pos(0)
    sub.close()
    d["x_end"] = fmt(x_end)
    late = [x for x, t in zip(xs, ts) if t > 1.2]
    d["late_drift"] = fmt(max(late) - min(late), 9) if len(late) > 1 else None
    if x_end is None or not (4.0 < x_end - x0 < 7.0):
        fails.append(f"租约到期后 X 应停在 4~7mm, 实际 {fmt(x_end - x0)}")
    if len(late) > 1 and max(late) - min(late) > 1e-9:
        fails.append("1.2s 后仍在运动 (租约未生效)")
    # 租约到期后方向必须回 0: auto_dir 是非实时配置, 上次按住的方向会留着;
    # 上位机见方向非 0 就不做手轮类型识别 (R17578 语义), 不回 0 手轮页会卡住
    st = hwv_status()
    d["direction_after_lease"] = st["direction"] if st else None
    if not st or st["direction"] != 0:
        fails.append(f"租约到期后方向应回 0, 实际 {d['direction_after_lease']}")
    err, ret = hwv_run(9, 10.0)
    d["bad_dir"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"非法方向应被拒 (-1), 实际 err={err} ret={ret}")
    err, ret = hwv_run(1, -3.0)
    d["bad_speed"] = (err, ret)
    if not (err != 0 or ret == -1):
        fails.append(f"非法速度应被拒 (-1), 实际 err={err} ret={ret}")
    end_session()
    err, ret = hwv_run(1, 10.0)
    d["run_no_session"] = (err, ret)
    if not (err != 0 or ret == -2):
        fails.append(f"无会话时 HwVerifyRun 应返回 -2, 实际 err={err} ret={ret}")
    return fails, d


def s13_alarm():
    fails, d = [], {}
    nc = write_nc("hwsim_long.nc", "G90 G17 G54 G94\nG01 X80 F6000\nM30\n")
    fails += setup(nc)
    fails += begin_session(d)
    sub = SnapSub()
    st, _ = run_until(1, 25.0, lambda s: s["speed"] > 15.0, timeout=5.0)
    if st is None:
        fails.append("自动前进未达到运行速度")
    inject_fault("X", 0)
    time.sleep(0.6)
    sub.read_fresh()
    x1 = sub.pos(0)
    st = hwv_status()
    d["x_after_fault"] = fmt(x1)
    d["active_after_fault"] = st["active"] if st else None
    time.sleep(0.6)
    sub.read_fresh()
    x1b = sub.pos(0)
    if not near(x1b, x1, 1e-6):
        fails.append(f"故障后机床仍在运动: {x1} -> {x1b}")
    clear_alarm()
    time.sleep(1.2)
    sub.read_fresh()
    x2 = sub.pos(0)
    time.sleep(0.6)
    sub.read_fresh()
    x3 = sub.pos(0)
    st = wait_inactive(timeout=3.0)
    sub.close()
    d["x_after_reset"] = fmt(x2)
    d["x_settled"] = fmt(x3)
    d["active_after_reset"] = st["active"] if st else None
    # 报警复位会把指令位对齐到驱动器实际位置 (故障瞬间的跟随误差), 允许这一步; 之后不得再动
    if x2 is None or x1 is None or abs(x2 - x1) > 0.5:
        fails.append(f"报警复位后位移过大 (不止是对齐实际位置): {x1} -> {x2}")
    if not near(x3, x2, 1e-9):
        fails.append(f"报警复位后机床仍在运动: {x2} -> {x3}")
    if not st or st["active"]:
        fails.append("报警后会话应结束 (active=0)")
    return fails, d


def s14_full_queue_stop():
    """队列满 (程序段数 > 1024) 且手轮不动 → 关闭模拟必须能退出:
    解析器卡在入队循环时 Stop 永远到不了退出路径, 入队循环必须响应中止。"""
    fails, d = [], {}
    lines = ["G90 G17 G54 G94", "G01 X0 F6000"]
    for i in range(1, 1501):
        lines.append("G01 X%.1f F6000" % (i * 0.5))     # 1500 段 x 0.5mm, 共 750mm
    nc = write_nc("hwsim_fill.nc", "\n".join(lines) + "\nM30\n")
    fails += setup(nc)
    fails += begin_session(d)
    sub = SnapSub()
    sub.read_fresh()
    time.sleep(1.5)          # 解析器把队列填满后阻塞在入队循环; 不转手轮, 机器不动
    st = hwv_status()
    sub.read_fresh()
    d["hist_before_stop"] = st["hist_count"] if st else None
    d["x_before_stop"] = fmt(sub.pos(0))
    if st is None or st["hist_count"] != 0:
        fails.append(f"未转手轮不应有段被执行, hist_count={d['hist_before_stop']}")
    t0 = time.monotonic()
    err, ret = hwv_stop()
    d["stop"] = (err, ret)
    st = wait_inactive(timeout=8.0)
    d["t_inactive_s"] = round(time.monotonic() - t0, 2)
    if err != 0 or ret != 0:
        fails.append(f"运行中 HwVerifyStop 应返回 0, 实际 err={err} ret={ret}")
    if not st or st["active"]:
        fails.append("队列满且手轮不动时, 关闭模拟后会话未结束 (入队循环未响应中止?)")
    sub.read_fresh()
    if not near(sub.pos(0), 0.0, 1e-9):
        fails.append(f"关闭过程不应产生运动, X={sub.pos(0)}")
    sub.close()
    time.sleep(0.6)
    err, ret = hwv_start()
    d["restart"] = (err, ret)
    if err != 0 or ret != 0:
        fails.append(f"关闭后应可重新开始手轮模拟, 实际 err={err} ret={ret}")
    return fails, d


SCENARIOS = [
    ("1_detent_floor", s1_detent_floor),
    ("2_retrace_xy", s2_retrace_xy),
    ("3_reverse_midrun", s3_reverse_midrun),
    ("4_speed_cap", s4_speed_cap),
    ("5_micro_segments", s5_micro_segments),
    ("6_m_codes_off", s6_m_codes_off),
    ("7_park_backup_stop", s7_park_backup_stop),
    ("8_stop_midrun", s8_stop_midrun),
    ("9_m0_ignored", s9_m0_ignored),
    ("10_feedhold", s10_feedhold),
    ("11_guards", s11_guards),
    ("12_lease", s12_lease),
    ("13_alarm", s13_alarm),
    ("14_full_queue_stop", s14_full_queue_stop),
]


def main():
    sel = sys.argv[1:]
    results = []
    for name, fn in SCENARIOS:
        if sel and not any(name.split("_")[0] == s for s in sel):
            continue
        print(f"########## 场景 {name} ##########", flush=True)
        CTX["marker"] = 0
        try:
            fails, d = fn()
        except Exception as ex:
            fails, d = [f"异常: {ex!r}"], {}
        try:
            end_session()
        except Exception:
            pass
        graceful_close()
        stop_server()
        if CTX["marker"]:
            evs = events_after(CTX["marker"])
            ot = codes_in(evs, EVT_OVERTRAVEL)
            if ot:
                fails.append(f"事件窗口内出现越程 trip 0x0062 x{len(ot)}")
            stuck = codes_in(evs, EVT_STUCK)
            if stuck:
                fails.append(f"出现收尾受阻事件 0x0074 x{len(stuck)}")
        ok = not fails
        results.append({"name": name, "pass": ok, "fails": fails, "data": d})
        print(f">>> {'PASS' if ok else 'FAIL'} {name}", flush=True)
        for f in fails:
            print(f"    - {f}", flush=True)
    npass = sum(1 for r in results if r["pass"])
    print("\n======== 手轮模拟 (HWSIM) 验证总结 ========")
    for r in results:
        print(f"  [{'PASS' if r['pass'] else 'FAIL'}] {r['name']}")
        for f in r["fails"]:
            print(f"        - {f}")
    print(f"\n=== RESULT: {npass} PASS, {len(results) - npass} FAIL ===")
    out = os.path.join(OUT_DIR, "HWSIM_RESULTS_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    try:
        with open(out, "w") as f:
            json.dump(results, f, ensure_ascii=False, indent=1, default=str)
        print(f"结果 JSON: {out}")
    except Exception as ex:
        print(f"结果 JSON 写入失败: {ex}")
    return 0 if npass == len(results) and results else 1


if __name__ == "__main__":
    sys.exit(main())
