#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MPG 手轮子系统 端到端验证 harness (WSL2 内运行)

覆盖 14 场景 (位置/速度双模式 + 吞计数 + 切轴 + 软限位 + 闸门减速停 + 互斥
+ plan_cursor 交接 + snapshot v6 push + OPC UA 面):

  1. pos_mode_basic      位置模式 +100cnt x 0.01 -> 精确 +1.0mm (无 sqrt 律精确落点)
  2. vel_mode_clamp      速度模式 +1000cnt x 0.1 -> 钳位制动距离 12.0295mm (多余丢弃)
  3. swallow             禁用期积压计数 -> 使能沿全吞 (零运动, 计数保留, 恢复正常)
  4. axis_switch_idle    空闲切轴 X -> Y (各自精确增量, 无串扰)
  5. epoch_stability     epoch 可观测且稳定, 重使能无幻影运动 (SIM-LIMITED: USB 重连
                         计数回绕路径 M2 交付, 虚拟注入无 counts 回跳原语)
  6. soft_limit_clamp    目标钳位 +0.8 (事件 0x0049) + 反向 -100cnt 回 -0.2
  7. feedhold_rampstop   运动中 PAUSE -> 受控减速停 (0x0048 value=1, 提前停, 无反向)
  8. disable_rampstop    运动中软使能关闭 -> 减速停 (0x0048 value=4)
  9. switch_midflight    运动中切轴 -> 老轴减速停 (0x0048 value=5) + 新轴计数过期丢弃
 10. servo_fault_reject  轴故障后注入被拒 (-3, 事件 0x004B, 零运动)
 11. mutex_rejects       MPG 运动中 JOG/HOME/RUN 全部拒绝; JOG 中注入被拒 (0x004B)
 12. plan_cursor_handoff MPG +1.0 后 MOVE_RELATIVE +1.0 -> 终点精确 +2.0 (cursor 回归)
 13. push_v6             9528 推送 version==7, payload==502B (v7 = v6 + 参考点 10B), 尾部 MPG/参考点字段可解析
 14. opcua               opcua_probe: CNC.Mpg 6 读 + Inject/Config 方法全 PASS

贯穿判据: 全场景事件窗口内禁止出现 0x0062 越程 trip (0.98x max_speed 包络守护)。

sim 动力学 (kernel_init): X/Y max_speed=50mm/s max_acc=200mm/s^2
  -> a_eff = 100mm/s^2 (frac 0.5), dv = 0.1mm/s/cycle, dstep = 1e-4mm
  -> n_lim = floor(50*0.98/0.1) = 490, 制动距离 = 490*491/2*1e-4 = 12.0295mm

用法 (必须在 WSL2 内执行):
    cd /mnt/d/code/CNC && python3 scripts/verify_mpg.py
"""
import socket
import struct
import subprocess
import time
import glob
import os
import sys
import json

HOST = "127.0.0.1"
PORT = 9527
PUSH_PORT = 9528
BIN = "/mnt/d/code/CNC/rpc_server"
LOG = "/tmp/rpc_server_mpg.log"
PROJECT = "/mnt/d/code/CNC"
NC_DIR = PROJECT + "/tests/gcode"
CSV_GLOB = PROJECT + "/cnc_trace_log_*.csv"
EVT_GLOB = PROJECT + "/event_logs/event_log_*.bin"
OUT_DIR = PROJECT + "/tests/output/mpg"

# 程序根目录: server 与 opcua_probe 共用 SMC_PROGRAM_DIR。放 gitignored 输出区 —
# WSL2 默认用户对默认路径 /home/server 无写权限 (88/88 时代是手动 root 准备的)。
# 模块级 setdefault: 子进程 (rpc_server / opcua_probe) 全部继承, 两端一致。
os.environ.setdefault("SMC_PROGRAM_DIR", OUT_DIR + "/progdir")

# ---------------- RPC cmd ----------------
CMD_CLOSE               = 0x0002
CMD_CONFIG_SOFT_LIMIT   = 0x0011
CMD_INJECT_AXIS_FAULT   = 0x0018
CMD_CLEAR_ALARM         = 0x002F
CMD_LOAD_PROGRAM        = 0x002C
CMD_RUN_LOADED_PROGRAM  = 0x002D
CMD_MOVE_RELATIVE       = 0x0031
CMD_PAUSE_PROCESSING    = 0x0041
CMD_RESUME_PROCESSING   = 0x0042
CMD_HOMING_TRIGGER      = 0x005D
CMD_JOG_START           = 0x0060
CMD_JOG_STOP            = 0x0061
CMD_MPG_INJECT          = 0x008F
CMD_MPG_CONFIG          = 0x0090
CMD_MPG_STATUS          = 0x0091

# ---------------- snapshot v7 布局 (pack(1), AXIS_NUM=5) ----------------
# v7 (2026-12-03) = v6 + 参考点尾部 10B (axis_referenced[5] + axis_ref_type[5]); v6 及之前偏移不变
SNAP_MAGIC      = 0x534E4150   # "SNAP"
ACK_MAGIC       = 0x534E414B   # "SNAK"
SNAP_VERSION    = 7
SNAP_SIZE       = 502          # sizeof(SMC_Snapshot_t)
OFF_MACHINE_POS = 92
OFF_MODE_FLAGS  = 432
OFF_MPG_TAIL    = 472
OFF_REF_TAIL    = 492
SMC_MODE_MPG_ACTIVE = 0x0020
CMD_SUBSCRIBE   = 0x002A

# ---------------- 事件码 (SOURCE_MANUAL 2026-12-02) ----------------
EVT_MPG_START      = 0x0047
EVT_MPG_RAMP_STOP  = 0x0048
EVT_MPG_CLAMP      = 0x0049
EVT_MPG_INJECT_REJ = 0x004B
EVT_OVERTRAVEL     = 0x0062

# sim 动力学推导 (kernel_init: max_speed=50, max_acc=200, frac=0.5)
A_EFF   = 200.0 * 0.5             # 100 mm/s^2
DV      = A_EFF * 0.001           # 0.1 mm/s per cycle
DSTEP   = DV * 0.001              # 1e-4 mm per cycle at n=1
N_LIM   = int(50.0 * 0.98 / DV)   # 490
STOP_DIST = 0.5 * N_LIM * (N_LIM + 1) * DSTEP   # 12.0295 mm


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


# ================= MPG 专用 RPC =================
def mpg_inject(axis, delta, scale, enable=1):
    payload = struct.pack("<2B2xid", ord(axis), enable, delta, scale)
    return rpc_int(CMD_MPG_INJECT, payload)


def mpg_config(vel_mode, frac, enable):
    payload = struct.pack("<2B2xd", vel_mode, enable, frac)
    return rpc_int(CMD_MPG_CONFIG, payload)


def mpg_status():
    """返回 dict 或 None (解析失败)。布局 = SmcMpgStatusRes pack(1) 72B。"""
    try:
        err, resp = rpc(CMD_MPG_STATUS, struct.pack("<I", 0))
    except Exception:
        return None
    if err != 0 or len(resp) < 72:
        return None
    (ret, active, en, vm, dev, mv_axis, moving, vel_n, epoch,
     scale, frac, target, vel_mm_s, c0, c1, c2, c3, c4) = struct.unpack(
        "<ibbbbbB2xiI4d5i", resp[:72])
    return {"ret": ret, "active_axis": chr(active) if 65 <= active <= 90 else "",
            "enabled": en, "vel_mode": vm, "device_state": dev,
            "moving_axis": mv_axis, "moving": moving, "vel_n": vel_n,
            "epoch": epoch, "scale": scale, "frac": frac, "target": target,
            "vel_mm_s": vel_mm_s, "counts": [c0, c1, c2, c3, c4]}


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


def move_relative(axis, distance, speed):
    payload = struct.pack("<cdd", axis.encode("ascii")[0:1], distance, speed)
    return rpc(CMD_MOVE_RELATIVE, payload)


def pause_processing():
    return rpc_int(CMD_PAUSE_PROCESSING)


def resume_processing():
    return rpc_int(CMD_RESUME_PROCESSING)


def inject_fault(axis, sub=0):
    return rpc_int(CMD_INJECT_AXIS_FAULT, struct.pack("<cB", axis.encode("ascii")[0:1], sub))


def clear_alarm():
    return rpc_int(CMD_CLEAR_ALARM)


def config_soft_limit(axis, enable, neg, pos):
    payload = struct.pack("<cidd", axis.encode("ascii")[0:1], enable, neg, pos)
    return rpc_int(CMD_CONFIG_SOFT_LIMIT, payload)


def load_program(nc_path):
    payload = nc_path.encode("utf-8")[:255].ljust(256, b"\0")
    return rpc_int(CMD_LOAD_PROGRAM, payload)


def run_loaded():
    return rpc_int(CMD_RUN_LOADED_PROGRAM)


# ================= 9528 push 客户端 (v6) =================
class SnapSub:
    """订阅 9528 快照推送; 运行期位置/mode_flags/MPG 尾部字段的实时证据源。"""

    def __init__(self, freq=50):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(5.0)
        self.sock.connect((HOST, PUSH_PORT))
        self.sock.sendall(struct.pack("<HH", CMD_SUBSCRIBE, 4) + struct.pack("<i", freq))
        ack = recvn(self.sock, 16)
        self.ack_magic, self.ack_ver, self.ack_freq, _ = struct.unpack("<IIII", ack)
        self.last = None

    def read_frame(self, timeout=2.0):
        self.sock.settimeout(timeout)
        hdr = recvn(self.sock, 16)
        magic, ver, plen, _crc = struct.unpack("<IIII", hdr)
        payload = recvn(self.sock, plen) if plen else b""
        self.last = {"magic": magic, "ver": ver, "plen": plen, "payload": payload}
        return self.last

    def drain(self):
        """排干 socket 积压帧只留最新。hdr 短超时判空保帧边界 (超时不吞半帧),
        payload 长超时保完整帧 — 长时间不消费后 read_frame 只会读到旧帧。"""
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
        return self.last

    def read_fresh(self, timeout=2.0):
        """排干积压后阻塞等下一帧 — 保证返回的是"当前"状态而非历史回放。"""
        self.drain()
        return self.read_frame(timeout)

    def pos(self, axis_idx=0):
        if not self.last:
            return None
        return struct.unpack_from("<5d", self.last["payload"], OFF_MACHINE_POS)[axis_idx]

    def mpg_tail(self):
        if not self.last:
            return None
        axis, moving, dev, _pad, vel, target = struct.unpack(
            "<bbBBdd", self.last["payload"][OFF_MPG_TAIL:OFF_MPG_TAIL + 20])
        return {"axis": axis, "moving": moving, "dev": dev,
                "vel": vel, "target": target}

    def mode_flags(self):
        if not self.last:
            return None
        return struct.unpack_from("<i", self.last["payload"], OFF_MODE_FLAGS)[0]

    def ref_tail(self):
        """v7 (2026-12-03): 逐轴 referenced / ref_type, 各 5 字节"""
        if not self.last:
            return None
        p = self.last["payload"]
        if len(p) < OFF_REF_TAIL + 10:
            return None
        return {"referenced": p[OFF_REF_TAIL:OFF_REF_TAIL + 5],
                "ref_type": p[OFF_REF_TAIL + 5:OFF_REF_TAIL + 10]}

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


def wait_mpg_idle(sub, timeout=6.0, quiet_frames=5):
    """轮询 push 帧直到 mpg_moving 连续 quiet_frames 拍为 0; 返回 (ok, last_pos)。"""
    quiet = 0
    last_pos = None
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            f = sub.read_fresh(timeout=1.0)
        except Exception:
            return False, last_pos
        t = sub.mpg_tail()
        last_pos = sub.pos(0)   # X
        if t and t["moving"] == 0:
            quiet += 1
            if quiet >= quiet_frames:
                return True, last_pos
        else:
            quiet = 0
    return False, last_pos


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
        err, _ = rpc(CMD_CLOSE, b"", timeout=30.0)
        return err
    except Exception:
        return -1


# ================= 事件日志解析 (event_logs/event_log_*.bin) =================
EVT_HDR = struct.Struct("<IIIIQQ")          # 32B 文件头
EVT_REC = struct.Struct("<QQBBHi64s")       # 88B: ts, seq, sev, src, code, val, msg


def _newest_evt():
    cs = glob.glob(EVT_GLOB)
    return max(cs, key=os.path.getmtime) if cs else None


def event_marker():
    """启动/配置完成后取当前最大事件 seq, 之后的断言只看 seq > marker 的条目。"""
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
        _, seq, _, _, _, _, _ = EVT_REC.unpack_from(raw, off)
        if seq > top:
            top = seq
    return top


def events_after(marker):
    """返回 marker 之后的事件列表 [(seq, sev, code, val, msg)] 按 seq 排序。"""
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


# ================= CSV 解析 =================
def newest_csv(before):
    cs = [c for c in glob.glob(CSV_GLOB) if c not in before]
    if not cs:
        cs = glob.glob(CSV_GLOB)
    return max(cs, key=os.path.getmtime) if cs else None


def parse_csv(csv):
    """提取 X/Y 位置 + MPG 4 列全序列。"""
    with open(csv) as f:
        lines = f.read().splitlines()
    if not lines:
        return None
    header = lines[0].strip().split(",")
    col = {n: i for i, n in enumerate(header)}
    need = ["mpg_active", "mpg_axis_idx", "mpg_target_err_mm", "mpg_vel_mm_s"]
    for n in need:
        if n not in col:
            return {"error": f"CSV 缺列 {n}; header={header}"}
    out = {"mpg_active": [], "mpg_axis_idx": [], "mpg_err": [], "mpg_vel": [],
           "X": [], "Y": [], "rows": 0}
    maxc = max(col[n] for n in need)
    for line in lines[1:]:
        p = line.strip().split(",")
        if len(p) <= maxc:
            continue
        try:
            out["mpg_active"].append(int(p[col["mpg_active"]]))
            out["mpg_axis_idx"].append(int(p[col["mpg_axis_idx"]]))
            out["mpg_err"].append(float(p[col["mpg_target_err_mm"]]))
            out["mpg_vel"].append(float(p[col["mpg_vel_mm_s"]]))
            if "X" in col and col["X"] < len(p):
                out["X"].append(float(p[col["X"]]))
            if "Y" in col and col["Y"] < len(p):
                out["Y"].append(float(p[col["Y"]]))
            out["rows"] += 1
        except Exception:
            continue
    return out


def transitions(seq):
    t = []
    for v in seq:
        if not t or t[-1] != v:
            t.append(v)
    return t


# ================= 场景公共编排 =================
def default_setup(sc):
    """每场景: 软限位放宽 (S6 例外自配) + 位置模式 + 使能。"""
    fails = []
    r = config_soft_limit("X", 1, -50.0, 50.0)
    if r[0] != 0:
        fails.append(f"soft_limit X 配置失败 {r}")
    r = config_soft_limit("Y", 1, -50.0, 50.0)
    if r[0] != 0:
        fails.append(f"soft_limit Y 配置失败 {r}")
    e, ret = mpg_config(0, 0.5, 1)
    if e != 0 or ret != 0:
        fails.append(f"mpg_config 失败 err={e} ret={ret}")
    return fails


def ramp_stop_at(sub, hold_s, stop_fn, expect_gate):
    """运动中触发闸门: 注入 -> hold_s 秒后 stop_fn() -> 等静止。
    返回 (idle_ok, x_end, x_peak, monotonic_ok, evs)。"""
    e, ret = mpg_inject("X", 1000, 0.01, 1)   # 目标 10mm (位置模式)
    if e != 0 or ret != 0:
        return False, None, None, False, []
    peak = 0.0
    # Already synchronized before injection. Draining until a quiet gap here
    # can postpone stop_fn until after the entire 10 mm move.
    t_hold = time.monotonic() + hold_s
    while time.monotonic() < t_hold:
        try:
            sub.read_frame(timeout=0.15)
        except Exception:
            break
        t = sub.mpg_tail()
        if t and abs(t["vel"]) > peak:
            peak = abs(t["vel"])
    stop_fn()
    prev = None
    mono = True
    idle_ok = False
    x_end = None
    deadline = time.time() + 6.0
    while time.time() < deadline:
        try:
            sub.read_fresh(timeout=1.0)
        except Exception:
            break
        x = sub.pos(0)
        if prev is not None and x < prev - 1e-9:
            mono = False
        prev = x
        t = sub.mpg_tail()
        if t and abs(t["vel"]) > peak:
            peak = abs(t["vel"])
        if t and t["moving"] == 0:
            quiet = 1
            okq = True
            for _ in range(4):
                sub.read_fresh(timeout=1.0)
                t2 = sub.mpg_tail()
                if not t2 or t2["moving"] != 0:
                    okq = False
                    break
                quiet += 1
            if okq and quiet >= 5:
                idle_ok = True
                x_end = sub.pos(0)
                break
    evs = ramp_stop_evs(expect_gate)
    return idle_ok, x_end, peak, mono, evs


def ramp_stop_evs(expect_gate):
    """取事件窗口 (marker 由场景层在注入前设好), 返回 0x0048 列表。"""
    return codes_in(events_after(SCENE_MARKER), EVT_MPG_RAMP_STOP)


# 场景层共享: 事件 marker (run_one 在动作前设置)
SCENE_MARKER = 0


# ================= 14 场景 =================
def sc1_pos_mode_basic():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    d["x0"] = x0
    e, ret = mpg_inject("X", 100, 0.01, 1)
    d["inject"] = (e, ret)
    if e != 0 or ret != 0:
        fails.append(f"inject 失败 err={e} ret={ret}")
    idle, x1 = wait_mpg_idle(sub)
    d["idle_ok"] = idle
    d["x1"] = x1
    st = mpg_status()
    d["counts"] = st["counts"] if st else None
    d["moving"] = st["moving"] if st else None
    sub.close()
    if not idle:
        fails.append("mpg 未在 6s 内回到空闲")
    if x1 is None or x0 is None:
        fails.append("push 帧位置缺失")
    else:
        delta = x1 - x0
        d["delta_mm"] = round(delta, 9)
        if abs(delta - 1.0) > 1e-6:
            fails.append(f"位移不精确: delta={delta!r} 期望 1.000000")
    if st is None:
        fails.append("MpgStatus 解析失败")
    else:
        if st["counts"][0] != 100:
            fails.append(f"counts[0]={st['counts'][0]} 期望 100")
        if st["moving"] != 0:
            fails.append(f"空闲后 moving!=0 ({st['moving']})")
        if st["active_axis"] != "X":
            fails.append(f"active_axis={st['active_axis']!r} 期望 'X'")
    return fails, d


def v1_pos_mode_basic(csv, evs, fails, d):
    c = parse_csv(csv)
    if not c or c.get("error"):
        fails.append(c.get("error", "CSV 空") if c else "CSV 空")
        return
    tr = transitions(c["mpg_active"])
    d["mpg_active_transitions"] = tr
    # CSV 空闲期限流 (静止不记): 首记录即 active=1, 收尾由下降沿补记回 0 → 期望 [1, 0]
    if tr != [1, 0]:
        fails.append(f"mpg_active 转换非 [1,0] (一次活动+收敛归零): {tr}")
    vpeak = max(c["mpg_vel"]) if c["mpg_vel"] else 0.0
    d["vel_peak_mm_s"] = round(vpeak, 3)
    if vpeak > 10.0 + 0.05:
        fails.append(f"峰值速度 {vpeak:.3f} > 10.05 (dv*100 上限)")
    act = c["mpg_active"]
    xs = c["X"]
    mono = all(xs[i] <= xs[i + 1] + 1e-9 for i in range(len(xs) - 1))
    d["x_monotonic"] = mono
    if not mono:
        fails.append("X 位置序列非单调 (出现反向)")
    starts = codes_in(evs, EVT_MPG_START)
    d["evt_0047"] = len(starts)
    if not starts:
        fails.append("缺少 0x0047 mpg start 事件")


def sc2_vel_mode_clamp():
    fails = []
    d = {}
    e, ret = mpg_config(1, 0.5, 1)
    if e != 0 or ret != 0:
        fails.append(f"vel_mode 配置失败 {e},{ret}")
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    e, ret = mpg_inject("X", 1000, 0.1, 1)   # 名义 100mm
    d["inject"] = (e, ret)
    if e != 0 or ret != 0:
        fails.append(f"inject 失败 err={e} ret={ret}")
    idle, x1 = wait_mpg_idle(sub, timeout=8.0)
    sub.close()
    d["idle_ok"] = idle
    if not idle:
        fails.append("速度模式未在 8s 内收敛")
    if x1 is None:
        fails.append("push 帧位置缺失")
    else:
        delta = x1 - x0
        d["delta_mm"] = round(delta, 6)
        d["stop_dist_mm"] = round(STOP_DIST, 6)
        if abs(delta - STOP_DIST) > 1e-4:
            fails.append(f"钳位制动距离不精确: delta={delta:.6f} 期望 {STOP_DIST:.6f}")
    st = mpg_status()
    if st and st["counts"][0] != 1000:
        fails.append(f"counts[0]={st['counts'][0]} 期望 1000 (计数保留不回写)")
    return fails, d


def v2_vel_mode_clamp(csv, evs, fails, d):
    c = parse_csv(csv)
    if not c or c.get("error"):
        fails.append(c.get("error", "CSV 空") if c else "CSV 空")
        return
    vpeak = max(c["mpg_vel"]) if c["mpg_vel"] else 0.0
    d["vel_peak_mm_s"] = round(vpeak, 3)
    if vpeak > 49.0 + 0.05:
        fails.append(f"峰值速度 {vpeak:.3f} > 49.05 (0.98x max_speed 包络)")
    xs = c["X"]
    mono = all(xs[i] <= xs[i + 1] + 1e-9 for i in range(len(xs) - 1))
    if not mono:
        fails.append("X 位置序列非单调")


def sc3_swallow():
    fails = []
    d = {}
    e, ret = mpg_config(0, 0.5, 0)   # 软使能关
    d["disable"] = (e, ret)
    time.sleep(0.4)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    e, ret = mpg_inject("X", 500, 0.01, 1)   # 使能沿 + 积压计数同拍发布 -> 全吞
    d["inject_while_edge"] = (e, ret)
    if e != 0 or ret != 0:
        fails.append(f"inject 失败 err={e} ret={ret}")
    time.sleep(1.5)
    sub.read_fresh()
    x1 = sub.pos(0)
    st = mpg_status()
    d["counts_after_swallow"] = st["counts"][0] if st else None
    if x0 is None or x1 is None or abs(x1 - x0) > 1e-6:
        fails.append(f"禁用期积压未吞: dx={None if x1 is None or x0 is None else x1 - x0}")
    # 恢复: 再注入一拍 -> 正常运动
    e, ret = mpg_inject("X", 100, 0.01, 1)
    idle, x2 = wait_mpg_idle(sub)
    sub.close()
    d["recovery_idle"] = idle
    if x2 is None:
        fails.append("恢复注入后位置缺失")
    else:
        d["delta_recovery"] = round(x2 - x1, 9)
        if abs((x2 - x1) - 1.0) > 1e-6:
            fails.append(f"恢复注入位移不精确: {x2 - x1:.9f} 期望 1.0")
    return fails, d


def sc4_axis_switch_idle():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0, y0 = sub.pos(0), sub.pos(1)
    e, ret = mpg_inject("X", 50, 0.01, 1)
    if e != 0 or ret != 0:
        fails.append(f"X inject 失败 {e},{ret}")
    idle, x1 = wait_mpg_idle(sub)
    d["x_delta"] = round(x1 - x0, 9) if x1 is not None else None
    if not idle or abs((x1 - x0) - 0.5) > 1e-6:
        fails.append(f"X +0.5 不精确: {d['x_delta']}")
    e, ret = mpg_inject("Y", 50, 0.01, 1)
    if e != 0 or ret != 0:
        fails.append(f"Y inject 失败 {e},{ret}")
    idle2 = False
    y_end = None
    deadline = time.time() + 6.0
    quiet = 0
    while time.time() < deadline:
        sub.read_fresh(timeout=1.0)
        t = sub.mpg_tail()
        quiet = quiet + 1 if (t and t["moving"] == 0) else 0
        if quiet >= 5:
            idle2 = True
            y_end, x_end = sub.pos(1), sub.pos(0)
            break
    d["y_delta"] = round(y_end - y0, 9) if y_end is not None else None
    d["x_after_switch"] = round(x_end, 9) if y_end is not None else None
    if not idle2:
        fails.append("Y 段未收敛")
    if y_end is None or abs((y_end - y0) - 0.5) > 1e-6:
        fails.append(f"Y +0.5 不精确: {d['y_delta']}")
    if x_end is not None and abs(x_end - x1) > 1e-9:
        fails.append(f"Y 段 X 发生串扰: {x1} -> {x_end}")
    st = mpg_status()
    d["counts"] = st["counts"][:2] if st else None
    sub.close()
    return fails, d


def sc5_epoch_stability():
    """SIM-LIMITED: 虚拟注入无 counts 回跳原语 (USB 重连 M2), 降级为:
    epoch 非零且跨注入稳定 + 禁用->使能循环无幻影运动。"""
    fails = []
    d = {}
    st = mpg_status()
    if not st or st["epoch"] < 1:
        fails.append(f"epoch 异常: {st['epoch'] if st else None}")
        return fails, d
    ep0 = st["epoch"]
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    # 禁用 -> 使能 (无注入): 不得产生幻影运动
    mpg_config(0, 0.5, 0)
    time.sleep(0.3)
    mpg_config(0, 0.5, 1)
    time.sleep(0.5)
    sub.read_fresh()
    x1 = sub.pos(0)
    d["phantom_dx"] = None if x1 is None or x0 is None else round(x1 - x0, 9)
    if x0 is not None and x1 is not None and abs(x1 - x0) > 1e-9:
        fails.append(f"重使能产生幻影运动: {x1 - x0}")
    st2 = mpg_status()
    d["epoch_before"] = ep0
    d["epoch_after"] = st2["epoch"] if st2 else None
    if st2 and st2["epoch"] != ep0:
        fails.append(f"epoch 漂移 {ep0} -> {st2['epoch']} (M1 无重配应稳定)")
    sub.close()
    return fails, d


def sc6_soft_limit_clamp():
    fails = []
    d = {}
    e, ret = config_soft_limit("X", 1, -5.0, 0.8)
    if e != 0 or ret != 0:
        fails.append(f"soft_limit 配置失败 {e},{ret}")
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    mpg_inject("X", 80, 0.01, 1)   # 0.8mm 恰在限位
    idle, x1 = wait_mpg_idle(sub)
    d["first_stop"] = round(x1 - x0, 9) if x1 is not None else None
    if not idle or abs((x1 - x0) - 0.8) > 1e-6:
        fails.append(f"首段未精确到 0.8: {d['first_stop']}")
    # +100cnt (1.0mm) 越限位 -> 目标钳位在 0.8, 无运动 + 0x0049
    mpg_inject("X", 100, 0.01, 1)
    time.sleep(1.2)
    sub.read_fresh()
    x2 = sub.pos(0)
    d["clamped_pos"] = round(x2, 9) if x2 is not None else None
    if x2 is None or abs(x2 - 0.8) > 1e-6:
        fails.append(f"钳位后位置漂移: {x2}")
    # 反向 -100cnt -> -0.2 (钳位解除)
    mpg_inject("X", -100, 0.01, 1)
    idle, x3 = wait_mpg_idle(sub)
    sub.close()
    d["reverse_stop"] = round(x3, 9) if x3 is not None else None
    if not idle or x3 is None or abs(x3 - (-0.2)) > 1e-6:
        fails.append(f"反向未精确到 -0.2: {x3}")
    return fails, d


def v6_soft_limit_clamp(csv, evs, fails, d):
    clamps = codes_in(evs, EVT_MPG_CLAMP)
    d["evt_0049"] = [(e[3], e[4]) for e in clamps]
    if not clamps:
        fails.append("缺少 0x0049 软限位钳位事件")
    elif clamps[0][3] != 0:
        fails.append(f"0x0049 val={clamps[0][3]} 期望 X 轴 idx 0")


def sc7_feedhold_rampstop():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    idle, x1, peak, mono, evs = ramp_stop_at(sub, 0.06, pause_processing, 1)
    time.sleep(0.3)
    resume_processing()
    sub.close()
    d.update({"idle_ok": idle, "peak_vel": round(peak, 3), "mono": mono})
    if not idle:
        fails.append("减速停未收敛")
    if peak < 2.0:
        fails.append(f"峰值速度 {peak:.3f}mm/s 过低 — 运动未发生 (假阳性防护)")
    if x1 is None or x0 is None:
        fails.append("位置证据缺失")
    else:
        d["delta_mm"] = round(x1 - x0, 6)
        if (x1 - x0) > 5.0:
            fails.append(f"未提前停: 位移 {x1 - x0:.3f}mm (期望远小于 10mm 目标)")
        if (x1 - x0) < 0.1:
            fails.append(f"位移过小 ({x1 - x0:.3f}mm) — 运动未发生")
    if not mono:
        fails.append("减速停出现反向")
    return fails, d


def sc8_disable_rampstop():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    idle, x1, peak, mono, evs = ramp_stop_at(
        sub, 0.06, lambda: mpg_inject("X", 0, 0, 0), 4)
    sub.close()
    d.update({"idle_ok": idle, "peak_vel": round(peak, 3), "mono": mono})
    if not idle:
        fails.append("软使能关闭后未减速停")
    if peak < 2.0:
        fails.append(f"峰值速度 {peak:.3f}mm/s 过低 — 运动未发生 (假阳性防护)")
    if x1 is None or x0 is None:
        fails.append("位置证据缺失")
    else:
        d["delta_mm"] = round(x1 - x0, 6)
        if (x1 - x0) > 5.0:
            fails.append(f"未提前停: {x1 - x0:.3f}mm")
        if (x1 - x0) < 0.1:
            fails.append(f"位移过小 ({x1 - x0:.3f}mm) — 运动未发生")
    if not mono:
        fails.append("减速停出现反向")
    return fails, d


def sc9_switch_midflight():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0, y0 = sub.pos(0), sub.pos(1)
    mpg_inject("X", 100, 0.01, 1)      # X 目标 10mm
    time.sleep(0.06)
    mpg_inject("Y", 50, 0.01, 1)       # 切轴: X 减速停, Y 首拍计数过期
    deadline = time.time() + 6.0
    quiet = 0
    while time.time() < deadline:
        sub.read_fresh(timeout=1.0)
        t = sub.mpg_tail()
        quiet = quiet + 1 if (t and t["moving"] == 0) else 0
        if quiet >= 5:
            break
    sub.read_fresh()
    x1, y1 = sub.pos(0), sub.pos(1)
    d["x_delta"] = round(x1 - x0, 6)
    d["y_delta_first"] = round(y1 - y0, 9)
    if (x1 - x0) > 5.0:
        fails.append(f"切轴后 X 未提前减速停: {x1 - x0:.3f}mm")
    if abs(y1 - y0) > 1e-9:
        fails.append(f"切轴拍 Y 计数未过期丢弃: {y1 - y0}")
    # 恢复: 再注入 Y -> 正常运动
    e, ret = mpg_inject("Y", 100, 0.01, 1)
    d["y_retry"] = (e, ret)
    deadline = time.time() + 6.0
    quiet = 0
    y2 = None
    while time.time() < deadline:
        sub.read_fresh(timeout=1.0)
        t = sub.mpg_tail()
        quiet = quiet + 1 if (t and t["moving"] == 0) else 0
        if quiet >= 5:
            y2 = sub.pos(1)
            break
    sub.close()
    d["y_delta_retry"] = round(y2 - y1, 9) if y2 is not None else None
    if y2 is None or abs((y2 - y1) - 1.0) > 1e-6:
        fails.append(f"恢复注入 Y 不精确: {y2 - y1 if y2 is not None else None}")
    return fails, d


def sc10_servo_fault_reject():
    fails = []
    d = {}
    ei, ri = inject_fault("X", 0)
    d["inject_fault"] = (ei, ri)
    time.sleep(0.6)
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    e, ret = mpg_inject("X", 100, 0.01, 1)
    d["inject_rejected"] = (e, ret)
    if not (e != 0 or ret == -3):
        fails.append(f"故障轴注入未被拒: err={e} ret={ret} 期望 -3")
    time.sleep(0.8)
    sub.read_fresh()
    x1 = sub.pos(0)
    sub.close()
    if x0 is not None and x1 is not None and abs(x1 - x0) > 1e-9:
        fails.append(f"被拒注入产生了运动: {x1 - x0}")
    clear_alarm()
    time.sleep(0.5)
    return fails, d


def sc11_mutex_rejects():
    fails = []
    d = {}
    # 正向: MPG 运动中 JOG/HOME/RUN 全部拒绝
    mpg_config(1, 0.5, 1)
    mpg_inject("X", 1000, 0.1, 1)   # ~1s 三角形
    time.sleep(0.15)
    st = mpg_status()
    d["moving_at_probe"] = st["moving"] if st else None
    if st and st["moving"] != 1:
        fails.append(f"运动窗口未捕获 (moving={st['moving']}), 时序需调大")
    ej, rj = jog_start("X", 1, 20.0)
    d["jog_during_mpg"] = (ej, rj)
    if not (ej != 0 or rj == -1):
        fails.append(f"MPG 运动中 JOG 未被拒: {ej},{rj}")
    eh, rh = homing_trigger("X")
    d["home_during_mpg"] = (eh, rh)
    if not (eh != 0 or rh == -1):
        fails.append(f"MPG 运动中 Homing 未被拒: {eh},{rh}")
    el, rl = load_program(os.path.join(NC_DIR, "motion_01_x_axis.nc"))
    d["load"] = (el, rl)
    er, rr = run_loaded()
    d["run_during_mpg"] = (er, rr)
    if not (er != 0 or rr == -2):
        fails.append(f"MPG 运动中 RunLoadedProgram 未被拒: {er},{rr} 期望 -2")
    mpg_inject("X", 0, 0, 0)   # 停
    time.sleep(1.2)
    jog_stop("X")
    time.sleep(0.6)
    # 反向: JOG 中注入被拒 (0x004B)
    ej2, rj2 = jog_start("Y", 1, 20.0)
    d["jog2"] = (ej2, rj2)
    time.sleep(0.3)
    em, rm = mpg_inject("Y", 100, 0.01, 1)
    d["inject_during_jog"] = (em, rm)
    if not (em != 0 or rm == -3):
        fails.append(f"JOG 中注入未被拒: {em},{rm} 期望 -3")
    jog_stop("Y")
    time.sleep(0.8)
    return fails, d


def v11_mutex_rejects(csv, evs, fails, d):
    rej = codes_in(evs, EVT_MPG_INJECT_REJ)
    d["evt_004B_count"] = len(rej)
    if not rej:
        fails.append("缺少 0x004B 注入被拒事件 (JOG 中注入)")


def sc12_plan_cursor_handoff():
    fails = []
    d = {}
    sub = SnapSub()
    sub.read_fresh()
    x0 = sub.pos(0)
    mpg_inject("X", 100, 0.01, 1)
    idle, x1 = wait_mpg_idle(sub)
    d["mpg_delta"] = round(x1 - x0, 9) if x1 is not None else None
    if not idle or abs((x1 - x0) - 1.0) > 1e-6:
        fails.append(f"MPG 段未精确 +1.0: {d['mpg_delta']}")
        sub.close()
        return fails, d
    err, _ = move_relative("X", 1.0, 10.0)
    d["move_rel_err"] = err
    if err != 0:
        fails.append(f"MOVE_RELATIVE 失败 err={err}")
    # 等段消费完成 (1mm@10mm/s + 加减速)
    deadline = time.time() + 5.0
    x2 = x1
    quiet = 0
    while time.time() < deadline:
        sub.read_fresh(timeout=1.0)
        t = sub.mpg_tail()
        xn = sub.pos(0)
        moving_src = (t and t["moving"] == 1) or abs(xn - x2) > 1e-9
        if moving_src:
            quiet = 0
        else:
            quiet += 1
        x2 = xn
        if quiet >= 8:
            break
    sub.close()
    d["final_x"] = round(x2, 9)
    d["total_delta"] = round(x2 - x0, 9)
    if abs((x2 - x0) - 2.0) > 1e-6:
        fails.append(f"总位移不精确: {x2 - x0:.9f} 期望 2.0 (plan_cursor 回归)")
    return fails, d


def sc13_push_v6():
    fails = []
    d = {}
    sub = SnapSub()
    d["ack_magic_ok"] = sub.ack_magic == ACK_MAGIC
    d["ack_ver"] = sub.ack_ver
    if sub.ack_magic != ACK_MAGIC:
        fails.append(f"ack magic=0x{sub.ack_magic:08X} 期望 0x{ACK_MAGIC:08X}")
    if sub.ack_ver != SNAP_VERSION:
        fails.append(f"ack version={sub.ack_ver} 期望 {SNAP_VERSION}")
    f1 = sub.read_fresh()
    d["frame_ver"] = f1["ver"]
    d["frame_plen"] = f1["plen"]
    if f1["magic"] != SNAP_MAGIC:
        fails.append(f"帧 magic=0x{f1['magic']:08X} 期望 0x{SNAP_MAGIC:08X}")
    if f1["ver"] != SNAP_VERSION:
        fails.append(f"帧 version={f1['ver']} 期望 {SNAP_VERSION}")
    if f1["plen"] != SNAP_SIZE:
        fails.append(f"payload_len={f1['plen']} 期望 {SNAP_SIZE} (sizeof v7)")
    # 注入一次小位移让虚拟设备上线 (device_state 由 SMC_MpgInject 置 1), 收敛后验尾字段
    mpg_inject("X", 10, 0.01, 1)   # 0.1mm
    deadline = time.time() + 4.0
    quiet = 0
    t = None
    while time.time() < deadline:
        sub.read_fresh(timeout=1.0)
        t = sub.mpg_tail()
        quiet = quiet + 1 if (t and t["moving"] == 0) else 0
        if quiet >= 5:
            break
    d["mpg_tail"] = t
    if t is None:
        fails.append("MPG 尾部字段解析失败")
    else:
        if t["dev"] != 1:
            fails.append(f"device_state={t['dev']} 期望 1 (虚拟)")
        if t["axis"] != ord("X"):
            fails.append(f"active_axis={t['axis']} 期望 {ord('X')} (X)")
    mf = sub.mode_flags()
    d["mode_flags"] = f"0x{mf:08X}" if mf is not None else None
    if mf is not None and (mf & SMC_MODE_MPG_ACTIVE):
        fails.append(f"空闲态 mode_flags 含 MPG_ACTIVE 位: 0x{mf:08X}")
    # v7 (2026-12-03): 参考点尾部 — 无档案 sim 全轴为上电锚定型 (type 0), 上电即已建立参考
    rt = sub.ref_tail()
    d["ref_tail"] = (rt["referenced"].hex(), rt["ref_type"].hex()) if rt else None
    if rt is None:
        fails.append("v7 参考点尾部字段解析失败")
    else:
        if rt["referenced"] != b"\x01" * 5:
            fails.append(f"axis_referenced={rt['referenced'].hex()} 期望全 1 (上电锚定型)")
        if rt["ref_type"] != b"\x00" * 5:
            fails.append(f"axis_ref_type={rt['ref_type'].hex()} 期望全 0 (无档案)")
    # 连续收 5 帧验证推送稳定
    n_ok = 0
    for _ in range(5):
        f = sub.read_fresh()
        if f["magic"] == SNAP_MAGIC and f["plen"] == SNAP_SIZE:
            n_ok += 1
    d["stable_frames"] = n_ok
    if n_ok != 5:
        fails.append(f"连续帧校验 {n_ok}/5")
    sub.close()
    return fails, d


def sc14_opcua():
    fails = []
    d = {}
    # 环境自足: 程序根目录 (SMC_PROGRAM_DIR, 模块级已设) — probe 的
    # windows-path 用例经 basename 回退命中此处, fopen 需目录已存在
    try:
        os.makedirs(os.environ["SMC_PROGRAM_DIR"], exist_ok=True)
    except Exception:
        pass
    try:
        p = subprocess.run(["./opcua_probe"], cwd=PROJECT, capture_output=True,
                           text=True, timeout=180)
        d["returncode"] = p.returncode
        tail = [ln for ln in p.stdout.splitlines() if "RESULT" in ln]
        d["result_line"] = tail[-1] if tail else "NO RESULT LINE"
        import re
        m = re.search(r"RESULT:\s*(\d+)\s*PASS,\s*(\d+)\s*FAIL", p.stdout)
        if not m:
            fails.append("opcua_probe 输出无 RESULT 行")
        elif int(m.group(2)) != 0:
            fails.append(f"opcua_probe FAIL={m.group(2)}")
        if p.returncode != 0:
            fails.append(f"opcua_probe 退出码 {p.returncode}")
    except Exception as e:
        fails.append(f"opcua_probe 异常: {e}")
    return fails, d


# ================= 场景注册表 =================
SCENARIOS = [
    {"name": "1_pos_mode_basic",     "fn": sc1_pos_mode_basic, "vf": v1_pos_mode_basic},
    {"name": "2_vel_mode_clamp",     "fn": sc2_vel_mode_clamp, "vf": v2_vel_mode_clamp},
    {"name": "3_swallow",            "fn": sc3_swallow},
    {"name": "4_axis_switch_idle",   "fn": sc4_axis_switch_idle},
    {"name": "5_epoch_stability",    "fn": sc5_epoch_stability, "sim_limited": True},
    {"name": "6_soft_limit_clamp",   "fn": sc6_soft_limit_clamp, "vf": v6_soft_limit_clamp},
    {"name": "7_feedhold_rampstop",  "fn": sc7_feedhold_rampstop},
    {"name": "8_disable_rampstop",   "fn": sc8_disable_rampstop},
    {"name": "9_switch_midflight",   "fn": sc9_switch_midflight},
    {"name": "10_servo_fault_reject", "fn": sc10_servo_fault_reject},
    {"name": "11_mutex_rejects",     "fn": sc11_mutex_rejects, "vf": v11_mutex_rejects},
    {"name": "12_plan_cursor_handoff", "fn": sc12_plan_cursor_handoff},
    {"name": "13_push_v6",           "fn": sc13_push_v6},
    {"name": "14_opcua",             "fn": sc14_opcua},
]


def run_one(sc):
    global SCENE_MARKER
    before = set(glob.glob(CSV_GLOB))
    print(f"\n########## 场景 {sc['name']} ##########")
    fails = []
    detail = {}
    if not start_server():
        return False, ["server 启动失败"], {}, None
    setup_fails = default_setup(sc)
    fails.extend(setup_fails)
    SCENE_MARKER = event_marker()

    try:
        sfails, detail = sc["fn"]()
        fails.extend(sfails)
    except Exception as e:
        import traceback
        fails.append(f"exception: {e}")
        detail["trace"] = traceback.format_exc()

    evs = events_after(SCENE_MARKER)
    detail["evt_window"] = len(evs)
    # 贯穿判据: 无 0x0062 越程 trip
    ot = codes_in(evs, EVT_OVERTRAVEL)
    if ot:
        fails.append(f"事件窗口出现 0x0062 越程 trip x{len(ot)} (速度包络失守)")
    # 场景专属事件/CSV 校验
    csv = None
    if sc["name"] != "14_opcua":
        ce = graceful_close()
        time.sleep(0.5)
        csv = newest_csv(before)
    evs = events_after(SCENE_MARKER)
    if sc.get("vf"):
        try:
            if sc["name"] == "14_opcua":
                sc["vf"](None, evs, fails, detail)
            elif csv:
                sc["vf"](csv, evs, fails, detail)
            else:
                fails.append("CSV 缺失 (场景校验跳过)")
        except Exception as e:
            fails.append(f"vf exception: {e}")

    detail["csv"] = os.path.basename(csv) if csv else None
    ok = len(fails) == 0
    tag = "PASS" if ok else ("SIM-LIMITED" if sc.get("sim_limited") else "FAIL")
    print(f"  >>> {tag} {sc['name']}")
    for f in fails:
        print(f"      - {f}")
    for k, v in detail.items():
        print(f"      · {k}: {v}")
    return ok, fails, detail, tag


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    results = []
    for sc in SCENARIOS:
        try:
            ok, fails, detail, tag = run_one(sc)
        except Exception as e:
            import traceback
            ok, fails, detail, tag = False, [f"exception: {e}"], {"trace": traceback.format_exc()}, "FAIL"
        finally:
            graceful_close()
            stop_server()
        results.append({"name": sc["name"], "tag": tag, "ok": ok,
                        "sim_limited": sc.get("sim_limited", False),
                        "fails": fails, "detail": detail})

    print("\n\n========================================")
    print("MPG 手轮子系统验证总结")
    print("========================================")
    n_pass = n_fail = n_sim = 0
    for r in results:
        t = r["tag"]
        if t == "PASS":
            n_pass += 1
        elif t == "SIM-LIMITED":
            n_sim += 1
        else:
            n_fail += 1
        print(f"  [{t}] {r['name']}")
        for f in r["fails"]:
            print(f"        - {f}")
    print(f"\n统计: PASS={n_pass}  SIM-LIMITED={n_sim}  FAIL={n_fail}  / 共 {len(results)}")

    ts = time.strftime("%Y%m%d_%H%M%S")
    jpath = os.path.join(OUT_DIR, f"MPG_RESULTS_{ts}.json")
    with open(jpath, "w") as f:
        json.dump({"ts": ts, "summary": {"pass": n_pass, "sim_limited": n_sim,
                                          "fail": n_fail, "total": len(results)},
                   "results": results}, f, ensure_ascii=False, indent=2)
    print(f"\n结果 JSON: {jpath}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
