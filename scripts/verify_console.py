"""Linux PTY smoke test. Uses only simulated drives and a disposable profile."""
import os
import pathlib
import pty
import re
import select
import subprocess
import tempfile
import time
from contextlib import contextmanager

BIN = pathlib.Path(__file__).resolve().parents[1] / "cnc_test"
PROFILE = """[general]
version=1
axis_order=X,Y,Z,C,B
[axis.X]
ref_type=1
soft_limit_enable=1
soft_limit_neg=-300
soft_limit_pos=300
[limit_src]
x_pos_slave=7
x_pos_input=gl10_ch3
x_pos_level=high
x_pos_stop_distance=15
"""


@contextmanager
def console(path):
    master, slave = pty.openpty()
    proc = subprocess.Popen([BIN, "sim", "hw"], cwd=path.parent,
                            env=dict(os.environ, SMC_MACHINE_PROFILE=str(path)),
                            stdin=slave, stdout=slave, stderr=slave)
    os.close(slave)

    def exchange(keys="", until="选择> "):
        os.write(master, keys.encode())
        data = b""
        deadline = time.monotonic() + 12
        while until.encode() not in data:
            if time.monotonic() > deadline:
                raise TimeoutError(data[-3000:].decode(errors="replace"))
            if select.select([master], [], [], .2)[0]:
                data += os.read(master, 65536)
        result = data.decode(errors="replace")
        print(result, flush=True)
        return result

    try:
        yield exchange
        os.write(master, b"0\n")
        assert proc.wait(timeout=10) == 0
    finally:
        os.close(master)
        if proc.poll() is None:
            proc.kill()
            proc.wait()


def ready(cmd):
    cmd("15\n7 1 0\n")
    time.sleep(.4)
    cmd("13\n")
    time.sleep(.5)


def pulse(cmd):
    return int(re.search(r"X 站5 raw=(-?\d+)", cmd("8\n"))[1])


def run(path):
    path.write_text(PROFILE)
    with console(path) as cmd:
        boot = cmd()
        for axis, ppu in zip("XYZCB", (10000, 10000, 1000, 2777.7778, 2777.7778)):
            assert f"{axis} PPU={ppu:.4f}" in boot
        ready(cmd)
        assert "主减从=0" in cmd("9\n")
        cmd("10\nX 5\n", "SET 确认")
        assert "标定结果=0" in cmd("SET\n")
    with console(path) as cmd:
        cmd()
        ready(cmd)
        assert "referenced=1 calibrated=1 G53指令=5" in cmd("11\n")
        initial = pulse(cmd)
        cmd("15\n7 1 4\n")
        time.sleep(.4)
        cmd("7\n", "X+ 触发")
        cmd("\n")
        cmd("13\n")
        time.sleep(.3)
        for direction, continuous in ((1, False), (-1, False), (-1, True)):
            cmd(f"14\nX {direction} 1\n", "连发退限")
            time.sleep(.1)
            if continuous:
                for _ in range(12):
                    cmd("r", "")
                    time.sleep(.05)
                result = cmd("q")
            else:
                result = cmd("rr")
            time.sleep(.4)
            pos = pulse(cmd)
            if direction == 1:
                assert "退限被拒绝" in result and pos == initial
            elif continuous:
                assert pulse_after_timeout - pos > 2000
                time.sleep(.3)
                assert pulse(cmd) == pos
            else:
                assert 0 < initial - pos < 2200
                pulse_after_timeout = pos
                time.sleep(.3)
                assert pulse(cmd) == pos
        cmd("15\n7 1 0\n")
        time.sleep(.2)
        cmd("13\n")
        time.sleep(.2)
        assert "X+ 正常" in cmd("12\n")
    print("PASS console")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(pathlib.Path(tmp) / "console.ini")
