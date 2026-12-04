"""Temporary read-only SSH agent: robotd subscription or guarded inactive IMU READ.

Nothing is installed. No service or actuator commands are issued. Exclusive UART
access is best effort against unrelated privileged tools; see the user guide.
"""
import argparse
from contextlib import contextmanager
from functools import partial
import hashlib
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import time
from servo_live import ServoReader

PORT = "/dev/ttyS2"
CGROUP = Path("/sys/fs/cgroup/system.slice/robotd.service/cgroup.procs")
DECODER = "/usr/local/bin/duckimu"


class SourceBusy(RuntimeError):
    pass


def emit(value):
    print(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")), flush=True)


def service_state():
    result = subprocess.run(["systemctl", "show", "robotd", "--property=ActiveState", "--property=MainPID"],
                            capture_output=True, text=True, timeout=3)
    if result.returncode:
        return "unknown", -1
    props = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    try:
        return props.get("ActiveState", "unknown"), int(props.get("MainPID", "-1"))
    except ValueError:
        return "unknown", -1


def choose_source(requested, state, pid):
    if requested == "robotd":
        return "robotd"
    if state == "active":
        return "robotd" if requested == "auto" else "wait"
    if state == "inactive" and pid == 0:
        return "direct"
    return "wait"


def no_daemon_process():
    try:
        if CGROUP.read_text().strip():
            raise SourceBusy("robotd 出现运行进程，释放串口")
    except FileNotFoundError:
        pass


def require_inactive():
    state, pid = service_state()
    if state != "inactive" or pid != 0:
        raise SourceBusy(f"直读要求 robotd 完全停止；当前 {state}, PID={pid}")
    no_daemon_process()


def uart_owners(port=PORT, ignore_pid=None):
    target = os.path.realpath(port)
    owners = []
    for process in Path("/proc").iterdir():
        if not process.name.isdecimal() or int(process.name) == ignore_pid:
            continue
        try:
            for fd in (process / "fd").iterdir():
                try:
                    if os.path.realpath(fd) == target:
                        owners.append(int(process.name))
                        break
                except FileNotFoundError:
                    pass
        except (FileNotFoundError, ProcessLookupError):
            pass
        # Permission errors fail closed: an unseen owner cannot be ruled out.
    return owners


@contextmanager
def direct_bus():
    require_inactive()
    owners = uart_owners()
    if owners:
        raise SourceBusy("串口正在被其他进程占用: " + str(owners))
    import fcntl
    import termios
    module = runpy.run_path(DECODER, run_name="imu_viewer_decoder")
    if module.get("READ_ADDR") != 56 or module.get("READ_LEN") != 15 or module.get("IMU_ID") != 200:
        raise SourceBusy("板端 duckimu 与当前替换板的 56/15 协议不匹配")
    fd = None
    exclusive = False
    with open("/run/lock/duck-imu-live.lock", "a") as lease:
        try:
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise SourceBusy("已有另一份 IMU 直读采集") from None
            require_inactive()
            if uart_owners():
                raise SourceBusy("串口在检查期间被占用")
            fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            exclusive = True
            require_inactive()
            if uart_owners(ignore_pid=os.getpid()):
                raise SourceBusy("串口存在其他读取者，取消直读")
            a = termios.tcgetattr(fd)
            a[0] = a[1] = a[3] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B1000000
            a[6][termios.VMIN] = a[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, a)
            bus = module["Bus"].__new__(module["Bus"])
            bus.fd = fd
            yield bus, module
        finally:
            if fd is not None:
                try:
                    if exclusive:
                        fcntl.ioctl(fd, termios.TIOCNXCL)
                finally:
                    os.close(fd)
            fcntl.flock(lease, fcntl.LOCK_UN)


def direct_message(raw, decode, mount, state, now):
    diag = {"raw_hex": raw.hex() if raw is not None else None,
            "counter": raw[12] if raw is not None else None,
            "firmware_status": raw[13] if raw is not None else None}
    decoded = decode(raw[:12], mount, state.get("quat")) if raw is not None else None
    live = bool(decoded and decoded["quat_live"])
    diag["quat_live"] = live
    diag["counter_changed"] = raw is not None and (state.get("counter") != raw[12])
    imu = None
    if live:
        state["quat"] = decoded["quat"]
        imu = {"gyro": decoded["gyro"], "quat": decoded["quat"]}
    if raw is not None:
        state["counter"] = raw[12]
    return {"jsonrpc": "2.0", "method": "robot.state", "params": {
        "t": now, "t_ns": int(now * 1e9), "imu_source": "direct", "imu": imu,
        "imu_diagnostics": diag}}


def direct_loop(hz):
    with direct_bus() as (bus, module):
        calibration = module["load_gyro_calibration"]()
        decode = partial(module["decode_block"],
                         gyro_bias_sensor_rad_s=calibration["gyro_bias_sensor_rad_s"])
        emit({"kind": "source", "source": "direct", "detail": "IMU 直读；robotd 未运行",
              "decoder_sha256": hashlib.sha256(Path(DECODER).read_bytes()).hexdigest(),
              "gyro_calibration": calibration})
        state = {}
        servos = ServoReader(bus.fd, no_daemon_process)
        next_servos = 0
        next_tick = time.monotonic()
        checked = next_tick
        while True:
            no_daemon_process()
            if time.monotonic() - checked >= .5:
                require_inactive()
                if uart_owners(ignore_pid=os.getpid()):
                    raise SourceBusy("检测到其他串口读取者，释放串口")
                checked = time.monotonic()
            raw = bus.read_block(retries=1)
            emit(direct_message(raw, decode, module["MOUNTS"]["default"], state, time.monotonic()))
            if time.monotonic() >= next_servos:
                emit(servos.snapshot())
                next_servos = time.monotonic() + .1
            next_tick += 1 / hz
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()


def forward_robotd(hz):
    emit({"kind": "source", "source": "robotd", "detail": "通过 robotd 状态订阅读取"})
    proc = subprocess.Popen(["robotctl", "monitor", "--json", "--hz", str(hz)],
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True, encoding="utf-8")
    try:
        for line in proc.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
        proc.wait(timeout=2)
        raise SourceBusy("robotd 状态订阅结束，重新检测来源")
    finally:
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill(); proc.wait(timeout=2)
        proc.stdout.close()


def run(requested="auto", hz=50, once=False):
    while True:
        source = "wait"
        try:
            state, pid = service_state()
            source = choose_source(requested, state, pid)
            if source == "robotd":
                forward_robotd(hz)
            elif source == "direct":
                direct_loop(hz)
            else:
                raise SourceBusy(f"等待安全的数据来源；robotd={state}, PID={pid}")
        except (OSError, RuntimeError, subprocess.SubprocessError) as e:
            emit({"kind": "source_wait", "source": source, "detail": str(e)})
        if once:
            return
        time.sleep(1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", choices=["auto", "robotd", "direct"], default="auto")
    parser.add_argument("--hz", type=int, default=50)
    args = parser.parse_args()
    if not 1 <= args.hz <= 100:
        parser.error("hz must be 1..100")
    def end(signum, frame):
        raise SystemExit(0)
    for name in ("SIGHUP", "SIGTERM", "SIGINT"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), end)
    try:
        run(args.source, args.hz)
    except (BrokenPipeError, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
