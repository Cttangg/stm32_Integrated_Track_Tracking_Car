"""SpinTest串口采集或日志提取；两轮同时采样，停车后回放，不使用ST-LINK。"""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path
import time

SPEED_TO_MM_S = .02917193178


class ReplayNeeded(ValueError):
    """传输不完整，可重读冻结的记录，不需要重复运动。"""


def frame(line):
    if not line.startswith("fw:"):
        return None
    parts = line[3:].strip().split(",")
    if len(parts) != 10:
        return None
    try:
        values = [int(x) for x in parts]
    except ValueError:
        return None
    return values


class Capture:
    def __init__(self, sequence=None):
        self.sequence = sequence
        self.header = None
        self.points = []
        self.reason = None
        self.replays = 0
        self.status = []
        self.status_timeouts = 0

    def accept(self, values):
        kind, seq = values[:2]
        if self.sequence is not None and seq != self.sequence:
            return
        if kind == 3:
            self.status.append(values)
            return
        if kind in (0, 5, 6):
            if values[2:4] != [256, 1]:
                raise ValueError("记录容量或周期不匹配")
            self.header = dict(sequence=seq, mode={0: "pair", 5: "wheel1", 6: "wheel2"}[kind],
                capacity=values[2], period_ms=values[3],
                from_milli=values[4], to_milli=values[5],
                kp_milli=[values[6], values[8]], ki_milli=[values[7], values[9]])
            self.points, self.reason = [], None
        elif self.header is not None and seq == self.header["sequence"]:
            if kind == 1:
                if values[2] != len(self.points) or len(self.points) >= 256:
                    raise ReplayNeeded("采样序号缺失、重复或越界；可用spin_dump重新回放")
                target = self.header["to_milli"]
                expected = {"pair": [target, -target], "wheel1": [target, 0], "wheel2": [0, target]}[self.header["mode"]]
                if values[4:6] != expected:
                    raise ValueError("目标与试验模式不符")
                if self.points and values[3] < self.points[-1][3]:
                    raise ValueError("板上采样时间倒退")
                self.points.append(values)
            elif kind == 2:
                if values[2] != len(self.points):
                    raise ReplayNeeded("结束帧计数与已收到样本不符")
                if values[3] == 0 and len(self.points) != self.header["capacity"]:
                    raise ReplayNeeded("正常结束却未收到完整记录")
                self.reason = values[3]

    def save(self, output, error=None):
        output.parent.mkdir(parents=True, exist_ok=True)
        fields = ["sequence", "index", "time_ms", "target_left_milli", "target_right_milli",
            "left_milli", "right_milli", "left_pwm", "right_pwm", "left_mm_s", "right_mm_s", "body_mm_s"]
        with output.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(fields)
            for v in self.points:
                writer.writerow([v[1], v[2], v[3], *v[4:10],
                    round(v[6]*SPEED_TO_MM_S, 4), round(v[7]*SPEED_TO_MM_S, 4),
                    round((v[6]+v[7])*SPEED_TO_MM_S/2, 4)])
        statuses = [v for v in self.status if self.header and v[1] == self.header["sequence"]]
        origins = [v[5] - (v[3]-1) for v in statuses if v[2] == 3 and 0 < v[3] < 256]
        origin = round(statistics.median(origins)) if origins else None
        with output.with_name(output.stem+"_live.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["sequence", "state", "board_ms", "time_ms", *fields[3:]])
            for v in statuses:
                target = self.header["to_milli"] if v[2] == 3 else self.header["from_milli"] if v[2] == 2 else 0
                targets = {"pair": [target, -target], "wheel1": [target, 0], "wheel2": [0, target]}[self.header["mode"]]
                writer.writerow([v[1], v[2], v[5], v[5]-origin if origin is not None else "", *targets,
                    *v[6:10], round(v[6]*SPEED_TO_MM_S, 4), round(v[7]*SPEED_TO_MM_S, 4),
                    round((v[6]+v[7])*SPEED_TO_MM_S/2, 4)])
        metadata = dict(header=self.header, samples=len(self.points), reason=self.reason,
            error=error, replays=self.replays, complete=self.reason == 0 and len(self.points) == 256)
        gaps = [b[5]-a[5] for a,b in zip(statuses,statuses[1:]) if b[5]>=a[5]]
        metadata.update(live_samples=len(statuses), live_origin_estimate_ms=origin,
            live_requested_period_ms=50, live_observed_mean_gap_ms=round(statistics.mean(gaps), 2) if gaps else None,
            status_write_timeouts=self.status_timeouts)
        output.with_suffix(".json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        return metadata


def extract(lines, capture):
    pending_replay = None
    for line in lines:
        value = frame(line.strip())
        if value is None:
            continue
        if pending_replay is not None:
            if value[0] in (0, 5, 6) and value[1] == capture.header["sequence"]:
                pending_replay = None
            else:
                continue
        try:
            capture.accept(value)
        except ReplayNeeded as exc:
            capture.replays += 1
            pending_replay = exc
    if pending_replay is not None:
        raise pending_replay


def live(args, capture, raw):
    import serial
    # Windows虚拟串口关闭后可能短暂拒绝重开；仅重试打开，不重复运动命令。
    for attempt in range(5):
        try:
            connection = serial.Serial(args.port, 115200, timeout=.05, write_timeout=1)
            break
        except (serial.SerialException, OSError):
            if attempt == 4:
                raise
            time.sleep(.3)
    with connection:
        pending = bytearray()

        def send(text):
            connection.write((text+"\n").encode("ascii"))
            connection.flush()

        def read():
            pending.extend(connection.read(connection.in_waiting or 1))
            while b"\n" in pending:
                line, _, rest = pending.partition(b"\n")
                pending[:] = rest
                raw.write(line+b"\n")
                value = frame(line.decode("ascii", errors="replace").strip())
                if value is not None:
                    yield value

        try:
            # 等待上一条记录回放结束；只用串口，不假设存在SWD复位后备。
            send("\nstop")
            deadline = time.monotonic()+args.timeout
            last_query = 0
            idle = False
            while time.monotonic() < deadline and not idle:
                if time.monotonic()-last_query > .25:
                    send("spin_status")
                    last_query = time.monotonic()
                for value in read():
                    if value[0] == 3 and value[2] == 0:
                        idle = True
                        break
            if not idle:
                raise TimeoutError("未收到空闲状态；请确认烧录的是SpinTest固件")
            start = round(args.from_mm/SPEED_TO_MM_S)
            target = round(args.to_mm/SPEED_TO_MM_S)
            command = f"wheel{args.motor}_step" if args.motor else "spin_step"
            send(f"{command} {start} {target} {args.hold_ms}")
            deadline = time.monotonic()+args.timeout
            waiting_header = False
            next_status = time.monotonic()+.05
            poll_status = True
            while time.monotonic() < deadline:
                if poll_status and capture.header is None and time.monotonic() >= next_status:
                    try:
                        send("spin_status")
                    except serial.SerialTimeoutException:
                        # 状态查询并非采集前提；停止查询，继续接收限时试验的回放。
                        capture.status_timeouts += 1
                        poll_status = False
                    next_status = time.monotonic()+.05
                for value in read():
                    if value[0] == 4:
                        raise RuntimeError(f"固件拒绝命令，错误码{value[2]}")
                    if value[0] == 3 and value[2] == 1:
                        capture.sequence = value[1]
                    if waiting_header:
                        if value[0] in (0, 5, 6) and value[1] == capture.header["sequence"]:
                            waiting_header = False
                        else:
                            continue
                    try:
                        capture.accept(value)
                    except ReplayNeeded:
                        if capture.header is None or capture.replays >= 2:
                            raise
                        capture.replays += 1
                        send("spin_dump")
                        waiting_header = True
                        deadline = time.monotonic()+args.timeout
                        continue
                    if capture.reason is not None:
                        return
            raise TimeoutError("记录回放超时；板上仍会按试验期限自动停机，可用spin_dump重读")
        finally:
            try:
                send("\nstop")
            except (serial.SerialException, OSError):
                pass  # 板上试验期限不依赖此停止命令是否送达。


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="COM19")
    p.add_argument("--motor", type=int, choices=(1, 2), help="单轮试验；不指定则两轮等幅反向")
    p.add_argument("--from-mm", type=float, default=0)
    p.add_argument("--to-mm", type=float, default=100)
    p.add_argument("--hold-ms", type=int, default=300)
    p.add_argument("--timeout", type=float, default=20)
    p.add_argument("--input", type=Path, help="仅离线提取串口日志，不打开串口")
    p.add_argument("--sequence", type=int, help="离线提取指定试验编号")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    speed_limit = 700 if args.motor else 200
    if not args.input and (not all(math.isfinite(v) for v in (args.from_mm, args.to_mm, args.timeout))
            or max(abs(args.from_mm), abs(args.to_mm)) > speed_limit
            or args.from_mm == args.to_mm or args.from_mm*args.to_mm < 0
            or not 256 <= args.hold_ms <= 5000 or not 8 <= args.timeout <= 60):
        p.error(f"当前模式速度限于±{speed_limit} mm/s且不可直接反转，保持256..5000 ms，超时8..60 s")
    capture = Capture(args.sequence)
    error = None
    try:
        if args.input:
            extract(args.input.read_text(encoding="utf-8-sig", errors="replace").splitlines(), capture)
        else:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.with_suffix(".log").open("wb") as raw:
                live(args, capture, raw)
        if capture.reason is None:
            raise ValueError("未收到结束帧，数据不完整")
        if capture.reason != 0:
            raise RuntimeError(f"试验中止，板上原因码{capture.reason}")
    except (Exception, KeyboardInterrupt) as exc:
        error = str(exc) or "用户中断"
    result = capture.save(args.out, error)
    print(json.dumps(result, ensure_ascii=False))
    if error:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
