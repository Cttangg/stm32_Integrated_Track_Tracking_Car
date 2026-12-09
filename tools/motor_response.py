"""悬空调试用：有界单轮阶跃，串口记录及停止保护；依赖 pyserial。"""
import argparse
import csv
import json
import math
import os
import subprocess
from pathlib import Path
import statistics
import time
import serial


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="COM19")
    ap.add_argument("--motor", type=int, choices=[1, 2], required=True)
    ap.add_argument("--mode", choices=["duty", "speed"], default="duty")
    ap.add_argument("--value", type=int, required=True)
    ap.add_argument("--kp", type=int, default=100000)
    ap.add_argument("--ki", type=int, default=5000000)
    ap.add_argument("--start-target", type=int, default=0, help="speed模式先稳定到该目标，再执行运行中阶跃")
    ap.add_argument("--current-gains", action="store_true", help="不发送pi命令，使用设备当前RAM参数")
    ap.add_argument("--seconds", type=float, default=1.2)
    ap.add_argument("--pwm-limit", type=int, default=350)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not 0.1 <= a.seconds <= 5 or not 1 <= a.pwm_limit <= 1000:
        ap.error("seconds必须在0.1..5，pwm-limit必须在1..1000")
    bound = a.pwm_limit if a.mode == "duty" else 100000
    if not 0 < abs(a.value) <= bound or not 0 <= a.kp <= 1000000 or not 0 <= a.ki <= 100000000:
        ap.error("测试目标或增益超出范围")
    if a.start_target and (a.mode != "speed" or abs(a.start_target) > 100000 or
                           a.start_target * a.value <= 0 or a.start_target == a.value):
        ap.error("起始速度必须为同向且不同于目标的合法speed目标")
    a.out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    began = time.monotonic()
    failure = None
    for attempt in range(5):
        try:
            connection = serial.Serial(a.port, 115200, timeout=0.02, write_timeout=0.3)
            break
        except serial.SerialException:
            if attempt == 4:
                raise
            time.sleep(0.3)
    with connection as s:
        rx_pending = bytearray()
        def cmd(value):
            s.write((value + "\n").encode("ascii"))
            s.flush()
        def record(phase, seconds, active=False):
            end = time.monotonic() + seconds
            last_frame = time.monotonic()
            while time.monotonic() < end:
                rx_pending.extend(s.readline())
                if rx_pending.endswith(b"\n"):
                    line = rx_pending.decode("ascii", errors="replace").strip()
                    rx_pending.clear()
                else:
                    line = ""
                if line.startswith("fw:"):
                    try:
                        values = [float(x) for x in line[3:].split(",")]
                    except ValueError:
                        continue
                    if len(values) == 4 and all(math.isfinite(x) for x in values):
                        last_frame = time.monotonic()
                        rows.append([phase, last_frame - began, *values])
                        if active and abs(values[3]) > a.pwm_limit:
                            raise RuntimeError("实际PWM超过测试上限")
                        if active and values[1] * a.value < 0 and abs(values[1]) > 0.125:
                            raise RuntimeError("编码器反馈方向与测试方向相反")
                if active and time.monotonic() - last_frame > 0.15:
                    raise RuntimeError("超过150 ms未收到有效示波帧")
        try:
            cmd("\nstop")
            cmd(f"scope {a.motor}")
            record("rest", 0.3)
            if a.mode == "speed" and not a.current_gains:
                cmd(f"pi {a.motor} {a.kp} {a.ki}")
            if a.start_target:
                # 高速基线先小步升速，避免从静止直接触发满输出。
                if abs(a.start_target) > 5000:
                    for intermediate in range(1000, abs(a.start_target), 1000):
                        cmd(f"speed {a.motor} {intermediate if a.start_target > 0 else -intermediate}")
                        record("ramp", 0.04, active=True)
                cmd(f"speed {a.motor} {a.start_target}")
                record("baseline", 0.6, active=True)
            cmd(f"{'motor' if a.mode == 'duty' else 'speed'} {a.motor} {a.value}")
            record("step", a.seconds, active=True)
            cmd("stop")
            record("coast", 0.6)
        except Exception as exc:
            failure = str(exc)
        finally:
            # 所有正常/异常退出都先停止；不恢复最后的运动命令。
            try:
                cmd("stop")
                cmd("scope 0")
            except (serial.SerialException, OSError) as exc:
                # 串口失联时通过独立ST-LINK复位，启动默认关闭闭环与PWM。
                failure = failure or f"串口停止失败: {exc}"
                cli = Path(os.environ["LOCALAPPDATA"]) / "stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI.exe"
                try:
                    reset = subprocess.run([str(cli), "-c", "port=SWD", "mode=UR", "-rst"],
                                           capture_output=True, timeout=8)
                    if reset.returncode:
                        failure += "; ST-LINK复位失败"
                except Exception as reset_error:
                    failure += f"; ST-LINK复位失败: {reset_error}"
            finally:
                with a.out.open("w", newline="", encoding="utf-8") as f:
                    writer = csv.writer(f)
                    writer.writerow(["phase", "host_s", "board_ms", "speed_pulses_per_0_5ms", "target_pulses_per_0_5ms", "pwm_permille"])
                    writer.writerows(rows)
    # 以板上实际目标/PWM变化为边界，消除USB批量接收造成的阶段错分。
    def driven(row):
        return abs(row[4] - a.value / 1000) < 0.0001 if a.mode == "speed" else row[5] == a.value
    start = next((i for i,r in enumerate(rows) if driven(r)), None)
    end = None
    if start is not None:
        end = next((i for i in range(start + 1, len(rows)-2)
                    if all(not driven(r) for r in rows[i:i+3])), len(rows))
    data = rows[start:end] if start is not None else []
    board_start = data[0][2] if data else 0
    summary = {"motor": a.motor, "mode": a.mode, "value": a.value,
               "kp_milli": None if a.current_gains else a.kp, "ki_milli": None if a.current_gains else a.ki,
               "gain_source": "unchanged_ram" if a.current_gains else "command",
               "start_target_milli": a.start_target, "samples": len(data),
               "file": str(a.out), "error": failure}
    if data:
        tail = [r for r in data if r[2] >= data[-1][2] - 250]
        steady = statistics.mean(r[3] for r in tail)
        summary.update(steady_speed=round(steady, 5),
                       steady_mm_s=round(steady * 29.17193178, 2),
                       speed_std=round(statistics.pstdev(r[3] for r in tail), 5),
                       pwm_min=min(r[5] for r in data), pwm_max=max(r[5] for r in data))
        baseline = [r[3] for r in rows[:start] if board_start - r[2] <= 100]
        v0 = statistics.mean(baseline) if baseline else 0
        change = steady - v0
        if abs(change) > 0.125:
            for label, fraction in [("t10_ms", 0.1), ("t63_ms", 0.632), ("t90_ms", 0.9)]:
                for idx in range(len(data) - 2):
                    if all((r[3]-v0)/change >= fraction for r in data[idx:idx+3]):
                        summary[label] = round(data[idx][2]-board_start, 1)
                        break
        if a.mode == "speed":
            target = a.value / 1000
            # 原t90以实测终值为参考；另报相对指令目标，避免饱和时误判已到达。
            summary["t90_to_target_ms"] = None
            target_change = target-v0
            if abs(target_change) > .125:
                for idx in range(len(data)-2):
                    if all((r[3]-v0)/target_change >= .9 for r in data[idx:idx+3]):
                        summary["t90_to_target_ms"] = round(data[idx][2]-board_start,1)
                        break
            band = max(abs(target)*0.05, 0.0625)
            summary["steady_error_percent"] = round((steady-target)/abs(target)*100, 2)
            summary["overshoot_percent"] = round(max(0, max((r[3]-target)*(1 if target >= v0 else -1) for r in data))/abs(target)*100, 2)
            bad = [i for i,r in enumerate(data) if abs(r[3]-target)>band]
            after = bad[-1]+1 if bad else 0
            if after < len(data) and data[-1][2]-data[after][2] >= 150:
                summary["settle_5pct_ms"] = round(data[after][2]-board_start, 1)
    print(json.dumps(summary, ensure_ascii=False))
    a.out.with_suffix(".json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    if failure:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
