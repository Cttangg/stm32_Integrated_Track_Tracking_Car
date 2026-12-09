"""悬空高速分级测试：小步爬升、短时保持、CSV记录，结束停止。依赖pyserial。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import time
import serial


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="COM19")
    p.add_argument("--motor", type=int, choices=[1, 2], default=2)
    p.add_argument("--mode", choices=["duty", "speed"], required=True)
    p.add_argument("--levels", required=True)
    p.add_argument("--hold", type=float, default=0.8)
    p.add_argument("--speed-limit", type=float, default=47.0)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--sequence", action="store_true", help="允许零值、降序和重复点，用于死区滞回扫描")
    p.add_argument("--rest-each", action="store_true", help="每个测点前停止并等待1秒，用于独立起转测试")
    a = p.parse_args()
    levels = [int(x) for x in a.levels.split(",")]
    bound = 1000 if a.mode == "duty" else 44000
    if not levels or any(not (0 if a.sequence else 1) <= x <= bound for x in levels) or (not a.sequence and levels != sorted(set(levels))):
        p.error("levels必须递增且不超过duty1000/speed44000")
    if not .2 <= a.hold <= 2 or not 44 <= a.speed_limit <= 50:
        p.error("hold必须为0.2..2秒，speed-limit为44..50")
    rows, results = [], []
    failure = None
    began = time.monotonic()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    for attempt in range(5):
        try:
            connection = serial.Serial(a.port, 115200, timeout=.02, write_timeout=.3)
            break
        except serial.SerialException:
            if attempt == 4:
                raise
            time.sleep(.3)
    with connection as s:
        pending = bytearray()
        def cmd(text):
            s.write((text + "\n").encode("ascii"))
            s.flush()
        def poll(seconds, phase, active=True):
            end = time.monotonic() + seconds
            last = time.monotonic()
            output = []
            while time.monotonic() < end:
                pending.extend(s.read(s.in_waiting or 1))
                while b"\n" in pending:
                    raw, _, rest = pending.partition(b"\n")
                    pending[:] = rest
                    text = raw.decode("ascii", errors="replace").strip()
                    if not text.startswith("fw:"):
                        continue
                    try:
                        v = [float(x) for x in text[3:].split(",")]
                    except ValueError:
                        continue
                    if len(v) != 4 or not all(math.isfinite(x) for x in v):
                        continue
                    last = time.monotonic()
                    row = [phase, last-began, *v]
                    rows.append(row)
                    output.append(row)
                    if active and (abs(v[1]) > a.speed_limit or v[1] < -.125 or abs(v[3]) > 1000):
                        raise RuntimeError("速度、方向或PWM越过本轮测试界限")
                if active and time.monotonic()-last > .15:
                    raise RuntimeError("超过150 ms没有有效示波帧")
            return output
        try:
            cmd("\nstop")
            cmd(f"scope {a.motor}")
            poll(.3, "rest", False)
            previous = 0
            increment = 50 if a.mode == "duty" else 1000
            for level in levels:
                if a.rest_each:
                    cmd("stop")
                    rest = poll(1.0, f"rest_before_{level}", False)
                    if not rest or any(abs(r[3]) > .125 for r in rest[-20:]):
                        raise RuntimeError("独立起转前车轮尚未静止")
                    previous = 0
                step = increment if level >= previous else -increment
                for value in range(previous + step, level, step):
                    cmd(f"{'motor' if a.mode == 'duty' else 'speed'} {a.motor} {value}")
                    poll(.04, f"ramp_{level}")
                cmd(f"{'motor' if a.mode == 'duty' else 'speed'} {a.motor} {level}")
                data = poll(a.hold, f"hold_{level}")
                data = [r for r in data if (r[5] == level if a.mode == "duty" else abs(r[4]-level/1000)<.0001)]
                if not data:
                    raise RuntimeError("未观测到本级命令生效")
                tail = [r for r in data if r[2] >= data[-1][2]-250]
                mean = statistics.mean(r[3] for r in tail)
                result = {"level":level, "mean_speed":round(mean,4), "mean_mm_s":round(mean*29.17193178,2),
                          "tail_frames":len(tail), "moving_fraction":round(sum(abs(r[3]) > .001 for r in tail)/len(tail),3),
                          "speed_std":round(statistics.pstdev(r[3] for r in tail),4),
                          "mean_pwm":round(statistics.mean(r[5] for r in tail),1),
                          "pwm_min":min(r[5] for r in tail), "pwm_max":max(r[5] for r in tail)}
                if a.mode == "speed":
                    result["error_percent"] = round((mean-level/1000)/(level/1000)*100,2)
                results.append(result)
                print(json.dumps(result, ensure_ascii=False), flush=True)
                previous = level
        except Exception as exc:
            failure = str(exc)
        finally:
            try:
                cmd("stop")
                poll(.8,"coast",False)
                cmd("scope 0")
            except (serial.SerialException,OSError) as exc:
                failure = failure or str(exc)
                cli = Path(os.environ["LOCALAPPDATA"])/"stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI.exe"
                try:
                    reset = subprocess.run([str(cli),"-c","port=SWD","mode=UR","-rst"], capture_output=True,timeout=8)
                    if reset.returncode:
                        failure += "; ST-LINK复位失败"
                except Exception as reset_error:
                    failure += f"; ST-LINK复位失败: {reset_error}"
            finally:
                with a.out.open("w",newline="",encoding="utf-8") as f:
                    w=csv.writer(f)
                    w.writerow(["phase","host_s","board_ms","speed_pulses_per_0_5ms","target_pulses_per_0_5ms","pwm_permille"])
                    w.writerows(rows)
    summary={"motor":a.motor,"mode":a.mode,"sequence":a.sequence,"rest_each":a.rest_each,"hold_s":a.hold,"levels":results,"error":failure}
    a.out.with_suffix(".json").write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({"finished":True,"error":failure,"file":str(a.out)},ensure_ascii=False))
    if failure:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
