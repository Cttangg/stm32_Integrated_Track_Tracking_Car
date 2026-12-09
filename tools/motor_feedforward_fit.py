"""离线拟合悬空正向速度前馈；不连接串口，不修改固件。"""
import argparse
import json
import math
import statistics
from pathlib import Path


MM_S_PER_SPEED_MILLI = 0.02917193178
VALIDATION_SPEEDS = (100, 150, 300, 600, 900, 1100)


def pwm_for_speed(model, speed_mm_s):
    """正向模型输出千分比；负向未标定，禁止直接套用。"""
    if not math.isfinite(speed_mm_s) or speed_mm_s < 0:
        raise ValueError("仅支持有限的正向目标速度")
    if speed_mm_s == 0:
        return 0
    return max(0, min(1000, round(10*(model["pwm_percent_per_mm_s"]*speed_mm_s + model["pwm_offset_percent"]))))


def affine(points):
    mx = statistics.mean(x for x, _ in points)
    my = statistics.mean(y for _, y in points)
    slope = sum((x-mx)*(y-my) for x, y in points) / sum((x-mx)**2 for x, _ in points)
    return slope, my-slope*mx


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path("build/feedforward"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    models = {}
    for motor in (1, 2):
        source = args.data / f"m{motor}_20points.json"
        data = json.loads(source.read_text(encoding="utf-8-sig"))
        if data["error"]:
            raise ValueError(f"不完整的拟合数据：{source}")
        # 静止点和扫描后端点不参与运动区回归，保持与原20点评估同一数据集。
        points = [(r["level"], r["mean_mm_s"]) for r in data["levels"] if 95 <= r["level"] <= 952]
        a, b = affine(points)
        errors = [y-(a*x+b) for x, y in points]
        models[str(motor)] = {
            "direction": "forward_only", "condition": "suspended",
            "training_file": source.name, "training_points": len(points),
            "speed_mm_s_per_pwm_permille": a, "speed_intercept_mm_s": b,
            "pwm_percent_per_mm_s": 1/(10*a), "pwm_offset_percent": -b/(10*a),
            "training_mae_mm_s": statistics.mean(abs(e) for e in errors),
            "training_max_error_mm_s": max(abs(e) for e in errors),
            "q100000_speed_milli_slope": round(MM_S_PER_SPEED_MILLI/a*100000),
            "q100000_pwm_permille_offset": round(-b/a*100000),
            "zero_target_pwm": 0,
        }
        model = models[str(motor)]
        # 起转成功仅表示本次1.5秒测试末段持续运动，不代表带载可靠性。
        startup = {}
        for name in (f"start_wide_m{motor}.json", f"start_fine_m{motor}.json", f"start_upper_m{motor}.json"):
            trial_path = args.data / name
            if not trial_path.exists():
                continue
            trials = json.loads(trial_path.read_text(encoding="utf-8-sig"))
            if trials["error"]:
                raise ValueError(f"不完整的重复测试：{trial_path}")
            for row in trials["levels"]:
                counts = startup.setdefault(str(row["level"]), {"moving": 0, "trials": 0})
                counts["trials"] += 1
                counts["moving"] += int(row["mean_mm_s"] > 5 and row["moving_fraction"] >= .9)
        model["startup_trials_by_pwm_permille"] = dict(sorted(startup.items(), key=lambda x: int(x[0])))
        falling_path = args.data / f"fall_fine_m{motor}.json"
        if falling_path.exists():
            falling = json.loads(falling_path.read_text(encoding="utf-8-sig"))
            if falling["error"]:
                raise ValueError(f"不完整的降速测试：{falling_path}")
            # 每段120千分比预转后降速，分别寻找最后仍持续运动的测点。
            minima = []
            current = []
            for row in falling["levels"]:
                if row["level"] == 120 and current:
                    minima.append(min(current))
                    current = []
                if row["mean_mm_s"] > 5 and row["moving_fraction"] >= .9:
                    current.append(row["level"])
            if current:
                minima.append(min(current))
            model["lowest_sustained_pwm_permille_each_pass"] = minima
        validation_path = args.data / f"validate_affine_m{motor}.json"
        if validation_path.exists():
            validation = json.loads(validation_path.read_text(encoding="utf-8-sig"))
            if validation["error"] or len(validation["levels"]) != len(VALIDATION_SPEEDS):
                raise ValueError(f"不完整的验证数据：{validation_path}")
            results = []
            for target, row in zip(VALIDATION_SPEEDS, validation["levels"]):
                if row["level"] != pwm_for_speed(model, target):
                    raise ValueError("验证PWM与拟合版本不一致")
                error = row["mean_mm_s"]-target
                results.append({"target_mm_s": target, "pwm_permille": row["level"],
                                "actual_mm_s": row["mean_mm_s"], "error_mm_s": error,
                                "error_percent": 100*error/target})
            model["independent_validation"] = results
            model["validation_mae_mm_s"] = statistics.mean(abs(r["error_mm_s"]) for r in results)
            model["validation_max_error_percent"] = max(abs(r["error_percent"]) for r in results)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(models, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(models, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
