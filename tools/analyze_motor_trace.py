"""汇总调参记录；按同工况等权比较平均稳定时间，不把缺失结果计为零。"""
import argparse
import csv
import json
from pathlib import Path
import statistics


def describe(rows):
    times = [r["settle_5pct_1ms"] for r in rows]
    complete = [v for v in times if v is not None]
    t90 = [r["t90_1ms"] for r in rows if r["t90_1ms"] is not None]
    return dict(count=len(rows), unresolved=len(times)-len(complete),
        mean_ms=round(statistics.mean(complete), 3) if complete and len(complete)==len(times) else None,
        max_ms=max(complete) if complete else None,
        mean_t90_ms=round(statistics.mean(t90), 3) if t90 else None,
        max_overshoot_percent=max(r["overshoot_percent"] for r in rows))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, default=Path("build/sub10"))
    a = p.parse_args()
    all_rows = []
    for path in sorted(a.data.glob("*/summary.json")):
        for row in json.loads(path.read_text(encoding="utf-8")):
            coarse = json.loads((path.parent / (row["test"]+".json")).read_text(encoding="utf-8"))
            row = dict(experiment=path.parent.name, **row)
            row["start_command_mm_s"] = round(coarse["start_target_milli"]*.02917193178)
            row["target_command_mm_s"] = round(coarse["value"]*.02917193178)
            all_rows.append(row)
    with (a.data / "all_summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0]))
        w.writeheader()
        w.writerows(all_rows)
    comparison = {}
    for label, stages in (("fixed_100_100", ("final_lower", "final_upper")),
                          ("scheduled_100_100", ("selected_lower", "selected_upper"))):
        rows = [r for r in all_rows if r["experiment"] in stages]
        if not rows:
            continue
        comparison[label] = dict(overall=describe(rows), scenarios={})
        for motor in (1, 2):
            for start, target in ((500,600),(600,500),(600,700),(700,600)):
                group = [r for r in rows if r["motor"] == motor and
                    r["start_command_mm_s"] == start and r["target_command_mm_s"] == target]
                if group:
                    comparison[label]["scenarios"][f"m{motor}_{start}_to_{target}"] = describe(group)
    (a.data / "comparison.json").write_text(json.dumps(comparison, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(dict(total_tests=len(all_rows), comparison=comparison), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
