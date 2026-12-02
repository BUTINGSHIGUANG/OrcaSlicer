#!/usr/bin/env python3
"""Render the buting_perf direct-call self-test summary into Markdown/CSV."""

from __future__ import annotations

import csv
import json
import statistics
import sys
from pathlib import Path


def ms(us: float | int | None) -> str:
    if us is None:
        return "-"
    return f"{us / 1000.0:.2f}"


def pct(values: list[float], q: float) -> float:
    if not values:
        return 0.0
    values = sorted(values)
    idx = min(len(values) - 1, max(0, int(round((len(values) - 1) * q))))
    return values[idx]


def main() -> int:
    summary_path = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    rows = json.loads(summary_path.read_text(encoding="utf-8"))
    out_dir.mkdir(parents=True, exist_ok=True)

    case_rows = []
    core_rows = []
    for row in rows:
        spans = row.get("spans", [])
        outer = next((s for s in spans if s.get("func") == "ButingPerfSelfTest::run_case"), None)
        cores = [s for s in spans if s is not outer]
        total_us = outer.get("dur_us") if outer else None
        case_rows.append({
            "case": row["case"],
            "ok": "PASS" if row.get("ok") else "FAIL",
            "feature_ms": round((total_us or 0) / 1000.0, 3),
            "reason": row.get("reason", ""),
            "core_ms": "; ".join(f"{s.get('func')}={ms(s.get('dur_us'))}" for s in cores),
            "artifact": row.get("artifact", ""),
            "artifact_size": row.get("artifact_size", ""),
            "artifact_hash": row.get("artifact_hash", ""),
            "before": row.get("before", ""),
            "after": row.get("after", ""),
        })
        for span in cores:
            if span.get("dur_us") is None:
                continue
            core_rows.append({
                "case": row["case"],
                "step": span.get("step", ""),
                "func": span.get("func", ""),
                "dur_us": float(span.get("dur_us") or 0),
            })

    with (out_dir / "selftest_cases.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(case_rows[0].keys()) if case_rows else [])
        writer.writeheader()
        writer.writerows(case_rows)

    with (out_dir / "selftest_core.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["case", "step", "func", "dur_us"])
        writer.writeheader()
        writer.writerows(core_rows)

    groups: dict[tuple[str, str], list[float]] = {}
    for item in core_rows:
        groups.setdefault((item["step"], item["func"]), []).append(item["dur_us"])

    lines = []
    lines.append("# buting_perf 直接调用自测报告（默认 U1）")
    lines.append("")
    total = len(case_rows)
    passed = sum(1 for row in case_rows if row["ok"] == "PASS")
    lines.append(f"- 用例：{passed}/{total} PASS")
    lines.append("- 输入：OrcaCube_U1_default.3mf（默认 Snapmaker U1 0.4 喷嘴，未使用 A250）")
    lines.append("- 每个 case 独立进程；直接调用入口函数，随后校验模型计数/网格/变换/涂装/产物。")
    lines.append("")
    lines.append("## 1. 逐项结果")
    lines.append("")
    lines.append("| case | 结果 | 功能总耗时 ms | 核心函数耗时 ms | 校验结果 |")
    lines.append("|---|---|---:|---|---|")
    for row in case_rows:
        reason = row["reason"].replace("|", "\\|")
        core = row["core_ms"].replace("|", "\\|")
        lines.append(f"| {row['case']} | {row['ok']} | {row['feature_ms']:.2f} | {core or '-'} | {reason} |")

    lines.append("")
    lines.append("## 2. 核心函数聚合")
    lines.append("")
    lines.append("| step | func | n | min ms | P50 ms | max ms |")
    lines.append("|---|---|---:|---:|---:|---:|")
    for (step, func), values in sorted(groups.items(), key=lambda item: -max(item[1])):
        lines.append(
            f"| {step} | {func} | {len(values)} | {min(values)/1000.0:.3f} | "
            f"{statistics.median(values)/1000.0:.3f} | {max(values)/1000.0:.3f} |"
        )

    lines.append("")
    lines.append("## 3. 产物校验")
    lines.append("")
    lines.append("| case | 产物 | 大小 | FNV64 | before | after |")
    lines.append("|---|---|---:|---|---|---|")
    for row in case_rows:
        if not row["artifact"]:
            continue
        lines.append(
            f"| {row['case']} | `{row['artifact']}` | {row['artifact_size']} | {row['artifact_hash']} | "
            f"{row['before']} | {row['after']} |"
        )

    lines.append("")
    lines.append("## 4. 失败项")
    failed = [row for row in case_rows if row["ok"] != "PASS"]
    if failed:
        for row in failed:
            lines.append(f"- `{row['case']}`：{row['reason']}")
    else:
        lines.append("- 无。")

    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
