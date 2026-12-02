#!/usr/bin/env python3
"""Run the buting_perf direct-call GUI self-test, one fresh process per case."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

CASES = [
    "add_model", "add_plate", "orient", "arrange", "split_objects", "split_parts",
    "layer_height", "move", "rotate", "scale", "flatten", "cut", "mesh_boolean",
    "paint_support", "paint_seam", "paint_fuzzy", "paint_color", "emboss", "measure",
    "simplify", "local_subdivision", "brim_ears", "assembly_view", "slice", "clone", "center", "drop",
    "mirror_x", "delete", "printable", "add_part", "add_negative", "add_modifier",
    "height_range", "object_boolean", "global_subdivision", "export_stl", "scale_to_fit",
    "convert_unit", "invalidate_cut", "assemble", "change_type", "change_filament",
    "rename", "reload_from_disk",
]

RESULT_RE = re.compile(r"\[buting_perf\] (\{.*\})")


def parse_log(path: Path) -> dict:
    result: dict = {}
    spans: list[dict] = []
    begins: dict[tuple, dict] = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        match = RESULT_RE.search(line)
        if not match:
            continue
        try:
            record = json.loads(match.group(1))
        except json.JSONDecodeError:
            continue
        if record.get("event") == "BEGIN":
            begins[(record.get("pid"), record.get("seq"))] = record
        elif record.get("event") == "END":
            begin = begins.pop((record.get("pid"), record.get("seq")), None)
            if begin is not None:
                spans.append({
                    "step": begin.get("step"),
                    "func": begin.get("func"),
                    "detail": begin.get("detail", ""),
                    "dur_us": record.get("dur_us"),
                    "result": record.get("result"),
                })
        elif record.get("event") == "MARK" and record.get("module") == "selftest":
            if record.get("step") == "result":
                result = record
    result["spans"] = spans
    return result


def parse_detail(detail: str) -> dict:
    out: dict[str, str] = {}
    detail = detail or ""
    for key in ("case", "ok", "changed", "artifact_size", "artifact_hash"):
        match = re.search(rf"(?:^| ){key}=([^ ]*)", detail)
        if match:
            out[key] = match.group(1)
    for key in ("reason", "artifact"):
        match = re.search(rf"(?:^| ){key}=(.*?)(?: (?:before|after|changed|artifact|artifact_size|artifact_hash)=|$)", detail)
        if match:
            out[key] = match.group(1)
    for key in ("before", "after"):
        match = re.search(rf"(?:^| ){key}=\{{([^}}]*)\}}", detail)
        if match:
            out[key] = match.group(1)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cases", default="")
    ap.add_argument("--timeout", type=int, default=180)
    args = ap.parse_args()

    exe = Path(args.exe).resolve()
    model = Path(args.model).resolve()
    out_root = Path(args.out).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    cases = [c.strip() for c in args.cases.split(",") if c.strip()] or CASES
    summary = []

    for case in cases:
        case_dir = out_root / case
        case_dir.mkdir(parents=True, exist_ok=True)
        for old in case_dir.glob("buting_perf*.log"):
            old.unlink()
        env = os.environ.copy()
        env.update({
            "BUTING_PERF_LOG": str(case_dir),
            "BUTING_PERF_SELFTEST": case,
            "BUTING_PERF_SELFTEST_MODEL": str(model),
            "BUTING_PERF_SELFTEST_OUT": str(case_dir),
            "BUTING_PERF_SELECT": "",
            "BUTING_PERF_FORCE_SELECTION": "1",
            "BUTING_PERF_FORCE_OBJECT_MENU": "1",
        })
        started = time.time()
        timed_out = False
        try:
            proc = subprocess.run(
                [str(exe)], cwd=str(exe.parent), env=env,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=args.timeout,
            )
            exit_code = proc.returncode
        except subprocess.TimeoutExpired:
            exit_code = -999
            timed_out = True
        elapsed = time.time() - started
        logs = sorted(case_dir.glob("buting_perf*.log"))
        parsed = parse_log(logs[-1]) if logs else {}
        detail = parse_detail(parsed.get("detail", ""))
        row = {
            "case": case,
            "exit": exit_code,
            "timed_out": timed_out,
            "elapsed_s": round(elapsed, 3),
            "ok": detail.get("ok") == "1",
            "reason": detail.get("reason", "no selftest result"),
            "changed": detail.get("changed", ""),
            "before": detail.get("before", ""),
            "after": detail.get("after", ""),
            "artifact": detail.get("artifact", ""),
            "artifact_size": detail.get("artifact_size", ""),
            "artifact_hash": detail.get("artifact_hash", ""),
            "selftest_dur_us": parsed.get("mono_us"),
            "spans": [
                s for s in parsed.get("spans", [])
                if s.get("step") != "switch_tab" and s.get("module") not in ("topbar",)
            ],
        }
        summary.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)
        (out_root / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    ok = sum(1 for row in summary if row["ok"])
    print(f"SUMMARY ok={ok}/{len(summary)}", flush=True)
    return 0 if ok == len(summary) else 1


if __name__ == "__main__":
    sys.exit(main())
