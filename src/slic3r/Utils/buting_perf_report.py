#!/usr/bin/env python3
"""Parse and summarise the local ``[buting_perf]`` trace.

This tool is intentionally dependency-free (Python 3.8+).  It reads the
independent perf log written by ``src/slic3r/Utils/ButingPerf.cpp`` and prints
markdown / CSV / JSON summaries suitable for a local performance report.

Examples
--------
    python buting_perf_report.py
    python buting_perf_report.py path/to/buting_perf_*.log --top 30
    python buting_perf_report.py --group-by detail --min-ms 1
    python buting_perf_report.py --csv perf.csv --json perf.json
    python buting_perf_report.py --op slice-1234-7 --timeline
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

TAG = "[buting_perf]"


@dataclass
class Span:
    path: str
    pid: int
    tid: int
    seq: int
    module: str
    func: str
    step: str
    op: str
    detail: str
    start_ts_ms: int
    start_mono_us: int
    end_mono_us: Optional[int] = None
    dur_us: Optional[int] = None
    result: str = ""

    @property
    def dur_ms(self) -> Optional[float]:
        return None if self.dur_us is None else self.dur_us / 1000.0

    @property
    def key(self) -> Tuple[str, int, int]:
        return (self.path, self.pid, self.seq)

    @property
    def group_key(self) -> str:
        return f"{self.module}/{self.func}/{self.step}"


@dataclass
class Report:
    spans: List[Span] = field(default_factory=list)
    marks: List[dict] = field(default_factory=list)
    files: List[str] = field(default_factory=list)
    malformed: int = 0
    incomplete: int = 0


def _default_log_dirs() -> Iterable[Path]:
    env = os.environ.get("BUTING_PERF_LOG")
    if env:
        p = Path(env)
        yield p if p.is_dir() else p.parent

    yield Path.cwd()

    appdata = os.environ.get("APPDATA")
    if appdata:
        yield Path(appdata) / "Snapmaker_Orca" / "log"
        yield Path(appdata) / "Snapmaker_Orca"

    localappdata = os.environ.get("LOCALAPPDATA")
    if localappdata:
        yield Path(localappdata) / "Snapmaker_Orca" / "log"

    home = Path.home()
    yield home / "AppData" / "Roaming" / "Snapmaker_Orca" / "log"


def discover_logs() -> List[Path]:
    seen: set[Path] = set()
    out: List[Path] = []
    for directory in _default_log_dirs():
        if not directory.exists():
            continue
        candidates = sorted(directory.glob("buting_perf*.log"))
        for p in candidates:
            rp = p.resolve()
            if rp not in seen:
                seen.add(rp)
                out.append(p)
    return out


def expand_paths(paths: Sequence[str]) -> List[Path]:
    out: List[Path] = []
    for raw in paths:
        p = Path(raw)
        if p.is_dir():
            out.extend(sorted(p.rglob("buting_perf*.log")))
        elif any(ch in raw for ch in "*?[]"):
            out.extend(sorted(Path().glob(raw)))
        else:
            out.append(p)
    # de-duplicate, preserving order
    seen: set[Path] = set()
    unique: List[Path] = []
    for p in out:
        rp = p.resolve()
        if rp not in seen:
            seen.add(rp)
            unique.append(p)
    return unique


def parse_lines(path: Path, report: Report) -> None:
    begins: Dict[Tuple[str, int, int], Span] = {}
    try:
        fh = path.open("r", encoding="utf-8", errors="replace")
    except OSError as exc:
        print(f"warning: cannot open {path}: {exc}", file=sys.stderr)
        return

    with fh:
        for line in fh:
            line = line.strip()
            if TAG not in line:
                continue
            payload = line.split(TAG, 1)[1].strip()
            if not payload.startswith("{"):
                report.malformed += 1
                continue
            try:
                obj = json.loads(payload)
            except json.JSONDecodeError:
                report.malformed += 1
                continue

            event = str(obj.get("event", "")).upper()
            if event == "HEADER":
                continue
            if event == "MARK":
                report.marks.append(obj)
                continue
            if event not in ("BEGIN", "END"):
                report.malformed += 1
                continue

            seq = int(obj.get("seq", 0))
            key = (str(path), int(obj.get("pid", 0)), seq)
            if seq <= 0:
                report.malformed += 1
                continue

            if event == "BEGIN":
                begins[key] = Span(
                    path=str(path),
                    pid=int(obj.get("pid", 0)),
                    tid=int(obj.get("tid", 0)),
                    seq=seq,
                    module=str(obj.get("module", "")),
                    func=str(obj.get("func", "")),
                    step=str(obj.get("step", "")),
                    op=str(obj.get("op", "")),
                    detail=str(obj.get("detail", "")),
                    start_ts_ms=int(obj.get("ts_ms", 0)),
                    start_mono_us=int(obj.get("mono_us", 0)),
                )
            else:
                span = begins.pop(key, None)
                if span is None:
                    # END without BEGIN: record as incomplete/orphan for visibility.
                    report.incomplete += 1
                    continue
                span.end_mono_us = int(obj.get("mono_us", 0)) or None
                dur = obj.get("dur_us")
                if dur is None and span.end_mono_us is not None:
                    dur = span.end_mono_us - span.start_mono_us
                span.dur_us = int(dur) if dur is not None else None
                span.result = str(obj.get("result", ""))
                report.spans.append(span)

    report.incomplete += len(begins)


def load(paths: Sequence[str]) -> Report:
    report = Report()
    files = expand_paths(paths) if paths else discover_logs()
    report.files = [str(p) for p in files]
    for path in files:
        parse_lines(path, report)
    report.spans.sort(key=lambda s: (s.start_ts_ms, s.seq))
    return report


def percentile(values: Sequence[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    k = (len(ordered) - 1) * pct / 100.0
    lo = int(k)
    hi = min(lo + 1, len(ordered) - 1)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (k - lo)


def fmt_ms(value: float) -> str:
    if value >= 1000.0:
        return f"{value / 1000.0:.3f}s"
    if value >= 10.0:
        return f"{value:.1f}ms"
    return f"{value:.3f}ms"


def group_rows(spans: Sequence[Span], group_by: str, min_ms: float) -> List[dict]:
    groups: Dict[str, List[Span]] = defaultdict(list)
    for span in spans:
        if span.dur_ms is None or span.dur_ms < min_ms:
            continue
        if group_by == "detail":
            key = f"{span.module}/{span.func}/{span.step} | {span.detail}"
        elif group_by == "op":
            key = span.op or "(no-op)"
        else:
            key = {
                "module": span.module,
                "func": f"{span.module}/{span.func}",
                "step": f"{span.module}/{span.func}/{span.step}",
            }.get(group_by, span.group_key)
        groups[key].append(span)

    rows: List[dict] = []
    for key, items in groups.items():
        durations = [s.dur_ms for s in items if s.dur_ms is not None]
        if not durations:
            continue
        rows.append(
            {
                "key": key,
                "count": len(durations),
                "total_ms": sum(durations),
                "mean_ms": statistics.fmean(durations),
                "p50_ms": percentile(durations, 50),
                "p95_ms": percentile(durations, 95),
                "p99_ms": percentile(durations, 99),
                "max_ms": max(durations),
                "first_ts_ms": min(s.start_ts_ms for s in items),
            }
        )
    rows.sort(key=lambda r: r["total_ms"], reverse=True)
    return rows


def markdown_table(rows: Sequence[dict]) -> str:
    lines = [
        "| 模块/函数/步骤 | 次数 | 总耗时 | 平均 | P50 | P95 | 最大 |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for r in rows:
        key = str(r["key"]).replace("|", "\\|")
        lines.append(
            f"| `{key}` | {r['count']} | {fmt_ms(r['total_ms'])} | {fmt_ms(r['mean_ms'])} | "
            f"{fmt_ms(r['p50_ms'])} | {fmt_ms(r['p95_ms'])} | {fmt_ms(r['max_ms'])} |"
        )
    return "\n".join(lines)


def slow_table(spans: Sequence[Span], top: int) -> str:
    lines = [
        "| 开始时间 | 模块 | 函数 | 步骤 | 耗时 | 结果 | 详情 |",
        "|---|---|---|---|---:|---|---|",
    ]
    rows = sorted((s for s in spans if s.dur_ms is not None), key=lambda s: s.dur_ms or 0.0, reverse=True)[:top]
    for s in rows:
        ts = datetime.fromtimestamp(s.start_ts_ms / 1000.0).strftime("%H:%M:%S.%f")[:-3] if s.start_ts_ms else "-"
        detail = s.detail.replace("|", "\\|")
        lines.append(
            f"| {ts} | {s.module} | `{s.func}` | {s.step} | {fmt_ms(s.dur_ms or 0.0)} | {s.result or '-'} | {detail} |"
        )
    return "\n".join(lines)


def print_timeline(spans: Sequence[Span], op: str, limit: int = 200) -> None:
    selected = [s for s in spans if s.op == op][:limit]
    if not selected:
        print(f"no spans for op={op}", file=sys.stderr)
        return
    base = min(s.start_mono_us for s in selected)
    print(f"# timeline op={op} ({len(selected)} spans)")
    print("| 相对开始(ms) | 耗时 | 线程 | 模块 | 函数 | 步骤 | 结果 |")
    print("|---:|---:|---:|---|---|---|---|")
    for s in sorted(selected, key=lambda s: s.start_mono_us):
        rel = (s.start_mono_us - base) / 1000.0
        print(
            f"| {rel:.3f} | {fmt_ms(s.dur_ms or 0.0)} | {s.tid} | {s.module} | `{s.func}` | {s.step} | {s.result or '-'} |"
        )


def write_csv(path: Path, spans: Sequence[Span]) -> None:
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            [
                "path",
                "pid",
                "tid",
                "seq",
                "module",
                "func",
                "step",
                "op",
                "detail",
                "start_ts_ms",
                "start_mono_us",
                "dur_us",
                "dur_ms",
                "result",
            ]
        )
        for s in spans:
            writer.writerow(
                [
                    s.path,
                    s.pid,
                    s.tid,
                    s.seq,
                    s.module,
                    s.func,
                    s.step,
                    s.op,
                    s.detail,
                    s.start_ts_ms,
                    s.start_mono_us,
                    s.dur_us if s.dur_us is not None else "",
                    f"{s.dur_ms:.6f}" if s.dur_ms is not None else "",
                    s.result,
                ]
            )


def write_json(path: Path, spans: Sequence[Span], rows: Sequence[dict]) -> None:
    payload = {
        "spans": [
            {
                "path": s.path,
                "pid": s.pid,
                "tid": s.tid,
                "seq": s.seq,
                "module": s.module,
                "func": s.func,
                "step": s.step,
                "op": s.op,
                "detail": s.detail,
                "start_ts_ms": s.start_ts_ms,
                "start_mono_us": s.start_mono_us,
                "dur_us": s.dur_us,
                "result": s.result,
            }
            for s in spans
        ],
        "summary": list(rows),
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Summarise [buting_perf] local trace logs.")
    parser.add_argument("paths", nargs="*", help="log files or directories (default: auto-discover)")
    parser.add_argument("--group-by", choices=["step", "func", "module", "detail", "op"], default="step")
    parser.add_argument("--min-ms", type=float, default=0.0, help="ignore spans shorter than this")
    parser.add_argument("--top", type=int, default=20, help="slowest spans to show")
    parser.add_argument("--op", default="", help="show timeline for one op id")
    parser.add_argument("--timeline", action="store_true", help="print timeline for --op")
    parser.add_argument("--csv", default="", help="write raw spans to CSV")
    parser.add_argument("--json", default="", help="write raw spans + summary to JSON")
    parser.add_argument("--no-summary", action="store_true", help="skip the grouped summary table")
    args = parser.parse_args(argv)

    report = load(args.paths)
    if not report.files:
        print(
            "no buting_perf log found. Pass a path explicitly or set BUTING_PERF_LOG.",
            file=sys.stderr,
        )
        return 2

    print(f"# buting_perf report\n")
    print(f"- files: {len(report.files)}")
    for f in report.files:
        print(f"  - `{f}`")
    print(f"- complete spans: {len(report.spans)}")
    print(f"- marks: {len(report.marks)}")
    print(f"- incomplete/orphan: {report.incomplete}")
    print(f"- malformed: {report.malformed}")
    if report.spans:
        t0 = min(s.start_ts_ms for s in report.spans)
        t1 = max(s.start_ts_ms + (s.dur_us or 0) // 1000 for s in report.spans)
        print(f"- wall window: {datetime.fromtimestamp(t0 / 1000.0)} .. {datetime.fromtimestamp(t1 / 1000.0)}")
    print()

    rows = group_rows(report.spans, args.group_by, args.min_ms)
    if not args.no_summary and rows:
        print(f"## Summary (group by {args.group_by})\n")
        print(markdown_table(rows))
        print()

    if args.top > 0 and report.spans:
        print(f"## Top {args.top} slowest spans\n")
        print(slow_table(report.spans, args.top))
        print()

    if args.timeline and args.op:
        print_timeline(report.spans, args.op)

    if args.csv:
        write_csv(Path(args.csv), report.spans)
        print(f"CSV written to {args.csv}")
    if args.json:
        write_json(Path(args.json), report.spans, rows)
        print(f"JSON written to {args.json}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
