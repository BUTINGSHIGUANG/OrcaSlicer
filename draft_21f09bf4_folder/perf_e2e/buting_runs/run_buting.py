#!/usr/bin/env python3
import json, os, subprocess, sys, time
from pathlib import Path

ROOT = Path(r"D:/workspace/code/OrcaSlicer_clipper2")
EXE = ROOT / "build/Snapmaker_Orca/snapmaker-orca.exe"
BASE = ROOT / "draft_21f09bf4_folder/perf_e2e/buting_runs"
MODELS = ROOT / "draft_21f09bf4_folder/perf_e2e/models"
CASES = [
    ("benchy_default", MODELS / "3DBenchy_U1_default.3mf", 3),
    ("bunny_default",  MODELS / "Stanford_Bunny_U1_default.3mf", 3),
    ("benchy_stress",  MODELS / "3DBenchy_U1_stress.3mf", 3),
    ("bunny_tree_brim", MODELS / "Stanford_Bunny_U1_tree_brim.3mf", 3),
]
recs = []
for name, model, repeats in CASES:
    for r in range(1, repeats + 1):
        tag = f"{name}_r{r}"
        run_dir = BASE / "runs" / tag
        run_dir.mkdir(parents=True, exist_ok=True)
        datadir = run_dir / "datadir"
        outdir = run_dir / "out"
        datadir.mkdir(exist_ok=True)
        outdir.mkdir(exist_ok=True)
        env = dict(os.environ)
        env["BUTING_PERF_LOG"] = str(run_dir / "buting_perf.log")
        env["TEMP"] = str(run_dir / "tmp")
        env["TMP"] = str(run_dir / "tmp")
        (run_dir / "tmp").mkdir(exist_ok=True)
        cmd = [str(EXE), "--datadir", str(datadir), "--outputdir", str(outdir),
               "--debug", "3", "--slice", "0", str(model)]
        t0 = time.perf_counter()
        with open(run_dir / "stdout.log", "w", encoding="utf-8", errors="replace") as fo, \
             open(run_dir / "stderr.log", "w", encoding="utf-8", errors="replace") as fe:
            try:
                p = subprocess.Popen(cmd, stdout=fo, stderr=fe, env=env)
                rc = p.wait(timeout=600)
            except subprocess.TimeoutExpired:
                p.kill(); p.wait(); rc = "TIMEOUT"
        wall = time.perf_counter() - t0
        rec = {"case": name, "repeat": r, "model": str(model), "cmd": cmd,
               "rc": rc, "wall_s": round(wall, 3),
               "perf_log": str(run_dir / "buting_perf.log"),
               "gcode_exists": (outdir / "plate_1.gcode").exists(),
               "gcode_bytes": (outdir / "plate_1.gcode").stat().st_size if (outdir / "plate_1.gcode").exists() else None}
        recs.append(rec)
        print(f"{tag:24s} rc={rc} wall={wall:7.3f}s gcode={rec['gcode_exists']} bytes={rec['gcode_bytes']}", flush=True)
(BASE / "runs.jsonl").write_text("\n".join(json.dumps(x) for x in recs) + "\n", encoding="utf-8")
print("wrote", BASE / "runs.jsonl")
