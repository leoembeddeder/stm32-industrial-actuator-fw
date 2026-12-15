#!/usr/bin/env python3
"""
Closed-loop SIL KPI regression checker backed by SQLite (stdlib only).

Runs `sil_runner`, stores KPI metrics per run in SQLite, compares against the
previous passing baseline run, and exits non-zero on control/physics regression.
"""

import argparse
import json
import os
import sqlite3
import subprocess
import sys
import tempfile
from datetime import datetime, timezone

SCHEMA = """
CREATE TABLE IF NOT EXISTS sil_runs (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    created_at TEXT NOT NULL,
    git_sha TEXT NOT NULL,
    label TEXT NOT NULL,
    all_passed INTEGER NOT NULL,
    step_settling_ms INTEGER NOT NULL,
    step_overshoot_permille INTEGER NOT NULL,
    step_sse_permille INTEGER NOT NULL,
    step_peak_current_ma INTEGER NOT NULL,
    bl_lag_ms INTEGER NOT NULL,
    bl_settling_ms INTEGER NOT NULL,
    bl_overshoot_permille INTEGER NOT NULL,
    bl_sse_permille INTEGER NOT NULL,
    cal_err_permille INTEGER NOT NULL,
    jam_trip_ms INTEGER NOT NULL
);
"""


def get_git_sha(repo_root: str) -> str:
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=repo_root,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        return out.strip()
    except Exception:
        return "unknown"


def run_sil(sil_bin: str, extra_args: list[str]) -> dict:
    proc = subprocess.run(
        [sil_bin, *extra_args],
        capture_output=True,
        text=True,
        check=False,
    )
    if not proc.stdout.strip():
        raise RuntimeError(f"sil_runner produced no output (rc={proc.returncode}): {proc.stderr}")
    data = json.loads(proc.stdout)
    data["_returncode"] = proc.returncode
    return data


def record_and_check(db_path: str, data: dict, git_sha: str, label: str) -> list[str]:
    conn = sqlite3.connect(db_path)
    conn.execute(SCHEMA)

    prev = conn.execute(
        """
        SELECT id, git_sha, step_settling_ms, step_overshoot_permille,
               step_sse_permille, bl_settling_ms, bl_overshoot_permille, bl_sse_permille
        FROM sil_runs
        WHERE all_passed = 1
        ORDER BY id DESC
        LIMIT 1
        """
    ).fetchone()

    step = data["step_response"]
    bl = data["backlash_reversal"]
    cal = data["autocal_inverted"]
    saf = data["safety_faults"]

    regressions: list[str] = []
    if not data["all_passed"]:
        regressions.append("SIL scenario invariant failed (all_passed=false)")

    if prev is not None:
        _, prev_sha, p_settle, p_over, p_sse, p_bl_settle, p_bl_over, p_bl_sse = prev
        if step["settling_time_ms"] > p_settle + 150:
            regressions.append(
                f"step_settling_ms regressed: {step['settling_time_ms']} > baseline {p_settle}+150 (sha={prev_sha})"
            )
        if step["overshoot_permille"] > p_over + 10:
            regressions.append(
                f"step_overshoot regressed: {step['overshoot_permille']} > baseline {p_over}+10"
            )
        if step["steady_state_err"] > p_sse + 4:
            regressions.append(
                f"step_sse regressed: {step['steady_state_err']} > baseline {p_sse}+4"
            )
        if bl["reversal_settling_ms"] > p_bl_settle + 200:
            regressions.append(
                f"backlash_settling_ms regressed: {bl['reversal_settling_ms']} > baseline {p_bl_settle}+200"
            )
        if bl["reversal_overshoot_permille"] > p_bl_over + 10:
            regressions.append(
                f"backlash_overshoot regressed: {bl['reversal_overshoot_permille']} > baseline {p_bl_over}+10"
            )
        if bl["steady_state_err"] > p_bl_sse + 4:
            regressions.append(
                f"backlash_sse regressed: {bl['steady_state_err']} > baseline {p_bl_sse}+4"
            )

    conn.execute(
        """
        INSERT INTO sil_runs (
            created_at, git_sha, label, all_passed,
            step_settling_ms, step_overshoot_permille, step_sse_permille, step_peak_current_ma,
            bl_lag_ms, bl_settling_ms, bl_overshoot_permille, bl_sse_permille,
            cal_err_permille, jam_trip_ms
        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """,
        (
            datetime.now(timezone.utc).isoformat(),
            git_sha,
            label,
            1 if data["all_passed"] else 0,
            step["settling_time_ms"],
            step["overshoot_permille"],
            step["steady_state_err"],
            step["peak_current_ma"],
            bl["reversal_lag_ms"],
            bl["reversal_settling_ms"],
            bl["reversal_overshoot_permille"],
            bl["steady_state_err"],
            cal["post_cal_err_permille"],
            saf["jam_trip_ms"],
        ),
    )
    conn.commit()
    conn.close()
    return regressions


def run_self_test(sil_bin: str, repo_root: str) -> int:
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = os.path.join(tmpdir, "sil_selftest.db")
        sha = get_git_sha(repo_root)

        baseline = run_sil(sil_bin, [])
        base_reg = record_and_check(db_path, baseline, sha, "baseline")
        if base_reg:
            print(f"[FAIL] Baseline run unexpectedly failed: {base_reg}", file=sys.stderr)
            return 1

        # Verify clean repeatability run passes against baseline.
        repeat = run_sil(sil_bin, [])
        rep_reg = record_and_check(db_path, repeat, sha, "repeat")
        if rep_reg:
            print(f"[FAIL] Repeat run regressed unexpectedly: {rep_reg}", file=sys.stderr)
            return 1

        # Inject degraded gain + heavier backlash: SQLite regression detector MUST catch it!
        degraded = run_sil(sil_bin, ["--kp", "0.6", "--backlash", "35.0"])
        deg_reg = record_and_check(db_path, degraded, sha, "degraded")
        if not deg_reg:
            print("[FAIL] Regression detector failed to catch degraded Kp/backlash run!", file=sys.stderr)
            return 1

        print("[PASS] SIL baseline + SQLite regression detection verified:")
        print(f"       Baseline step={baseline['step_response']}")
        print(f"       Baseline backlash={baseline['backlash_reversal']}")
        print(f"       Caught injected regressions: {deg_reg}")
        return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="SIL closed-loop KPI & SQLite regression gate")
    parser.add_argument("--sil-bin", required=True, help="Path to compiled sil_runner executable")
    parser.add_argument("--db", default="build/sil_history.db", help="SQLite database path")
    parser.add_argument("--label", default="ci", help="Run label")
    parser.add_argument("--self-test", action="store_true", help="Verify baseline + regression detection")
    args = parser.parse_args()

    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if args.self_test:
        return run_self_test(args.sil_bin, repo_root)

    os.makedirs(os.path.dirname(os.path.abspath(args.db)), exist_ok=True)
    data = run_sil(args.sil_bin, [])
    regressions = record_and_check(args.db, data, get_git_sha(repo_root), args.label)
    print(json.dumps(data, indent=2))
    if regressions:
        for r in regressions:
            print(f"REGRESSION: {r}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
