#!/usr/bin/env python3
"""Summarize loop and fixed-step CPG timing from a JSONL hardware log.

Percentiles use the empirical nearest-rank definition: sorted[ceil(p * n) - 1].
This is a descriptive analysis; it does not estimate footfall or link-side motion.
"""

import argparse
import json
import math
import statistics
from collections import Counter
from pathlib import Path


def percentile(values, p):
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[max(0, math.ceil(p * len(ordered)) - 1)]


def summarize(values):
    if not values:
        return {"n": 0, "mean": None, "median": None, "p95_nearest_rank": None,
                "min": None, "max": None}
    return {
        "n": len(values),
        "mean": statistics.fmean(values),
        "median": statistics.median(values),
        "p95_nearest_rank": percentile(values, 0.95),
        "min": min(values),
        "max": max(values),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("jsonl", type=Path, help="Input hardware JSONL log")
    args = parser.parse_args()

    records = [json.loads(line) for line in args.jsonl.read_text().splitlines() if line.strip()]
    metadata = next((r for r in records if r.get("_type") == "metadata"), {})
    run_start = next((r for r in records if r.get("_type") == "run_start"), {})
    run_end = next((r for r in records if r.get("_type") == "metadata_end"), {})
    steps = [r for r in records if r.get("_type") == "policy_step"]

    loop_starts = [r.get("timestamps_s", {}).get("loop_start_monotonic") for r in steps]
    loop_starts = [t for t in loop_starts if isinstance(t, (int, float))]
    loop_intervals_ms = [(b - a) * 1000.0 for a, b in zip(loop_starts, loop_starts[1:])]

    active = [r for r in steps if r.get("cpg", {}).get("phase_advanced")]
    phase_starts = [r.get("timestamps_s", {}).get("cpg_phase_update_start_monotonic") for r in active]
    phase_starts = [t for t in phase_starts if isinstance(t, (int, float))]
    phase_intervals_ms = [(b - a) * 1000.0 for a, b in zip(phase_starts, phase_starts[1:])]
    configured_dt = metadata.get("nominal_control_dt_s")
    phase_nominal_elapsed = ((len(phase_starts) - 1) * configured_dt
                             if configured_dt is not None and len(phase_starts) > 1 else None)
    phase_wall_elapsed = phase_starts[-1] - phase_starts[0] if len(phase_starts) > 1 else None

    velocity_sources = Counter(r.get("velocity_source", "missing") for r in steps)
    output = {
        "source_file": str(args.jsonl),
        "analysis_script": "DATA/analyze_hardware_log_timing.py",
        "percentile_method": "empirical nearest rank; sorted[ceil(p*n)-1]",
        "policy_step_count": len(steps),
        "velocity_source_counts": dict(sorted(velocity_sources.items())),
        "loop_start_interval_ms": summarize(loop_intervals_ms),
        "loop_start_intervals_over_100ms": sum(dt > 100.0 for dt in loop_intervals_ms),
        "loop_start_intervals_under_40ms": sum(dt < 40.0 for dt in loop_intervals_ms),
        "first_to_last_loop_start_span_s": loop_starts[-1] - loop_starts[0] if len(loop_starts) > 1 else None,
        "active_phase_update_count": len(phase_starts),
        "phase_update_interval_ms": summarize(phase_intervals_ms),
        "nominal_phase_elapsed_between_first_and_last_update_s": phase_nominal_elapsed,
        "wall_elapsed_between_first_and_last_phase_update_s": phase_wall_elapsed,
        "phase_elapsed_minus_wall_elapsed_s": (phase_nominal_elapsed - phase_wall_elapsed
                                                if phase_nominal_elapsed is not None and phase_wall_elapsed is not None
                                                else None),
        "metadata_wall_duration_s": run_end.get("wall_duration_s"),
        "last_rate_sleep_ms": run_end.get("last_rate_sleep_ms"),
        "run_start_monotonic_s": run_start.get("monotonic_s"),
        "metadata_end_counts": {k: run_end.get(k) for k in
                                 ("loop_count", "policy_step_count", "recovery_loop_count")},
        "configured": {k: metadata.get(k) for k in
                       ("ctrl_hz", "nominal_control_dt_s", "loop_scheduler", "cpg_phase_clock")},
    }
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
