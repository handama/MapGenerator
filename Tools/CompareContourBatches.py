"""Compare paired complete-map generation runs using an unchanged contour detector."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def measures(generation, audit):
    counts, severity = Counter(), Counter()
    long_counts, long_severity = Counter(), Counter()
    fits=audit["contour_fit"]
    hits = fits["actionable"] if "actionable" in fits else fits["matches"]
    for hit in hits:
        counts[hit["terrain"]] += 1
        weight = round(hit["score"] * hit["span"]**2, 2)
        severity[hit["terrain"]] += weight
        if hit["span"] >= 25:
            long_counts[hit["terrain"]] += 1
            long_severity[hit["terrain"]] += weight
    lengths = audit["contour_fit"].get("traced_cells")
    ramps = audit["contour_fit"].get("ramps")
    return dict(matches=sum(counts.values()), by_terrain=dict(counts), severity=round(sum(severity.values()), 2),
                severity_by_terrain={k: round(v, 2) for k, v in severity.items()},
                at_least_25_cells=dict(matches=sum(long_counts.values()), severity=round(sum(long_severity.values()), 2)),
                ramp_crossings=len(ramps) if ramps is not None else None,
                matches_touching_ramps=sum(bool(hit.get("ramp_ids")) for hit in hits)
                    if ramps is not None else None,
                traced_cells=lengths,
                matches_per_100_cells={k: round(100*counts[k]/v, 3) for k, v in lengths.items() if v>0}
                    if lengths is not None else None,
                directed_runs=fits.get("directed_runs"),
                generation_ms=generation["generation_ms"], hard_errors=max(audit["hard_errors"], generation["stats"]["hard_errors"]),
                terrain_stats={k: v for k, v in generation["stats"].items()
                               if k in ("water_cells", "shore_cells", "cliff_cells", "water_cliff_cells",
                                        "ramp_cells", "high_cells")})


def compare(pairs, timings=(), reduction_goal=50.):
    if not 0<=reduction_goal<100:
        raise ValueError("Required percentage reduction must be at least 0 and less than 100")
    rows = []
    controls = {}
    for before_run, before_check, after_run, after_check in pairs:
        a, b = load(before_run), load(after_run)
        initial, final = load(before_check), load(after_check)
        if any(a[k] != b[k] for k in ("seed_user", "params")):
            raise ValueError(f"Seed or controls differ for {a['seed_user']}")
        if a["seed_user"] in controls:
            raise ValueError(f"Duplicate seed {a['seed_user']}. Supply repeated timings with --timing-pair")
        controls[a["seed_user"]] = a["params"]
        if ("actionable" in initial["contour_fit"]) != ("actionable" in final["contour_fit"]):
            raise ValueError("Cannot compare actionable risks to legacy short observations; re-audit both maps.")
        for key in ("threshold", "single_span", "corner_arm"):
            if initial["contour_fit"][key] != final["contour_fit"][key]:
                raise ValueError(f"Contour detector {key} differs for {a['seed_user']}")
        rows.append(dict(seed=a["seed_user"], before=measures(a, initial), after=measures(b, final)))
    if timings:
        # Shape reviews and interleaved performance runs can be produced at
        # different times. Never mix a stressed exploratory run with the
        # repetitions of a controlled timing comparison.
        samples = {seed: [] for seed in controls}
        for before_time, after_time in timings:
            a, b = load(before_time), load(after_time)
            seed = a["seed_user"]
            if (seed not in samples or b["seed_user"] != seed or
                    any(g["params"] != controls[seed] or g["stats"]["hard_errors"] for g in (a,b))):
                raise ValueError("Timing pair does not match the reviewed terrain and controls")
            samples[seed].append((a["generation_ms"], b["generation_ms"]))
        for row in rows:
            times = samples[row["seed"]]
            if not times:
                raise ValueError(f"Missing paired timings for {row['seed']}")
            row["timing_pairs_ms"] = times
            for i,label in enumerate(("before", "after")):
                row[label]["generation_ms"] = median(t[i] for t in times)
    totals = {label: {key: sum(r[label][key] for r in rows) for key in
                      ("matches", "severity", "generation_ms", "hard_errors")} for label in ("before", "after")}
    before, after = totals["before"], totals["after"]
    # Timing improvement on the larger landmass cannot pay for a slower
    # water-heavy map. Compare each seed with its own identical controls.
    measurable = before["matches"] > 0 and before["severity"] > 0
    ratio=(100.-reduction_goal)/100.
    features_pass = (after["matches"] < ratio*before["matches"] and after["severity"] < ratio*before["severity"]
                     if measurable else None)
    known=all(set(row["after"]["directed_runs"] or {})>={"shore","cliff"} for row in rows)
    length_pass=all(not row["after"]["directed_runs"][k]["over_six"] for row in rows for k in ("shore","cliff")) if known else None
    time_pass = all(row["after"]["generation_ms"] <= row["before"]["generation_ms"] for row in rows)
    return dict(maps=rows, **totals, passes=after["hard_errors"] == before["hard_errors"] == 0 and
                features_pass is True and length_pass is True and time_pass, contour_target_measurable=measurable,
                required_reduction_percent_exclusive=reduction_goal,shore_and_cliff_at_most_six=length_pass,
                contour_reduction_met=features_pass,
                contour_target_met=(False if features_pass is False or length_pass is False else
                                    True if features_pass is True and length_pass is True else None),
                each_seed_time_met=time_pass)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pair", required=True, nargs=4, action="append",
                        metavar=("BASE_GENERATION", "BASE_AUDIT", "NEW_GENERATION", "NEW_AUDIT"))
    parser.add_argument("--timing-pair", nargs=2, action="append", default=[],
                        metavar=("BASE_GENERATION", "NEW_GENERATION"), help="interleaved complete runs; use medians per seed")
    parser.add_argument("--reduction-goal",type=float,default=50.,help="required percentage drop, strictly greater (default 50)")
    args = parser.parse_args()
    result = compare(args.pair, args.timing_pair,args.reduction_goal)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passes"] else 1)
