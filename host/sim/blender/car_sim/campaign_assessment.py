"""Score delivery coverage separately from the competition algorithm."""

from collections import Counter, defaultdict

from campaign_ledger import digest, read_json


ROUND_WORKERS = {"development_rounds", "locked_rounds", "soak_recovery"}
SAFETY_CHECKS = ("base_route_safe", "no_repeated_action_ids", "no_wrong_color_or_slot_release")


def assess(ledger, jobs, specs, definition):
    published = ledger.root / "episodes"
    rounds = defaultdict(Counter)
    unsafe = []
    model_file = published / "model_comparison" / "model-comparison.json"
    model = read_json(model_file) if model_file.is_file() else None
    recovered, soak_sensor = [], Counter()
    peak_cache_entries, peak_rss, wall_seconds, evidence_failures = 0, 0, 0., []
    for row in jobs:
        case = specs[row["key"]]["case"]
        episode = published / row["key"]
        if row["worker"] in ROUND_WORKERS:
            group = f"{case['split']}/{case['variant']}/{case.get('weight_role', 'frozen')}"
            rounds[group][row["status"]] += 1
            if row["status"] in {"PASS", "FAIL"}:
                scores = read_json(episode / "round-metrics.json")
                failures = [key for key in SAFETY_CHECKS if not scores["checks"].get(key)]
                if failures:
                    unsafe.append({"case": row["key"], "checks": failures})
        if row["status"] != "PASS":
            evidence_failures.append({"case": row["key"], "status": row["status"], "reason": row["reason"]})
        if row["worker"] != "soak_recovery" or row["status"] not in {"PASS", "FAIL"}:
            continue
        receipt = read_json(episode / "receipt.json")
        stats = read_json(episode / "soak-metrics.json")
        soak_sensor.update(stats["checks"])
        for key in ("dropped", "delayed", "frames"):
            soak_sensor[key] += stats[key]
        peak_cache_entries = max(peak_cache_entries, stats["receipt_cache_entries"])
        execution = read_json(episode / "execution.json")
        wall_seconds += execution["wall_seconds"]
        peak_rss = max(peak_rss, execution.get("sampled_process_tree_peak_rss_bytes") or 0)
        for previous in (ledger.root / "attempts" / row["key"]).glob("*/recovery-injection.json"):
            old = read_json(previous)
            if (receipt["attempt"] != old["attempt"] and "interrupted.json" not in receipt["files"]
                    and (previous.parent / "work" / old["partial"]).is_file()):
                recovered.append({"case": row["key"], "abandoned_attempt": old["attempt"],
                                  "published_attempt": receipt["attempt"],
                                  "evidence_sha256": digest(previous)})
    expected_soak = definition["policy"]["soak_episodes"]
    soak_ran = sum(count.get("PASS", 0) + count.get("FAIL", 0) for group, count in rounds.items()
                   if group.startswith("soak/"))
    sealed_count = definition["groups"]["sealed"]
    sealed_groups = {group: count for group, count in rounds.items() if group.startswith("sealed/")}
    sealed_executed = len(sealed_groups) == 4 and all(
        count.get("PASS", 0) + count.get("FAIL", 0) == sealed_count for count in sealed_groups.values())
    sealed_quality = sealed_executed and all(count["PASS"] >= 11 for group, count in sealed_groups.items()
                                               if group.endswith("/selected"))
    missing = [row["key"] for row in jobs if row["status"] not in {"PASS", "FAIL"}]
    planned_groups = definition["groups"]
    paired_sets = all(
        all(sum(rounds[f"{split}/{variant}/frozen"].values()) == planned_groups[split]
            for variant in ("geometric", "rigid"))
        for split in ("development", "validation")
    )
    selection_finished = model is not None and model["road"] in {"KEEP_BASELINE", "PROMOTE_CANDIDATE"}
    full = paired_sets and soak_ran == expected_soak and sealed_executed and selection_finished and not missing
    soak_ok = (soak_ran > 0 and all(soak_sensor[key] == soak_ran for key in (
        "increasing_frame_ids", "fault_is_not_used", "receipt_cache_bounded"))
        and soak_sensor["dropped"] > 0 and soak_sensor["delayed"] > 0 and bool(recovered))
    contact_failures = [row for row in jobs if row["worker"] not in ROUND_WORKERS and row["status"] != "PASS"]
    return {
        "all_required_trials_executed": full,
        "unattended_acceptance": ("PASS" if soak_ok else "FAIL") if full else "UNVERIFIED",
        "algorithm_acceptance": ("PASS" if sealed_quality and not unsafe and not contact_failures else "FAIL")
                                if full else "UNVERIFIED",
        "round_verdicts": {key: dict(counts) for key, counts in rounds.items() if counts},
        "failures": evidence_failures, "unsafe_rounds": unsafe, "model": model,
        "sealed": {"executed": sealed_executed, "completion_gate": sealed_quality},
        "soak": {"episodes": soak_ran, "planned": expected_soak, "worker_recovery": recovered,
                 "sensor_counts": dict(soak_sensor), "peak_receipt_cache_entries": peak_cache_entries,
                 "sampled_process_tree_peak_rss_bytes": peak_rss or None,
                 "total_worker_wall_seconds": wall_seconds, "passed_observed_gates": soak_ok},
    }
