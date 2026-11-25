"""Deterministic competition fixtures, split by material and field family."""

from itertools import combinations
import random

from scenario_catalog import ORIGINAL_TASK


VARIANTS = ("geometric", "rigid")
VALIDATION_FAMILIES = {"124", "135", "236", "456"}
SEALED_FAMILIES = {"126", "145", "234", "356"}
FAMILIES = tuple("".join(map(str, triple)) for triple in combinations(range(1, 7), 3))
DEVELOPMENT_FAMILIES = set(FAMILIES) - VALIDATION_FAMILIES - SEALED_FAMILIES
SPLITS = {
    "development": (DEVELOPMENT_FAMILIES, 5000),
    "validation": (VALIDATION_FAMILIES, 6000),
    "sealed": (SEALED_FAMILIES, 7000),
}


def fixture(family, index, seed, split):
    rng = random.Random(seed)
    number = FAMILIES.index(family)
    colors = list(map(int, family))
    first, second = (rng.sample(colors, 3) for _ in range(2))
    slot_order = [rng.sample([1, 2, 3], 3) for _ in range(2)]
    task = "+".join("".join(map(str, group))
                    for group in (first, slot_order[0], second, slot_order[1]))
    orders = [rng.sample(colors, 3) for _ in range(2)]
    if family == "156" and index == 0 and split == "development":
        task, orders = ORIGINAL_TASK, [[1, 5, 6], [5, 1, 6]]
    return {
        "seed": seed, "task": task, "raw_orders": orders,
        "start_id": f"START_{1 + (number + index) % 2}",
        "split": split, "layout_family": f"gray-{family}",
        "layout": {
            "qr_y_offset_m": round(-.045 + .030 * (number % 4), 3),
            "qr_z_offset_m": round(-.018 + .009 * (number // 4), 3),
            "obstacle_center_m": [round(.860 + .037 * (number % 5), 3), round(-.365 - .07 * (number // 5), 3)],
        },
        "tray_direction": 1 if (number + index) % 2 else -1,
        "period_ms": (6000, 8000, 10000)[(number + index) % 3],
        "tray_phase": (index + number) % 3,
        "tray_dwell_ms": (3100, 3300, 3400)[(2 * index + number) % 3],
        "tray_stop_error_deg": [round(rng.uniform(-.42, .42), 2) for _ in range(3)],
        "exposure_ev": (0., -.18, .18, -.10, .10)[(number + index) % 5],
    }


def competition_cases(split):
    families, seed_start = SPLITS[split]
    # Commit all layouts before the runs, with paired geometric and rigid scenes.
    definitions = [fixture(family, index, seed_start + 20 * index + offset, split)
                   for index in range(3) for offset, family in enumerate(sorted(families))]
    return [{**case, "variant": variant, "key": f"{split}-{case['seed']}-{variant}",
             "collect_data": split != "sealed" and variant == "geometric", "compact_frames": True}
            for case in definitions for variant in VARIANTS]


def soak_cases(count, seed_start):
    cases = []
    for index in range(count):
        seed = seed_start + index
        family = FAMILIES[index % len(FAMILIES)]
        case = fixture(family, index // len(FAMILIES), seed, "soak")
        cases.append({**case, "key": f"soak-{seed}", "variant": VARIANTS[index % 2],
                      "frame_faults": True, "compact_frames": True,
                      "recovery_probe": index == 0})
    return cases
