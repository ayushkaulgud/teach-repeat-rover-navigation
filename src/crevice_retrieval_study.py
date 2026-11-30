"""Does a stored manoeuvre transfer to a similar hazard, or only to the same one?

Every guided result in this project so far handed the planner a hint that was
chosen knowing which opening was viable. That measures the value of the
information. It does not measure teach-and-repeat, because on Mars nobody is
standing by to say which stored manoeuvre applies.

This closes that gap. The rover must retrieve a stored demonstration from what
it can actually measure about the hazard in front of it, and the hidden part of
the world is what decides whether the retrieved choice was right.

The worlds are the paired fixtures from ``crevice_matched_gap_study``: the two
worlds in a pair share the start, goal, barrier, both openings and the divider,
and differ only in which side carries the pocket roof. That roof sits about
4.5 m beyond the barrier, so no arm can see it before committing. Each pair
passes an independent footprint-inflated connectivity check for exactly one
viable opening per world.

Five arms, same follower, same planner, same sensor:

``none``       no stored manoeuvre. The scan-only planner alone.
``retrieved``  nearest neighbour over the stored library, matched on what the
               rover can measure of the barrier, then the matched human's
               crossing side mapped onto the openings in front of it. This is
               literal teach-and-repeat against a hazard that resembles a
               taught one.
``gated``      the retrieved hint, used only when the match is close. Otherwise
               the rover drives unguided. The deployment-shaped version.
``revisit``    a hint carrying the viable opening, as a demonstration recorded
               on *this* hazard would. Teach-and-repeat against the same hazard.
``stale``      a hint pointing at the other opening, as a demonstration from a
               hazard that looked alike but was not would. The safety case.

Retrieval is given idealized measurement of the barrier it faces: exact angle,
extent, opening offsets and opening widths, with nothing from beyond the
barrier. That is deliberately generous. A perception pipeline could only do
worse, so a null here is a statement about the information in a stored
manoeuvre rather than about feature extraction.

Usage:
    python src/crevice_retrieval_study.py --pairs 12 --horizons 2 3 4 6
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_matched_gap_study import RecordApproach, check_pair, first_gap
from crevice_planners import SensorModel, drive_local
from crevice_world import (Crevice, Layout, crossing_offsets,
                           load_demonstrations)

ARMS = ("none", "retrieved", "gated", "revisit", "stale")

# Features are z-scored over the library before matching, so this threshold is
# in pooled standard deviations of the library's own spread. 1.0 admits a match
# no further from the query than a typical library layout sits from the mean.
GATE = 1.0


def barrier_of(layout: Layout) -> tuple[int, Crevice]:
    """The crevice with openings: the one the rover has to get through."""
    for index, crevice in enumerate(layout.crevices):
        if crevice.has_neck:
            return index, crevice
    raise ValueError("layout has no crevice with an opening")


def observable_features(layout: Layout) -> np.ndarray:
    """What the rover can measure of the hazard without seeing past it.

    Everything here is a property of the barrier itself or of the rover's pose
    relative to it. Nothing describes the space beyond, which is the whole
    point: the pocket roof is the hidden variable the stored manoeuvre would
    have to carry, and it cannot be read off the approach.
    """
    _, barrier = barrier_of(layout)
    axis = np.array((np.cos(barrier.angle), np.sin(barrier.angle)))
    normal = np.array((-axis[1], axis[0]))
    centre = np.array((barrier.cx, barrier.cy))
    offsets = sorted(c / barrier.half_length for c, _ in barrier.necks)
    widths = sorted(w for _, w in barrier.necks)
    to_start = np.asarray(layout.start, float) - centre
    to_goal = np.asarray(layout.goal, float) - centre
    return np.array([
        barrier.angle,
        barrier.half_length,
        offsets[0], offsets[-1],
        widths[0], widths[-1],
        float(axis @ to_start) / barrier.half_length,
        float(normal @ to_start),
        float(axis @ to_goal) / barrier.half_length,
    ], float)


def human_side(demo) -> float:
    """Which opening the human took, as a sign on the barrier's own axis."""
    index, _ = barrier_of(demo.layout)
    offset = crossing_offsets(demo.layout, demo.path)[index]
    return float(np.sign(offset)) if not np.isnan(offset) else 0.0


class Library:
    """The stored demonstrations, indexed by what the rover can measure."""

    def __init__(self, demos):
        usable = [d for d in demos
                  if any(c.has_neck for c in d.layout.crevices)
                  and human_side(d) != 0.0]
        self.index = [d.index for d in usable]
        self.sides = np.array([human_side(d) for d in usable])
        raw = np.array([observable_features(d.layout) for d in usable])
        self.centre = raw.mean(axis=0)
        # A feature the library never varies carries no information, so it must
        # not dominate the metric once scaled. Guarding the scale at 1e-6 would
        # divide a tiny real difference into a huge one.
        self.scale = np.where(raw.std(axis=0) > 1e-3, raw.std(axis=0), np.inf)
        self.table = (raw - self.centre) / self.scale

    def retrieve(self, layout: Layout) -> tuple[float, float, int]:
        """Return the matched demo's crossing side, its distance, and its id."""
        query = (observable_features(layout) - self.centre) / self.scale
        gaps = np.linalg.norm(self.table - query, axis=1)
        best = int(np.argmin(gaps))
        # Distance is normalized per feature so libraries of different widths
        # stay comparable against GATE.
        return (float(self.sides[best]),
                float(gaps[best] / np.sqrt(len(query))),
                self.index[best])


def make_pair(rng: np.random.Generator):
    """Paired worlds, identical on approach, opposite beyond the barrier.

    Mirrors ``crevice_matched_gap_study.make_pair``. Kept here rather than
    imported so this study's fixtures cannot drift if that one is retuned, and
    so the openings can be stated explicitly as equal in width: a width
    difference would be an observable cue to viability, and the stored library
    has identical widths on both openings of every demonstration, so it could
    not have taught the rover to read one.
    """
    x, y = 10.0, 5.5
    offset = rng.uniform(2.5, 3.5)
    half_gap = rng.uniform(0.95, 1.25)
    roof = rng.uniform(9.6, 10.4)
    barrier = Crevice(x, y, 10.5, 0.30, 0, -offset, half_gap,
                      ((offset, half_gap),))
    divider = Crevice(x, (y + roof) / 2, (roof - y) / 2 + 0.20, 0.30, np.pi / 2)
    common = Layout((barrier, divider), np.array((x + rng.uniform(-2, 2), 1.2)),
                    np.pi / 2, np.array((x, 12.8)), 20.0, 14.0)
    return tuple(
        replace(common, crevices=(*common.crevices,
                                  Crevice(x - viable * 5, roof, 5.2, 0.30, 0)))
        for viable in (-1, 1)
    )


def gap_waypoint(layout: Layout, side: float) -> np.ndarray:
    """A single point at the mouth of the opening on the requested side."""
    _, barrier = barrier_of(layout)
    axis = np.array((np.cos(barrier.angle), np.sin(barrier.angle)))
    centre = np.array((barrier.cx, barrier.cy))
    chosen = min(barrier.necks, key=lambda n: abs(np.sign(n[0]) - side))
    return (centre + chosen[0] * axis)[None, :]


def run(pairs: int, seed: int, horizons, library: Library, out: Path):
    rng = np.random.default_rng(seed)
    rows: list[dict] = []
    for pair_id in range(pairs):
        pair = make_pair(rng)
        check_pair(pair)
        for horizon in horizons:
            by_arm: dict[str, list[dict]] = {}
            for arm in ARMS:
                arm_rows = []
                for viable, layout in zip((-1, 1), pair):
                    side, match, matched_id = library.retrieve(layout)
                    if arm == "none":
                        hint = 0.0
                    elif arm == "retrieved":
                        hint = side
                    elif arm == "gated":
                        hint = side if match <= GATE else 0.0
                    elif arm == "revisit":
                        hint = float(viable)
                    else:
                        hint = float(-viable)
                    guide = None if hint == 0.0 else gap_waypoint(layout, hint)
                    recorder = RecordApproach(SensorModel(range_m=horizon))
                    result = drive_local(layout, sensor=recorder, guide=guide)
                    first = first_gap(layout, result.path)
                    arm_rows.append(dict(
                        pair=pair_id, sensor_range_m=horizon, viable_gap=viable,
                        arm=arm, hint_side=hint,
                        retrieved_side=side, match_distance=round(match, 4),
                        matched_demo=matched_id, gate_open=int(match <= GATE),
                        first_gap=first, first_gap_viable=int(first == viable),
                        entered_decoy=int(first == -viable),
                        reached=int(result.success),
                        collision=int(result.min_clearance_m <= 0),
                        distance_m=round(result.distance_m, 3),
                        min_clearance_m=round(result.min_clearance_m, 4),
                        reason=result.reason,
                    ))
                by_arm[arm] = arm_rows
            for arm, arm_rows in by_arm.items():
                for row, baseline in zip(arm_rows, by_arm["none"]):
                    row["distance_delta_vs_none_m"] = round(
                        row["distance_m"] - baseline["distance_m"], 3)
                    rows.append(row)
        # Written every pair: a sweep that only writes at the end has cost this
        # project an hour before.
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print(f"  pair {pair_id} done ({len(rows)} drives)", flush=True)
    return rows


def wilson(k: int, n: int) -> tuple[float, float]:
    if n == 0:
        return (0.0, 0.0)
    z, p = 1.96, k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = (z / (1 + z * z / n)) * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (max(0.0, centre - half), min(1.0, centre + half))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos_branching.json")
    parser.add_argument("--pairs", type=int, default=12)
    parser.add_argument("--horizons", type=float, nargs="+",
                        default=[2.0, 3.0, 4.0, 6.0])
    parser.add_argument("--seed", type=int, default=20261130)
    parser.add_argument("--out", type=Path,
                        default=Path("results/crevice/retrieval.csv"))
    args = parser.parse_args()
    if args.pairs < 1 or any(not np.isfinite(h) or h <= 0 for h in args.horizons):
        parser.error("use a positive pair count and finite, positive horizons")
    horizons = sorted(set(args.horizons))

    library = Library(load_demonstrations(args.demos))
    left = int(np.sum(library.sides < 0))
    print(f"library: {len(library.sides)} demonstrations, "
          f"{left} crossed left and {len(library.sides) - left} crossed right")

    rows = run(args.pairs, args.seed, horizons, library, args.out)

    print(f"\nTook the viable opening first "
          f"(pairs are the unit of replication, {args.pairs} pairs)")
    print(f"  {'arm':11s}" + "".join(f"{h:>18.0f} m" for h in horizons))
    for arm in ARMS:
        cells = []
        for horizon in horizons:
            subset = [r for r in rows if r["arm"] == arm
                      and r["sensor_range_m"] == horizon]
            k = sum(r["first_gap_viable"] for r in subset)
            lo, hi = wilson(k, len(subset))
            cells.append(f"{k:3d}/{len(subset):<3d}({100 * lo:2.0f}-{100 * hi:3.0f})")
        print(f"  {arm:11s}" + "".join(f"{c:>20s}" for c in cells))

    print("\nMedian travel against the unguided run of the same world (m)")
    print(f"  {'arm':11s}" + "".join(f"{h:>12.0f} m" for h in horizons))
    for arm in ARMS:
        cells = []
        for horizon in horizons:
            subset = [r for r in rows if r["arm"] == arm
                      and r["sensor_range_m"] == horizon]
            cells.append(f"{statistics.median(r['distance_delta_vs_none_m'] for r in subset):+8.2f}")
        print(f"  {arm:11s}" + "".join(f"{c:>14s}" for c in cells))

    print("\nSafety and completion across every drive")
    for arm in ARMS:
        subset = [r for r in rows if r["arm"] == arm]
        print(f"  {arm:11s} reached {sum(r['reached'] for r in subset):3d}/"
              f"{len(subset):<3d} collisions {sum(r['collision'] for r in subset)}")

    gated = [r for r in rows if r["arm"] == "gated"]
    print(f"\nRetrieval match distance: median "
          f"{statistics.median(r['match_distance'] for r in gated):.3f} "
          f"pooled SD, gate open on {sum(r['gate_open'] for r in gated)}"
          f"/{len(gated)} drives at GATE={GATE}")
    matched = {r["matched_demo"] for r in gated}
    print(f"Retrieval selected {len(matched)} distinct demonstrations: "
          f"{sorted(matched)}")
    print(f"\nwrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
