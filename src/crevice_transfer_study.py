"""Sweep the five methods over layouts nobody demonstrated on.

Each recorded demonstration is treated as the one manoeuvre a human was called
in to perform.  The test layouts are that same hazard perturbed: the start pose
moves, the crevices change length and angle, they shift, and a necked crack's
neck slides along it.  Nothing is re-demonstrated.  The question each trial
asks is whether the stored manoeuvre still gets the rover across.

Two metrics matter more than the success rate.  The first is where the path
crossed each crevice, measured in that crevice's own frame: on a necked crack
that is the whole task, and on a free-ended slit it is the side the human
chose.  The second is the configuration distance between the test layout and
the demonstrated one, because a method that holds up as that distance grows is
the only kind worth storing.

Usage:
    python src/crevice_transfer_study.py --demos data/crevice/demos.json
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from crevice_transfer import METHODS, Library, global_reference, run_method
from crevice_world import (Crevice, Demonstration, Layout, crossing_offsets,
                           load_demonstrations, rounded_ends)


def displace_start(layout: Layout, rng: np.random.Generator, *,
                   lateral_m: float, heading_deg: float) -> Layout:
    """Move only where the rover starts from, leaving the hazard untouched.

    This is the original question the project was set up to ask: the same
    crevice, approached from somewhere the human never started. Bundling it
    into the general perturbation made it unreportable, because one number
    then covered both the start moving and the hazard moving.
    """
    return layout.replace_start(
        float(layout.start[0] + rng.normal(0.0, lateral_m)),
        float(layout.start[1]),
        float(layout.start_heading + np.radians(rng.normal(0.0, heading_deg))))


def perturb(layout: Layout, rng: np.random.Generator, *, strength: float,
            neck_jitter: float = 0.04) -> Layout:
    """Move the hazard without changing what kind of hazard it is.

    ``neck_jitter`` is deliberately a separate knob from ``strength`` rather
    than scaling with it, because the two ask different questions and mixing
    them answers neither.

    ``strength`` moves the crack: where it sits, how long it is, how it is
    turned. All of that changes the neck's world position while leaving its
    position *along the crack* alone, which is exactly the change a manoeuvre
    stored in the crack's own frame should absorb and one stored against the
    start and the goal should not.

    ``neck_jitter`` slides the neck along the crack. A neck is about 2 m wide,
    so a jitter of 0.15 on a 13 m half-length moves it roughly 2 m and the
    crossing point a stored manoeuvre aims at is simply not a gap any more.
    No open-loop method can survive that, which is a finding about open-loop
    replay rather than a comparison between frames, so it gets its own sweep.
    """
    crevices = []
    for crevice in layout.crevices:
        shift = rng.normal(0.0, 0.6 * strength, 2)
        updates = dict(
            cx=crevice.cx + shift[0],
            cy=crevice.cy + shift[1],
            half_length=crevice.half_length * (1.0 + rng.normal(0.0, 0.12 * strength)),
            angle=crevice.angle + np.radians(rng.normal(0.0, 9.0 * strength)),
        )
        if crevice.has_neck:
            # The neck slides along the crack, which is the perturbation that
            # separates a manoeuvre stored relative to the crack from one
            # stored relative to the start and the goal.
            fraction = float(crevice.neck_centre) / crevice.half_length
            fraction = float(np.clip(fraction + rng.normal(0.0, neck_jitter),
                                     -0.9, 0.9))
            updates["neck_centre"] = fraction * updates["half_length"]
        crevices.append(replace(crevice, **updates))
    start_x = layout.start[0] + rng.normal(0.0, 1.0 * strength)
    heading = layout.start_heading + np.radians(rng.normal(0.0, 18.0 * strength))
    moved = Layout(tuple(crevices), np.array((start_x, layout.start[1])), heading,
                   layout.goal, layout.width, layout.height, layout.rover_radius)
    return moved


def configuration_distance(demo: Layout, test: Layout) -> float:
    """A single number for how far a test layout sits from the demonstrated one.

    Position, length and angle are combined in metres, with the angle converted
    through the crevice's own half-length so a rotation counts as the distance
    it moves the crevice tip.
    """
    terms = [float(np.linalg.norm(test.start - demo.start)),
             2.0 * abs(test.start_heading - demo.start_heading)]
    for a, b in zip(demo.crevices, test.crevices):
        terms.append(float(np.hypot(b.cx - a.cx, b.cy - a.cy)))
        terms.append(abs(b.half_length - a.half_length))
        terms.append(abs(b.angle - a.angle) * a.half_length)
        if a.has_neck and b.has_neck:
            terms.append(abs(float(b.neck_centre) - float(a.neck_centre)))
    return float(np.mean(terms))


def crossing_error(demo: Demonstration, layout: Layout, path: np.ndarray) -> float:
    """Mean absolute difference in crossing position, in crack half-lengths.

    Only crevices that have a neck are counted. On a branching fissure the
    pocket's lid and side wall are obstacles the rover goes round rather than
    through, and a path that passes beyond one of their ends still registers a
    crossing of the infinite line through it, at offsets like -1.34 that mean
    nothing. Averaging those in buries the quantity the metric exists for,
    which is whether the rover crossed at the neck it was shown.
    """
    wanted = crossing_offsets(demo.layout, demo.path)
    got = crossing_offsets(layout, path)
    necked = [i for i, c in enumerate(demo.layout.crevices) if c.has_neck]
    keep = necked or range(len(wanted))
    pairs = [(wanted[i], got[i]) for i in keep
             if i < len(got) and not (np.isnan(wanted[i]) or np.isnan(got[i]))]
    if not pairs:
        return float("nan")
    return float(np.mean([abs(w - g) for w, g in pairs]))


def side_match(demo: Demonstration, layout: Layout, path: np.ndarray) -> float:
    """Did the drive take the same gap as the human, on the crack with gaps?

    Restricted to crevices that have a neck, for the same reason the crossing
    error is: on a branching fissure the pocket's lid and side wall are
    obstacles the rover goes round, and counting them dilutes the quantity
    being measured. Averaging over all three crevices reported 91% agreement
    where the gap itself agreed on 83%, because a drive that took the wrong
    gap still "matched" on the two obstacles it merely drove past.
    """
    wanted = rounded_ends(demo.layout, demo.path)
    got = rounded_ends(layout, path)
    necked = [i for i, c in enumerate(demo.layout.crevices) if c.has_neck]
    keep = necked or range(len(wanted))
    pairs = [(wanted[i], got[i]) for i in keep
             if i < len(got) and wanted[i] != 0 and got[i] != 0]
    if not pairs:
        return float("nan")
    return float(np.mean([w == g for w, g in pairs]))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demos", default="data/crevice/demos.json")
    parser.add_argument("--out", default="results/crevice/transfer.csv")
    parser.add_argument("--trials", type=int, default=24,
                        help="perturbed layouts per demonstration per strength")
    parser.add_argument("--strengths", type=float, nargs="+",
                        default=[0.0, 0.5, 1.0, 1.5])
    parser.add_argument("--only-necked", action="store_true",
                        help="restrict to wall-spanning cracks, the hazards a "
                             "planner cannot simply round")
    parser.add_argument("--neck-jitter", type=float, default=0.04,
                        help="how far the neck slides along its crack, as a "
                             "fraction of half-length (see perturb)")
    parser.add_argument("--seed", type=int, default=20261129)
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS,
                        help="Limit execution to the selected planner arms.")
    args = parser.parse_args()
    methods = tuple(dict.fromkeys(args.methods))

    demos = load_demonstrations(args.demos)
    if args.only_necked:
        # "any" rather than "all": a branching fissure is one necked crack
        # plus the solid branches that close the pocket behind it, and those
        # branches have no neck of their own.
        demos = [d for d in demos if any(c.has_neck for c in d.layout.crevices)]
    rng = np.random.default_rng(args.seed)
    rows: list[dict] = []
    out = Path(args.out)

    def checkpoint() -> None:
        """Write everything measured so far, after every demonstration.

        A previous sweep in this project wrote only at the end, the directory
        went missing mid-run, and an hour of completed work was lost. Writing
        as it goes costs nothing and removes the failure mode.
        """
        if not rows:
            return
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    for demo in demos:
        library = Library.learn(demo)
        necked = any(c.has_neck for c in demo.layout.crevices)
        branching = necked and not all(c.has_neck for c in demo.layout.crevices)
        print(f"demo #{demo.index}: {demo.n_crevices} crevice(s), "
              f"{'branching fissure' if branching else 'necked crack' if necked else 'free-ended slit'}, "
              f"{demo.length_m:.1f} m")
        for strength in args.strengths:
            for trial in range(args.trials if strength > 0 else 1):
                layout = (demo.layout if strength == 0.0
                          else perturb(demo.layout, rng, strength=strength,
                                       neck_jitter=args.neck_jitter))
                if layout.clearance(*layout.start) <= 0.0:
                    continue
                reference = global_reference(layout)
                if reference is None:
                    continue  # the perturbation sealed the world; not a fair test
                feasible = float(np.sum(np.linalg.norm(
                    np.diff(reference, axis=0), axis=1)))
                distance = configuration_distance(demo.layout, layout)
                for method in methods:
                    result = run_method(method, library, layout)
                    rows.append(dict(
                        demo=demo.index, necked=int(necked), method=method,
                        strength=strength, neck_jitter=args.neck_jitter,
                        trial=trial,
                        configuration_distance_m=round(distance, 4),
                        success=int(result.success), reason=result.reason,
                        min_clearance_m=round(result.min_clearance_m, 4),
                        distance_m=round(result.distance_m, 3),
                        feasible_m=round(feasible, 3),
                        crossing_error=round(
                            crossing_error(demo, layout, result.path), 4),
                        side_match=round(side_match(demo, layout, result.path), 4),
                        cross_track_rmse_m=round(result.cross_track_rmse_m, 4),
                    ))
        done = [r for r in rows if r["demo"] == demo.index]
        for method in methods:
            subset = [r for r in done if r["method"] == method]
            ok = sum(r["success"] for r in subset)
            print(f"    {method:22s} {ok:3d}/{len(subset):3d}")
        checkpoint()

    checkpoint()
    print(f"\nwrote {len(rows)} trials to {out}\n")

    print(f"{'method':24s} {'reached':>9s} {'clearance':>10s} "
          f"{'crossing err':>13s} {'side match':>11s}")
    for method in methods:
        subset = [r for r in rows if r["method"] == method]
        ok = [r for r in subset if r["success"]]
        clearance = [r["min_clearance_m"] for r in ok]
        crossing = [r["crossing_error"] for r in ok
                    if not np.isnan(r["crossing_error"])]
        sides = [r["side_match"] for r in ok if not np.isnan(r["side_match"])]
        print(f"{method:24s} {100 * len(ok) / max(len(subset), 1):7.0f}%  "
              f"{np.median(clearance) if clearance else float('nan'):9.2f}m "
              f"{np.mean(crossing) if crossing else float('nan'):12.3f} "
              f"{100 * np.mean(sides) if sides else float('nan'):9.0f}%")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
