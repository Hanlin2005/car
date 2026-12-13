"""Build the corner-network training index from the car's recordings (../../car-data).

One row per frame: image path, class (0 none, 1 left corner, 2 right corner), lens-to-kink
distance in cm (empty = unknown, not trained), the lane detector's offset/heading for that frame
(empty = unknown), a sample weight, which split, and where the label came from.

Label sources
  cal      14 frames the user measured with a tape at the mat's left corner (truth.csv), the
           four mid-turn frames count as "none" (no corner ahead to sight).           -> val
  push     drive-20261212-011106: hand push from 31 in to the kink, 80.8 cm of wheel travel.
           distance = 78.7 cm scaled by the travel left.                              -> train
  stop     drive-20261212-012503: live run that stopped with the lens at the kink (83.7 cm). -> val
  turning  frames inside the corner phase with > 15 deg already turned: "none".       -> train
  approach frames before the turn in the purple-marked runs: class left, distance unknown.
  far      frames of any other run with more than FAR_CM of travel still ahead of where the
           run ended (a run ends at or before the corner, never past it unless it turned): "none".

Run:  python build_dataset.py            -> dataset/index.csv
"""
import csv
import glob
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("CAR_DATA", os.path.join(HERE, "..", "..", "..", "car-data"))
CAL = os.environ.get("CAL_DIR", os.path.join(HERE, "cal"))
OUT = os.path.join(HERE, "dataset", "index.csv")
FAR_CM = 100.0          # travel still ahead of the run's end beyond which no corner can be in view
FAR_PER_RUN = 25        # at most this many far-away negatives from one run
START_IN = 31.0         # the push run started with the lens 31 in from the kink
random.seed(0)

CAL_TRUTH = {  # label -> (class, dist_cm or None)
    "in31": (1, 31 * 2.54), "in27": (1, 27 * 2.54), "in23": (1, 23 * 2.54), "in19": (1, 19 * 2.54),
    "in15": (1, 15 * 2.54), "in11": (1, 11 * 2.54), "in8": (1, 8 * 2.54), "in5": (1, 5 * 2.54),
    "in2": (1, 2 * 2.54), "in0": (1, 0.0),
    "curve20": (0, None), "curve45": (0, None), "curve70": (0, None), "curve90": (0, None),
}


def read_log(run):
    path = os.path.join(run, "log.csv")
    try:
        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
    except Exception:
        return []
    good = []
    for r in rows:
        if not r.get("file") or not os.path.exists(os.path.join(run, r["file"])):
            continue
        try:
            r["_travel"] = float(r.get("left_dist") or "nan")
        except ValueError:
            r["_travel"] = float("nan")
        good.append(r)
    return good


def fnum(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def teacher(r):
    """The classical detector's offset/heading when it saw the lane (distilled into the net)."""
    if r.get("seen") == "1" and r.get("offset_cm") and r.get("heading_rad"):
        return fnum(r["offset_cm"]), fnum(r["heading_rad"])
    return None, None


def main():
    rows = []

    def add(path, cls, dist, off, hdg, weight, split, source):
        rows.append(dict(file=os.path.abspath(path), cls=cls, dist_cm="" if dist is None else f"{dist:.1f}",
                         offset_cm="" if off is None else f"{off:.2f}", heading_rad="" if hdg is None else f"{hdg:.4f}",
                         weight=weight, split=split, source=source))

    # cal
    for label, (cls, dist) in CAL_TRUTH.items():
        p = os.path.join(CAL, label + ".jpg")
        if os.path.exists(p):
            add(p, cls, dist, None, None, 3.0, "val", "cal")

    runs = sorted(glob.glob(os.path.join(DATA, "runs", "drive-*")))
    for run in runs:
        name = os.path.basename(run)
        log = read_log(run)
        if len(log) < 5:
            continue
        travel = [r["_travel"] for r in log]
        end = max(t for t in travel if t == t) if any(t == t for t in travel) else None
        phases = {r.get("corner_phase") for r in log}

        if name == "drive-20261212-011106":           # hand push, 31 in -> lens at the kink
            for r in log:
                left = max(0.0, end - r["_travel"])
                dist = START_IN * 2.54 * left / end
                off, hdg = teacher(r)
                add(os.path.join(run, r["file"]), 1, dist, off, hdg, 2.0, "train", "push")
            continue
        if name == "drive-20261212-012503":           # live run, stopped at the kink
            for r in log:
                left = max(0.0, end - r["_travel"])
                off, hdg = teacher(r)
                add(os.path.join(run, r["file"]), 1, left, off, hdg, 1.0, "val", "stop")
            continue
        if name == "drive-20261212-012320":           # odometry reset mid-run: unusable distances
            continue

        if "turn" in phases and not name.startswith("drive-20261212-022"):
            continue                                   # older courses turned both ways: no direction label
        if "turn" in phases:
            # approach frames before the turn: a left corner ahead (the purple-marked runs), distance unknown
            turn_i = next(i for i, r in enumerate(log) if r.get("corner_phase") == "turn")
            for i, r in enumerate(log):
                off, hdg = teacher(r)
                if i < turn_i and r.get("corner_phase") in ("", "approach", None):
                    if r["_travel"] == r["_travel"] and log[turn_i]["_travel"] - r["_travel"] < 85:
                        add(os.path.join(run, r["file"]), 1, None, off, hdg, 0.7, "train", "approach")
                elif r.get("corner_phase") == "turn" and (fnum(r.get("corner_turned_deg")) or 0) > 15:
                    add(os.path.join(run, r["file"]), 0, None, None, None, 1.0, "train", "turning")
            continue

        if end is None:
            continue
        far = [r for r in log if r["_travel"] == r["_travel"] and end - r["_travel"] > FAR_CM]
        random.shuffle(far)
        for r in far[:FAR_PER_RUN]:
            off, hdg = teacher(r)
            add(os.path.join(run, r["file"]), 0, None, off, hdg, 1.0, "train", "far")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    from collections import Counter
    print(f"{len(rows)} rows -> {OUT}")
    print(Counter((r["split"], r["source"], r["cls"]) for r in rows))


if __name__ == "__main__":
    main()
