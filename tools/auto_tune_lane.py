#!/usr/bin/env python3
"""Offline auto-tuner for LaneDetector colour thresholds.

There is no hand-labelled ground truth, so the physical lane geometry is used
as a pseudo-label: the lane has a constant real width, hence in the image the
distance between the yellow and white tape at row `y` must follow the line
`width(y) = k * (y - y0)`. A detection of BOTH tapes whose pixel distance
matches that model is almost certainly correct (an inlier); one that is far
from it is almost certainly wrong (an outlier). The tuner maximises

    score = inliers - outlier_penalty * outliers

over the HSV thresholds with a random search followed by coordinate descent.
It reads frames only and never touches the robot.

    python3 tools/auto_tune_lane.py --frames datasets/hand_walk/raw \
        --output lane_thresholds.yaml
"""
import argparse
import glob
import json
from multiprocessing import Pool
from pathlib import Path
import random
import sys

import cv2 as cv
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'rover_contest'))
from rover_contest.lane_follower import LaneDetector  # noqa: E402

EVAL_ROWS = [278, 318]          # rows scored (same band as the production ROI); see --roi-*
INLIER_TOL = 0.10               # |width / model - 1| <= 10 %  -> inlier
OUTLIER_TOL = 0.25              # > 25 % -> outlier
SEARCH = {                      # name: (low, high) inclusive integer ranges
    'yellow_h_min': (2, 20), 'yellow_h_max': (22, 70),
    'yellow_s_min': (15, 170), 'yellow_v_min': (70, 245),
    'white_s_max': (30, 120), 'white_v_min': (100, 210),
    'yellow_r_minus_b': (4, 100),
}

_FRAMES = None
_MODEL = None


def _init(frames, model):
    global _FRAMES, _MODEL
    _FRAMES, _MODEL = frames, model


def width_model(y):
    k, y0 = _MODEL
    return max(20.0, k * (y - y0))


def detect_rows(params, frames):
    # use_width_prior=False: the edges are chosen WITHOUT the geometry prior, so agreement with the
    # width model is independent evidence that both tapes were found correctly.
    det = LaneDetector(**params, roi_y_start=EVAL_ROWS[0], roi_y_end=EVAL_ROWS[1], roi_y_step=10,
                       use_width_prior=False)
    for image in frames:
        yield det.detect(image)


def evaluate(params):
    inliers = outliers = frames_ok = 0
    for result in detect_rows(params, _FRAMES):
        good = 0
        for y, lx, rx, *_ in result.samples:
            if lx is None or rx is None:
                continue
            rel = (rx - lx) / width_model(y) - 1.0
            if abs(rel) <= INLIER_TOL:
                inliers += 1
                good += 1
            elif abs(rel) > OUTLIER_TOL:
                outliers += 1
        frames_ok += good >= 2
    return inliers, outliers, frames_ok


def score(stats, penalty):
    inliers, outliers, _ = stats
    return inliers - penalty * outliers


def fit_width_model(frames, params):
    ys, ws = [], []
    for result in detect_rows(params, frames):
        for y, lx, rx, *_ in result.samples:
            if lx is not None and rx is not None:
                ys.append(y)
                ws.append(rx - lx)
    ys, ws = np.asarray(ys, float), np.asarray(ws, float)
    for y in sorted(set(ys)):
        sel = ws[ys == y]
        print(f'  row {int(y)}: n={len(sel)} width median={np.median(sel):.0f} '
              f'p25={np.percentile(sel, 25):.0f} p75={np.percentile(sel, 75):.0f}', flush=True)
    keep = np.ones(len(ys), bool)
    for _ in range(6):                      # iterative trimmed least squares
        slope, icpt = np.polyfit(ys[keep], ws[keep], 1)
        res = ws - (slope * ys + icpt)
        mad = np.median(np.abs(res[keep])) + 1e-6
        keep = np.abs(res) < 3.0 * 1.4826 * mad
    return float(slope), float(-icpt / slope), int(keep.sum()), int(len(ys))


def clip(name, value):
    low, high = SEARCH[name]
    return int(min(high, max(low, round(value))))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--frames', required=True, help='Directory with *.jpg frames')
    parser.add_argument('--step', type=int, default=2, help='Use every N-th frame')
    parser.add_argument('--random', type=int, default=300, help='Random-search samples')
    parser.add_argument('--descent', type=int, default=3, help='Coordinate-descent sweeps')
    parser.add_argument('--penalty', type=float, default=2.0, help='Outlier penalty')
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--roi-start', type=int, default=278)
    parser.add_argument('--roi-end', type=int, default=318)
    parser.add_argument('--slice', default='', help='Frame index range START:END (after sorting) for tuning / eval')
    parser.add_argument('--eval-only', default='', help='Score this YAML on the selected frames and exit')
    parser.add_argument('--jobs', type=int, default=0, help='Worker processes (0 = all cores)')
    parser.add_argument('--output', default='lane_thresholds_auto.yaml')
    args = parser.parse_args()

    EVAL_ROWS[:] = [args.roi_start, args.roi_end]
    files = sorted(glob.glob(str(Path(args.frames) / '*.jpg')))
    if args.slice:
        lo, hi = (int(v) if v else None for v in args.slice.split(':'))
        files = files[lo:hi]
    files = files[::args.step]
    frames = [cv.resize(cv.imread(f), (640, 480)) for f in files]
    if not frames:
        parser.exit(1, 'No frames found\n')
    base = {k: v for k, v in vars(LaneDetector()).items() if k in SEARCH}
    slope, y0, n_in, n_all = fit_width_model(frames, base)
    model = (slope, y0)
    print(f'{len(frames)} frames; lane width model: width(y) = {slope:.3f} * (y - {y0:.1f})'
          f'  ({n_in}/{n_all} rows used for the fit)', flush=True)

    rng = random.Random(args.seed)
    with Pool(args.jobs or None, initializer=_init, initargs=(frames, model)) as pool:
        base_stats = pool.apply(evaluate, (base,))
        if args.eval_only:
            cfg = yaml.safe_load(Path(args.eval_only).read_text())['lane_follower']['ros__parameters']
            stats = pool.apply(evaluate, ({k: cfg[k] for k in SEARCH},))
            print(f'baseline : inliers={base_stats[0]} outliers={base_stats[1]} frames_ok={base_stats[2]} '
                  f'score={score(base_stats, args.penalty):.0f}')
            print(f'yaml     : inliers={stats[0]} outliers={stats[1]} frames_ok={stats[2]} '
                  f'score={score(stats, args.penalty):.0f}')
            return
        best, best_stats = dict(base), base_stats
        print(f'baseline : inliers={base_stats[0]} outliers={base_stats[1]} '
              f'frames_ok={base_stats[2]} score={score(base_stats, args.penalty):.0f}', flush=True)

        candidates = [{n: rng.randint(*SEARCH[n]) for n in SEARCH} for _ in range(args.random)]
        for params, stats in zip(candidates, pool.map(evaluate, candidates, chunksize=2)):
            if score(stats, args.penalty) > score(best_stats, args.penalty):
                best, best_stats = params, stats
        print(f'random   : inliers={best_stats[0]} outliers={best_stats[1]} '
              f'frames_ok={best_stats[2]} score={score(best_stats, args.penalty):.0f}', flush=True)

        for sweep in range(args.descent):
            improved = False
            for name, (low, high) in SEARCH.items():
                span = max(2, (high - low) // (4 * (sweep + 1)))
                trials = [dict(best, **{name: clip(name, best[name] + d)})
                          for d in (-3 * span, -2 * span, -span, span, 2 * span, 3 * span)]
                for params, stats in zip(trials, pool.map(evaluate, trials)):
                    if score(stats, args.penalty) > score(best_stats, args.penalty):
                        best, best_stats, improved = params, stats, True
            print(f'sweep {sweep + 1}  : inliers={best_stats[0]} outliers={best_stats[1]} '
                  f'frames_ok={best_stats[2]} score={score(best_stats, args.penalty):.0f}', flush=True)
            if not improved:
                break

    result = vars(LaneDetector()).copy()
    result.update(best)
    result['lane_width_k'] = round(slope, 3)
    result['lane_width_y0'] = round(y0, 1)
    out = Path(args.output)
    out.write_text(yaml.safe_dump({'lane_follower': {'ros__parameters': result}}, sort_keys=False))
    print(json.dumps({'baseline': base, 'best': best, 'width_model': {'k': slope, 'y0': y0}}, indent=1))
    print(f'Saved {out.resolve()}')


if __name__ == '__main__':
    main()
