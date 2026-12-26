"""Compare the plants the robot found with their true positions."""
import argparse
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TRUTH = ROOT / 'ros2_ws/src/weed_robot_description/worlds/plants.csv'


def inside(x, y, c, margin):
    """Is the point inside the camera view c, at least margin from its edge?"""
    pts = [(c[i], c[i + 1]) for i in range(0, 8, 2)]
    signs = []
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        signs.append(((x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)) / math.dist((x1, y1), (x2, y2)))
    return min(signs) > margin or max(signs) < -margin


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='run1')
    ap.add_argument('--max-dist', type=float, default=0.10, help='largest allowed position error in m')
    a = ap.parse_args()
    folder = ROOT / 'results' / a.name
    truth = [(r['type'], float(r['x']), float(r['y']), float(r['size_x']), float(r['size_y']))
             for r in csv.DictReader(open(TRUTH))]
    found = [(r['type'], float(r['x']), float(r['y'])) for r in csv.DictReader(open(folder / 'found.csv'))]
    views = [list(map(float, r)) for r in csv.reader(open(folder / 'views.csv')) if r]
    # Only count plants that the camera saw completely
    truth = [t for t in truth if any(inside(t[1], t[2], v, max(t[3], t[4]) / 2 + 0.01) for v in views)]

    pairs = sorted((math.dist(t[1:3], f[1:3]), i, j) for i, t in enumerate(truth) for j, f in enumerate(found))
    match, used = {}, set()
    for d, i, j in pairs:
        if d <= a.max_dist and i not in match and j not in used:
            match[i] = (j, d)
            used.add(j)

    weeds = [i for i, t in enumerate(truth) if t[0] == 'weed']
    crops = [i for i, t in enumerate(truth) if t[0] == 'crop']
    ok = sum(1 for i in weeds if i in match and found[match[i][0]][0] == 'weed')
    hurt = sum(1 for i in crops if i in match and found[match[i][0]][0] == 'weed')
    marked = sum(1 for f in found if f[0] == 'weed')
    errors = [d for _, d in match.values()]

    def pct(n, total):
        return f'{n} of {total}' + (f' ({100 * n / total:.0f} %)' if total else '')

    lines = [f'Run: {a.name}',
             f'Weeds found:             {pct(ok, len(weeds))}',
             f'Weed markers correct:    {pct(ok, marked)}',
             f'Crops marked as weeds:   {pct(hurt, len(crops))}',
             f'Mean position error:     {100 * sum(errors) / len(errors):.1f} cm' if errors else 'No plants matched']
    print('\n'.join(lines))
    (folder / 'report.txt').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
