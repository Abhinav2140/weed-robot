"""Build a Gazebo field from real PhenoBench photos.

Each photo becomes one ground tile. We only use the official "val" photos,
which the detector never saw in training. Every plant's true position is
written to plants.csv, so detections can be checked later.
"""
import argparse
import csv
import sys
from pathlib import Path

import cv2
import numpy as np

PX = 1024          # photo size in pixels
TILE = 1.024       # tile size in metres (about 1 mm per pixel)
START_X = 1.0      # the field starts 1 m in front of the robot


def read_labels(path):
    rows = [line.split() for line in path.read_text().splitlines() if line.strip()]
    return [(int(r[0]), *map(float, r[1:])) for r in rows]


def row_profile(labels):
    """Where across the photo do the crops stand? Used to line up the rows."""
    p = np.zeros(PX, np.float32)
    for cls, u, v, w, h in labels:
        if cls == 0:
            p[min(PX - 1, int(u * PX))] += w * h
    p = cv2.GaussianBlur(p.reshape(1, -1), (0, 0), 40).ravel()
    n = np.linalg.norm(p)
    return p / n if n > 0 else p


def choose(labels_dir, date, need):
    groups = {}
    for f in sorted(labels_dir.glob('*.txt')):
        labels = read_labels(f)
        crops = sum(1 for l in labels if l[0] == 0)
        weeds = len(labels) - crops
        if crops >= 2 and weeds >= 1:
            groups.setdefault(f.name[:5], []).append((f, labels))
    print('Usable photos per date:', {d: len(g) for d, g in groups.items()})
    if date is None:
        date = next((d for d, g in sorted(groups.items()) if len(g) >= need), None)
    if date not in groups or len(groups[date]) < need:
        sys.exit(f'Not enough photos for date {date}. Try fewer tiles or another --date.')
    group = groups[date]
    prof = np.array([row_profile(l) for _, l in group])
    sim = prof @ prof.T
    best = np.argsort(-np.sort(sim, axis=1)[:, -need:].sum(axis=1))[0]
    order = np.argsort(-sim[best])[:need]
    print(f'Using photos from {date}')
    return [group[i] for i in order]


def post(name, x, y, r=0.05, h=0.8):
    g = f'<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
    return f'''    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {h / 2} 0 0 0</pose>
      <link name="link"><collision name="c">{g}</collision>
        <visual name="v">{g}<material><ambient>0.45 0.3 0.15 1</ambient><diffuse>0.45 0.3 0.15 1</diffuse></material></visual>
      </link></model>
'''


def shed(x, y):
    g = '<geometry><box><size>1.2 0.8 1.2</size></box></geometry>'
    return f'''    <model name="shed"><static>true</static><pose>{x:.3f} {y:.3f} 0.6 0 0 0</pose>
      <link name="link"><collision name="c">{g}</collision>
        <visual name="v">{g}<material><ambient>0.5 0.15 0.1 1</ambient><diffuse>0.5 0.15 0.1 1</diffuse></material></visual>
      </link></model>
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--yolo', required=True, help='folder made by prepare_phenobench.py')
    ap.add_argument('--worlds', required=True, help="the robot package's worlds folder")
    ap.add_argument('--length', type=int, default=6, help='tiles along the rows')
    ap.add_argument('--width', type=int, default=3, help='tiles across the rows')
    ap.add_argument('--date', help='recording date, for example 05-15')
    a = ap.parse_args()
    test = Path(a.yolo).expanduser() / 'test'
    worlds = Path(a.worlds).expanduser()
    base = worlds / 'test.sdf'
    if not (test / 'labels').is_dir():
        sys.exit(f'Folder not found: {test / "labels"}')
    if not base.is_file():
        sys.exit(f'File not found: {base}')
    tex = worlds / 'field_tiles'
    tex.mkdir(exist_ok=True)

    models, plants = [], []
    for k, (f, labels) in enumerate(choose(test / 'labels', a.date, a.length * a.width)):
        i, j = divmod(k, a.width)
        cx = START_X + (i + 0.5) * TILE
        cy = ((a.width - 1) / 2 - j) * TILE
        img = cv2.imread(str(test / 'images' / f'{f.stem}.png'))
        if img is None:
            sys.exit(f'Photo missing for {f.name}')
        cv2.imwrite(str(tex / f'tile_{k:02d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        models.append(f'''    <model name="tile_{k:02d}"><static>true</static><pose>{cx:.4f} {cy:.4f} 0.002 0 0 TILE_YAW</pose>
      <link name="link"><visual name="v"><cast_shadows>false</cast_shadows>
        <geometry><plane><normal>0 0 1</normal><size>{TILE} {TILE}</size></plane></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
          <pbr><metal><albedo_map>field_tiles/tile_{k:02d}.jpg</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
        </material></visual></link></model>
'''.replace('TILE_YAW', '-1.570796'))
        # Top of the photo points forward (+x), its right side points to -y
        for cls, u, v, w, h in labels:
            plants.append((('crop', 'weed')[cls], round(cx + (0.5 - v) * TILE, 4),
                           round(cy + (0.5 - u) * TILE, 4), round(h * TILE, 4), round(w * TILE, 4)))

    # Uneven posts and a shed around the field: landmarks for the LiDAR
    x0, x1 = START_X, START_X + a.length * TILE
    side = a.width * TILE / 2 + 0.5
    marks = [post(f'left_post_{n}', x, side) for n, x in enumerate(np.arange(x0, x1, 1.7))]
    marks += [post(f'right_post_{n}', x, -side) for n, x in enumerate(np.arange(x0 + 0.6, x1, 2.3))]
    marks += [post('end_post_0', x1 + 0.9, 0.9), post('end_post_1', x1 + 0.7, -0.5), shed(x0 + 1.5, side + 1.2)]

    sdf = base.read_text()
    head = sdf.split('    <!-- Obstacles')[0].replace('<world name="test">', '<world name="field">')
    (worlds / 'field.sdf').write_text(head + ''.join(models) + ''.join(marks) + '  </world>\n</sdf>\n')
    with open(worlds / 'plants.csv', 'w', newline='') as fh:
        out = csv.writer(fh)
        out.writerow(['type', 'x', 'y', 'size_x', 'size_y'])
        out.writerows(plants)
    n = sum(p[0] == 'weed' for p in plants)
    print(f'Field: {a.length * TILE:.1f} x {a.width * TILE:.1f} m, {len(plants) - n} crops, {n} weeds')


if __name__ == '__main__':
    main()
