"""Turn PhenoBench masks into YOLO boxes (0 = crop, 1 = weed).

PhenoBench has no labels for its own test images, so we use:
  test  = the official "val" images (never used in training)
  train = 90 % and val = 10 % of the official "train" images
"""
import argparse
import random
import sys
from pathlib import Path

import cv2
import numpy as np

NAMES = ['crop', 'weed']
# semantics values: 1 crop, 2 weed, 3 partly visible crop, 4 partly visible weed
CLASS_VALUES = {0: (1, 3), 1: (2, 4)}
MIN_SIZE = 6  # ignore boxes narrower or lower than this many pixels


def boxes_from_masks(semantics, instances):
    """Return (class, x, y, w, h) in pixels for every plant."""
    boxes = []
    for cls, values in CLASS_VALUES.items():
        ids = np.where(np.isin(semantics, values), instances, 0)
        for plant_id in np.unique(ids):
            if plant_id == 0:
                continue
            x, y, w, h = cv2.boundingRect((ids == plant_id).astype(np.uint8))
            if w >= MIN_SIZE and h >= MIN_SIZE:
                boxes.append((cls, x, y, w, h))
    return boxes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True, help='PhenoBench folder with train/ and val/')
    ap.add_argument('--out', required=True, help='new folder for the YOLO dataset')
    args = ap.parse_args()
    src, out = Path(args.src).expanduser().resolve(), Path(args.out).expanduser().resolve()

    for split in ('train', 'val'):
        for sub in ('images', 'semantics', 'plant_instances'):
            if not (src / split / sub).is_dir():
                sys.exit(f'Folder not found: {src / split / sub}')

    train = sorted((src / 'train' / 'images').glob('*.png'))
    random.Random(0).shuffle(train)
    n_val = max(1, len(train) // 10)
    splits = {'train': train[n_val:], 'val': train[:n_val],
              'test': sorted((src / 'val' / 'images').glob('*.png'))}

    (out / 'preview').mkdir(parents=True, exist_ok=True)
    for name, images in splits.items():
        (out / name / 'images').mkdir(parents=True, exist_ok=True)
        (out / name / 'labels').mkdir(parents=True, exist_ok=True)
        counts = [0, 0]
        for i, img_path in enumerate(images):
            root = img_path.parent.parent
            sem = cv2.imread(str(root / 'semantics' / img_path.name), cv2.IMREAD_UNCHANGED)
            ins = cv2.imread(str(root / 'plant_instances' / img_path.name), cv2.IMREAD_UNCHANGED)
            if sem is None or ins is None:
                sys.exit(f'Labels missing for {img_path}')
            H, W = sem.shape
            boxes = boxes_from_masks(sem, ins)
            lines = []
            for cls, x, y, w, h in boxes:
                counts[cls] += 1
                lines.append(f'{cls} {(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}')
            (out / name / 'labels' / f'{img_path.stem}.txt').write_text('\n'.join(lines))
            link = out / name / 'images' / img_path.name
            if not link.exists():
                link.symlink_to(img_path)  # no copy, saves disk space
            if name == 'train' and i < 6:
                img = cv2.imread(str(img_path))
                for cls, x, y, w, h in boxes:
                    colour = (0, 255, 0) if cls == 0 else (0, 0, 255)
                    cv2.rectangle(img, (x, y), (x + w, y + h), colour, 2)
                cv2.imwrite(str(out / 'preview' / img_path.name), img)
            if (i + 1) % 200 == 0:
                print(f'  {name}: {i + 1}/{len(images)}')
        print(f'{name}: {len(images)} images, {counts[0]} crops, {counts[1]} weeds')

    (out / 'weeds.yaml').write_text(
        f'path: {out}\ntrain: train/images\nval: val/images\ntest: test/images\n'
        f'names:\n  0: {NAMES[0]}\n  1: {NAMES[1]}\n')
    print(f'Done. Check the boxes in {out / "preview"} (green = crop, red = weed)')


if __name__ == '__main__':
    main()
