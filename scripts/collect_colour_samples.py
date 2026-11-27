#!/usr/bin/env python3
"""Collect labelled detections for refitting the colour model in YOUR pool.

Film one task object at a time (e.g. only the yellow flare in view, from 1 m to 8 m, from several
sides, at the depths the vehicle uses), extract the frames (e.g. `ffmpeg -i clip.mp4 -vf fps=3
frames/yellow_%04d.png`, raw camera colours, no white balance applied afterwards), then

    python3 scripts/collect_colour_samples.py frames/yellow_*.png --shape Flare --label yellow >> samples.jsonl
    python3 scripts/collect_colour_samples.py frames/blue_drum_*.png --shape Drum --label blue >> samples.jsonl
    python3 scripts/collect_colour_samples.py frames/empty_*.png --label background >> samples.jsonl
    python3 scripts/fit_colour_model.py samples.jsonl -o my_pool_colour_model.json

and start the vehicle with `colour_model:=/path/my_pool_colour_model.json` (detector and task
perception). Every YOLO box of --shape (conf >= --min-conf) in a frame gets --label; with
--label background, every box of any shape is a background sample (frames with no task object).
Check the printed counts and look at a few frames: a second object of the same shape in view
would be labelled wrongly.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('images', nargs='+')
    parser.add_argument('--shape', choices=('Flare', 'Drum'), default=None)
    parser.add_argument('--label', required=True, choices=('red', 'yellow', 'blue', 'orange', 'background'))
    parser.add_argument('--min-conf', type=float, default=.5)
    parser.add_argument('--model', default=str(ROOT / 'src/object_detection_auv/object_detection/models3/shape3_from_best4.torchscript'))
    args = parser.parse_args()
    if args.label != 'background' and args.shape is None:
        parser.error('--shape is required for a colour label')
    import cv2
    from ultralytics import YOLO
    model = YOLO(args.model, task='detect')
    names = {int(i): str(n) for i, n in model.names.items()}
    counts = 0
    for path in args.images:
        image = cv2.imread(path)
        if image is None:
            print('cannot read ' + path, file=sys.stderr)
            continue
        for box in model.predict(image, conf=args.min_conf, imgsz=640, device='cpu', verbose=False)[0].boxes:
            name = names[int(box.cls[0])].lower()
            shape = 'Gate' if 'gate' in name else ('Drum' if 'drum' in name else 'Flare')
            if shape == 'Gate' or (args.label != 'background' and shape != args.shape):
                continue
            print(json.dumps({'image': str(Path(path).resolve()), 'bbox': [float(v) for v in box.xyxy[0].tolist()],
                              'shape': shape, 'label': args.label}))
            counts += 1
    print('%d samples labelled %s' % (counts, args.label), file=sys.stderr)


if __name__ == '__main__':
    main()
