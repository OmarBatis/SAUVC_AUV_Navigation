#!/usr/bin/env python3
"""Check a colour model (colour after YOLO, method water_contrast) on labelled detections that were
NOT used to fit it, e.g. clips of another session or another part of the pool:

    python3 scripts/check_colour_model.py heldout.jsonl --model pool_colour_model.json

Input: JSON lines from scripts/collect_colour_samples.py ({"image", "bbox", "shape", "label"}).
Prints, per true label, how many detections got the right colour, "unknown" (with the reasons)
and a WRONG colour (with what they were taken for). Exit status 1 when more than --max-wrong
detections got a wrong colour (background boxes given any colour count as wrong).
"""
import argparse
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))


def tally(samples, classify, load_image):
    """{label: {'n', 'right', 'unknown', 'wrong', 'wrong_as': Counter, 'reasons': Counter}}"""
    table = {}
    for sample in samples:
        image = load_image(sample['image'])
        if image is None:
            print('cannot read ' + sample['image'], file=sys.stderr)
            continue
        result = classify(image, sample['bbox'], sample['shape'])
        row = table.setdefault(sample['label'], {'n': 0, 'right': 0, 'unknown': 0, 'wrong': 0,
                                                 'wrong_as': Counter(), 'reasons': Counter()})
        row['n'] += 1
        if sample['label'] == 'background' and result.colour == 'unknown':
            row['right'] += 1             # a box on no task object: no colour is the right answer
        elif result.colour == 'unknown':
            row['unknown'] += 1
            row['reasons'][result.reason] += 1
        elif result.colour == sample['label']:
            row['right'] += 1
        else:
            row['wrong'] += 1
            row['wrong_as'][result.colour] += 1
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('samples', nargs='+', help='JSON-lines files of labelled detections (held out)')
    parser.add_argument('--model', default='', help='colour model JSON (default: the shipped one)')
    parser.add_argument('--max-wrong', type=int, default=0)
    args = parser.parse_args()
    import cv2
    from object_detection.colour import ColourClassifier
    classifier = ColourClassifier({'method': 'water_contrast', 'model_path': args.model})
    samples = [json.loads(line) for path in args.samples for line in Path(path).read_text().splitlines()
               if line.strip()]
    cache = {}

    def load_image(path):
        if path not in cache:
            cache.clear()
            cache[path] = cv2.imread(path)
        return cache[path]

    table = tally(samples, classifier.classify, load_image)
    wrong = 0
    print('%-11s %6s %7s %8s %6s' % ('true label', 'boxes', 'right', 'unknown', 'WRONG'))
    for label in sorted(table):
        row = table[label]
        wrong += row['wrong']
        print('%-11s %6d %7d %8d %6d  %s' % (label, row['n'], row['right'], row['unknown'], row['wrong'],
                                            dict(row['wrong_as']) if row['wrong'] else ''))
        for reason, count in row['reasons'].most_common(3):
            print('            unknown: %d x %s' % (count, reason))
    print('wrong colours: %d (allowed %d)' % (wrong, args.max_wrong))
    return 1 if wrong > args.max_wrong else 0


if __name__ == '__main__':
    sys.exit(main())
