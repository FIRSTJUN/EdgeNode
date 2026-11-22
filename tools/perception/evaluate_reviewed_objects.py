#!/usr/bin/env python3
"""Score object detections only against explicitly reviewed, hash-bound labels."""
from collections import Counter
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from edgenode_perception.person_fusion import box_iou
from edgenode_perception.person_postprocess import suppress_duplicates


CATEGORIES = {'vehicle', 'pedestrian', 'two_wheeler', 'other_obstacle'}


def category(class_id):
    if class_id in (2, 5, 7):
        return 'vehicle'
    if class_id == 0:
        return 'pedestrian'
    if class_id in (1, 3):
        return 'two_wheeler'
    return 'other_obstacle'


def validated_labels(document, expected):
    frames = document.get('frames', [])
    if len(frames) != len(expected) or len({f.get('image_id') for f in frames}) != len(expected):
        raise ValueError('LABEL_SET_INCOMPLETE_OR_DUPLICATED')
    result = {}
    for frame in frames:
        identifier = frame.get('image_id')
        if (identifier not in expected or frame.get('image_sha256') != expected[identifier]
                or frame.get('human_verified') is not True
                or frame.get('review_complete') is not True
                or not str(frame.get('reviewer', '')).strip()):
            raise ValueError('INDEPENDENT_HUMAN_REVIEW_REQUIRED')
        for box in frame.get('boxes', []):
            if (box.get('category') == 'vehicle' and box.get('vehicle_subclass','UNKNOWN')
                    not in {'UNKNOWN','car','truck','bus','other_vehicle'}):
                raise ValueError('INVALID_VEHICLE_SUBCLASS')
            a,b,c,d = box['box_xyxy']
            if (box.get('category') not in CATEGORIES or not np.isfinite([a,b,c,d]).all()
                    or not 0 <= a < c <= 640 or not 0 <= b < d <= 480):
                raise ValueError('INVALID_REVIEWED_BOX')
        result[identifier] = frame['boxes']
    return result


def score_frame(detections, truth, iou_threshold=.5, include_details=False):
    used = set()
    tp = 0
    matches = []
    for detection in sorted(detections, key=lambda value: -value['confidence']):
        choices = [(box_iou(detection['box_xyxy'], box['box_xyxy']), index)
                   for index, box in enumerate(truth)
                   if index not in used and box['category'] == category(detection['class_id'])]
        if choices and max(choices)[0] >= iou_threshold:
            iou, index = max(choices)
            used.add(index)
            matches.append(dict(truth_index=index,category=truth[index]['category'],iou=iou,
                truth_vehicle_subclass=truth[index].get('vehicle_subclass','UNKNOWN'),
                predicted_class_id=detection['class_id']))
            tp += 1
    result = dict(tp=tp, fp=len(detections)-tp, fn=len(truth)-tp)
    if include_details:
        result['matches'] = matches
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--experiments', type=Path, required=True)
    parser.add_argument('--labels', type=Path, required=True)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    experiments = json.loads(args.experiments.read_text())
    expected = {p.stem: hashlib.sha256(p.read_bytes()).hexdigest()
                for p in args.capture.glob('*.jpg')}
    error = None
    try:
        labels = validated_labels(json.loads(args.labels.read_text()), expected)
    except (ValueError, KeyError, TypeError) as exc:
        labels = None
        error = str(exc)
    results = []
    for run in experiments['runs']:
        for threshold in (.10,.25,.35,.50):
            total = dict(tp=0,fp=0,fn=0)
            counts = {}
            roi_excluded = roi_partial = 0
            vehicle_ious = []
            vehicle_confusion = Counter()
            subclass_unreviewed = 0
            for frame in run['frames']:
                selected = [d for d in frame['detections'] if d['confidence'] >= threshold]
                selected, _ = suppress_duplicates(selected,.5)
                counts[frame['image_id']] = selected
                if labels is not None:
                    truth=labels[frame['image_id']]
                    region=run['configuration'].get('region',[0,0,640,480])
                    for box in truth:
                        a,b,c,d=box['box_xyxy']
                        x0,y0,x1,y1=region
                        outside=c <= x0 or a >= x1 or d <= y0 or b >= y1
                        roi_excluded += outside
                        roi_partial += not outside and not (x0 <= a and y0 <= b and c <= x1 and d <= y1)
                    value = score_frame(selected,truth,include_details=True)
                    for match in value['matches']:
                        if match['category'] != 'vehicle':
                            continue
                        vehicle_ious.append(match['iou'])
                        subclass = match['truth_vehicle_subclass']
                        if subclass == 'UNKNOWN':
                            subclass_unreviewed += 1
                        else:
                            predicted = {2:'car',5:'bus',7:'truck'}[match['predicted_class_id']]
                            vehicle_confusion[subclass+' -> '+predicted] += 1
                    total = {k:total[k]+value[k] for k in total}
            metrics = None
            if labels is not None:
                metrics = dict(total,
                    matched_vehicle_iou=vehicle_ious,
                    vehicle_subclass_confusion=dict(vehicle_confusion),
                    vehicle_subclass_unreviewed_matches=subclass_unreviewed,
                    roi_excluded_ground_truth=roi_excluded,
                    roi_partially_visible_ground_truth=roi_partial,
                    precision=total['tp']/(total['tp']+total['fp']) if total['tp']+total['fp'] else None,
                    recall=total['tp']/(total['tp']+total['fn']) if total['tp']+total['fn'] else None)
            results.append(dict(configuration=run['configuration'],threshold=threshold,
                vehicle_candidate_frames=sum(any(d['class_id'] in (2,5,7) for d in detections)
                                             for detections in counts.values()),
                car_candidate_frames=sum(any(d['class_id']==2 for d in detections)
                                         for detections in counts.values()),
                airplane_candidate_frames=sum(any(d['class_id']==4 for d in detections)
                                              for detections in counts.values()),
                worker_median_ms=float(np.median([f['inference_ms'] for f in run['frames']])),
                total_median_ms=float(np.median([f['total_ms'] for f in run['frames']])),
                metrics=metrics))
    args.output.write_text(json.dumps(dict(
        label_status='HUMAN_REVIEWED' if labels is not None else 'PENDING_HUMAN_REVIEW',
        reason=error,metrics_verified=labels is not None,mean_average_precision_status='NOT_EVALUATED',
        records=results),indent=2))


if __name__ == '__main__':
    main()
