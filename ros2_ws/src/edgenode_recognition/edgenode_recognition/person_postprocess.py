"""Explicit same-class duplicate suppression from perception@d016199."""

import math

from .person_distance_estimator_v3 import estimate_distance


def needs_ground_check(box, confidence, width, height):
    """Check small Camera-4 boxes whose feet project above the road."""
    if (width, height) != (1280, 960) or confidence >= .5:
        return False
    _, top, _, bottom = box
    distance = estimate_distance(bottom - top)['decision_candidate_m']
    if distance is None or distance < 20.:
        return False
    pitch = math.radians(8.55)
    road_y = height/2 + width/2 * math.tan(
        math.atan2(.98, distance - 1.85) - pitch)
    return bottom + .25 * (bottom - top) < road_y


def box_iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = ((a[2]-a[0])*(a[3]-a[1])
             + (b[2]-b[0])*(b[3]-b[1]) - intersection)
    return intersection / union if union > 0 else 0.0


def suppress_duplicates(detections, iou_threshold=0.5):
    if not math.isfinite(iou_threshold) or not 0 <= iou_threshold <= 1:
        raise ValueError('INVALID_PERSON_NMS_IOU')
    for item in detections:
        left, top, right, bottom = item['box_xyxy']
        confidence = item['confidence']
        if (not all(math.isfinite(value) for value in
                    (left, top, right, bottom, confidence))
                or left >= right or top >= bottom
                or not 0 <= confidence <= 1):
            raise ValueError('INVALID_PERSON_NMS_DETECTION')
    if iou_threshold == 0:
        return list(detections), []
    order = sorted(range(len(detections)),
                   key=lambda index: (-detections[index]['confidence'], index))
    kept = []
    removed = []
    for index in order:
        current = detections[index]
        duplicate = next((other for other in kept
                          if detections[other]['class_id'] == current['class_id']
                          and box_iou(detections[other]['box_xyxy'],
                                      current['box_xyxy']) > iou_threshold), None)
        if duplicate is None:
            kept.append(index)
        else:
            removed.append({
                'raw_index': index,
                'kept_raw_index': duplicate,
                'iou': box_iou(detections[duplicate]['box_xyxy'],
                               current['box_xyxy']),
            })
    return [detections[index] for index in kept], removed
