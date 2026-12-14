"""Explicit same-class duplicate suppression for diagnostic person detections."""
import math


def box_iou(a, b):
    w, h = max(0., min(a[2], b[2])-max(a[0], b[0])), max(0., min(a[3], b[3])-max(a[1], b[1]))
    intersection = w*h
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0.


def suppress_duplicates(detections, iou_threshold=.5):
    if not math.isfinite(iou_threshold) or not 0 <= iou_threshold <= 1:
        raise ValueError('INVALID_PERSON_NMS_IOU')
    for item in detections:
        a, b, c, d = item['box_xyxy']
        confidence = item['confidence']
        if not all(math.isfinite(v) for v in (a,b,c,d,confidence)) or a >= c or b >= d or not 0 <= confidence <= 1:
            raise ValueError('INVALID_PERSON_NMS_DETECTION')
    if iou_threshold == 0:
        return list(detections), []
    order = sorted(range(len(detections)), key=lambda i: (-detections[i]['confidence'],i))
    keep, removed = [], []
    for index in order:
        current = detections[index]
        duplicate = next((j for j in keep if detections[j]['class_id'] == current['class_id']
                          and box_iou(detections[j]['box_xyxy'], current['box_xyxy']) > iou_threshold), None)
        if duplicate is None:
            keep.append(index)
        else:
            removed.append(dict(raw_index=index, kept_raw_index=duplicate,
                                iou=box_iou(detections[duplicate]['box_xyxy'],current['box_xyxy'])))
    return [detections[i] for i in keep], removed
