"""School-zone pavement detector adapted for the shared Camera-4 worker."""

from collections import Counter, deque

import cv2
import numpy as np


def classify_road(frame):
    h, w = frame.shape[:2]
    x1, x2 = int(w * .30), int(w * .70)
    y1, y2 = int(h * .46), int(h * .60)
    if x2 <= x1 or y2 <= y1:
        return 'UNKNOWN', 0.0, 0.0, (x1, y1, x2, y2)
    roi = frame[y1:y2, x1:x2]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    red_low = cv2.inRange(hsv, (0, 70, 35), (18, 255, 255))
    red_high = cv2.inRange(hsv, (170, 70, 35), (179, 255, 255))
    red_mask = cv2.bitwise_or(red_low, red_high)
    gray_mask = cv2.inRange(hsv, (0, 0, 45), (179, 55, 240))
    red_ratio = float(np.count_nonzero(red_mask)) / red_mask.size
    gray_ratio = float(np.count_nonzero(gray_mask)) / gray_mask.size
    mid = red_mask.shape[1] // 2
    halves = np.split(red_mask, [mid], axis=1)
    if (red_ratio >= .25 and all(mask.size
            and np.count_nonzero(mask) / mask.size >= .25 for mask in halves)):
        raw_label = 'RED'
    elif red_ratio <= .02 and gray_ratio >= .35:
        raw_label = 'GRAY'
    else:
        raw_label = 'UNKNOWN'
    return raw_label, red_ratio, gray_ratio, (x1, y1, x2, y2)


def plain_pavement(frame, rect):
    x1, y1, x2, y2 = rect
    if x2 <= x1 or y2 <= y1:
        return False
    hsv = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    sat, value = hsv[:, :, 1], hsv[:, :, 2]
    neutral = (sat <= 55) & (value >= 65) & (value <= 210)
    red = ((hsv[:, :, 0] <= 18) | (hsv[:, :, 0] >= 170)) & (sat >= 70)
    if red.mean() > .02 or not neutral.any() or (value < 65).mean() > .05:
        return False
    return (all(part.mean() >= .65 for part in np.array_split(neutral, 2, axis=1))
            and neutral.mean(axis=1).min() >= .35
            and np.percentile(value[neutral], 95)
            - np.percentile(value[neutral], 5) < 70)


def pavement_observation(frame):
    label, red, gray, rect = classify_road(frame)
    if label == 'RED':
        x1, y1, x2, y2 = rect
        if np.median(frame[y1:y2, x1:x2].max(axis=2)) < 65:
            return 'UNKNOWN', red, gray, rect
        return label, red, gray, rect
    h, w = frame.shape[:2]
    rect = (int(.36*w), int(.485*h), int(.64*w), int(.575*h))
    return ('GRAY' if plain_pavement(frame, rect) else 'UNKNOWN'), red, gray, rect


class SchoolZoneRoadDetector:
    def __init__(self, pavement_exit=True):
        self.pavement_exit = bool(pavement_exit)
        self.history = deque(maxlen=7)
        self.frames = 0
        self.last_stamp = None

    def relocate(self, stamp):
        self.history.clear()
        self.last_stamp = stamp

    def process(self, frame, stamp_ns, now_ns):
        if not 0 < stamp_ns <= now_ns or now_ns - stamp_ns > 500_000_000:
            self.history.clear()
            return None
        if self.last_stamp is not None:
            if stamp_ns <= self.last_stamp:
                return None
            if stamp_ns - self.last_stamp > 500_000_000:
                self.history.clear()
        self.last_stamp = stamp_ns
        observe = pavement_observation if self.pavement_exit else classify_road
        raw_label, red_ratio, gray_ratio, rect = observe(frame)
        dark_stamp = 0
        if self.pavement_exit:
            x1, y1, x2, y2 = rect
            road = frame[y1:y2, x1:x2]
            dark = bool(road.size and np.median(road.max(axis=2)) < 65)
            dark_stamp = stamp_ns if dark else 0
        self.history.append(raw_label)
        counts = Counter(self.history)
        state = ('UNKNOWN' if len(self.history) < 7 else
                 next((label for label, count in counts.items()
                       if count >= 5 and label != 'UNKNOWN'), 'UNKNOWN'))
        if self.pavement_exit and state == 'GRAY' and raw_label != 'GRAY':
            state = 'UNKNOWN'
        self.frames += 1
        return {
            'state': state,
            'raw_label': raw_label,
            'red_ratio': red_ratio,
            'gray_ratio': gray_ratio,
            'rect': rect,
            'dark_stamp': dark_stamp,
            'visualization_frame': self.frames % 5 == 0,
        }


def annotated_road(frame, observation):
    annotated = frame.copy()
    x1, y1, x2, y2 = observation['rect']
    state = observation['state']
    color = {'RED': (0, 0, 255), 'GRAY': (150, 150, 150)}.get(
        state, (0, 255, 255))
    cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
    cv2.putText(
        annotated,
        f"{state} red:{observation['red_ratio']:.2f} gray:{observation['gray_ratio']:.2f}",
        (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, color, 2, cv2.LINE_AA)
    return annotated
