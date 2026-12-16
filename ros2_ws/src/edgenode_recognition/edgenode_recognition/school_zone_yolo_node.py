"""School-zone YOLO detector adapted for the shared Camera-4 worker."""

from collections import deque

import cv2


def sign_score(frame, boxes):
    """Exclude paired overhead dark panels with blue-green illumination only."""
    h, w = frame.shape[:2]
    panels = {}
    for i, (x, y, right, bottom, score) in enumerate(boxes):
        dx, dy = right-x, bottom-y
        if not (0 < dy < .12*h and .55*dy <= dx <= 1.4*dy and bottom < .20*h):
            continue
        roi = frame[max(0, int(y)):int(bottom), max(0, int(x)):int(right)]
        if not roi.size:
            continue
        hue, sat, value = cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV))
        red = ((hue < 15) | (hue > 165)) & (sat > 90) & (value > 95)
        lit = (hue >= 35) & (hue <= 115) & (sat > 60) & (value > 100)
        if (value < 100).mean() > .75 and red.mean() < .02 and lit.mean() > .01:
            panels[i] = (x, bottom, dx)
    excluded = {i for i, (x, y, width) in panels.items()
                for j, (u, v, size) in panels.items()
                if i != j and 2*width < abs(x-u) < 7*width
                and abs(y-v) < width and .65 < size/width < 1.5}
    return max((box[4] for i, box in enumerate(boxes) if i not in excluded),
               default=0.0)


class SchoolZoneYoloDetector:
    """Keep the reviewed five-frame sign decision outside any ROS callback."""

    def __init__(self, model, device='0', half=False, pavement_exit=True):
        self.model = model
        self.device = device
        self.half = bool(half)
        self.pavement_exit = bool(pavement_exit)
        self.history = deque(maxlen=5)
        self.event_sent = False
        self.missing_frames = 0
        self.last_source_stamp = None

    def relocate(self, stamp):
        self.history.clear()
        self.event_sent = False
        self.missing_frames = 0
        self.last_source_stamp = stamp

    def process(self, frame, source_stamp_ns):
        if self.last_source_stamp is not None:
            if source_stamp_ns <= self.last_source_stamp:
                return None
            if source_stamp_ns - self.last_source_stamp > 700_000_000:
                self.history.clear()
                self.missing_frames = 0
        self.last_source_stamp = source_stamp_ns
        result = self.model.predict(
            frame, conf=.5, imgsz=640, device=self.device,
            half=self.half, verbose=False)[0]
        score = float(result.boxes.conf.max()) if len(result.boxes) else 0.0
        if self.pavement_exit:
            boxes = [row[:5] for row in result.boxes.data.detach().cpu().tolist()]
            score = sign_score(frame, boxes)
        self.history.append(score)
        if score > 0.:
            self.missing_frames = 0
        else:
            self.missing_frames += 1
        stable = (len(self.history) == 5
                  and sum(confidence >= .5 for confidence in self.history) >= 3
                  and max(self.history) >= .80)
        sign_event = stable and not self.event_sent
        if sign_event:
            self.event_sent = True
        if self.missing_frames >= 10:
            self.event_sent = False
            self.history.clear()
        return {
            'score': score,
            'stable': stable,
            'sign_event': sign_event,
            'clear_stamp': 0 if score else source_stamp_ns,
            'result': result,
        }
