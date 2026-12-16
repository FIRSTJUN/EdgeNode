"""Image-only evidence for a reviewed horizontal red/yellow/left/green head."""
import math

import cv2
import numpy as np


HORIZONTAL_RYLG = 'horizontal_rylg'
SLOTS = ('red', 'yellow', 'left_arrow', 'green')
COLORS = ('red', 'yellow', 'green', 'green')


def inspect_lamps(frame, detection, layout):
    evidence = dict(layout=layout, valid=False, lamps={}, reason='UNSUPPORTED_LAYOUT')
    if layout != HORIZONTAL_RYLG:
        return evidence
    x, y, w, h = (detection[name] for name in ('x', 'y', 'w', 'h'))
    height, width = frame.shape[:2]
    left, top = math.floor(x-w/2), math.floor(y-h/2)
    right, bottom = math.ceil(x+w/2), math.ceil(y+h/2)
    if not (0 <= left < right <= width and 0 <= top < bottom <= height):
        return dict(evidence, reason='CLIPPED_BOX')
    # A nearby, fully visible overhead housing can appear taller because
    # the detector includes its underside. The four slot checks still apply.
    overhead = top > 1 and y <= .15 * height and w >= 48
    minimum_aspect = 1.9 if overhead else 2.1
    if w < 40 or h < 12 or not minimum_aspect <= w/h <= 5.5:
        return dict(evidence, reason='INSUFFICIENT_RESOLUTION_OR_ASPECT')
    roi = frame[top:bottom, left:right]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    evidence['quality'] = dict(box_width_px=right-left, box_height_px=bottom-top,
                               laplacian_variance=sharpness, contrast=float(np.percentile(gray, 95) - np.percentile(gray, 10)))
    if sharpness < 90 or evidence['quality']['contrast'] < 38:
        return dict(evidence, reason='BLUR_OR_LOW_CONTRAST')
    hue, saturation, brightness = cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV))
    lit = (saturation >= 75) & (brightness >= 125)
    masks = {
        'red': lit & ((hue < 12) | (hue > 169)),
        'yellow': lit & (hue >= 17) & (hue <= 39),
        'green': lit & (hue >= 40) & (hue <= 96),
    }
    # Require a coherent patch near each slot centre. Ignore isolated JPEG
    # pixels, but treat weak or conflicting lamp evidence as indeterminate.
    columns = {color: np.array_split(mask, 4, axis=1) for color, mask in masks.items()}
    areas = {}
    weak_slots = []
    for index, (lamp, expected) in enumerate(zip(SLOTS, COLORS)):
        strengths = {}
        for color, regions in columns.items():
            region = regions[index]
            _, _, stats, centers = cv2.connectedComponentsWithStats(region.astype(np.uint8), connectivity=8)
            strengths[color] = max((int(item[cv2.CC_STAT_AREA])
                                    for item, (cx, cy) in zip(stats[1:], centers[1:])
                                    if .10 * region.shape[1] <= cx <= .90 * region.shape[1]
                                    and .15 * region.shape[0] <= cy <= .85 * region.shape[0]), default=0)
        areas[lamp] = strengths
        minimum = max(9, round(columns[expected][index].size * .05))
        if any(area >= max(4, minimum // 2) for color, area in strengths.items() if color != expected):
            return dict(evidence, reason='CONFLICTING_SLOT_COLOR', component_areas=areas)
        strength = strengths[expected]
        if 4 <= strength < minimum:
            weak_slots.append(lamp)
        evidence['lamps'][lamp] = strength >= minimum
    lamps = evidence['lamps']
    if weak_slots == ['left_arrow'] and overhead:
        # Inspect the component before cutting the image into slots. A
        # circular green patch spilling from the neighbouring slot cannot
        # count as an independent arrow.
        green = masks['green'].astype(np.uint8)
        _, _, stats, centers = cv2.connectedComponentsWithStats(green, connectivity=8)
        start = sum(region.shape[1] for region in columns['green'][:2])
        stop = start + columns['green'][2].shape[1]
        minimum_arrow = max(14, round(columns['green'][2].size * .035))
        evidence['isolated_arrow'] = any(
            area >= minimum_arrow and component_width >= 5 and component_height >= 3
            and start < bx and bx + component_width < stop
            and start + .22 * (stop - start) <= cx <= stop - .22 * (stop - start)
            and .2 * green.shape[0] <= cy <= .8 * green.shape[0]
            for (bx, _, component_width, component_height, area), (cx, cy)
            in zip(stats[1:], centers[1:]))
    if weak_slots:
        return dict(evidence, reason='WEAK_LAMP', component_areas=areas,
                    weak_slots=weak_slots)
    if not any(lamps.values()) or sum(lamps[key] for key in ('red', 'yellow', 'green')) > 1:
        return dict(evidence, reason='DARK_OR_INCONSISTENT_LAMPS', component_areas=areas)
    return dict(evidence, valid=True, reason='OBSERVED', component_areas=areas)


def native_round_green(frame, detection):
    """Check only the rightmost circular lamp on a small native RYLG crop.

    No resizing or inferred arrow. Reject stray light, ambiguous slots,
    clipped housings and isolated pixels before returning positive evidence.
    """
    x, y, w, h = (detection[k] for k in ('x', 'y', 'w', 'h'))
    if (frame.shape != (960, 1280, 3) or detection.get('label') != 'green'
            or not 17 <= w < 40 or h < 5 or not 2.8 <= w/h <= 4.5):
        return None
    l, t, r, b = math.floor(x-w/2), math.floor(y-h/2), math.ceil(x+w/2), math.ceil(y+h/2)
    if not (0 < l < r < 1280 and 0 < t < b < 960):
        return None
    crop = frame[t:b, l:r]
    hue, sat, val = cv2.split(cv2.cvtColor(crop, cv2.COLOR_BGR2HSV))
    lit = (sat >= 75) & (val >= 125)
    green = lit & (hue >= 40) & (hue <= 96)
    if np.any(lit & ~green) or np.any(green[:, :int(.75*w)]):
        return None
    count, _, stats, centers = cv2.connectedComponentsWithStats(green.astype(np.uint8), connectivity=8)
    if count != 2:
        return None
    _, _, width, height, area = stats[1]
    cx, cy = centers[1]
    if not (area >= max(9, .06*w*h) and min(width, height) >= 3
            and .65 <= width/height <= 1.5 and .80 <= (l+cx-x)/w+.5 <= .95
            and abs(t+cy-y) <= .22*h):
        return None
    # Verify the dark body behind all three unlit slots, including the arrow.
    body = val[round(y-t-.24*h):round(y-t+.24*h)+1, :int(.75*w)]
    if not body.size or np.max(body) >= 125 or np.mean(val[green]) - np.mean(body) < 100:
        return None
    return dict(layout=HORIZONTAL_RYLG, valid=True, reason='NATIVE_ROUND_GREEN',
                lamps=dict(red=False, yellow=False, left_arrow=False, green=True),
                component_area=int(area))
