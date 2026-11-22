"""Conservative stripe-pattern detector and nominal flat-road distance estimate."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass
class CrosswalkConfig:
    crosswalk_roi: tuple = (.20, .45, .80, .72)
    crosswalk_min_stripes: int = 3
    crosswalk_min_score: float = .80
    white_min_value: int = 220
    white_max_saturation: int = 75
    stripe_min_width_ratio: float = .15
    zebra_min_piece_width_ratio: float = .04
    zebra_max_piece_width_ratio: float = .20
    zebra_min_piece_aspect: float = 2.5
    zebra_row_spread_ratio: float = .025
    # Thin, distant rows require more pieces and tighter grouping than above.
    zebra_thin_min_width_ratio: float = .018
    zebra_thin_max_width_ratio: float = .06
    zebra_thin_min_thickness_ratio: float = .00625
    zebra_thin_max_thickness_ratio: float = .01875
    zebra_thin_min_pieces: int = 4
    zebra_thin_min_aspect: float = 2.5
    zebra_thin_row_tolerance_ratio: float = .00625
    zebra_thin_min_span_ratio: float = .15
    zebra_thin_max_width_ratio_between: float = 1.8
    zebra_thin_max_thickness_ratio_between: float = 1.5
    # Separate ground-facing Zebra mode; these do not relax horizontal stripes.
    zebra_forward_min_width_ratio: float = .012
    zebra_forward_max_width_ratio: float = .09
    zebra_forward_min_height_ratio: float = .025
    zebra_forward_max_height_ratio: float = .28
    zebra_forward_min_height_width: float = .40  # Foreshortened rectangles included.
    zebra_forward_max_height_width: float = 6.
    zebra_forward_max_tilt_deg: float = 35.
    zebra_forward_max_size_ratio: float = 2.
    zebra_forward_row_tolerance_ratio: float = .012
    zebra_forward_min_span_ratio: float = .18
    zebra_forward_min_road_y_ratio: float = .45
    zebra_forward_min_contrast: float = 25.
    stripe_max_thickness_ratio: float = .045
    stripe_min_aspect: float = 4.
    stripe_max_angle_deg: float = 15.
    stripe_angle_spread_deg: float = 10.
    stripe_min_fill: float = .65
    stripe_gap_cv_max: float = .35
    stripe_min_gap_ratio: float = .012
    stripe_max_gap_ratio: float = .12
    stripe_width_ratio_max: float = 2.5
    central_overlap_min: float = .5
    crosswalk_stable_frames: int = 3
    crosswalk_stable_duration_sec: float = .25
    stable_y_delta_ratio: float = .08
    # Historical MORAI nominal settings, NOT a calibrated current camera model.
    camera_height_m: float = .98
    camera_pitch_down_deg: float = 8.55
    camera_forward_offset_m: float = 1.85
    camera_horizontal_fov_deg: float = 90.

    def validate(self):
        if len(self.crosswalk_roi)!=4 or not all(math.isfinite(v) and 0<=v<=1 for v in self.crosswalk_roi):
            raise ValueError('INVALID_CROSSWALK_ROI')
        x1,y1,x2,y2=self.crosswalk_roi
        if not x1<x2 or not y1<y2:raise ValueError('INVALID_CROSSWALK_ROI')
        if self.crosswalk_min_stripes<3 or self.crosswalk_stable_frames<3:raise ValueError('MINIMUM_THREE_STRIPES_AND_FRAMES')
        if type(self.zebra_thin_min_pieces) is not int or self.zebra_thin_min_pieces < 4:
            raise ValueError('MINIMUM_FOUR_THIN_PIECES')
        for key,value in vars(self).items():
            if key=='crosswalk_roi':continue
            if not math.isfinite(value) or value<=0:raise ValueError('INVALID_CROSSWALK_PARAMETER: '+key)
        if not 0<self.crosswalk_min_score<=1 or not 0<self.stripe_gap_cv_max<1 or not 0<self.central_overlap_min<=1:
            raise ValueError('INVALID_CROSSWALK_SCORE_OR_CONSISTENCY')
        if not 0<self.camera_horizontal_fov_deg<180:raise ValueError('INVALID_CAMERA_FOV')


def estimate_distance(y, width, height, cfg):
    """Reference-point distance; nominal pitch, square pixels, level road only."""
    focal=width/(2*math.tan(math.radians(cfg.camera_horizontal_fov_deg)/2))
    angle=math.radians(cfg.camera_pitch_down_deg)+math.atan((y-height/2)/focal)
    if not math.radians(1)<angle<math.radians(85):return None
    distance=cfg.camera_forward_offset_m+cfg.camera_height_m/math.tan(angle)
    return distance if math.isfinite(distance) and 0<distance<=80 else None


def _row_groups(pieces, tolerance, minimum):
    """Interleaved depths must not hide a valid same-row subsequence."""
    seen = set()
    for anchor in pieces:
        row = [p for p in pieces if abs(p['center_y']-anchor['center_y']) <= tolerance]
        for start in range(len(row)):
            for end in range(start+minimum, min(len(row), start+8)+1):
                group = row[start:end]
                key = tuple(id(p) for p in group)
                if key not in seen:
                    seen.add(key)
                    yield group


def _thin_piece(contour, contrast, raw_labels, raw_stats, bounds, w, h, cfg, long, short, angle, fill, solidity):
    """Independent eligibility: never inherits the longitudinal size gate."""
    ax, ay, bx, by = bounds
    x, y, width, height = cv2.boundingRect(contour)
    reason = None
    fraction = None
    if not cfg.zebra_thin_min_width_ratio*w <= long <= cfg.zebra_thin_max_width_ratio*w:
        reason = 'WIDTH'
    elif not cfg.zebra_thin_min_thickness_ratio*h <= short <= cfg.zebra_thin_max_thickness_ratio*h:
        reason = 'THICKNESS'
    elif long/max(1., short) < cfg.zebra_thin_min_aspect:
        reason = 'ASPECT'
    elif abs(angle) > cfg.stripe_max_angle_deg:
        reason = 'ANGLE'
    elif fill < cfg.stripe_min_fill:
        reason = 'FILL'
    elif solidity < .90:
        reason = 'SOLIDITY'
    elif (x <= 0 or y <= 0 or x+width >= bx-ax or y+height >= by-ay
            or y+ay < cfg.zebra_forward_min_road_y_ratio*h):
        reason = 'ROI'
    else:
        support = np.zeros((height, width), np.uint8)
        cv2.drawContours(support, [contour-np.array([x, y])], -1, 255, -1)
        # Opening can erase an arrow shaft and leave a rectangular head.
        # Thin patches must still belong to a compatible pre-opening component.
        labels = raw_labels[y:y+height, x:x+width][support > 0]
        counts = np.bincount(labels, minlength=len(raw_stats))
        counts[0] = 0
        label = int(np.argmax(counts))
        if (counts[label] < .5*len(labels)
                or (raw_stats[label, cv2.CC_STAT_HEIGHT] > 2*height
                    and raw_stats[label, cv2.CC_STAT_WIDTH] <= 2*width)):
            return 'RAW_COMPONENT', None
        fraction = float(np.mean(contrast[y:y+height, x:x+width][support > 0]
                                 >= cfg.zebra_forward_min_contrast))
        if fraction < .5:
            reason = 'CONTRAST'
    return reason, fraction


def _thin_groups(pieces, w, h, cfg, diagnostics):
    """Four or more separated, similarly sized patches in a tight road row."""
    pieces = sorted(pieces, key=lambda p: p['center_x'])[:64]
    diagnostics['zebra_thin_piece_geometry'] = pieces
    diagnostics['zebra_thin_groups'] = []
    best = None
    tolerance = cfg.zebra_thin_row_tolerance_ratio*h
    for group in _row_groups(pieces, tolerance, max(cfg.crosswalk_min_stripes, cfg.zebra_thin_min_pieces)):
        xs = np.array([p['center_x'] for p in group])
        ys = [p['center_y'] for p in group]
        gaps = np.diff(xs)
        widths = [p['width'] for p in group]; thicknesses = [p['thickness'] for p in group]
        cv = float(np.std(gaps)/max(1., np.mean(gaps)))
        spread = max(ys)-min(ys)
        failures = []
        if (max(widths)/min(widths) > cfg.zebra_thin_max_width_ratio_between
                or max(thicknesses)/min(thicknesses) > cfg.zebra_thin_max_thickness_ratio_between):
            failures.append('INCONSISTENT_SIZE')
        if (cv > cfg.stripe_gap_cv_max or min(gaps) < 1.4*max(widths)
                or max(gaps) > 4*min(widths)
                or any(gap-(a['width']+b['width'])/2 < max(3., .25*min(a['width'], b['width']))
                       for gap, a, b in zip(gaps, group, group[1:]))):
            failures.append('SPACING')
        if spread > tolerance:
            failures.append('ROW_ALIGNMENT')
        if max(p['angle_deg'] for p in group)-min(p['angle_deg'] for p in group) > cfg.stripe_angle_spread_deg:
            failures.append('ANGLE_SPREAD')
        if (xs[-1]-xs[0] < cfg.zebra_thin_min_span_ratio*w or not xs[0] < .5*w < xs[-1]
                or not .4*w <= float(np.mean(xs)) <= .6*w):
            failures.append('OFF_CENTER_OR_NARROW')
        if len(diagnostics['zebra_thin_groups']) < 32:
            diagnostics['zebra_thin_groups'].append(dict(centers_xy=[[p['center_x'], p['center_y']] for p in group],
                gaps_px=gaps.tolist(), gap_cv=cv, y_spread_px=spread, failures=failures))
        if failures:
            continue
        score = (.25+.25*(1-cv/cfg.stripe_gap_cv_max)+.20*min(p['fill'] for p in group)
                 +.15*(1-spread/tolerance)+.15)
        if best is None or score > best[0]:
            best = (float(score), group, 'THIN_COMPRESSED_ZEBRA')
    return best


def _forward_zebra(hsv, white, bounds, w, h, cfg, diagnostics, candidates, raw_white):
    """Repeated rectangular road patches across x, including perspective tilt.

    Horizontal white top-hat isolates bright patches from a permissive HSV
    mask's connected road/hood. Original contours are also tested, but every
    accepted piece needs local contrast; neither mask alone can declare Zebra.
    """
    ax, ay, bx, by = bounds
    kernel_width = max(3, int(.16*w) | 1)
    contrast = cv2.morphologyEx(hsv[:, :, 2], cv2.MORPH_TOPHAT,
        cv2.getStructuringElement(cv2.MORPH_RECT, (kernel_width, 3)))
    isolated = cv2.bitwise_and(white, np.uint8(contrast >= cfg.zebra_forward_min_contrast)*255)
    isolated = cv2.morphologyEx(isolated, cv2.MORPH_OPEN, np.ones((2, 3), np.uint8))
    diagnostics['zebra_contrast_pixels'] = int(cv2.countNonZero(isolated))
    pieces = []; compressed = []; thin = []
    _, raw_labels, raw_stats, _ = cv2.connectedComponentsWithStats(raw_white, connectivity=8)
    diagnostics['zebra_forward_size_failures'] = {k: 0 for k in ('SHORT_SIDE', 'HEIGHT', 'HEIGHT_WIDTH_RATIO')}
    diagnostics['zebra_thin_rejected'] = {k: 0 for k in ('WIDTH', 'THICKNESS', 'ASPECT', 'ANGLE', 'FILL', 'SOLIDITY', 'ROI', 'RAW_COMPONENT', 'CONTRAST')}
    for source, mask in (('HSV', white), ('LOCAL_CONTRAST', isolated)):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        diagnostics['zebra_contour_count'] += len(contours)
        for contour in contours:
            x, y, width, height = cv2.boundingRect(contour)
            poly = cv2.boxPoints(cv2.minAreaRect(contour))
            edges = np.roll(poly, -1, axis=0)-poly
            lengths = np.linalg.norm(edges, axis=1)
            long, short = float(max(lengths)), float(min(lengths))
            fill = cv2.contourArea(contour)/max(1., long*short)
            edge = edges[int(np.argmax(lengths))]
            angle = (math.degrees(math.atan2(float(edge[1]), float(edge[0])))+90)%180-90
            vertical_tilt = 90-abs(angle)
            size_failures = []
            if not cfg.zebra_forward_min_width_ratio*w <= short <= cfg.zebra_forward_max_width_ratio*w:
                size_failures.append('SHORT_SIDE')
            if not cfg.zebra_forward_min_height_ratio*h <= height <= cfg.zebra_forward_max_height_ratio*h:
                size_failures.append('HEIGHT')
            if not cfg.zebra_forward_min_height_width <= height/width <= cfg.zebra_forward_max_height_width:
                size_failures.append('HEIGHT_WIDTH_RATIO')
            for failure in size_failures:
                diagnostics['zebra_forward_size_failures'][failure] += 1
            shape_failure = None
            solidity = cv2.contourArea(contour)/max(1., cv2.contourArea(cv2.convexHull(contour)))
            row_widths = None
            contrast_fraction = None
            compressed_eligible = False
            # Retain the existing compressed horizontal-row shape after local
            # contrast separates marks merged by a permissive HSV threshold.
            if (source == 'LOCAL_CONTRAST' and x > 0 and y > 0
                    and x+width < bx-ax and y+height < by-ay
                    and y+ay >= cfg.zebra_forward_min_road_y_ratio*h
                    and 2 <= short <= cfg.stripe_max_thickness_ratio*h
                    and abs(angle) <= cfg.stripe_max_angle_deg and fill >= cfg.stripe_min_fill
                    and cfg.zebra_min_piece_width_ratio*w <= long <= cfg.zebra_max_piece_width_ratio*w
                    and long/max(1., short) >= cfg.zebra_min_piece_aspect):
                compressed.append(dict(polygon=(poly+np.array([ax, ay])).tolist(),
                    center_x=float(poly[:, 0].mean())+ax, center_y=float(poly[:, 1].mean())+ay,
                    bottom_y=float(poly[:, 1].max())+ay, width=long, thickness=short, angle_deg=angle,
                    central_overlap=0.))
                compressed_eligible = True
            reason = None
            if size_failures:
                reason = 'SIZE'
            elif (x <= 0 or y <= 0 or x+width >= bx-ax or y+height >= by-ay
                    or y+ay < cfg.zebra_forward_min_road_y_ratio*h):
                reason = 'ROI_EDGE_OR_ABOVE_ROAD'
            elif not (vertical_tilt <= cfg.zebra_forward_max_tilt_deg
                    or (abs(angle) <= cfg.stripe_max_angle_deg and height <= width*1.5)):
                reason = 'ANGLE'
            elif fill < cfg.stripe_min_fill:
                reason = 'SHAPE'
                shape_failure = 'MIN_AREA_RECT_FILL'
            else:
                support = np.zeros((height, width), np.uint8)
                cv2.drawContours(support, [contour-np.array([x, y])], -1, 255, -1)
                active = support > 0
                contrast_fraction = float(np.mean(contrast[y:y+height, x:x+width][active]
                    >= cfg.zebra_forward_min_contrast)) if np.any(active) else 0.
                row_widths = []
                for fraction in (.25, .5, .75):
                    row = np.flatnonzero(active[min(height-1, int(fraction*height))])
                    row_widths.append(float(row[-1]-row[0]+1) if len(row) else 0.)
                if solidity < .90:
                    reason = 'SHAPE'
                    shape_failure = 'SOLIDITY'
                elif min(row_widths[0], row_widths[2]) < .65*row_widths[1]:
                    reason = 'SHAPE'  # Diamonds/arrow tips are not rectangular patches.
                    shape_failure = 'WIDTH_PROFILE'
                elif contrast_fraction < .5:
                    reason = 'LOW_LOCAL_CONTRAST'
            if reason:
                diagnostics['zebra_rejected'][reason] += 1
            poly += np.array([ax, ay])
            thin_reason, thin_contrast = _thin_piece(contour, contrast, raw_labels, raw_stats, bounds, w, h, cfg,
                long, short, angle, fill, solidity)
            if thin_reason:
                diagnostics['zebra_thin_rejected'][thin_reason] += 1
            else:
                p = dict(polygon=poly.tolist(), center_x=float(poly[:, 0].mean()),
                    center_y=float(poly[:, 1].mean()), bottom_y=float(poly[:, 1].max()),
                    width=long, thickness=short, angle_deg=angle, fill=fill,
                    contrast_fraction=thin_contrast)
                if not any(abs(p['center_x']-q['center_x']) < .5*min(p['width'], q['width'])
                    and abs(p['center_y']-q['center_y']) < .5*min(p['thickness'], q['thickness']) for q in thin):
                    thin.append(p)
            measurements = dict(bounds_xywh=[x+ax, y+ay, width, height],
                area_px2=float(cv2.contourArea(contour)), long_px=long, short_px=short,
                angle_deg=angle, height_width_ratio=height/width, fill=fill,
                solidity=solidity, profile_widths_px=row_widths,
                contrast_fraction=contrast_fraction)
            if len(candidates) < 160 and cv2.contourArea(contour) >= 20:
                candidates.append(dict(mode='FORWARD_ZEBRA', source=source,
                    polygon=poly.tolist(), reason=reason or 'PIECE_CANDIDATE',
                    metrics=measurements,
                    size_failures=size_failures, shape_failure=shape_failure))
            if compressed_eligible and len(candidates) < 160:
                candidates.append(dict(mode='COMPRESSED_ZEBRA', source=source,
                    polygon=poly.tolist(), reason='PIECE_CANDIDATE', metrics=measurements))
            if len(candidates) < 160 and cv2.contourArea(contour) >= 20:
                candidates.append(dict(mode='THIN_ZEBRA', source=source, polygon=poly.tolist(),
                    reason=thin_reason or 'PIECE_CANDIDATE', metrics=measurements))
            if reason:
                continue
            piece = dict(polygon=poly.tolist(), center_x=x+ax+width/2.,
                center_y=y+ay+height/2., top_y=float(y+ay), bottom_y=float(y+ay+height-1),
                width=float(width), height=float(height), angle_deg=angle, fill=fill,
                central_overlap=0.)
            # Two masks can produce the same piece; never count it twice.
            if not any(abs(p['center_x']-piece['center_x']) < .5*min(p['width'], width)
                       and abs(p['center_y']-piece['center_y']) < .5*min(p['height'], height)
                       for p in pieces):
                pieces.append(piece)
    diagnostics['zebra_forward_candidates'] = len(pieces)
    # Bound worst-case group search on noisy images while retaining large marks.
    diagnostics['zebra_candidates_truncated'] = len(pieces) > 64
    pieces = sorted(pieces, key=lambda p: p['width']*p['height'], reverse=True)[:64]
    pieces.sort(key=lambda p: p['center_x'])
    diagnostics['zebra_piece_geometry'] = [dict(center_x=p['center_x'], center_y=p['center_y'],
        width=p['width'], height=p['height'], fill=p['fill']) for p in pieces]
    best = None
    diagnostics['zebra_forward_groups'] = []
    diagnostics['zebra_row_seeds'] = []
    # Anchor each row so interleaved markings at another depth cannot hide it.
    for anchor in pieces:
        row = [p for p in pieces if abs(p['center_y']-anchor['center_y'])
               <= .5*min(p['height'], anchor['height'])]
        if len(diagnostics['zebra_row_seeds']) < 32:
            diagnostics['zebra_row_seeds'].append(dict(anchor_xy=[anchor['center_x'], anchor['center_y']],
                support_count=len(row), required_count=cfg.crosswalk_min_stripes))
        for start in range(len(row)):
            for end in range(start+cfg.crosswalk_min_stripes, min(len(row), start+8)+1):
                group = row[start:end]
                xs = np.array([p['center_x'] for p in group])
                widths = [p['width'] for p in group]; heights = [p['height'] for p in group]
                gaps = np.diff(xs)
                cv = float(np.std(gaps)/max(1., np.mean(gaps)))
                failure = None
                if (max(widths)/min(widths) > cfg.zebra_forward_max_size_ratio
                        or max(heights)/min(heights) > cfg.zebra_forward_max_size_ratio):
                    failure = 'INCONSISTENT_SIZE'
                elif (cv > cfg.stripe_gap_cv_max or min(gaps) < max(widths)*1.15
                        or max(gaps) > min(widths)*5. or max(gaps) > .20*w):
                    failure = 'SPACING'
                elif (xs[-1]-xs[0] < cfg.zebra_forward_min_span_ratio*w
                        or not xs[0] < .5*w < xs[-1]
                        or not .4*w <= float(np.mean(xs)) <= .6*w):
                    failure = 'OFF_CENTER_OR_NARROW'
                residual = 0.
                envelopes = []
                # Top and bottom envelopes must form two aligned road rows.
                for field in ('top_y', 'bottom_y'):
                    ys = np.array([p[field] for p in group])
                    slope, intercept = np.polyfit(xs-xs[0], ys, 1)
                    error = float(max(abs(ys-(slope*(xs-xs[0])+intercept))))
                    residual = max(residual, error)
                    envelopes.append(dict(edge=field, slope=float(slope), residual_px=error))
                    if abs(slope) > .25 or error > cfg.zebra_forward_row_tolerance_ratio*h:
                        failure = failure or 'ROW_ALIGNMENT'
                if len(diagnostics['zebra_forward_groups']) < 32:
                    diagnostics['zebra_forward_groups'].append(dict(
                        centers_xy=[[p['center_x'], p['center_y']] for p in group],
                        gaps_px=gaps.tolist(), gap_cv=cv, width_ratio=max(widths)/min(widths),
                        height_ratio=max(heights)/min(heights), span_px=float(xs[-1]-xs[0]),
                        envelopes=envelopes, failure=failure))
                if failure:
                    diagnostics['zebra_group_rejected'][failure] += 1
                    continue
                score = (.25+.25*(1-cv/cfg.stripe_gap_cv_max)
                    +.20*min(p['fill'] for p in group)
                    +.15*(1-residual/(cfg.zebra_forward_row_tolerance_ratio*h))+.15)
                if best is None or score > best[0]:
                    best = (float(score), group, 'FORWARD_ZEBRA')
    diagnostics['zebra_contrast_row_candidates'] = len(compressed)
    compressed = sorted(compressed, key=lambda p: p['center_x'])[:32]
    diagnostics['zebra_compressed_piece_geometry'] = [dict(center_x=p['center_x'], center_y=p['center_y'],
        width=p['width'], thickness=p['thickness'], angle_deg=p['angle_deg']) for p in compressed]
    diagnostics['zebra_compressed_groups'] = []
    for group in _row_groups(compressed, cfg.zebra_row_spread_ratio*h, cfg.crosswalk_min_stripes):
        xs = [p['center_x'] for p in group]; ys = [p['center_y'] for p in group]
        gaps = np.diff(xs); widths = [p['width'] for p in group]
        angles = [p['angle_deg'] for p in group]
        cv = float(np.std(gaps)/max(1., np.mean(gaps)))
        thickness_ratio = max(p['thickness'] for p in group)/min(p['thickness'] for p in group)
        failures = []
        if (min(gaps) < cfg.zebra_min_piece_width_ratio*w or max(gaps) > .20*w
                or any(gap-(a['width']+b['width'])/2 < .2*min(a['width'], b['width'])
                       for gap, a, b in zip(gaps, group, group[1:])) or cv > cfg.stripe_gap_cv_max):
            failures.append('SPACING')
        if thickness_ratio > cfg.zebra_forward_max_size_ratio or max(widths)/min(widths) > cfg.stripe_width_ratio_max:
            failures.append('INCONSISTENT_SIZE')
        if max(ys)-min(ys) > cfg.zebra_row_spread_ratio*h:
            failures.append('ROW_ALIGNMENT')
        if max(angles)-min(angles) > cfg.stripe_angle_spread_deg:
            failures.append('ANGLE_SPREAD')
        if not min(xs) < .5*w < max(xs) or not .4*w <= np.mean(xs) <= .6*w:
            failures.append('OFF_CENTER')
        if len(diagnostics['zebra_compressed_groups']) < 32:
            diagnostics['zebra_compressed_groups'].append(dict(centers_xy=[[p['center_x'], p['center_y']] for p in group],
                gaps_px=gaps.tolist(), gap_cv=cv, y_spread_px=max(ys)-min(ys),
                angle_spread_deg=max(angles)-min(angles), width_ratio=max(widths)/min(widths),
                thickness_ratio=thickness_ratio, failures=failures))
        if failures:
            continue
        lower = min(1., max(0., (max(ys)-ay)/max(1, by-ay)))
        score = (.25+.25*(1-cv/cfg.stripe_gap_cv_max)
            +.20*(1-max(abs(a) for a in angles)/cfg.stripe_max_angle_deg)+.15+.15*lower)
        if best is None or score > best[0]:
            best = (float(score), group, 'COMPRESSED_ZEBRA_LOCAL_CONTRAST')
    diagnostics['zebra_thin_candidates'] = len(thin)
    thin_best = _thin_groups(thin, w, h, cfg, diagnostics)
    if thin_best is not None and (best is None or thin_best[0] > best[0]):
        best = thin_best
    return best


def detect_crosswalk(frame,cfg=None):
    cfg=cfg or CrosswalkConfig();cfg.validate()
    h,w=frame.shape[:2];x1,y1,x2,y2=cfg.crosswalk_roi
    bounds=[int(x1*w),int(y1*h),int(x2*w),int(y2*h)]
    ax,ay,bx,by=bounds;roi=frame[ay:by,ax:bx]
    result=dict(detected=False,score=0.,stripes=[],nearest_stripe_y=None,distance_m=None,
        distance_method='NOMINAL_GROUND_PLANE_APPROX',distance_calibrated=False,
        roi_xyxy=bounds,image_size=[w,h],reason='NO_PARALLEL_STRIPE_PATTERN',
        pattern_type=None, candidates=[], detector_policy='OPENCV_ZEBRA_THIN_ROWS_V3')
    diagnostics = dict(white_pixels=0, morphology_pixels=0, contour_count=0,
        rejected_size=0, rejected_angle=0, rejected_shape=0,
        horizontal_candidates=0, zebra_row_candidates=0, zebra_forward_candidates=0,
        rejected_width_aspect_or_center=0,
        zebra_contour_count=0, zebra_contrast_pixels=0,
        zebra_rejected={k: 0 for k in ('SIZE', 'ROI_EDGE_OR_ABOVE_ROAD', 'ANGLE',
            'SHAPE', 'LOW_LOCAL_CONTRAST')},
        zebra_group_rejected={k: 0 for k in ('INCONSISTENT_SIZE', 'SPACING',
            'OFF_CENTER_OR_NARROW', 'ROW_ALIGNMENT')})
    result['diagnostics'] = diagnostics
    diagnostics['zebra_limits'] = dict(short_side_px=[cfg.zebra_forward_min_width_ratio*w, cfg.zebra_forward_max_width_ratio*w],
        height_px=[cfg.zebra_forward_min_height_ratio*h, cfg.zebra_forward_max_height_ratio*h],
        height_width_ratio=[cfg.zebra_forward_min_height_width, cfg.zebra_forward_max_height_width],
        min_fill=cfg.stripe_min_fill, min_solidity=.90, min_profile_ratio=.65,
        forward_max_row_residual_px=cfg.zebra_forward_row_tolerance_ratio*h,
        compressed_max_y_spread_px=cfg.zebra_row_spread_ratio*h, max_gap_cv=cfg.stripe_gap_cv_max)
    diagnostics['zebra_thin_limits'] = dict(width_px=[cfg.zebra_thin_min_width_ratio*w, cfg.zebra_thin_max_width_ratio*w],
        thickness_px=[cfg.zebra_thin_min_thickness_ratio*h, cfg.zebra_thin_max_thickness_ratio*h],
        min_pieces=max(cfg.crosswalk_min_stripes, cfg.zebra_thin_min_pieces),
        max_y_spread_px=cfg.zebra_thin_row_tolerance_ratio*h, min_span_px=cfg.zebra_thin_min_span_ratio*w)
    if roi.size==0:
        result['reason'] = 'EMPTY_ROI'
        return result
    hsv=cv2.cvtColor(roi,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([0,0,cfg.white_min_value],np.uint8),np.array([179,cfg.white_max_saturation,255],np.uint8))
    raw_white = mask.copy()
    diagnostics['white_pixels'] = int(cv2.countNonZero(mask))
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,cv2.getStructuringElement(cv2.MORPH_RECT,(max(3,w//80),2)))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    diagnostics['morphology_pixels'] = int(cv2.countNonZero(mask))
    diagnostics['contour_count'] = len(contours)
    stripes=[];zebra_pieces=[]
    for contour in contours:
        rect=cv2.minAreaRect(contour);poly=cv2.boxPoints(rect)
        edges=np.roll(poly,-1,axis=0)-poly;lengths=np.linalg.norm(edges,axis=1)
        idx=int(np.argmax(lengths));long=float(lengths[idx]);short=float(np.min(lengths))
        angle=math.degrees(math.atan2(float(edges[idx,1]),float(edges[idx,0])))
        angle=(angle+90)%180-90
        rejection = ('SIZE' if short<2 or short>cfg.stripe_max_thickness_ratio*h else
            'ANGLE' if abs(angle)>cfg.stripe_max_angle_deg else
            'SHAPE' if cv2.contourArea(contour)/max(1.,long*short)<cfg.stripe_min_fill else None)
        if rejection:
            diagnostics['rejected_'+rejection.lower()] += 1
            if len(result['candidates']) < 80:
                result['candidates'].append(dict(mode='HORIZONTAL', source='HSV',
                    polygon=(poly+np.array([ax, ay])).tolist(), reason=rejection))
            continue
        poly+=np.array([ax,ay]);left=float(poly[:,0].min());right=float(poly[:,0].max())
        overlap=max(0.,min(right,.6*w)-max(left,.4*w))/(.2*w)
        piece=dict(polygon=poly.tolist(),center_x=float(poly[:,0].mean()),center_y=float(poly[:,1].mean()),
            bottom_y=float(poly[:,1].max()),width=long,thickness=short,angle_deg=angle,central_overlap=min(1.,overlap))
        if cfg.zebra_min_piece_width_ratio*w<=long<=cfg.zebra_max_piece_width_ratio*w and long/short>=cfg.zebra_min_piece_aspect:
            zebra_pieces.append(piece)
        if long>=cfg.stripe_min_width_ratio*w and long/short>=cfg.stripe_min_aspect and overlap>=cfg.central_overlap_min:
            stripes.append(piece)
        if piece not in stripes and piece not in zebra_pieces:
            diagnostics['rejected_width_aspect_or_center'] += 1
        if len(result['candidates']) < 80:
            result['candidates'].append(dict(mode='HORIZONTAL', source='HSV', polygon=poly.tolist(),
                reason='PIECE_CANDIDATE' if piece in stripes or piece in zebra_pieces else 'WIDTH_ASPECT_OR_CENTER'))
    diagnostics['horizontal_candidates'] = len(stripes)
    diagnostics['zebra_row_candidates'] = len(zebra_pieces)
    stripes=sorted(stripes,key=lambda s:s['center_y'])[:32]
    best=None
    for start in range(len(stripes)):
        for end in range(start+cfg.crosswalk_min_stripes,min(len(stripes),start+8)+1):
            group=stripes[start:end];ys=[s['center_y'] for s in group];gaps=np.diff(ys)
            if min(gaps)<cfg.stripe_min_gap_ratio*h or max(gaps)>cfg.stripe_max_gap_ratio*h:continue
            cv=float(np.std(gaps)/np.mean(gaps));angles=[s['angle_deg'] for s in group];widths=[s['width'] for s in group]
            if cv>cfg.stripe_gap_cv_max or max(angles)-min(angles)>cfg.stripe_angle_spread_deg or max(widths)/min(widths)>cfg.stripe_width_ratio_max:continue
            lower=min(1.,max(0.,(max(ys)-ay)/max(1,by-ay)))
            score=.25*min(1.,len(group)/5)+.25*(1-cv/cfg.stripe_gap_cv_max)+.20*(1-max(abs(a) for a in angles)/cfg.stripe_max_angle_deg)+.15*min(s['central_overlap'] for s in group)+.15*lower
            if best is None or score>best[0]:best=(float(score),group)
    # Perspective-compressed zebra: three parallel pieces across one road row.
    # This mode is needed by saved MORAI images; large hood/curb contours fail
    # piece size, row alignment, spacing and center-envelope constraints.
    zebra_pieces=sorted(zebra_pieces,key=lambda p:p['center_x'])[:32]
    for start in range(len(zebra_pieces)):
        for end in range(start+cfg.crosswalk_min_stripes,min(len(zebra_pieces),start+8)+1):
            group=zebra_pieces[start:end];xs=[p['center_x'] for p in group];ys=[p['center_y'] for p in group]
            gaps=np.diff(xs);angles=[p['angle_deg'] for p in group];widths=[p['width'] for p in group]
            if min(gaps)<cfg.zebra_min_piece_width_ratio*w or max(gaps)>.20*w:continue
            if any(gap-(a['width']+b['width'])/2 < .2*min(a['width'], b['width'])
                   for gap, a, b in zip(gaps, group, group[1:])):continue
            cv=float(np.std(gaps)/np.mean(gaps))
            if cv>cfg.stripe_gap_cv_max or max(ys)-min(ys)>cfg.zebra_row_spread_ratio*h or max(angles)-min(angles)>cfg.stripe_angle_spread_deg or max(widths)/min(widths)>cfg.stripe_width_ratio_max:continue
            if not min(xs)<.5*w<max(xs) or not .4*w<=float(np.mean(xs))<=.6*w:continue
            lower=min(1.,max(0.,(max(ys)-ay)/max(1,by-ay)))
            score=.25*min(1.,len(group)/cfg.crosswalk_min_stripes)+.25*(1-cv/cfg.stripe_gap_cv_max)+.20*(1-max(abs(a) for a in angles)/cfg.stripe_max_angle_deg)+.15+.15*lower
            if best is None or score>best[0]:best=(float(score),group)
    pattern = 'HORIZONTAL_OR_COMPRESSED_ROW' if best else None
    forward = _forward_zebra(hsv, mask, bounds, w, h, cfg, diagnostics, result['candidates'], raw_white)
    if forward is not None and (best is None or forward[0] > best[0]):
        best, pattern = forward[:2], forward[2]
    if best is None:
        result['reason'] = ('NO_WHITE_PIXELS' if not diagnostics['white_pixels'] else
            'MORPHOLOGY_REMOVED_ALL' if not diagnostics['morphology_pixels'] and not diagnostics['zebra_contrast_pixels'] else
            'NO_ELIGIBLE_PIECES' if not stripes and not zebra_pieces and not diagnostics['zebra_forward_candidates']
                and not diagnostics['zebra_contrast_row_candidates'] and not diagnostics['zebra_thin_candidates'] else
            'NO_CONSISTENT_PATTERN')
        return result
    score,group=best;nearest=max(s['bottom_y'] for s in group)
    result.update(detected=score>=cfg.crosswalk_min_score,score=score,stripes=group,
        pattern_type=pattern,
        nearest_stripe_y=nearest,distance_m=estimate_distance(nearest,w,h,cfg),
        reason='STRIPE_PATTERN' if score>=cfg.crosswalk_min_score else 'PATTERN_SCORE_TOO_LOW')
    return result


def render_crosswalk_debug(frame, result):
    """Render on a copy; diagnostics and the source image stay unchanged."""
    frame = frame.copy()
    x1, y1, x2, y2 = result['roi_xyxy']
    cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 180, 0), 2)
    for candidate in result.get('candidates', []):
        accepted = candidate['reason'] == 'PIECE_CANDIDATE'
        color = (0, 180, 255) if accepted else (100, 80, 180)
        poly = np.asarray(candidate['polygon'], np.int32)
        cv2.polylines(frame, [poly], True, color, 1)
        # Text only for nontrivial candidates; tiny contour clutter stays outlined.
        if cv2.contourArea(poly) >= 60:
            x, y = poly.min(axis=0)
            label = {'FORWARD_ZEBRA': 'ZF:', 'COMPRESSED_ZEBRA': 'ZC:', 'THIN_ZEBRA': 'ZT:'}.get(candidate['mode'], 'H:')+candidate['reason']
            m = candidate.get('metrics', {})
            if candidate['reason'] == 'SIZE' and m:
                label += f" {m['bounds_xywh'][2]}x{m['bounds_xywh'][3]} r={m['height_width_ratio']:.2f}"
            elif candidate['reason'] == 'SHAPE' and m:
                label += f" {candidate.get('shape_failure')} fill={m['fill']:.2f}"
            cv2.putText(frame, label, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX, .28, color, 1)
    for stripe in result['stripes']:
        cv2.polylines(frame, [np.asarray(stripe['polygon'], np.int32)], True, (0, 255, 0), 2)
    d = result['diagnostics']
    lines = [f"crosswalk={result['detected']} stable={result.get('stable', False)} score={result['score']:.2f}",
        f"{result['reason']} pattern={result.get('pattern_type')}",
        f"white={d['white_pixels']} open={d['morphology_pixels']} contours={d['contour_count']}",
        f"H reject size/angle/shape={d['rejected_size']}/{d['rejected_angle']}/{d['rejected_shape']} Z={d['zebra_forward_candidates']}",
        f"distance~{result['distance_m']}m y={result['nearest_stripe_y']}"]
    for index, text in enumerate(lines):
        cv2.putText(frame, text, (8, 20+index*17), cv2.FONT_HERSHEY_SIMPLEX, .40, (0, 255, 255), 1)
    return frame


class CrosswalkStability:
    def __init__(self):self.reset()
    def reset(self):self.count=0;self.since=None;self.last=None;self.y=None
    def update(self,result,source,cfg):
        if self.last==source:return self.count>=cfg.crosswalk_stable_frames and source-self.since>=cfg.crosswalk_stable_duration_sec*1e9 if self.since is not None else False
        good=result['detected'] and result['nearest_stripe_y'] is not None
        gap=(source-self.last)/1e9 if self.last is not None else None
        y=result['nearest_stripe_y']
        continuous=good and gap is not None and 0<gap<=.5 and self.y is not None and abs(y-self.y)<=cfg.stable_y_delta_ratio*result['image_size'][1]
        if not good:self.reset();self.last=source;return False
        if not continuous:self.count=0;self.since=source
        self.count+=1;self.last=source;self.y=y
        return self.count>=cfg.crosswalk_stable_frames and source-self.since>=cfg.crosswalk_stable_duration_sec*1e9
