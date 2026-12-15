"""Agreement between a YOLO head label and image-only lamp evidence."""

HORIZONTAL_RYLG = 'horizontal_rylg'
LAMPS = ('red', 'yellow', 'left_arrow', 'green')
YOLO_LAMPS = {
    'RED': (True, False, False, False),
    'YELLOW': (False, True, False, False),
    'GREEN': (False, False, False, True),
    'LEFT_RED': (True, False, True, False),
    'LEFT_GREEN': (False, False, True, True),
}


def signal_permissions(yolo_state, evidence, reviewed_layout, *, same_head_straight=False, same_head_left=False):
    result = dict(straight_allowed=False, left_turn_allowed=False, right_turn_allowed=False,
                  valid=False, yolo_state=yolo_state, opencv=evidence, reason='LAYOUT_UNVERIFIED')
    if reviewed_layout != HORIZONTAL_RYLG:
        return result
    result['reason'] = 'OPENCV_EVIDENCE_UNAVAILABLE'
    if not isinstance(evidence, dict) or evidence.get('layout') != reviewed_layout:
        return result
    lamps = evidence.get('lamps')
    if evidence.get('valid') is not True:
        # A weak arrow leaves its own permission unknown. The separately
        # inspected circular lamps can still corroborate tracked straight green.
        if (same_head_straight and yolo_state in ('GREEN', 'LEFT_GREEN')
                and evidence.get('reason') == 'WEAK_LAMP'
                and evidence.get('weak_slots') == ['left_arrow']
                and isinstance(lamps, dict) and lamps.get('green') is True
                and lamps.get('red') is False and lamps.get('yellow') is False):
            return dict(result, valid=True, straight_allowed=True, reason='ROUND_GREEN_WEAK_ARROW')
        if (same_head_left and evidence.get('isolated_arrow') is True
                and evidence.get('reason') == 'WEAK_LAMP'
                and evidence.get('weak_slots') == ['left_arrow']
                and isinstance(lamps, dict) and lamps.get('yellow') is False
                and (yolo_state, lamps.get('red'), lamps.get('green')) in
                    (('LEFT_RED', True, False), ('LEFT_GREEN', False, True))):
            return dict(result, valid=True, straight_allowed=lamps['green'],
                        left_turn_allowed=True, reason='ISOLATED_LEFT_ARROW_AGREEMENT')
        return result
    if not isinstance(lamps, dict) or not all(type(lamps.get(name)) is bool for name in LAMPS):
        return result
    if tuple(lamps[name] for name in LAMPS) != YOLO_LAMPS.get(yolo_state):
        if (same_head_straight and yolo_state in ('GREEN', 'LEFT_GREEN')
                and lamps['green'] and not (lamps['red'] or lamps['yellow'])):
            return dict(result, valid=True, straight_allowed=True, reason='ROUND_GREEN_AGREEMENT')
        return dict(result, reason='YOLO_OPENCV_CONFLICT')
    return dict(result, valid=True, reason='AGREEMENT',
                straight_allowed=lamps['green'], left_turn_allowed=lamps['left_arrow'])
