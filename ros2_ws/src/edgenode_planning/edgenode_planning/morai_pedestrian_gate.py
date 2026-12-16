"""YOLO-based pedestrian stop gate for MORAI simulation."""

INPUT_TIMEOUT_NS = 500_000_000
CLEAR_DURATION_NS = 1_000_000_000


def fresh(stamp, now):
    return (
        type(stamp) is int
        and stamp > 0
        and 0 <= now - stamp <= INPUT_TIMEOUT_NS
    )


class MoraiPedestrianGate:

    def __init__(self, object_frame=None):
        self.camera = None
        self.clear_since = None

    def record_objects(self, msg, now):
        # MORAI 보행자 위치 정보는 사용하지 않음
        pass

    def record_camera(self, payload, now):
        stamp = payload.get('source_stamp_ns')
        status = payload.get('status')
        boxes = payload.get('detections')

        # 카메라 및 YOLO 데이터 유효성 검사
        if (
            payload.get('schema') != 1
            or payload.get('model_connected') is not True
            or payload.get('full_frame_status') != 'EVALUATED'
            or not fresh(stamp, now)
            or not isinstance(boxes, list)
            or status != ('OK' if boxes else 'NO_DETECTIONS')
        ):
            self.camera = None
            self.clear_since = None
            return

        # 사람 검출 여부
        detected = any(
            box.get('class_id') == 0 for box in boxes
        )

        # 이전 데이터보다 오래된 데이터는 거부
        if self.camera is not None:
            if stamp <= self.camera[0]:
                if stamp < self.camera[0]:
                    self.camera = None
                    self.clear_since = None
                return

            if not fresh(self.camera[0], now):
                self.clear_since = None

        self.camera = (stamp, detected)

        if detected:
            self.clear_since = None

        elif self.clear_since is None:
            self.clear_since = stamp

    def stop_required(
        self, *, now, route, path, pose, pose_stamp
    ):
        # 위치 및 경로 정보 오류 시 안전 정지
        if (
            path is None
            or len(path) < 2
            or not fresh(pose_stamp, now)
        ):
            self.clear_since = None
            return True

        # 카메라 데이터가 없거나 만료된 경우 정지
        if self.camera is None or not fresh(self.camera[0], now):
            self.clear_since = None
            return True

        stamp, detected = self.camera

        # 사람이 검출되면 정지
        if detected:
            self.clear_since = None
            return True

        # 미검출 상태 확인 시작
        if self.clear_since is None:
            self.clear_since = stamp
            return True

        # 연속 1초 동안 미검출된 경우에만 출발 허용
        if stamp - self.clear_since < CLEAR_DURATION_NS:
            return True

        return False