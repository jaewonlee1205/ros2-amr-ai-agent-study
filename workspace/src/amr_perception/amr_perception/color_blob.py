"""색상 영역 검출과 방위각 계산. ROS 에 의존하지 않는 함수 (단위 테스트 대상)."""
import math

import cv2
import numpy as np

# OpenCV HSV 범위: H 0~179, S 0~255, V 0~255. 빨강은 H 가 0 근처와 179 근처 두 구간에 걸친다.
COLOR_RANGES = {
    'red': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    'green': [((40, 80, 60), (85, 255, 255))],
    'blue': [((95, 120, 60), (130, 255, 255))],
}


def color_mask(bgr: np.ndarray, color: str) -> np.ndarray:
    """BGR 영상에서 color 에 해당하는 픽셀을 255, 나머지를 0 으로 만든 마스크."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for low, high in COLOR_RANGES[color]:
        mask |= cv2.inRange(hsv, np.array(low), np.array(high))
    # 작은 잡음 제거 (열림 연산)
    kernel = np.ones((3, 3), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def largest_blob(mask: np.ndarray, min_area: float):
    """가장 큰 연결 영역의 (cx, cy, area). min_area 미만이면 None."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best)
    if area < min_area:
        return None
    m = cv2.moments(best)
    if m['m00'] == 0:
        return None
    return int(m['m10'] / m['m00']), int(m['m01'] / m['m00']), float(area)


def bearing_from_pixel(u: float, fx: float, cx: float) -> float:
    """핀홀 카메라 모델로 픽셀 열 u 의 방위각(rad)을 구한다. 왼쪽이 +.

    영상의 u 는 오른쪽으로 커지므로 부호를 바꾼다: bearing = atan((cx - u) / fx)
    """
    if fx <= 0:
        raise ValueError('fx 는 0 보다 커야 합니다')
    return math.atan2(cx - u, fx)
