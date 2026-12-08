"""운영 구역 -> Nav2 Costmap Filter 마스크 생성기 (ROS 에 의존하지 않는 명령행 도구).

warehouse_layout.yaml 의 keepout_zones, speed_zones 다각형을 지도와 같은 크기·원점의 그림으로 그린다.
  keepout_mask.pgm/.yaml : 출입 금지 = 검정(0), 나머지 흰색. mode trinary
  speed_mask.pgm/.yaml   : 픽셀값 = 감속량(100 - 제한%), 나머지 0(제한 없음). mode raw
                           SpeedFilter 설정 base 100, multiplier -1 -> 속도 제한(%) = 100 - 픽셀값

지도를 다시 만들면(원점·크기 변경) 마스크도 반드시 다시 생성해야 한다. 원점이 다르면 금지 구역이 엉뚱한 곳에 생긴다.

ros2 run amr_nav zone_mask --map ~/maps/warehouse.yaml --out ~/maps
결과: ~/maps/keepout_mask.pgm/.yaml, ~/maps/speed_mask.pgm/.yaml, 확인용 그림 ~/maps/zone_masks_preview.png
"""
import argparse
import os

import cv2
import numpy as np
import yaml

from amr_nav.layout import Layout


def read_pgm_size(path):
    """P5/P2 PGM 헤더에서 폭·높이만 읽는다 (주석 줄 허용)."""
    with open(path, "rb") as f:
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                break
            line = line.split(b"#")[0]
            tokens += line.split()
    if tokens[0] not in (b"P5", b"P2"):
        raise ValueError(f"PGM 형식이 아님: {path}")
    return int(tokens[1]), int(tokens[2])


def write_pgm(path, img):
    h, w = img.shape
    with open(path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        f.write(img.astype(np.uint8).tobytes())


def world_to_pixel(x, y, origin, resolution, height):
    """map 좌표 -> 이미지 (열, 행). 이미지 행 0 이 지도 위쪽(y 최대)이라 뒤집는다."""
    col = int(round((x - origin[0]) / resolution))
    row = int(round(height - 1 - (y - origin[1]) / resolution))
    return col, row


def polygon_pixels(poly, origin, resolution, height):
    return np.array([world_to_pixel(x, y, origin, resolution, height) for x, y in poly], dtype=np.int32)


def build_masks(layout, width, height, origin, resolution):
    keepout = np.full((height, width), 255, dtype=np.uint8)
    for z in layout.keepout_zones.values():
        cv2.fillPoly(keepout, [polygon_pixels(z["polygon"], origin, resolution, height)], 0)
    speed = np.zeros((height, width), dtype=np.uint8)
    # 제한이 강한 구역을 나중에 그려 겹칠 때 더 낮은 속도가 남게 한다
    for z in sorted(layout.speed_zones.values(), key=lambda z: -int(z["limit"])):
        cv2.fillPoly(speed, [polygon_pixels(z["polygon"], origin, resolution, height)], 100 - int(z["limit"]))
    return keepout, speed


def main(argv=None):
    ap = argparse.ArgumentParser(description="운영 구역 -> costmap filter 마스크")
    ap.add_argument("--map", required=True, help="Nav2 가 쓰는 지도 yaml (마스크는 이 지도와 크기·원점이 같아야 한다)")
    ap.add_argument("--out", required=True, help="마스크 저장 폴더")
    ap.add_argument("--layout", default=None, help="warehouse_layout.yaml (기본: 설치 경로)")
    a = ap.parse_args(argv)
    a.map, a.out = os.path.expanduser(a.map), os.path.expanduser(a.out)
    with open(a.map, encoding="utf-8") as f:
        m = yaml.safe_load(f)
    img_path = m["image"] if os.path.isabs(m["image"]) else os.path.join(os.path.dirname(a.map), m["image"])
    w, h = read_pgm_size(img_path)
    origin, res = m["origin"], float(m["resolution"])
    layout = Layout.load(layout_path=a.layout)
    keepout, speed = build_masks(layout, w, h, origin, res)
    os.makedirs(a.out, exist_ok=True)
    write_pgm(os.path.join(a.out, "keepout_mask.pgm"), keepout)
    write_pgm(os.path.join(a.out, "speed_mask.pgm"), speed)
    common = {"resolution": res, "origin": origin, "negate": 0}
    with open(os.path.join(a.out, "keepout_mask.yaml"), "w") as f:
        yaml.safe_dump({"image": "keepout_mask.pgm", "mode": "trinary", **common,
                        "occupied_thresh": 0.65, "free_thresh": 0.196}, f, sort_keys=False)
    with open(os.path.join(a.out, "speed_mask.yaml"), "w") as f:
        yaml.safe_dump({"image": "speed_mask.pgm", "mode": "raw", **common,
                        "occupied_thresh": 1.0, "free_thresh": 0.0}, f, sort_keys=False)
    print(f"지도 {w}x{h}, 해상도 {res}, 원점 {origin}")
    print(f"출입 금지 픽셀 {(keepout == 0).sum()}개, 감속 픽셀 {(speed > 0).sum()}개 -> {a.out}")
    base = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if base is not None:
        prev = cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)
        k, sel = keepout == 0, speed > 0
        prev[k] = np.clip(0.5 * prev[k] + (0, 0, 120), 0, 255).astype(np.uint8)       # BGR: 빨강
        prev[sel] = np.clip(0.5 * prev[sel] + (120, 40, 0), 0, 255).astype(np.uint8)  # BGR: 파랑
        cv2.imwrite(os.path.join(a.out, "zone_masks_preview.png"), prev)
        print("확인 그림:", os.path.join(a.out, "zone_masks_preview.png"), "(빨강=출입 금지, 파랑=감속)")


if __name__ == "__main__":
    main()
