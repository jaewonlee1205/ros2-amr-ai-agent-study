#!/usr/bin/env python3
"""학습용 결함 지도 만들기. 정상 지도에 이중 벽, 미탐색 구멍, 잡음 점을 일부러 넣는다 (지도 결함 검사 도구 시험용).

  python3 ~/amr_ws/tools/make_bad_map.py ~/maps/tb3_world.pgm ~/maps/tb3_world_bad.pgm

같은 이름의 .yaml 도 함께 만든다. 원본 지도는 바꾸지 않는다.
"""
import os
import sys

import cv2
import numpy as np
if len(sys.argv) != 3:
    sys.exit("사용법: make_bad_map.py 원본.pgm 결과.pgm")
src, dst = os.path.expanduser(sys.argv[1]), os.path.expanduser(sys.argv[2])
img = cv2.imread(src, cv2.IMREAD_UNCHANGED)
h, w = img.shape
# 1) 이중 벽: 지도 오른쪽 절반의 벽을 3칸 옆에 한 번 더 찍는다 (회전 중 위치가 틀어진 흔적)
occ = img == 0
twin = np.zeros_like(occ)
twin[:, w // 2 + 3:] = occ[:, w // 2:w - 3]
img[twin & (img == 254)] = 0
# 2) 미탐색 구멍: 벽에서 가장 먼 자유 칸 둘레 8 x 8 칸 (스캔이 지나가지 않은 곳)
dist = cv2.distanceTransform((img == 254).astype(np.uint8), cv2.DIST_L2, 3)
r, c = np.unravel_index(np.argmax(dist), dist.shape)
img[r - 4:r + 4, c - 4:c + 4] = 205
# 3) 잡음 점 15개: 벽에서 5칸 이상 떨어진 자유 칸에 한 칸짜리 점유 (지나간 사람·지게차)
dist = cv2.distanceTransform((img == 254).astype(np.uint8), cv2.DIST_L2, 3)
picked = []
for r, c in np.random.default_rng(7).permutation(np.argwhere(dist > 5)):
    if all(abs(r - a) + abs(c - b) > 6 for a, b in picked):
        picked.append((r, c))
        img[r, c] = 0
    if len(picked) == 15:
        break
cv2.imwrite(dst, img)
y = open(os.path.splitext(src)[0] + '.yaml').read()
open(os.path.splitext(dst)[0] + '.yaml', 'w').write(y.replace(os.path.basename(src), os.path.basename(dst)))
print('저장:', dst, '잡음 점', len(picked), '개')
