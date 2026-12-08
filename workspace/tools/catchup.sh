#!/usr/bin/env bash
# 참조 소스(amr_ws_ref)의 회차 완료 시점 코드를 내 작업 공간으로 가져온다.
# 앞 회차를 마치지 못했을 때, 다음 회차를 같은 출발점에서 시작하기 위해 쓴다.
#
#   bash ~/amr_ws_ref/tools/catchup.sh s02          # s02 완료 시점의 src/, tools/ 를 ~/amr_ws 로
#   bash ~/amr_ws_ref/tools/catchup.sh s02 ~/my_ws  # 대상 작업 공간 지정
#
# 내 작업 공간의 기존 src/ 와 tools/ 는 ~/amr_ws_backup_<시각>/ 으로 옮겨 둔다 (지우지 않음).
set -euo pipefail
TAG=${1:?사용법: catchup.sh <태그 s01|s02|...> [대상 작업 공간]}
DEST=${2:-$HOME/amr_ws}
REF=$(cd "$(dirname "$0")/.." && pwd)

git -C "$REF" rev-parse -q --verify "refs/tags/$TAG" >/dev/null || {
  echo "참조 저장소에 태그 $TAG 가 없습니다. 있는 태그: $(git -C "$REF" tag | tr '\n' ' ')"; exit 1; }
[ "$REF" = "$(cd "$DEST" 2>/dev/null && pwd)" ] && { echo "참조 저장소 자신에는 적용할 수 없습니다."; exit 1; }

mkdir -p "$DEST"
STAMP=$(date +%Y%m%d_%H%M%S)
BACKUP="$HOME/amr_ws_backup_$STAMP"
if [ -d "$DEST/src" ] || [ -d "$DEST/tools" ]; then
  mkdir -p "$BACKUP"
  [ -d "$DEST/src" ] && mv "$DEST/src" "$BACKUP/"
  [ -d "$DEST/tools" ] && mv "$DEST/tools" "$BACKUP/"
  echo "기존 코드를 $BACKUP 으로 옮겼습니다."
fi
git -C "$REF" archive "$TAG" src tools setup | tar -x -C "$DEST"
rm -rf "$DEST/build" "$DEST/install" "$DEST/log"
echo "$TAG 시점 코드를 $DEST 에 풀었습니다. 다음을 실행합니다:"
echo "  cd $DEST && colcon build --symlink-install && source install/setup.bash"
