#!/usr/bin/env bash
# Gazebo Fuel 서버(fuel.gazebosim.org)에 접속할 수 없는 네트워크에서 TurtleBot3 월드를 열기 위한 오프라인 캐시.
# turtlebot3_world 는 바닥(Ground Plane)과 조명(Sun) 모델을 Fuel 에서 내려받는다.
# 접속이 막혀 있으면 "Unable to find uri[https://fuel.gazebosim.org/...]" 오류와 함께 월드가 열리지 않는다.
# 이 스크립트는 같은 이름의 모델을 로컬 캐시에 만들어 접속 없이 열리게 한다. 인터넷이 되면 실행하지 않아도 된다.
set -euo pipefail
BASE=~/.gz/fuel/fuel.gazebosim.org/openrobotics/models

make_model() {   # $1=캐시 폴더 이름(소문자)  $2=모델 이름  $3=model.sdf 내용
  local dir="$BASE/$1/1"
  if [ -f "$dir/model.sdf" ]; then echo "이미 있음: $dir"; return; fi
  mkdir -p "$dir"
  cat > "$dir/model.config" <<CFG
<?xml version="1.0"?><model><name>$2</name><version>1.0</version><sdf version="1.6">model.sdf</sdf></model>
CFG
  echo "$3" > "$dir/model.sdf"
  echo "생성: $dir"
}

make_model "ground plane" "Ground Plane" '<?xml version="1.0"?>
<sdf version="1.6"><model name="ground_plane"><static>true</static><link name="link">
<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
<material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual></link></model></sdf>'

make_model "sun" "Sun" '<?xml version="1.0"?>
<sdf version="1.6"><light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
<diffuse>0.8 0.8 0.8 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction></light></sdf>'
echo "완료"
