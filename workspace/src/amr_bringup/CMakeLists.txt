cmake_minimum_required(VERSION 3.8)
project(amr_bringup)

find_package(ament_cmake REQUIRED)

# 코드가 없는 실행 구성 패키지: 폴더를 share/amr_bringup 아래로 설치한다
install(DIRECTORY launch rviz models worlds config DESTINATION share/${PROJECT_NAME})

ament_package()
