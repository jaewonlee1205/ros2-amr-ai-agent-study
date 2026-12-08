"""Nav2 Simple Commander 보조 함수."""


def wait_for_nav2(nav):
    """Nav2 가 활성화될 때까지 기다린다.

    BasicNavigator.waitUntilNav2Active() 는 amcl_pose 를 아직 받지 못했으면 초기 위치를
    지도 원점 (0, 0, 0) 으로 보낸다. 로봇이 다른 곳에 있을 때 새 프로그램을 실행하면
    AMCL 위치가 원점으로 바뀌어 위치 추정이 틀어진다. 초기 위치는 nav2_params.yaml 의
    amcl set_initial_pose 로 한 번만 정하고, 여기서는 노드 활성화만 기다린다.
    """
    nav.initial_pose_received = True
    nav.waitUntilNav2Active()
