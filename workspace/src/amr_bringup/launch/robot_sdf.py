"""TurtleBot3 Waffle 모델(SDF)을 실습용으로 바꿔 임시 파일로 만든다. warehouse_sim.launch.py 가 쓴다.

- namespace : 로봇 여러 대를 띄울 때 Gazebo 토픽 이름 앞에 붙인다 (robot1/scan ...). '' 이면 그대로.
- camera    : 'rgb'  = 컬러 카메라 640x360, 10 Hz (원본 1920x1080, 30 Hz 보다 가볍다)
              'rgbd' = 컬러 + 깊이 카메라 320x240 (Vision SLAM)
              'none' = 카메라 없음 (가장 가볍다. 주행·SLAM 실습용)
- 모든 로봇에 실제 위치(Ground Truth) 발행 플러그인을 붙인다 (토픽 ground_truth).
"""
import os
import re
import tempfile

RGBD_SENSOR = '''<sensor name="rgbd_camera" type="rgbd_camera">
        <always_on>true</always_on>
        <visualize>false</visualize>
        <update_rate>5</update_rate>
        <topic>camera</topic>
        <gz_frame_id>camera_rgb_optical_frame</gz_frame_id>
        <camera>
          <horizontal_fov>1.02974</horizontal_fov>
          <image><width>320</width><height>240</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>8.0</far></clip>
          <depth_camera><clip><near>0.1</near><far>6.0</far></clip></depth_camera>
        </camera>
      </sensor>'''


GT_PLUGIN = '''    <!-- [AMR] 실제 위치(Ground Truth): 월드 좌표의 로봇 위치를 odometry 로 발행 -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency>
      <odom_topic>{topic}</odom_topic>
      <dimensions>2</dimensions>
    </plugin>
  </model>'''


def make_robot_sdf(base_sdf, namespace='', camera='rgb'):
    with open(base_sdf) as f:
        s = f.read()
    gt_topic = (namespace + '/' if namespace else '') + 'ground_truth'
    i = s.rfind('</model>')
    s = s[:i] + GT_PLUGIN.format(topic=gt_topic) + s[i + len('</model>'):]
    cam_re = re.compile(r'<sensor name="camera" type="camera">.*?</sensor>', re.S)
    if camera == 'none':
        s = cam_re.sub('', s)
    elif camera == 'rgbd':
        s = cam_re.sub(RGBD_SENSOR, s)
    else:
        s = s.replace('<width>1920</width>', '<width>640</width>').replace('<height>1080</height>',
                                                                          '<height>360</height>')
        s = cam_re.sub(lambda m: m.group(0).replace('<update_rate>30</update_rate>',
                                                    '<update_rate>10</update_rate>'), s)
    if namespace:
        p = namespace + '/'
        for t in ('imu', 'scan', 'camera/image_raw', 'cmd_vel', 'joint_states', 'camera'):
            s = s.replace(f'<topic>{t}</topic>', f'<topic>{p}{t}</topic>')
        s = s.replace('<camera_info_topic>camera/camera_info</camera_info_topic>',
                      f'<camera_info_topic>{p}camera/camera_info</camera_info_topic>')
        s = s.replace('<odom_topic>odom</odom_topic>', f'<odom_topic>{p}odom</odom_topic>')
        s = s.replace('<tf_topic>/tf</tf_topic>', f'<tf_topic>/{p}tf</tf_topic>')
    fd, path = tempfile.mkstemp(prefix=f'amr_{namespace or "robot"}_', suffix='.sdf')
    with os.fdopen(fd, 'w') as f:
        f.write(s)
    return path


def bridge_entries(namespace='', camera='rgb'):
    """parameter_bridge 설정. ROS 쪽은 상대 이름(노드 namespace 아래), Gazebo 쪽은 접두어를 붙인다."""
    p = namespace + '/' if namespace else ''

    def e(ros, gz, rtype, gtype, direction='GZ_TO_ROS'):
        return {'ros_topic_name': ros, 'gz_topic_name': p + gz, 'ros_type_name': rtype,
                'gz_type_name': gtype, 'direction': direction}
    ents = [
        e('joint_states', 'joint_states', 'sensor_msgs/msg/JointState', 'gz.msgs.Model'),
        e('odom', 'odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        e('tf', 'tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V'),
        e('cmd_vel', 'cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'),
        e('imu', 'imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
        e('scan', 'scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan'),
        e('ground_truth', 'ground_truth', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
    ]
    if camera == 'rgb':
        ents += [e('camera/image_raw', 'camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                 e('camera/camera_info', 'camera/camera_info', 'sensor_msgs/msg/CameraInfo',
                   'gz.msgs.CameraInfo')]
    elif camera == 'rgbd':
        ents += [e('camera/image_raw', 'camera/image', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                 e('camera/depth/image_raw', 'camera/depth_image', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                 e('camera/camera_info', 'camera/camera_info', 'sensor_msgs/msg/CameraInfo',
                   'gz.msgs.CameraInfo')]
    return ents
