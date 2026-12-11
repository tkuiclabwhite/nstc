"""兩腕 RealSense D435i：各開一個 realsense2_camera 節點＋網頁看深度用的 depth_view。

    ros2 launch wrist_cameras wrist_cameras.launch.py               # 兩顆都開
    ros2 launch wrist_cameras wrist_cameras.launch.py cams:=right   # 只開右手
    ros2 launch wrist_cameras wrist_cameras.launch.py align:=false  # 不對齊（預設對齊，每顆 CPU ~57% → ~9%）
    ros2 launch wrist_cameras wrist_cameras.launch.py color_profile:=1280,720,30   # 臨時換彩色解析度（深度 depth_profile:=）

nstc.launch.py 會 include 這支（wrist_cams:=both|left|right|none）。設定在 config/wrist_cameras.yaml
（哪顆序號是哪隻手、解析度、串流），config_file:=<路徑> 可以換一份、不用重新 build。

主題（右手；左手把 right 換成 left）：
    /right_wrist_cam/color/image_raw            彩色
    /right_wrist_cam/depth/image_rect_raw       深度（16UC1，mm）
    /right_wrist_cam/depth/colorized            深度上色（給網頁，有人看才算）
    /right_wrist_cam/aligned_depth_to_color/image_raw   對齊到彩色的深度（預設有，align:=false 時沒有）

不 include 官方 rs_launch.py：它的參數全部都要經 LaunchConfiguration，兩顆會互相蓋；這裡直接開節點、參數照它的名字。
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIDES = ('right', 'left')


def _setup(context):
    cams = LaunchConfiguration('cams').perform(context).strip().lower()
    if cams in ('none', 'false', ''):
        return []
    sides = SIDES if cams in ('both', 'true') else tuple(s for s in SIDES if s == cams)
    if not sides:
        raise RuntimeError(f"cams 只能是 both／right／left／none，收到 '{cams}'")

    path = LaunchConfiguration('config_file').perform(context)
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    rs = dict(cfg.get('realsense') or {})
    align = LaunchConfiguration('align').perform(context).strip().lower()
    if align:
        rs['align_depth.enable'] = align in ('true', '1', 'yes')
    for arg, key in (('color_profile', 'rgb_camera.color_profile'), ('depth_profile', 'depth_module.depth_profile')):
        val = LaunchConfiguration(arg).perform(context).strip()
        if val:
            rs[key] = val
    view = cfg.get('depth_view') or {}
    gap = float(cfg.get('start_gap_s', 0.0))

    actions = []
    for i, side in enumerate(sides):
        cam = cfg['cameras'][side]
        name = cam['name']
        serial = str(cam['serial_no'])
        params = dict(rs, camera_name=name, serial_no=serial if serial.startswith('_') else '_' + serial)
        group = [
            Node(package='realsense2_camera', executable='realsense2_camera_node',
                 namespace='', name=name, parameters=[params], output='screen', emulate_tty=True),
            Node(package='wrist_cameras', executable='depth_view', namespace=name, name='depth_view',
                 parameters=[{'depth_topic': 'depth/image_rect_raw', 'out_topic': 'depth/colorized',
                              'width': int(view.get('width', 640)), 'max_hz': float(view.get('max_hz', 10.0)),
                              'min_m': float(view.get('min_m', 0.1)), 'max_m': float(view.get('max_m', 2.0))}],
                 output='screen'),
        ]
        actions += [TimerAction(period=i * gap, actions=group)] if i and gap > 0 else group
    return actions


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('wrist_cameras'), 'config', 'wrist_cameras.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('cams', default_value='both', description="開哪幾顆：both／right／left／none"),
        DeclareLaunchArgument('config_file', default_value=default_cfg, description='設定檔路徑'),
        DeclareLaunchArgument('align', default_value='',
                              description="深度對齊彩色：true／false；空的 = 照設定檔 align_depth.enable"),
        DeclareLaunchArgument('color_profile', default_value='',
                              description="彩色 寬,高,fps（例如 1280,720,30）；空的 = 照設定檔"),
        DeclareLaunchArgument('depth_profile', default_value='',
                              description="深度 寬,高,fps（例如 848,480,30）；空的 = 照設定檔"),
        OpaqueFunction(function=_setup),
    ])
