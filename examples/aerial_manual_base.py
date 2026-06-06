"""
AerialManualStrategyを使用して、上空からの手動操作で移動するシンプルな例。
RGBCameraとSemanticSegmentationCameraを下方に向けて装着し、ディスプレイ表示のみ行う。
"""
import os
import sys

import pygame

import carla

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from ext_agent.simulator import SequentialSimulator
from ext_agent.display import DisplayManager
from ext_agent.sensor import SensorManager
from ext_agent.route import RouteManager
from ext_agent.strategies import AerialManualStrategy

###### CARLA用パラメータ ######
CAMERA_FOV = 15  # カメラ視野角（度）
CAMERA_PITCH = 0.715  # カメラpitch角補正（度）→ 0度だとまっすぐ下を向かないため調整
CAMERA_YAW = -0.715  # カメラyaw角補正（度）→ 0度だとまっすぐ下を向かないため調整
DEFAULT_ALTITUDE = 200.0  # デフォルト高度（m）
Z_MOVE_SPEED = 50.0  # 高度変更速度（m/s）
FPS = 20.0

if __name__ == '__main__':
    client = None
    route_manager = None
    sensor_managers = []
    display_manager = None

    try:
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(20)

        server_clock = pygame.time.Clock()
        display_manager = DisplayManager(grid_size=[1, 2], window_size=[1280, 480])

        print('setting up route manager...')
        strategy = AerialManualStrategy(
            init_loc=carla.Location(x=0, y=0, z=DEFAULT_ALTITUDE),
            init_rot=carla.Rotation(pitch=-90, yaw=90, roll=180),
            z_speed=Z_MOVE_SPEED)
        route_manager = RouteManager(strategy)
        world = client.get_world()
        route_manager.init(world)

        print('spawning sensors...')
        sensor_managers = [
            SensorManager(world, display_manager, 'RGBCamera',
                          carla.Transform(carla.Location(x=0, y=0, z=0),
                                          carla.Rotation(pitch=CAMERA_PITCH, yaw=CAMERA_YAW, roll=0)),
                          route_manager.get_ego_actor(), display_pos=[0, 0],
                          sensor_options={'fov': str(CAMERA_FOV)},
                          name='AerialRGB'),
            SensorManager(world, display_manager, 'SemanticSegmentationCamera',
                          carla.Transform(carla.Location(x=0, y=0, z=0),
                                          carla.Rotation(pitch=CAMERA_PITCH, yaw=CAMERA_YAW, roll=0)),
                          route_manager.get_ego_actor(), display_pos=[0, 1],
                          sensor_options={'fov': str(CAMERA_FOV)},
                          name='AerialSemanticSeg'),
        ]

        print('initializing simulator...')
        simulator = SequentialSimulator(client, server_clock, display_manager,
                                        route_manager, sensor_managers,
                                        fps=FPS, enable_traffic_manager=False)
        print('running simulator...')
        simulator.run()

    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')
    except Exception as e:
        print(f'Error occurred: {e}')
    finally:
        SequentialSimulator.cleanup_emergency(sensor_managers, display_manager, route_manager)
