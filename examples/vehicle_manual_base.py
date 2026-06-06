"""
VehicleManualStrategyを使用して、マニュアル操作で走行するシンプルな例。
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
from ext_agent.strategies import VehicleManualStrategy

if __name__ == '__main__':
    client = None
    route_manager = None
    sensor_managers = []
    display_manager = None
    simulator = None

    try:
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(20)

        server_clock = pygame.time.Clock()
        display_manager = DisplayManager(grid_size=[2, 3], window_size=[1280, 720])

        print('setting up route manager...')
        strategy = VehicleManualStrategy(
            server_clock=server_clock)
        route_manager = RouteManager(strategy)
        # Strategy初期化はSequentialSimulator._init_settings()で行われるため、
        # センサースポーンの前にworld初期化が必要
        world = client.get_world()
        route_manager.init(world)

        print('spawning sensors...')
        sensor_managers = [
            SensorManager(world, display_manager, 'RGBCamera',
                          carla.Transform(carla.Location(x=0, z=2.4), carla.Rotation(yaw=+00)),
                          route_manager.get_ego_actor(), display_pos=[0, 1],
                          name='FrontCamera'),
            SensorManager(world, display_manager, 'LiDAR',
                          carla.Transform(carla.Location(x=0, z=2.4)),
                          route_manager.get_ego_actor(), display_pos=[1, 0],
                          sensor_options={'channels': '64', 'range': '100', 'points_per_second': '250000', 'rotation_frequency': '20'},
                          name='TopLiDAR'),
            SensorManager(world, display_manager, 'RGBCamera',
                          carla.Transform(carla.Location(x=0, z=2.4), carla.Rotation(yaw=+180)),
                          route_manager.get_ego_actor(), display_pos=[1, 1],
                          name='RearCamera'),
            SensorManager(world, display_manager, 'RGBCamera',
                          carla.Transform(carla.Location(x=0, z=20), carla.Rotation(pitch=-90)),
                          route_manager.get_ego_actor(), display_pos=[1, 2],
                          name='BEVCamera'),
        ]

        weather_parameters = carla.WeatherParameters(
            cloudiness=70.0,
            precipitation=30.0,
            sun_altitude_angle=45.0
        )

        print('initializing simulator...')
        simulator = SequentialSimulator(client, server_clock, display_manager,
                                        route_manager, sensor_managers,
                                        fps=20.0, enable_traffic_manager=False,
                                        weather_parameters=weather_parameters)
        print('running simulator...')
        simulator.run()

    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')
    except Exception as e:
        print(f'Error occurred: {e}')
    finally:
        SequentialSimulator.cleanup_emergency(sensor_managers, display_manager, route_manager)
