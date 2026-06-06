import carla

from typing import List, Optional
from queue import Empty

import pygame
from pygame.locals import K_ESCAPE

from ext_agent.display import DisplayManager, VehicleHUD
from ext_agent.sensor import SensorManager, SensorLogger
from ext_agent.route import RouteManager
from ext_agent.strategies.vehicle_manual import VehicleManualStrategy
from ext_agent.strategies.vehicle_autopilot_tm import VehicleAutopilotTMStrategy


class SequentialSimulator:
    """
    A simulator which performs one test run using the specified parameters and connecting to the carla client passed.
    """
    def __init__(self, client: carla.Client, server_clock: pygame.time.Clock,
                 display_manager: DisplayManager,
                 route_manager: RouteManager,
                 sensor_managers: List[SensorManager],
                 sensor_logger: Optional[SensorLogger] = None,
                 fps: float = 20.0,
                 synchronous_mode: bool = True,
                 enable_traffic_manager: bool = False,
                 weather_parameters: carla.WeatherParameters = None,
                 tm_port: int = 8100):
        """
        Initialize the simulator with the specified parameters.

        Args:
            client (carla.Client): The CARLA client to connect to.
            server_clock (pygame.time.Clock): The server clock for the simulation.
            display_manager (DisplayManager): The display manager for rendering.
            route_manager (RouteManager): The route manager for the ego vehicle.
            sensor_managers (List[SensorManager]): The sensor managers for the ego vehicle.
            sensor_logger (SensorLogger, optional): Logger for saving sensor data. Defaults to None.
            fps (float, optional): The target frames per second. Defaults to 20.0.
            synchronous_mode (bool, optional): Whether to run in synchronous mode. Defaults to True.
            enable_traffic_manager (bool, optional): Whether to enable the traffic manager. Defaults to False.
            weather_parameters (carla.WeatherParameters, optional): Weather parameters to set in the simulation. Defaults to None.
            tm_port (int, optional): The traffic manager port. Defaults to 8100.
        """
        self.client = client
        self.server_clock = server_clock
        self.display_manager = display_manager
        self.route_manager = route_manager
        self.sensor_managers = sensor_managers
        self.sensor_logger = sensor_logger
        self.fps = fps
        self.enable_traffic_manager = enable_traffic_manager
        self.synchronous_mode = synchronous_mode
        self.weather_parameters = weather_parameters
        self.tm_port = tm_port
        self.ticks_simulation = 0
        self.vehicle_hud = None

    def _init_settings(self):
        """Initialize simulation settings."""
        self.world = self.client.get_world()
        self.original_settings = self.world.get_settings()

        if self.enable_traffic_manager:
            self.traffic_manager = self.client.get_trafficmanager(self.tm_port)
            self.traffic_manager.set_synchronous_mode(True)

        settings = self.world.get_settings()
        settings.synchronous_mode = self.synchronous_mode
        settings.fixed_delta_seconds = 0.05
        self.world.apply_settings(settings)

        # 天候パラメータの適用（apply_settings後、アクター生成前）
        if self.weather_parameters is not None:
            self.original_weather = self.world.get_weather()
            self.world.set_weather(self.weather_parameters)
        else:  # デフォルトの天候を設定（ClearNoon）
            self.world.set_weather(carla.WeatherParameters.ClearNoon)

        # Strategy初期化（アクター生成）
        self.route_manager.init(self.world)
        self.ego_actor = self.route_manager.get_ego_actor()

        # 車両モード時にHUDを作成
        if isinstance(self.route_manager.strategy, (VehicleManualStrategy, VehicleAutopilotTMStrategy)):
            self.vehicle_hud = VehicleHUD(
                self.world, self.ego_actor, self.server_clock)

    def _start_all_sensors(self):
        """Start listening to all sensors"""
        print("Starting all sensors...")
        for sensor_manager in self.sensor_managers:
            sensor_manager.start_listening()

    def _stop_all_sensors(self):
        """Stop listening to all sensors"""
        print("Stopping all sensors...")
        for sensor_manager in self.sensor_managers:
            sensor_manager.stop_listening()

    def tick(self):
        """Advance the simulation by one tick."""
        if self.ticks_simulation == 0:
            self._start_all_sensors()
        # Carla Tick
        self.world.tick()

        # Synchronous queue process for sensor logger
        if self.sensor_logger:
            wait_timeout = self.sensor_logger.timeout if self.sensor_logger.timeout is not None else self.sensor_logger.max_timeout
            for i in range(len(self.sensor_logger.sensor_dict)):
                try:
                    s_frame = self.sensor_logger.sensor_queue.get(True, wait_timeout)
                except Empty:
                    print(f"    Sensor {i+1}/{len(self.sensor_logger.sensor_dict)} timed out after {wait_timeout}s")

        # PyGame Tick
        dt = self.server_clock.tick_busy_loop(self.fps) / 1000.0

        # Handle pygame events (イベント処理を移動操作より先に行う)
        call_exit = False
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                call_exit = True
            elif event.type == pygame.KEYDOWN:
                if event.key == K_ESCAPE:
                    call_exit = True
                    break
            self.route_manager.handle_event(event)

        # Move ego vehicle
        finished = self.route_manager.move_one_step(dt)
        if finished:
            return True

        # Render received data
        self.display_manager.render()
        # HUDオーバーレイ描画
        if self.vehicle_hud is not None:
            self.vehicle_hud.tick()
            self.vehicle_hud.render(self.display_manager.display)
        # Flipは全描画完了後
        self.display_manager.flip()

        self.ticks_simulation += 1
        if self.ticks_simulation % 20 == 0:
            print(f"Simulation tick: {self.ticks_simulation}", end='\r')

        return call_exit

    def run(self):
        """Simulation main loop."""
        try:
            print("Initializing simulation settings...")
            self._init_settings()
            self._setup_logger()
            print("Simulation started. Press ESC to exit.")
            while True:
                call_exit = self.tick()
                if call_exit:
                    break
        finally:
            self._cleanup()

    def _setup_logger(self):
        """Add sensor loggers if provided"""
        if self.sensor_logger:
            print("Setting up sensor logger...")
            if self.sensor_logger.target_sensor_names is None:
                for sensor_manager in self.sensor_managers:
                    self.sensor_logger.add_sensor(sensor_manager)
            else:
                for sensor_name in self.sensor_logger.target_sensor_names:
                    logged_sensor = [sm for sm in self.sensor_managers if sm.name == sensor_name]
                    if len(logged_sensor) == 0:
                        raise ValueError(f"Sensor name '{sensor_name}' not found in sensor managers.")
                    self.sensor_logger.add_sensor(logged_sensor[0])

    def _cleanup(self):
        """Clean up all resources properly."""
        print("Cleaning up simulation resources...")
        self._stop_all_sensors()

        if self.vehicle_hud is not None:
            self.vehicle_hud.destroy()
            self.vehicle_hud = None

        if hasattr(self, 'display_manager') and self.display_manager:
            self.display_manager.destroy()

        if hasattr(self, 'route_manager') and self.route_manager:
            self.route_manager.cleanup()

        if hasattr(self, 'original_weather') and self.original_weather is not None:
            try:
                self.world.set_weather(self.original_weather)
            except Exception as e:
                print(f"Error restoring weather: {e}")

        if hasattr(self, 'world') and hasattr(self, 'original_settings'):
            print("Restoring original world settings...")
            try:
                self.world.apply_settings(self.original_settings)
            except Exception as e:
                print(f"Error restoring settings: {e}")

        print("Cleanup completed.")

    @staticmethod
    def cleanup_emergency(sensor_managers=None, display_manager=None, route_manager=None):
        """Emergency cleanup function for external use."""
        print("Performing emergency cleanup...")
        if sensor_managers:
            for sensor_manager in sensor_managers:
                try:
                    sensor_manager.destroy()
                except Exception as e:
                    print(f"Error destroying sensor: {e}")
        if display_manager:
            try:
                display_manager.destroy()
            except Exception as e:
                print(f"Error destroying display: {e}")
        if route_manager:
            try:
                route_manager.cleanup()
            except Exception as e:
                print(f"Error in route manager cleanup: {e}")
        try:
            pygame.quit()
        except Exception as e:
            print(f"Error quitting pygame: {e}")
        print("Emergency cleanup completed.")
