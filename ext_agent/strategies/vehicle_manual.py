import carla
import random
import pygame
from pygame.locals import K_q

from ext_agent.route import RouteStrategy


class VehicleManualStrategy(RouteStrategy):
    """キーボード操作による手動運転モード"""

    def __init__(self, server_clock: pygame.time.Clock,
                 vehicle_filter: str = None,
                 init_loc: carla.Location = None,
                 init_rot: carla.Rotation = None):
        super().__init__()
        self.server_clock = server_clock
        self.vehicle_filter = vehicle_filter if vehicle_filter else 'vehicle.*'
        self.init_loc = init_loc
        self.init_rot = init_rot

        self._vehicle_control = carla.VehicleControl()
        self._steer_cache = 0.0

    def init(self, world: carla.World):
        if (self.init_loc is None) != (self.init_rot is None):
            raise ValueError("Both init_loc and init_rot must be provided together.")
        bp = random.choice(world.get_blueprint_library().filter(self.vehicle_filter))
        if self.init_loc is not None and self.init_rot is not None:
            self.ego_actor = world.spawn_actor(bp, carla.Transform(self.init_loc, self.init_rot))
        else:
            self.ego_actor = world.spawn_actor(bp, random.choice(world.get_map().get_spawn_points()))
        # 手動モードではautopilotは不要（set_autopilot(False)はTM接続を試みるため省略）

    def move_one_step(self, dt: float) -> bool:
        self._parse_vehicle_keys()
        return False

    def handle_event(self, event: pygame.event.Event):
        if event.type != pygame.KEYDOWN:
            return
        if event.key == K_q:
            # リバースギアをトグル
            self._vehicle_control.reverse = not self._vehicle_control.reverse
            self._vehicle_control.gear = -1 if self._vehicle_control.reverse else 1

    def cleanup(self):
        if self.ego_actor is not None:
            try:
                self.ego_actor.destroy()
                print(f"Destroyed ego vehicle {self.ego_actor.id}")
            except Exception as e:
                print(f"Error destroying ego vehicle: {e}")

    def _parse_vehicle_keys(self):
        """Handle manual control for CARLA ego vehicle."""
        from pygame.locals import K_UP, K_DOWN, K_LEFT, K_RIGHT, K_SPACE, K_w, K_s, K_a, K_d
        keys = pygame.key.get_pressed()
        if keys[K_UP] or keys[K_w]:
            self._vehicle_control.throttle = min(self._vehicle_control.throttle + 0.1, 1.00)
        else:
            self._vehicle_control.throttle = 0.0
        if keys[K_DOWN] or keys[K_s]:
            self._vehicle_control.brake = min(self._vehicle_control.brake + 0.2, 1)
        else:
            self._vehicle_control.brake = 0
        steer_increment = 5e-4 * self.server_clock.get_time()
        if keys[K_LEFT] or keys[K_a]:
            if self._steer_cache > 0:
                self._steer_cache = 0
            else:
                self._steer_cache -= steer_increment
        elif keys[K_RIGHT] or keys[K_d]:
            if self._steer_cache < 0:
                self._steer_cache = 0
            else:
                self._steer_cache += steer_increment
        else:
            self._steer_cache = 0.0
        self._steer_cache = min(0.7, max(-0.7, self._steer_cache))
        self._vehicle_control.steer = round(self._steer_cache, 1)
        self._vehicle_control.hand_brake = keys[K_SPACE]
        self.ego_actor.apply_control(self._vehicle_control)
