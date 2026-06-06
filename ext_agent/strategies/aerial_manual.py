import carla
import math
import pygame
from pygame.locals import K_UP, K_DOWN, K_LEFT, K_RIGHT, K_q, K_e

from ext_agent.route import RouteStrategy


class AerialManualStrategy(RouteStrategy):
    """キーボード操作による空中移動モード"""

    XY_MOVE_SPEED = 10.0  # m/s
    Z_MOVE_SPEED = 10.0   # m/s（高度変更速度のデフォルト）

    def __init__(self, init_loc: carla.Location, init_rot: carla.Rotation,
                 z_speed: float = None):
        super().__init__()
        self.current_loc = init_loc
        self.current_rot = init_rot
        if z_speed is not None:
            self.Z_MOVE_SPEED = z_speed

    def init(self, world: carla.World):
        self.ego_actor = world.get_spectator()
        self.ego_actor.set_transform(carla.Transform(self.current_loc, self.current_rot))

    def move_one_step(self, dt: float) -> bool:
        keys = pygame.key.get_pressed()
        dx = dy = dz = 0.0

        if keys[K_UP]:
            dx -= self.XY_MOVE_SPEED * dt * math.cos(math.radians(self.current_rot.yaw))
            dy -= self.XY_MOVE_SPEED * dt * math.sin(math.radians(self.current_rot.yaw))
        if keys[K_DOWN]:
            dx += self.XY_MOVE_SPEED * dt * math.cos(math.radians(self.current_rot.yaw))
            dy += self.XY_MOVE_SPEED * dt * math.sin(math.radians(self.current_rot.yaw))
        if keys[K_LEFT]:
            dx += self.XY_MOVE_SPEED * dt * math.cos(math.radians(self.current_rot.yaw + 90))
            dy += self.XY_MOVE_SPEED * dt * math.sin(math.radians(self.current_rot.yaw + 90))
        if keys[K_RIGHT]:
            dx += self.XY_MOVE_SPEED * dt * math.cos(math.radians(self.current_rot.yaw - 90))
            dy += self.XY_MOVE_SPEED * dt * math.sin(math.radians(self.current_rot.yaw - 90))
        if keys[K_q]:
            dz += self.Z_MOVE_SPEED * dt
        if keys[K_e]:
            dz -= self.Z_MOVE_SPEED * dt

        new_loc = carla.Location(
            x=self.current_loc.x + dx,
            y=self.current_loc.y + dy,
            z=self.current_loc.z + dz)
        if new_loc != self.current_loc:
            self.current_loc = new_loc
            self.ego_actor.set_transform(carla.Transform(self.current_loc, self.current_rot))
        return False

    def cleanup(self):
        # spectatorはworld所有のため破棄しない
        pass
