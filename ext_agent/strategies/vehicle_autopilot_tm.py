import carla
import random

from ext_agent.route import RouteStrategy


class VehicleAutopilotTMStrategy(RouteStrategy):
    """CARLAのTraffic Managerによるオートパイロット自動運転モード"""

    def __init__(self, vehicle_filter: str = None,
                 tm_port: int = None,
                 init_loc: carla.Location = None,
                 init_rot: carla.Rotation = None):
        super().__init__()
        self.vehicle_filter = vehicle_filter if vehicle_filter else 'vehicle.*'
        self.tm_port = tm_port
        self.init_loc = init_loc
        self.init_rot = init_rot

    def init(self, world: carla.World):
        if (self.init_loc is None) != (self.init_rot is None):
            raise ValueError("Both init_loc and init_rot must be provided together.")
        bp = random.choice(world.get_blueprint_library().filter(self.vehicle_filter))
        if self.init_loc is not None and self.init_rot is not None:
            self.ego_actor = world.spawn_actor(bp, carla.Transform(self.init_loc, self.init_rot))
        else:
            self.ego_actor = world.spawn_actor(bp, random.choice(world.get_map().get_spawn_points()))
        self.ego_actor.set_autopilot(True, self.tm_port)

    def move_one_step(self, dt: float) -> bool:
        return False

    def cleanup(self):
        if self.ego_actor is not None:
            try:
                self.ego_actor.destroy()
                print(f"Destroyed ego vehicle {self.ego_actor.id}")
            except Exception as e:
                print(f"Error destroying ego vehicle: {e}")
