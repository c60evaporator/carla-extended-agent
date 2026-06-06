import carla
from typing import List, Optional, Tuple, Union

import numpy as np

from ext_agent.route import RouteStrategy


class AerialGridStrategy(RouteStrategy):
    """マップ全域を自動グリッドスキャンする空撮モード"""

    def __init__(self, init_loc: carla.Location, init_rot: carla.Rotation,
                 grid_spacing: Union[List[float], Tuple[float, float], float],
                 auto_boundary: str = 'road_bbs',
                 grid_boundary: Optional[Tuple[float, float, float, float]] = None):
        super().__init__()
        self.current_loc = init_loc
        self.current_rot = init_rot
        self.auto_boundary = auto_boundary
        self.grid_boundary = grid_boundary

        if isinstance(grid_spacing, (list, tuple)):
            if len(grid_spacing) != 2:
                raise ValueError("If `grid_spacing` is a list or tuple, it must have exactly two elements.")
            self.grid_spacing = list(grid_spacing)
        else:
            self.grid_spacing = [grid_spacing, grid_spacing]

        self.map_edges = None
        self.grid_points = None
        self.grid_index = 1

    def init(self, world: carla.World):
        self.ego_actor = world.get_spectator()
        self.ego_actor.set_transform(carla.Transform(self.current_loc, self.current_rot))

        min_x, max_x, min_y, max_y = self._get_map_boundaries(world)
        self.map_edges = {'xmin': min_x, 'xmax': max_x, 'ymin': min_y, 'ymax': max_y}
        self.grid_points = self._get_grid_points()

    def move_one_step(self, dt: float) -> bool:
        if self.grid_index >= len(self.grid_points):
            print("Reached last position, ending scan")
            return True
        point = self.grid_points[self.grid_index]
        new_loc = carla.Location(x=point['x'], y=point['y'], z=self.current_loc.z)
        self.ego_actor.set_transform(carla.Transform(new_loc, self.current_rot))
        print(f"Camera center: idx={self.grid_index}/{len(self.grid_points)}, x={new_loc.x:.2f}, y={new_loc.y:.2f}, x_idx={point['x_idx']}, y_idx={point['y_idx']}")
        self.grid_index += 1
        return False

    def cleanup(self):
        # spectatorはworld所有のため破棄しない
        pass

    def _get_map_boundaries(self, world: carla.World):
        """マップ境界を取得する。"""
        if self.grid_boundary is not None:
            return self.grid_boundary

        if self.auto_boundary == 'road_bbs':
            bbs = (world.get_level_bbs(carla.CityObjectLabel.Roads)
                   + world.get_level_bbs(carla.CityObjectLabel.Sidewalks)
                   + world.get_level_bbs(carla.CityObjectLabel.Terrain))
            if len(bbs) == 0:
                print("Warning: No road/sidewalk/terrain bounding boxes found. Falling back to 'map_edges'.")
                bbs = world.get_level_bbs()
        elif self.auto_boundary == 'waypoints':
            waypoints = world.get_map().generate_waypoints(5.0)
            if len(waypoints) == 0:
                raise RuntimeError("No waypoints found.")
            xs = [wp.transform.location.x for wp in waypoints]
            ys = [wp.transform.location.y for wp in waypoints]
            result = (min(xs), max(xs), min(ys), max(ys))
            print(f"Calculated map boundaries (mode={self.auto_boundary}): min_x={result[0]:.1f}, max_x={result[1]:.1f}, min_y={result[2]:.1f}, max_y={result[3]:.1f}")
            return result
        elif self.auto_boundary == 'map_edges':
            bbs = world.get_level_bbs()
        else:
            raise ValueError(f"Unknown auto_boundary mode: '{self.auto_boundary}'.")

        min_x = min(bb.location.x - bb.extent.x for bb in bbs)
        max_x = max(bb.location.x + bb.extent.x for bb in bbs)
        min_y = min(bb.location.y - bb.extent.y for bb in bbs)
        max_y = max(bb.location.y + bb.extent.y for bb in bbs)
        print(f"Calculated map boundaries (mode={self.auto_boundary}): min_x={min_x:.1f}, max_x={max_x:.1f}, min_y={min_y:.1f}, max_y={max_y:.1f}")
        return min_x, max_x, min_y, max_y

    def _get_grid_points(self):
        """グリッドポイントを生成する。"""
        if self.grid_boundary is not None:
            min_x, max_x, min_y, max_y = self.grid_boundary
        else:
            min_x, max_x = self.map_edges['xmin'], self.map_edges['xmax']
            min_y, max_y = self.map_edges['ymin'], self.map_edges['ymax']

        spacing_x, spacing_y = self.grid_spacing
        start_x = min_x + spacing_x / 2
        start_y = min_y + spacing_y / 2
        end_x = max_x - spacing_x / 2
        end_y = max_y - spacing_y / 2
        x_points = np.arange(start_x, end_x + spacing_x, spacing_x).tolist()
        y_points = np.arange(start_y, end_y + spacing_y, spacing_y).tolist()

        meshgrid = np.meshgrid(x_points, y_points)
        x_grid = meshgrid[0].flatten().tolist()
        y_grid = meshgrid[1].flatten().tolist()

        num_x = len(x_points)
        num_y = len(y_points)
        x_indices = np.tile(np.arange(num_x), num_y)
        y_indices = np.repeat(np.arange(num_y), num_x)
        print(f"Generated grid points for aerial grid scan. Total points: {len(x_grid)}, X: {num_x}, Y: {num_y}")

        # 最初のポイントに移動
        self.current_loc = carla.Location(x=x_grid[0], y=y_grid[0], z=self.current_loc.z)
        self.ego_actor.set_transform(carla.Transform(self.current_loc, self.current_rot))

        return [
            {
                'index': i, 'x': x, 'y': y,
                'xmin': x - spacing_x / 2, 'xmax': x + spacing_x / 2,
                'ymin': y - spacing_y / 2, 'ymax': y + spacing_y / 2,
                'x_idx': int(x_idx), 'y_idx': int(y_idx)
            }
            for i, (x, y, x_idx, y_idx) in enumerate(zip(x_grid, y_grid, x_indices, y_indices))
        ]
