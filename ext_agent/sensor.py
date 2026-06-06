import carla

from typing import List, Optional
import os
import time
from queue import Queue

import numpy as np
from PIL import Image
import pygame

from ext_agent.display import DisplayManager
from ext_agent.utils import CustomTimer


class SensorLogger:
    def __init__(self, save_dir: str, target_sensor_names: Optional[List[str]] = None,
                 timeout: Optional[float] = None, max_timeout: float = 60.0, verbose=False):
        """
        SensorLogger for logging sensor data to disk.
        Args:
            save_dir (str): Directory to save the logged data.
            target_sensor_names (List[str], optional): List of sensor names to log. If None, all sensors will be logged.
            timeout (float or None, optional): Timeout for sensor data retrieval in seconds.
                If None, blocks until data arrives (with max_timeout as a safety limit).
            max_timeout (float, optional): Maximum wait time in seconds when timeout is None. Defaults to 60.0.
            verbose (bool, optional): Whether to print verbose logging information. Defaults to False.
        """
        self.save_dir = save_dir
        os.makedirs(self.save_dir, exist_ok=True)
        self.target_sensor_names = target_sensor_names
        self.timeout = timeout
        self.max_timeout = max_timeout
        self.verbose = verbose

        self.save_subdir = None
        self.frame_count = 0
        self.sensor_queue = Queue()
        self.sensor_dict = {}

    def add_sensor(self, sensor):
        save_subdir = f'{self.save_dir}/{sensor.name}'
        os.makedirs(save_subdir, exist_ok=True)
        sensor.add_sensor_logger(self)
        self.sensor_dict[sensor.name] = {
            'sensor': sensor,
            'save_subdir': save_subdir
        }


class SensorManager:
    def __init__(self, world, display_man: DisplayManager,
                 sensor_type, transform, attached, display_pos,
                 image_size_x=None, image_size_y=None, image_palette=None,
                 sensor_options=None, name=None, proc_func=None,
                 auto_start=False):
        """
        SensorManager for launching and managing each CARLA sensor.

        Args:
            world: The CARLA world instance.
            display_man: The DisplayManager instance for rendering.
            sensor_type (str): Type of the sensor ('RGBCamera', 'InstanceSegmentationCamera', 'SemanticSegmentationCamera', 'LiDAR', 'SemanticLiDAR', 'Radar').
            transform: The carla.Transform for sensor placement.
            attached: The carla.Actor to which the sensor is attached.
            display_pos (tuple): Grid position (row, column) for display.
            image_size_x (int, optional): Width of the image for camera sensors. Defaults to display size width.
            image_size_y (int, optional): Height of the image for camera sensors. Defaults to display size height.
            image_palette (carla.ColorConverter, optional): Color converter for camera sensors. Defaults to None.
            sensor_options (dict, optional): Additional sensor options as key-value pairs. Defaults to None.
            name (str, optional): Name of the sensor. Defaults to None.
            proc_func (function, optional): Function to process the sensor data. Defaults to None.
            auto_start (bool, optional): Whether to start listening immediately. Defaults to False.
        """
        self.surface = None
        self.world = world
        self.display_man = display_man
        self.display_pos = display_pos
        self.disp_size = self.display_man.get_display_size()
        if image_size_x is None:
            self.image_size_x = self.disp_size[0]
        else:
            self.image_size_x = image_size_x
        if image_size_y is None:
            self.image_size_y = self.disp_size[1]
        else:
            self.image_size_y = image_size_y
        self.image_palette = image_palette
        self.sensor_type = sensor_type
        if sensor_options is None:
            self.sensor_options = {}
        elif not isinstance(sensor_options, dict):
            raise ValueError("`sensor_options` argument must be a dictionary.")
        else:
            self.sensor_options = sensor_options
        self.name = name
        self.proc_func = proc_func
        self.sensor_logger: SensorLogger = None
        self.auto_start = auto_start

        self.last_processed_sensor_frame = -1
        self.sensor = self.init_sensor(sensor_type, transform, attached)
        self.is_listening = False

        self.timer = CustomTimer()
        self.time_processing = 0.0
        self.tics_processing = 0

        self.display_man.add_sensor(self)

        if self.auto_start:
            self.start_listening()

    def init_sensor(self, sensor_type, transform, attached):
        if sensor_type == 'RGBCamera':
            blueprint_id = 'sensor.camera.rgb'
        elif sensor_type == 'InstanceSegmentationCamera':
            blueprint_id = 'sensor.camera.instance_segmentation'
        elif sensor_type == 'SemanticSegmentationCamera':
            blueprint_id = 'sensor.camera.semantic_segmentation'
        elif sensor_type == 'LiDAR':
            blueprint_id = 'sensor.lidar.ray_cast'
        elif sensor_type == 'SemanticLiDAR':
            blueprint_id = 'sensor.lidar.ray_cast_semantic'
        elif sensor_type == 'Radar':
            blueprint_id = 'sensor.other.radar'
        if len(self.world.get_actors().filter(blueprint_id)) > 0:
            if self.name is None:
                raise AttributeError("`name` attribute must be set if the same sensor type is used.")
        else:
            self.name = sensor_type if self.name is None else self.name

        if sensor_type in ['RGBCamera', 'InstanceSegmentationCamera', 'SemanticSegmentationCamera']:
            if self.image_palette is None:
                if self.sensor_type in ['RGBCamera', 'InstanceSegmentationCamera']:
                    self.image_palette = carla.ColorConverter.Raw
                elif self.sensor_type in ['SemanticSegmentationCamera']:
                    self.image_palette = carla.ColorConverter.CityScapesPalette
            camera_bp = self.world.get_blueprint_library().find(blueprint_id)
            camera_bp.set_attribute('image_size_x', str(self.image_size_x))
            camera_bp.set_attribute('image_size_y', str(self.image_size_y))
            for key in self.sensor_options:
                camera_bp.set_attribute(key, self.sensor_options[key])
            camera = self.world.spawn_actor(camera_bp, transform, attach_to=attached)
            return camera
        elif sensor_type == 'LiDAR':
            lidar_bp = self.world.get_blueprint_library().find(blueprint_id)
            lidar_bp.set_attribute('range', '100')
            lidar_bp.set_attribute('dropoff_general_rate', lidar_bp.get_attribute('dropoff_general_rate').recommended_values[0])
            lidar_bp.set_attribute('dropoff_intensity_limit', lidar_bp.get_attribute('dropoff_intensity_limit').recommended_values[0])
            lidar_bp.set_attribute('dropoff_zero_intensity', lidar_bp.get_attribute('dropoff_zero_intensity').recommended_values[0])
            for key in self.sensor_options:
                lidar_bp.set_attribute(key, self.sensor_options[key])
            lidar = self.world.spawn_actor(lidar_bp, transform, attach_to=attached)
            return lidar
        elif sensor_type == 'SemanticLiDAR':
            lidar_bp = self.world.get_blueprint_library().find(blueprint_id)
            lidar_bp.set_attribute('range', '100')
            for key in self.sensor_options:
                lidar_bp.set_attribute(key, self.sensor_options[key])
            lidar = self.world.spawn_actor(lidar_bp, transform, attach_to=attached)
            return lidar
        elif sensor_type == "Radar":
            radar_bp = self.world.get_blueprint_library().find(blueprint_id)
            for key in self.sensor_options:
                radar_bp.set_attribute(key, self.sensor_options[key])
            radar = self.world.spawn_actor(radar_bp, transform, attach_to=attached)
            return radar
        else:
            raise ValueError(f"Unsupported sensor type: {sensor_type}")

    def get_sensor(self):
        return self.sensor

    def add_sensor_logger(self, sensor_logger: SensorLogger):
        self.sensor_logger = sensor_logger

    def start_listening(self):
        """Start listening to the sensor data."""
        if not self.is_listening and self.sensor is not None:
            time.sleep(0.05)
            self.sensor.listen(self._parse_sensor_data)
            self.is_listening = True
            print(f"Started listening for {self.sensor_type} sensor")

    def stop_listening(self):
        """Stop listening to the sensor data."""
        if self.is_listening and self.sensor is not None:
            self.sensor.stop()
            self.is_listening = False
            print(f"Stopped listening for {self.sensor_type} sensor")

    def _parse_sensor_data(self, image):
        t_start = self.timer.time()
        self.current_sensor_frame = image.frame
        self.current_world_frame = self.world.get_snapshot().frame

        if hasattr(self, 'last_processed_sensor_frame') and self.last_processed_sensor_frame >= self.current_sensor_frame:
            print(f'Frame skipped. last_sensor:{self.last_processed_sensor_frame}, current_sensor:{self.current_sensor_frame}, world:{self.current_world_frame}')
            return

        self.last_processed_sensor_frame = self.current_sensor_frame

        if self.sensor_type in ['RGBCamera', 'InstanceSegmentationCamera', 'SemanticSegmentationCamera']:
            self._parse_camera_image(image)
        elif self.sensor_type == 'LiDAR':
            self._parse_lidar_image(image)
        elif self.sensor_type == 'SemanticLiDAR':
            self._parse_semanticlidar_image(image)
        elif self.sensor_type == 'Radar':
            self._parse_radar_image(image)

        t_end = self.timer.time()
        self.time_processing += (t_end - t_start)
        self.tics_processing += 1

    def _parse_camera_image(self, image):
        """Convert CARLA image to a NumPy array format suitable for pygame and PIL."""
        image.convert(self.image_palette)
        array = np.frombuffer(image.raw_data, dtype=np.dtype("uint8"))
        array = np.reshape(array, (image.height, image.width, 4))
        array = array[:, :, :3]
        array = array[:, :, ::-1]

        if self.proc_func is not None:
            array = self.proc_func(array)

        if self.sensor_logger is not None:
            img = Image.fromarray(array)
            img.save(f'{self.sensor_logger.sensor_dict[self.name]["save_subdir"]}/tic{self.tics_processing:05d}_frame{self.current_sensor_frame:06d}.png')
            if self.sensor_logger.verbose:
                print(f'image saved sensor_type={self.sensor_type}, tic={self.tics_processing:06d}, sensor_frame={self.current_sensor_frame:06d}, world_frame={self.current_world_frame:06d}')
            self.sensor_logger.sensor_queue.put((self.current_sensor_frame, self.sensor_type))

        if self.display_man.render_enabled():
            surface = pygame.surfarray.make_surface(array.swapaxes(0, 1))
            if surface.get_size() != (self.disp_size[0], self.disp_size[1]):
                surface = pygame.transform.smoothscale(surface, (self.disp_size[0], self.disp_size[1]))
            self.surface = surface

    def _parse_lidar_image(self, image):
        """Parse LiDAR data and create a 2D representation for display."""
        lidar_range = 2.0 * float(self.sensor_options['range'])
        points = np.frombuffer(image.raw_data, dtype=np.dtype('f4'))
        points = np.reshape(points, (int(points.shape[0] / 4), 4))
        lidar_data = np.array(points[:, :2])
        lidar_data *= min(self.disp_size) / lidar_range
        lidar_data += (0.5 * self.disp_size[0], 0.5 * self.disp_size[1])
        lidar_data = np.fabs(lidar_data)
        lidar_data = lidar_data.astype(np.int32)
        lidar_data = np.reshape(lidar_data, (-1, 2))
        lidar_img_size = (self.disp_size[0], self.disp_size[1], 3)
        lidar_img = np.zeros((lidar_img_size), dtype=np.uint8)
        lidar_img[tuple(lidar_data.T)] = (255, 255, 255)
        if self.display_man.render_enabled():
            self.surface = pygame.surfarray.make_surface(lidar_img)

    def _parse_semanticlidar_image(self, image):
        """Parse Semantic LiDAR data and create a 2D representation for display."""
        lidar_range = 2.0 * float(self.sensor_options['range'])
        points = np.frombuffer(image.raw_data, dtype=np.dtype('f4'))
        points = np.reshape(points, (int(points.shape[0] / 6), 6))
        lidar_data = np.array(points[:, :2])
        lidar_data *= min(self.disp_size) / lidar_range
        lidar_data += (0.5 * self.disp_size[0], 0.5 * self.disp_size[1])
        lidar_data = np.fabs(lidar_data)
        lidar_data = lidar_data.astype(np.int32)
        lidar_data = np.reshape(lidar_data, (-1, 2))
        lidar_img_size = (self.disp_size[0], self.disp_size[1], 3)
        lidar_img = np.zeros((lidar_img_size), dtype=np.uint8)
        lidar_img[tuple(lidar_data.T)] = (255, 255, 255)
        if self.display_man.render_enabled():
            self.surface = pygame.surfarray.make_surface(lidar_img)

    def _parse_radar_image(self, radar_data):
        """Parse Radar data."""
        points = np.frombuffer(radar_data.raw_data, dtype=np.dtype('f4'))
        points = np.reshape(points, (len(radar_data), 4))

    def render(self):
        if self.surface is not None:
            offset = self.display_man.get_display_offset(self.display_pos)
            self.display_man.display.blit(self.surface, offset)

    def destroy(self):
        """Clean up the sensor safely."""
        try:
            if hasattr(self, 'sensor') and self.sensor is not None:
                self.sensor.destroy()
                print(f"Destroyed sensor {self.sensor.type_id}")
        except Exception as e:
            print(f"Error destroying sensor: {e}")
