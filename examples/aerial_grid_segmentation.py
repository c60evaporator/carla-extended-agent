#!/usr/bin/env python3
""" Aerial grid scan segmentation."""
import sys
import os
import math
import time
import copy
import argparse
import json
import shutil

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

import carla
import pygame
import pandas as pd
import cv2
import numpy as np

from ext_agent.simulator import SequentialSimulator
from ext_agent.display import DisplayManager
from ext_agent.sensor import SensorManager
from ext_agent.route import RouteManager
from ext_agent.sensor import SensorLogger
from ext_agent.strategies import AerialGridStrategy

###### CARLA用パラメータ ######
CAMERA_FOV = 15  # カメラ視野角（度）→ 視野角が広いと地面高の変化で視野範囲が変わるため狭めに設定
RESOLUTION = 0.1  # 画像解像度（m/pixel）
CAMERA_PITCH = 0.715  # カメラpitch角（度）→ 0度だとなぜかまっすぐ下を向かないため調整が必要
CAMERA_YAW = -0.715  # カメラyaw角（度）→ 0度だとなぜかまっすぐ下を向かないため調整が必要
CAMERA_IMG_H = 2400  # カメラ画像の高さ（pixel）
CAMERA_IMG_W = 2400  # カメラ画像の幅（pixel）
W_MARGIN = 0  # カメラ移動時の横方向（x方向）マージン（m）
H_MARGIN = 0  # カメラ移動時の縦方向（y方向）マージン（m）
FPS = 1.0  # シミュレーションのFPS（早すぎると処理が追い付かなくなるので注意）

SENSOR_LIST = ['RGBCamera', 'InstanceSegmentationCamera', 'SemanticSegmentationCamera']
SAVE_PATH = './.output/map_capture'  # 画像データ保存先ディレクトリ

###### セグメンテーション用パラメータ ######
SEMANTIC_RGB_TO_CLASS = {  # CARLAのRGBとクラス名の対応表
    (0, 0, 0): 'Unlabeled',
    (70, 70, 70): 'Building',
    (100, 40, 40): 'Fence',
    (55, 90, 80): 'Other',
    (220, 20, 60): 'Pedestrian',
    (153, 153, 153): 'Pole',
    (157, 234, 50): 'RoadLine',
    (128, 64, 128): 'Road',
    (244, 35, 232): 'SideWalk',
    (107, 142, 35): 'Vegetation',
    (0, 0, 142): 'Vehicles',
    (102, 102, 156): 'Wall',
    (220, 220, 0): 'TrafficSign',
    (70, 130, 180): 'Sky',
    (81, 0, 81): 'Ground',
    (150, 100, 100): 'Bridge',
    (230, 150, 140): 'RailTrack',
    (180, 165, 180): 'GuardRail',
    (250, 170, 30): 'TrafficLight',
    (110, 190, 160): 'Static',
    (170, 120, 50): 'Dynamic',
    (45, 60, 150): 'Water',
    (145, 170, 100): 'Terrain',
}

def calc_camera_spacing_and_resolution(fov, img_w, img_h, altitude, x_margin=0, y_margin=0):
    """Calculate grid spacing based on FoV, image size, and altitude."""
    spacing_x = 2 * altitude * math.tan(math.radians(fov / 2))
    spacing_y = spacing_x * (img_h / img_w)
    resolution = (spacing_x + x_margin) / img_w
    return spacing_x - x_margin, spacing_y - y_margin, resolution

def calc_camera_spacing_and_height(fov, img_w, img_h, resolution, x_margin=0, y_margin=0):
    """Calculate camera altitude based on FoV, image size, and resolution."""
    spacing_x = resolution * img_w - x_margin
    spacing_y = resolution * img_h - y_margin
    altitude = spacing_x / (2 * math.tan(math.radians(fov / 2)))
    return spacing_x, spacing_y, altitude

def grid_scan(map_name, camera_fov, camera_res, camera_pitch, camera_yaw, camera_img_h, camera_img_w, fps):
    """Perform a grid scan to create a map."""
    client = None
    route_manager = None
    sensor_managers = []
    display_manager = None
    simulator = None
    
    try:
        # Connect to CARLA server
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(20)
        # Create server clock
        server_clock = pygame.time.Clock()
        # Get the current time
        current_time = time.strftime("%Y%m%d%H%M")
        # Get map name
        map_name = client.get_world().get_map().name.split("/")[-1]
        print(f'Connected to map: {map_name}')
        save_dir = f'{SAVE_PATH}/{map_name}/{current_time}'
        # spacing_x, spacing_y, resolution = calc_camera_spacing_and_resolution(CAMERA_FOV, img_w, img_h, camera_height,
        #                                                                       x_margin=H_MARGIN, y_margin=W_MARGIN)
        spacing_x, spacing_y, camera_height = calc_camera_spacing_and_height(CAMERA_FOV, CAMERA_IMG_W, CAMERA_IMG_H, RESOLUTION,
                                                                             x_margin=H_MARGIN, y_margin=W_MARGIN)
        print(f'Grid spacing: spacing_x={spacing_x:.2f} m, spacing_y={spacing_y:.2f} m, camera_height={camera_height:.2f} m')
        # Create display manager
        num_sensors = len(SENSOR_LIST)
        window_rows = math.ceil(num_sensors / 2)
        window_cols = 2 if num_sensors > 1 else 1
        display_manager = DisplayManager(grid_size=[window_rows, window_cols], 
                                         window_size=[480*window_cols, 480*window_rows])
        # Create route manager
        print('setting up route manager...')
        strategy = AerialGridStrategy(
            init_loc=carla.Location(x=0, y=0, z=camera_height),
            init_rot=carla.Rotation(pitch=-90, yaw=90, roll=180),  # カメラとマップの軸方向を一致させるため(pitch=-90, yaw=90, roll=180)とする
            grid_spacing=(spacing_x, spacing_y),
            grid_boundary=None)
        route_manager = RouteManager(strategy)
        # Strategy初期化（アクター生成 + グリッド計算）
        world = client.get_world()
        route_manager.init(world)
        grid_points = copy.deepcopy(strategy.grid_points)
        map_edges = strategy.map_edges
        # Create sensor managers
        print('spawning sensors...')
        sensor_managers = [
            SensorManager(world, display_manager, sensor_type,
                          carla.Transform(carla.Location(x=0, y=0, z=0), carla.Rotation(pitch=CAMERA_PITCH, yaw=CAMERA_YAW, roll=0)),
                          route_manager.get_ego_actor(), display_pos=[int(i/2), i%2],
                          image_size_x=CAMERA_IMG_W, image_size_y=CAMERA_IMG_H,
                          sensor_options={
                              'fov': str(CAMERA_FOV),
                              #'bloom_intensity': str(0.0),  # bloom effect is not needed
                              #'lens_flare_intensity': str(0.0),  # lens flare effect is not needed
                              #'fstop': str(32.0)  # Higher fstop for higher depth of field
                          } if sensor_type == 'RGBCamera'
                            else {'fov': str(CAMERA_FOV)})
            for i, sensor_type in enumerate(SENSOR_LIST)
        ]
        
        print('initializing simulator...')
        # Create sensor logger (timeout=None: 処理完了まで待つ)
        sensor_logger = SensorLogger(f'{save_dir}/sensors', timeout=None)
        # Run simulator
        simulator = SequentialSimulator(client, server_clock, display_manager, 
                                        route_manager, sensor_managers,
                                        sensor_logger=sensor_logger,
                                        fps=FPS)
        print('running simulator...')
        simulator.run()

        # Save grid points and map edges as JSON
        grid_metadata ={
            'camera_height': camera_height,
            'camera_pitch': CAMERA_PITCH,
            'camera_yaw': CAMERA_YAW,
            'spacing_x': spacing_x,
            'spacing_y': spacing_y,
            'image_size': [CAMERA_IMG_H, CAMERA_IMG_W],
            'fov': CAMERA_FOV,
            'resolution': RESOLUTION,
            'map_edges': map_edges,
            'grid_points': grid_points,
        }
        with open(f'{save_dir}/grid_metadata.json', 'w') as f:
            json.dump(grid_metadata, f, indent=4)
    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')
    except Exception as e:
        print(f'Error occurred: {e}')
    finally:
        # Emergency cleanup using the centralized cleanup method
        SequentialSimulator.cleanup_emergency(
            sensor_managers=sensor_managers,
            display_manager=display_manager,
            route_manager=route_manager
        )

    return save_dir

def merge_captured_images(save_dir):
    """Merge the captured data into a single map file."""
    # Load grid points from JSON
    with open(f'{save_dir}/grid_metadata.json', 'r') as f:
        grid_metadata = json.load(f)
    grid_points = grid_metadata['grid_points']
    df_grid = pd.DataFrame(grid_points)
    sensor_names = os.listdir(f'{save_dir}/sensors')

    print(f'Merging {len(sensor_names)} sensors data with {len(grid_points)} grid points')

    # Iterate the sensors
    for sensor_name in sensor_names:
        print(f'Processing sensor: {sensor_name}')
        # List up the images
        img_files = {
            int(f.split('tic')[1].split('_')[0]): f'{save_dir}/sensors/{sensor_name}/{f}'
            for f in os.listdir(f'{save_dir}/sensors/{sensor_name}') if f.endswith('.png')
        }
        if len(img_files) != len(grid_points):
            raise ValueError(f'Warning: Number of images ({len(img_files)}) does not match number of grid points ({len(grid_points)}) for sensor {sensor_name}')

        world_map = []
        # Group the grid points by y_idx (descending order)
        for y_idx in sorted(df_grid['y_idx'].unique(), reverse=False):
            group = df_grid[df_grid['y_idx'] == y_idx]
            print(f'Processing row y_idx={y_idx}/{len(df_grid["y_idx"].unique())} with {len(group)} points')
            cat_row = []
            for x_idx, point in group.sort_values('x_idx', ascending=True).iterrows():
                # Check the existence of images
                img_path = img_files.get(point['index'], None)
                if img_path is None:
                    raise FileNotFoundError(f'  Warning: No image found for grid point id={point["id"]} at (x_idx={point["x_idx"]}, y_idx={point["y_idx"]})')
                # Load image
                img = cv2.imread(img_path)
                # Add the image to the row
                cat_row.append(img)
            # Concatenate images in the row
            row_img = cv2.hconcat(cat_row)
            world_map.append(row_img)
        # Concatenate all rows to form the full map
        full_map = cv2.vconcat(world_map)
        # Save the full map
        print(f'Saving full map image for sensor {sensor_name}...')
        image_save_path = f'{save_dir}/fullmap_{sensor_name}.png'
        cv2.imwrite(image_save_path, full_map)

def save_semantic_masks(save_dir):
    """Separate semantic segmentation map into each class masks."""
    # Clean up directory if it exists
    seg_dir = f'{save_dir}/SemanticSegmentation'
    shutil.rmtree(seg_dir, ignore_errors=True)
    # Create directory if not exists
    os.makedirs(seg_dir, exist_ok=True)
    # Load the semantic segmentation map
    sem_map = cv2.imread(f'{save_dir}/fullmap_SemanticSegmentationCamera.png')
    print(f'Detecting road boundaries. Height={sem_map.shape[0]}, Width={sem_map.shape[1]}')
    # Concat channel values
    rgb_merged_map = sem_map[:, :, 2].astype(np.uint32) * 256 * 256 + \
                     sem_map[:, :, 1].astype(np.uint32) * 256 + \
                     sem_map[:, :, 0].astype(np.uint32)
    unique_rgb_values = np.unique(rgb_merged_map)
    print(f'Number of unique RGB merged values: {len(unique_rgb_values)}')
    # Create masks for each RED channel value
    for rgb in unique_rgb_values:
        # Create a semantic mask
        mask = (rgb_merged_map == rgb).astype(np.uint8) * 255
        # Get RGB value
        r_val = (rgb >> 16) & 0xFF
        g_val = (rgb >> 8) & 0xFF
        b_val = rgb & 0xFF
        rgb_tuple = (r_val, g_val, b_val)
        class_name = SEMANTIC_RGB_TO_CLASS.get(rgb_tuple, 'Unknown')
        print(f'Processing class: R{r_val}_G{g_val}_B{b_val}, Name={class_name}')
        # Save mask image
        mask_save_path = f'{seg_dir}/semantic_mask_R{r_val}_G{g_val}_B{b_val}_{class_name}.png'
        cv2.imwrite(mask_save_path, mask)

def save_instance_masks(save_dir):
    """Separate instance segmentation map into each instance masks."""
    # Clean up directory if it exists
    inst_dir = f'{save_dir}/InstanceSegmentation'
    shutil.rmtree(inst_dir, ignore_errors=True)
    # Load the instance segmentation map
    inst_map = cv2.imread(f'{save_dir}/fullmap_InstanceSegmentationCamera.png')
    print(f'Detecting instances. Height={inst_map.shape[0]}, Width={inst_map.shape[1]}')
    # Load the semantic segmentation map (for class identification)
    sem_map = cv2.imread(f'{save_dir}/fullmap_SemanticSegmentationCamera.png')
    sem_rgb_map = sem_map[:, :, 2].astype(np.uint32) * 256 * 256 + \
                  sem_map[:, :, 1].astype(np.uint32) * 256 + \
                  sem_map[:, :, 0].astype(np.uint32)
    # Create semantic (class) mask from RED channel
    class_map = inst_map[:, :, 2].astype(np.uint8)
    class_unique = np.unique(class_map)
    print(f'Number of unique RED (Class) channel values: {len(class_unique)}')
    # Create instance IDs (BLUE * 256 + GREEN)
    inst_id_map = (inst_map[:, :, 0].astype(np.uint32) * 256 + inst_map[:, :, 1].astype(np.uint32))
    inst_ids = np.unique(inst_id_map)
    print(f'Number of unique instance IDs: {len(inst_ids)}')
    
    # Iterate classes (RED channel)
    class_dict = {}
    for class_idx in class_unique:
        # Create a mask by RED channel (class) value
        mask = (class_map == class_idx).astype(np.uint8) * 255
        # Identify the class name from semantic map
        sem_rgbs = np.unique(sem_rgb_map[mask == 255])
        if len(sem_rgbs) == 0:
            print(f'Warning: No semantic class found for RED={class_idx}')
        # If multiple semantic classes are found, select the one with the largest area
        areas = {}
        for sem_rgb in sem_rgbs:
            rgb_tuple = ((sem_rgb >> 16) & 0xFF, (sem_rgb >> 8) & 0xFF, sem_rgb & 0xFF)
            class_name = SEMANTIC_RGB_TO_CLASS.get(rgb_tuple, 'Unknown')
            areas[class_name] = np.sum((sem_rgb_map == sem_rgb) & (mask == 255)).item()
        areas_sorted = sorted(areas.items(), key=lambda item: item[1], reverse=True)
        if len(sem_rgbs) > 1:
            print(f'Warning: Multiple semantic classes found for RED={class_idx}: select a class {areas_sorted[0]} with largest area. {areas}')
        class_name = areas_sorted[0][0]
        class_dict[class_idx] = class_name
        # Create directory if not exists
        os.makedirs(f'{inst_dir}/class_mask', exist_ok=True)
        # Save mask image
        mask_save_path = f'{inst_dir}/class_mask/class_mask_R{class_idx:03d}_{class_name}.png'
        cv2.imwrite(mask_save_path, mask)
        print(f'Saved instance mask for RED={class_idx} at {mask_save_path}')
    
    # Iterate instances
    for inst_id in np.unique(inst_ids):
        # Create a mask for the current instance ID
        mask = (inst_id_map == inst_id).astype(np.uint8) * 255
        # Identify the class by matching R channel
        class_id = np.unique(class_map[mask == 255])
        if len(class_id) == 0:
            print(f'Warning: No class found for instance ID={inst_id}')
        elif len(class_id) > 1:
            print(f'Warning: Multiple classes found for instance ID={inst_id}: {class_id}')
        class_name = class_dict[class_id[0]]
        # Extract GREEN and BLUE channel values
        gr = (inst_id % 256)
        bl = (inst_id // 256) % 256
        # Create directory if not exists
        os.makedirs(f'{inst_dir}/instance_mask', exist_ok=True)
        # Save mask image
        mask_save_path = f'{inst_dir}/instance_mask/instance_mask_{inst_id:05d}_G{gr:03d}_B{bl:03d}_R{class_id[0]}_{class_name}.png'
        cv2.imwrite(mask_save_path, mask)
        print(f'Saved instance mask for ID={inst_id} at {mask_save_path}')

def create_carla_map(args, skip_mask_creation=False):
    """Main function for create_map.py"""
    # Perform a grid scan to create a map
    save_dir = grid_scan(args.map_name, args.camera_fov, args.camera_res, args.camera_pitch, args.camera_yaw, 
                         args.camera_img_h, args.camera_img_w, args.fps)
    # Merge the captured data into a single map file
    merge_captured_images(save_dir)

    if not skip_mask_creation:
        # Detect road boundary from the semantic segmentation map
        save_semantic_masks(save_dir)
        # Create instance masks from the instance segmentation map
        save_instance_masks(save_dir)
    
    return save_dir

if __name__ == '__main__':
    # Arguments parsing
    parser = argparse.ArgumentParser(description='Create a map from CARLA sensor data')
    parser.add_argument('-m', '--map_name', default='Town10HD_Opt', help='Specify the map name if not simulating')
    parser.add_argument('--camera_fov', type=float, default=CAMERA_FOV, help='Camera field of view in degrees')
    parser.add_argument('--camera_res', type=float, default=RESOLUTION, help='Image resolution in meters per pixel')
    parser.add_argument('--camera_pitch', type=float, default=CAMERA_PITCH, help='Camera pitch angle in degrees')
    parser.add_argument('--camera_yaw', type=float, default=CAMERA_YAW, help='Camera yaw angle in degrees')
    parser.add_argument('--camera_img_h', type=float, default=CAMERA_IMG_H, help='Camera image height in pixels')
    parser.add_argument('--camera_img_w', type=float, default=CAMERA_IMG_W, help='Camera image width in pixels')
    parser.add_argument('--fps', type=float, default=FPS, help='Frames per second (FPS)')
    args = parser.parse_args()
    save_dir = create_carla_map(args)
