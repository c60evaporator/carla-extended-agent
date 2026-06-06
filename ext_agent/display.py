import math
import os

import pygame


class VehicleHUD:
    """vehicle_manualモード用の半透明ダッシュボードHUD"""

    _PANEL_WIDTH = 260
    _LINE_HEIGHT = 18
    _NUM_LINES = 8
    _UPDATE_INTERVAL = 5

    def __init__(self, world, ego_vehicle, client_clock):
        self.world = world
        self.ego_vehicle = ego_vehicle
        self.client_clock = client_clock

        # サーバーFPS計測用の専用クロック
        self._server_clock = pygame.time.Clock()
        self.server_fps = 0.0
        self._on_tick_id = self.world.on_tick(self._on_world_tick)

        # フォント設定
        font_name = 'courier' if os.name == 'nt' else 'mono'
        fonts = [x for x in pygame.font.get_fonts() if font_name in x]
        default_font = 'ubuntumono'
        mono = default_font if default_font in fonts else fonts[0]
        mono = pygame.font.match_font(mono)
        self._font = pygame.font.Font(mono, 14)

        # 背景Surfaceを事前生成
        panel_height = self._LINE_HEIGHT * self._NUM_LINES + 8
        self._bg_surface = pygame.Surface((self._PANEL_WIDTH, panel_height))
        self._bg_surface.set_alpha(100)

        # テキストSurfaceキャッシュ
        self._info_text = [''] * self._NUM_LINES
        self._text_cache = [None] * self._NUM_LINES
        self._frame_counter = 0

    def _on_world_tick(self, timestamp):
        """world.on_tickコールバックでサーバー側FPSを計測"""
        self._server_clock.tick()
        self.server_fps = self._server_clock.get_fps()

    def tick(self):
        """HUD表示テキストを更新（_UPDATE_INTERVALフレームごと）"""
        self._frame_counter += 1
        if self._frame_counter % self._UPDATE_INTERVAL != 1 and self._frame_counter != 1:
            return

        t = self.ego_vehicle.get_transform()
        v = self.ego_vehicle.get_velocity()
        c = self.ego_vehicle.get_control()
        speed_kmh = 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)
        vehicle_name = self.ego_vehicle.type_id.replace('vehicle.', '')
        gear_str = {-1: 'R', 0: 'N'}.get(c.gear, str(c.gear))

        new_text = [
            'Server:  %16.0f FPS' % self.server_fps,
            'Client:  %16.0f FPS' % self.client_clock.get_fps(),
            '',
            'Vehicle: %20s' % vehicle_name,
            'Speed:   %15.0f km/h' % speed_kmh,
            'Location:%20s' % ('(%5.1f, %5.1f, %4.1f)' % (t.location.x, t.location.y, t.location.z)),
            'Gear:    %20s' % gear_str,
            'Brake:   %20s' % ('ON' if c.brake > 0 else 'OFF'),
        ]

        for i, text in enumerate(new_text):
            if text != self._info_text[i]:
                self._info_text[i] = text
                if text:
                    self._text_cache[i] = self._font.render(text, True, (255, 255, 255))
                else:
                    self._text_cache[i] = None

    def render(self, display):
        """キャッシュ済みSurfaceでHUD情報を描画"""
        display.blit(self._bg_surface, (0, 0))
        v_offset = 4
        for cached_surface in self._text_cache:
            if cached_surface is not None:
                display.blit(cached_surface, (8, v_offset))
            v_offset += self._LINE_HEIGHT

    def destroy(self):
        """on_tickコールバックを解除"""
        if self._on_tick_id is not None:
            self.world.remove_on_tick(self._on_tick_id)
            self._on_tick_id = None


class DisplayManager:
    def __init__(self, grid_size, window_size):
        """
        DisplayManager for managing the visualization of sensor data on a pygame window.
        Args:
            grid_size (tuple): Number of rows and columns in the display grid (rows, cols).
            window_size (tuple): Size of the pygame window (width, height).
        """
        pygame.init()
        pygame.font.init()
        self.display = pygame.display.set_mode(window_size, pygame.HWSURFACE | pygame.DOUBLEBUF)

        self.grid_size = grid_size
        self.window_size = window_size
        self.sensor_list = []

    def get_window_size(self):
        return [int(self.window_size[0]), int(self.window_size[1])]

    def get_display_size(self):
        return [int(self.window_size[0] / self.grid_size[1]), int(self.window_size[1] / self.grid_size[0])]

    def get_display_offset(self, gridPos):
        dis_size = self.get_display_size()
        return [int(gridPos[1] * dis_size[0]), int(gridPos[0] * dis_size[1])]

    def add_sensor(self, sensor):
        self.sensor_list.append(sensor)

    def get_sensor_list(self):
        return self.sensor_list

    def render(self):
        if not self.render_enabled():
            return
        for s in self.sensor_list:
            s.render()

    def flip(self):
        """pygame.display.flipを呼び出す。HUD等のオーバーレイ描画後に使用する。"""
        if self.render_enabled():
            pygame.display.flip()

    def destroy(self):
        """Clean up all sensors and pygame resources."""
        print("Destroying display manager and sensors...")
        for s in self.sensor_list:
            try:
                s.destroy()
            except Exception as e:
                print(f"Error destroying sensor: {e}")
        try:
            if self.display is not None:
                pygame.display.quit()
        except Exception as e:
            print(f"Error cleaning up pygame display: {e}")
        print("Display manager cleanup completed.")

    def render_enabled(self):
        return self.display != None
