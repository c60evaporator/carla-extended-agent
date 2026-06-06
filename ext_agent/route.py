import carla
from abc import ABC, abstractmethod
import pygame


class RouteStrategy(ABC):
    """ルートモードの基底クラス。各モードはこのクラスを継承して実装する。"""

    def __init__(self):
        self.ego_actor: carla.Actor = None

    @abstractmethod
    def init(self, world: carla.World):
        """アクター生成・初期化を行い、self.ego_actorを設定する。"""
        pass

    @abstractmethod
    def move_one_step(self, dt: float) -> bool:
        """1ステップの移動を実行する。終了時にTrueを返す。"""
        pass

    def handle_event(self, event: pygame.event.Event):
        """pygameイベントを処理する（KEYDOWNベースの操作用）。オーバーライド任意。"""
        pass

    @abstractmethod
    def cleanup(self):
        """リソースを解放する。"""
        pass


class RouteManager:
    """RouteStrategyのファサード。SequentialSimulatorから利用される。"""

    def __init__(self, strategy: RouteStrategy):
        self.strategy = strategy

    def init(self, world: carla.World):
        """Strategyを初期化する。既に初期化済みの場合はスキップする。"""
        if self.strategy.ego_actor is not None:
            return
        self.strategy.init(world)

    def get_ego_actor(self) -> carla.Actor:
        """egoアクターを返す。"""
        return self.strategy.ego_actor

    def move_one_step(self, dt: float) -> bool:
        """1ステップの移動をStrategyに委譲する。"""
        return self.strategy.move_one_step(dt)

    def handle_event(self, event: pygame.event.Event):
        """pygameイベント処理をStrategyに委譲する。"""
        self.strategy.handle_event(event)

    def cleanup(self):
        """Strategyのリソースを解放する。"""
        self.strategy.cleanup()
