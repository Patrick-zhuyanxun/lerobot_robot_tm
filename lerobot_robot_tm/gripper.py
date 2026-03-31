from abc import ABC, abstractmethod


class BaseGripper(ABC):
    """Minimal abstract gripper interface for TM plugin extensions."""

    @abstractmethod
    def connect(self) -> None:
        pass

    @abstractmethod
    def disconnect(self) -> None:
        pass

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        pass

    @property
    @abstractmethod
    def gap(self) -> float:
        pass

    @abstractmethod
    def set_gap(self, gap_mm: float) -> float:
        pass

    @abstractmethod
    def open(self) -> None:
        pass

    def close_to(self, gap_mm: float) -> float:
        return self.set_gap(gap_mm)
