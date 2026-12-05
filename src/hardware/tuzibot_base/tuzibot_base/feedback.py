"""与驱动器厂家无关的单轮反馈接口。"""

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class WheelFeedback:
    velocity_rad_s: float
    encoder_counts: int
    status_word: int
    fault_code: int


class WheelFeedbackSource(Protocol):
    def read(self) -> WheelFeedback:
        ...


class MockWheel:
    """离线台架默认值，程序启动时不接触总线。"""

    def read(self) -> WheelFeedback:
        return WheelFeedback(0.0, 0, 0x0040, 0)
