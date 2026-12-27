"""Shared contracts, independent of image libraries and physical actuators."""
from dataclasses import dataclass
from enum import StrEnum
import math


class OperatingMode(StrEnum):
    REPLAY = "replay"
    SIMULATION = "simulation"
    CAMERA_PREVIEW = "camera-preview"
    PHYSICAL_RACE = "physical-race"


class SafetyState(StrEnum):
    DISARMED = "disarmed"
    ARMED = "armed"
    RUNNING = "running"
    STOPPED = "stopped"
    FAULT = "fault"


@dataclass(frozen=True, slots=True)
class FrameStamp:
    """Source PTS and local monotonic receive time are intentionally separate."""

    frame_id: int
    pts_s: float | None
    received_ns: int

    def __post_init__(self) -> None:
        if self.frame_id < 0 or self.received_ns < 0:
            raise ValueError("Frame identifiers and local times must be nonnegative")
        if self.pts_s is not None and not math.isfinite(self.pts_s):
            raise ValueError("Source PTS must be finite or unknown")


@dataclass(frozen=True, slots=True)
class DriveCommand:
    """Normalized request: -1 left, +1 right; throttle 0 stopped, 1 forward.

    This is not a wire packet or a claim of measured vehicle speed.
    """

    steering: float
    throttle: float
    created_ns: int
    expires_ns: int
    source_frame_id: int | None = None

    def __post_init__(self) -> None:
        if not math.isfinite(self.steering) or not -1 <= self.steering <= 1:
            raise ValueError("Steering must be finite and within [-1, 1]")
        if not math.isfinite(self.throttle) or not 0 <= self.throttle <= 1:
            raise ValueError("Throttle must be finite and within [0, 1]")
        if self.created_ns < 0 or self.expires_ns <= self.created_ns:
            raise ValueError("A command requires a positive monotonic lifetime")
        if self.source_frame_id is not None and self.source_frame_id < 0:
            raise ValueError("Source frame identifier must be nonnegative")

    def is_valid_at(self, now_ns: int) -> bool:
        return self.created_ns <= now_ns < self.expires_ns

    @classmethod
    def neutral(cls, now_ns: int, ttl_ns: int = 100_000_000) -> "DriveCommand":
        return cls(0.0, 0.0, now_ns, now_ns + ttl_ns)
