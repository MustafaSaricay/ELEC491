"""Interface between the link server and the (future) autonomy stack.

The server calls `start`, then `step` every tick while a task runs, and
`cancel` on stop / e-stop / heartbeat loss. Plug the onboard stack (EKF,
Hybrid A*, Pure Pursuit, ported from parksim) in by implementing this class.
"""

from __future__ import annotations

from dataclasses import dataclass


class AutonomyError(Exception):
    """A task could not be started; the message is shown in the app."""


@dataclass
class Step:
    throttle: float = 0.0   # [-1, 1], + = forward
    steer: float = 0.0      # [-1, 1], + = left
    finished: bool = False
    error: str | None = None  # set -> task aborted, vehicle stops, error shown in the app


class Autonomy:
    """Placeholder until the onboard stack runs on the Pi: rejects park / summon."""

    available = False

    def start(self, task: str, target: list[float] | None) -> None:
        """task is "park" or "summon". target: [x_m, y_m, yaw_deg] (vehicle centre) or
        None, which for summon means the pose where the last park started."""
        raise AutonomyError(f"{task.capitalize()} is not available yet: the autonomy stack is not on the Pi.")

    def step(self, now: float) -> Step:
        return Step(finished=True)

    def cancel(self) -> None:
        pass

    def pose(self) -> list[float] | None:
        """Current vehicle-centre pose [x_m, y_m, yaw_deg], or None if not localized."""
        return None
