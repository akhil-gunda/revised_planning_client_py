"""Playing a planned trajectory on its own timestamps. No ROS, no Viser.

Between two trajectory states the joints are interpolated linearly, only so the motion looks
smooth: a controller interpolates them its own way.
"""

import bisect
from typing import Sequence, Tuple


class Playback:
    def __init__(self, times: Sequence[float], points: Sequence[Sequence[float]]):
        if len(times) != len(points) or not points:
            raise ValueError('a playback needs one time per trajectory state')
        self.times = [float(t) for t in times]
        self.points = [tuple(p) for p in points]
        self.time = self.times[0]
        self.playing = False

    @property
    def start(self) -> float:
        return self.times[0]

    @property
    def end(self) -> float:
        return self.times[-1]

    def play(self) -> None:
        """From where it is; from the start when it is at the end."""
        if self.end <= self.start:
            return  # nothing moves
        if self.time >= self.end:
            self.time = self.start
        self.playing = True

    def pause(self) -> None:
        self.playing = False

    def advance(self, elapsed: float, speed: float = 1.0, loop: bool = False) -> None:
        """``elapsed`` wall-clock seconds later. Without ``loop`` it stops at the end."""
        if not self.playing:
            return
        self.time += elapsed * speed
        if self.time < self.end:
            return
        if loop:
            self.time = self.start + (self.time - self.start) % (self.end - self.start)
        else:
            self.time = self.end
            self.playing = False

    def seek_state(self, index: int) -> None:
        self.time = self.times[max(0, min(index, len(self.times) - 1))]

    @property
    def state(self) -> int:
        """The last trajectory state already passed."""
        if self.time >= self.end:
            return len(self.times) - 1
        return max(0, bisect.bisect_right(self.times, self.time) - 1)

    def positions(self) -> Tuple[float, ...]:
        index = self.state
        if index >= len(self.points) - 1:
            return self.points[-1]
        span = self.times[index + 1] - self.times[index]
        fraction = (self.time - self.times[index]) / span if span > 0 else 0.0
        return tuple(a + fraction * (b - a) for a, b in zip(self.points[index], self.points[index + 1]))
