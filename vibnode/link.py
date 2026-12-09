"""Serial link fault injector.

Sits between node and gateway. Per byte, with a seeded RNG:
  - drop the byte with probability drop_rate
  - flip one random bit with probability byte_error_rate
It can also deterministically corrupt the first byte of the next N frames
(used to test command retries). Every damaged byte's position in the input
stream is logged, which gives the ground truth for which frames a perfect
receiver could still recover.
"""
from __future__ import annotations

import random


class LinkEmulator:
    def __init__(self, byte_error_rate: float = 0.0, drop_rate: float = 0.0,
                 seed: int = 0, corrupt_next_frames: int = 0):
        self.byte_error_rate = byte_error_rate
        self.drop_rate = drop_rate
        self.rng = random.Random(seed)
        self.corrupt_next_frames = corrupt_next_frames
        self.offset = 0                 # position in the input stream
        self.damaged: list[int] = []    # input positions of dropped or corrupted bytes
        self._at_frame_start = True

    def apply(self, data: bytes) -> bytes:
        out = bytearray()
        random_faults = self.byte_error_rate > 0 or self.drop_rate > 0
        for b in data:
            pos = self.offset
            self.offset += 1
            frame_start = self._at_frame_start
            self._at_frame_start = (b == 0)

            if self.corrupt_next_frames > 0 and frame_start and b != 0:
                self.corrupt_next_frames -= 1
                self.damaged.append(pos)
                out.append(b ^ 0x5A if b ^ 0x5A else b ^ 0xA5)
                continue
            if random_faults:
                r = self.rng.random()
                if r < self.drop_rate:
                    self.damaged.append(pos)
                    continue
                if r < self.drop_rate + self.byte_error_rate:
                    self.damaged.append(pos)
                    out.append(b ^ (1 << self.rng.randrange(8)))
                    continue
            out.append(b)
        return bytes(out)
