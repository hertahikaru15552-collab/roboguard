"""Discrete-event reference at 1 ms. Shared schedule across closed-loop controllers."""
from collections import defaultdict
from copy import deepcopy
from dataclasses import asdict, dataclass, fields
import math


@dataclass(frozen=True)
class FaultConfig:
    start_ms: int = 250
    delay_ms: int = 0
    jitter_ms: int = 0
    loss_prob: float = 0.
    burst_start_ms: int = 1200
    burst_ms: int = 0
    reorder_prob: float = 0.
    replay_lag_ms: int = 12
    q_noise_rad: float = 0.
    dq_noise_rad_s: float = 0.
    tilt_offset_deg: float = 0.
    friction_coefficient: float = 0.
    payload_kg: float = 0.
    contact_stiffness_scale: float = 1.

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if type(value) not in (int,float) or not math.isfinite(value):
                raise ValueError(field.name)
            if field.type is int and type(value) is not int:
                raise ValueError(field.name)
        if min(self.start_ms,self.burst_start_ms,self.burst_ms,self.q_noise_rad,
               self.dq_noise_rad_s,self.payload_kg) < 0 or self.friction_coefficient < 0:
            raise ValueError("negative time/noise/mass or negative friction")
        if not (0 <= self.delay_ms <= 60 and 0 <= self.jitter_ms <= 60 and
                1 <= self.replay_lag_ms <= 60 and 0 <= self.loss_prob <= 1 and
                0 <= self.reorder_prob <= 1 and self.contact_stiffness_scale > 0 and
                abs(self.tilt_offset_deg) < 45):
            raise ValueError("invalid transport or table parameters")

    def normalized(self):
        return asdict(self)


def draw(seed, tick, lane):
    mask = 0xffffffff
    x = (seed ^ (0x9e3779b9*(tick+1)) ^ (0x85ebca6b*(lane+1))) & mask
    x = ((x ^ (x >> 16))*0x7feb352d) & mask
    x = ((x ^ (x >> 15))*0x846ca68b) & mask
    return ((x ^ (x >> 16))+.5)/2**32


@dataclass
class Packet:
    issue: int
    value: object
    replay: bool


class Injector:
    def __init__(self, config, seed):
        self.config, self.seed = config, seed
        self.pending = defaultdict(list)

    def noise(self, tick, axis, velocity=False):
        c = self.config
        if tick < c.start_ms:
            return 0.
        u = draw(self.seed,tick,(40 if velocity else 8)+axis)
        return (2*u-1)*math.sqrt(3)*(c.dq_noise_rad_s if velocity else c.q_noise_rad)

    def transmit(self, tick, value):
        c = self.config
        active = tick >= c.start_ms
        blackout = c.burst_start_ms <= tick < c.burst_start_ms+c.burst_ms
        if not blackout and not (active and draw(self.seed,tick,0) < c.loss_prob):
            delay = 0
            if active:
                jitter = int(draw(self.seed,tick,1)*(2*c.jitter_ms+1))-c.jitter_ms
                delay = max(0,min(60,c.delay_ms+jitter))
            self.pending[tick+delay].append(Packet(tick,deepcopy(value),False))
            if active and draw(self.seed,tick,2) < c.reorder_prob:
                arrival = tick+min(60,delay+c.replay_lag_ms)
                self.pending[arrival].append(Packet(tick,deepcopy(value),True))
        batch = self.pending.pop(tick, [])
        if batch and not blackout:
            return max(batch,key=lambda pkt:(pkt.replay,pkt.issue))
        return None
