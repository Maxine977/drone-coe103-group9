"""Canonical mission encoding shared by upload, readback and JSON files (SI)."""
from __future__ import annotations
from dataclasses import dataclass, asdict
import math
import struct
from .protocol import crc16

def quantize(value: float, scale: int) -> int:
    if not math.isfinite(value): raise ValueError('Mission values must be finite')
    return int(math.copysign(math.floor(abs(value)*scale+.5),value))

@dataclass(frozen=True)
class Mission:
    waypoints: tuple[tuple[float,float,float], ...] = ((5,0,1),(5,3.5,1),(0,3.5,1),(0,0,1))
    cruise_height: float = 1.
    speed: float = .4
    acceleration: float = .3
    dwell: float = 2
    fence: float = 6
    timeout: float = 240
    arrival_radius: float = .25
    arrival_speed: float = .12

    def validate(self):
        if not 1 <= len(self.waypoints) <= 16: raise ValueError('Mission requires 1..16 waypoints')
        bounds = ((self.cruise_height,.15,2),(self.speed,.02,.4),(self.acceleration,.05,1),
                  (self.dwell,.5,10),(self.fence,.5,10),(self.timeout,10,900),
                  (self.arrival_radius,.01,1),(self.arrival_speed,.01,.4))
        if any(not math.isfinite(v) or not lo <= v <= hi for v,lo,hi in bounds):
            raise ValueError('Mission header outside firmware limits')
        for v in (self.arrival_radius, self.arrival_speed):
            if not math.isclose(v * 100, round(v * 100), abs_tol=1e-8):
                raise ValueError('Arrival limits require whole cm and cm/s')
        previous, length = (0,0), 0
        for point in self.waypoints:
            if len(point)!=3 or not all(math.isfinite(v) for v in point): raise ValueError('Invalid waypoint')
            x,y,z = point
            if abs(x)>self.fence-.25 or abs(y)>self.fence-.25 or not .15<=z<=2: raise ValueError('Waypoint outside fence/height limits')
            distance = math.hypot(x-previous[0],y-previous[1])
            if distance < .05: raise ValueError('Consecutive horizontal waypoints must be at least 5 cm apart')
            length += distance; previous = (x,y)
        length += math.hypot(*previous)
        if length>100 or self.timeout<=length/self.speed+len(self.waypoints)*self.dwell+5:
            raise ValueError('Mission timeout too short, or total path exceeds 100 m')

    def header(self) -> bytes:
        self.validate()
        radius, speed = quantize(self.arrival_radius,100), quantize(self.arrival_speed,100)
        # The original 14-byte wire format always represents 40 cm and 10 cm/s.
        extended = (radius,speed) != (40,10)
        header = struct.pack('<BB6H',len(self.waypoints),radius if extended else 0,
                             quantize(self.cruise_height,1000),quantize(self.speed,1000),
                             quantize(self.acceleration,1000),quantize(self.dwell,1000),
                             quantize(self.fence,100),quantize(self.timeout,1))
        return header + bytes([speed]) if extended else header

    def point(self, index: int) -> bytes:
        return struct.pack('<Biih',index,*(quantize(v,1000) for v in self.waypoints[index]))

    def canonical(self) -> bytes:
        return self.header()+b''.join(self.point(n) for n in range(len(self.waypoints)))

    def checksum(self) -> int: return crc16(self.canonical())

    def to_dict(self): return asdict(self)

    @classmethod
    def from_dict(cls, data):
        m = cls(**{**data,'waypoints':tuple(tuple(p) for p in data['waypoints'])})
        m.validate(); return m

    @classmethod
    def from_wire(cls, header, points):
        if len(header) not in (14,15): raise ValueError('Bad mission header size')
        count,radius,h,s,a,d,f,t = struct.unpack_from('<BB6H',header)
        if count != len(points): raise ValueError('Bad mission count')
        if len(header)==14:
            if radius: raise ValueError('Reserved mission byte must be zero')
            radius, speed = 40, 10
        else:
            speed = header[14]
            if (radius,speed)==(40,10): raise ValueError('Noncanonical mission header')
        waypoints = []
        for n, p in enumerate(points):
            index,x,y,z = struct.unpack('<Biih',p)
            if index != n: raise ValueError('Out-of-order mission readback')
            waypoints.append((x/1000,y/1000,z/1000))
        m = cls(tuple(waypoints),h/1000,s/1000,a/1000,d/1000,f/100,t,radius/100,speed/100)
        m.validate(); return m
