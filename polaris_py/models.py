"""Data models for Polaris PCB parsing, classification, and routing."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class NetCategory(str, Enum):
    SIGNAL = "Signal"
    DATA_BUS = "Data/Address Bus"
    PROTOCOL_SPI = "Protocol: SPI"
    PROTOCOL_I2C = "Protocol: I2C"
    PROTOCOL_UART = "Protocol: UART"
    DIFF_PAIR = "Differential Pair"
    POWER = "Power"
    GROUND = "Ground (GND)"
    HIGH_CURRENT = "High-Current Motor/Load"
    LOGIC_CONTROL = "Driver Logic/Control"
    PHYSICAL_BUS = "Physical Bus"


class ViaPolicy(str, Enum):
    AUTO = "auto"
    MINIMAL = "minimal"
    BALANCED = "balanced"
    FLEXIBLE = "flexible"


@dataclass
class PadInfo:
    ref: str
    pad_number: str
    pin_name: str
    x: float
    y: float
    width: float
    height: float
    layers: list[str]
    net_id: int
    net_name: str
    is_tht: bool = False


@dataclass
class FootprintInfo:
    ref: str
    value: str
    footprint_name: str
    x: float
    y: float
    angle: float
    layer: str
    pads: list[PadInfo] = field(default_factory=list)
    locked: bool = False
    bbox_w: float = 4.0
    bbox_h: float = 4.0


@dataclass
class SegmentInfo:
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    layer: str
    net_id: int


@dataclass
class ViaInfo:
    x: float
    y: float
    size: float
    drill: float
    layers: list[str]
    net_id: int


@dataclass
class OutlineEdge:
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass
class NetClassRule:
    name: str
    track_width_mm: float = 0.25
    clearance_mm: float = 0.2
    via_size_mm: float = 0.6
    via_drill_mm: float = 0.3


@dataclass
class NetInfo:
    net_id: int
    name: str
    category: NetCategory = NetCategory.SIGNAL
    reason: str = "Default signal net"
    bus_group: str | None = None
    current_a: float = 0.0
    delta_t_c: float = 10.0
    track_width_mm: float = 0.25
    manual_track_width_mm: float | None = None
    neck_down_width_mm: float | None = None
    clearance_mm: float = 0.2
    via_size_mm: float = 0.6
    via_drill_mm: float = 0.3
    net_class: str = "Default"
    pads: list[PadInfo] = field(default_factory=list)
    preset_name: str | None = None
    via_policy: ViaPolicy = ViaPolicy.AUTO
    length_match_group: str | None = None
    length_tolerance_mm: float = 0.25


@dataclass
class BoardData:
    file_path: str
    footprints: list[FootprintInfo] = field(default_factory=list)
    nets: dict[int, NetInfo] = field(default_factory=dict)
    segments: list[SegmentInfo] = field(default_factory=list)
    vias: list[ViaInfo] = field(default_factory=list)
    outline: list[OutlineEdge] = field(default_factory=list)
    net_classes: dict[str, NetClassRule] = field(default_factory=dict)
    bbox: tuple[float, float, float, float] = (0.0, 0.0, 100.0, 100.0)
