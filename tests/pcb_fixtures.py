"""Synthetic PCB test fixtures for Polaris automated tests."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from kiutils.board import Board
from kiutils.footprint import Footprint, Pad
from kiutils.items.brditems import Segment
from kiutils.items.common import Net, Position
from kiutils.items.gritems import GrRect


@dataclass(frozen=True)
class ScenarioSpec:
    key: str
    title: str
    description: str


SCENARIOS: list[ScenarioSpec] = [
    ScenarioSpec(
        key="stepper_cnc",
        title="1. Stepper CNC 2-Axis (DRV8825 + NEMA 17)",
        description="High-current motor coils (1A/1B/2A/2B), VMOT/GND + STEP/DIR logic.",
    ),
    ScenarioSpec(
        key="diff_pair_sync",
        title="2. High-Speed Diff Pair (USB + CAN + UART)",
        description="USB_D+/D- & CAN_P/N equal-length minimal-via pairs + flexible UART.",
    ),
    ScenarioSpec(
        key="parallel_bus_spi",
        title="3. Parallel 8-Bit Data Bus + SPI (MCU -> Display)",
        description="D0..D7 equal-length bus (simultaneous arrival) + SPI + 3V3/GND.",
    ),
    ScenarioSpec(
        key="congested_maze",
        title="4. Congested Multi-Via Maze (Obstacle Fallback)",
        description="F.Cu barriers force multi-via fallback on blocked nets; easy nets stay 0-1 via.",
    ),
    ScenarioSpec(
        key="bldc_foc",
        title="5. 3-Phase BLDC FOC Driver (DRV8301 + Hall)",
        description="High-current 3-phase U/V/W + length-matched Hall sensors + SPI.",
    ),
    ScenarioSpec(
        key="dual_hbridge_robot",
        title="6. Dual H-Bridge Robot (L298N + Encoders + I2C)",
        description="OUT1..OUT4 DC motors + I2C + Encoders + 12V/5V/GND.",
    ),
]


def _make_fp(
    ref: str,
    value: str,
    entry: str,
    x: float,
    y: float,
    pads: list[Pad],
) -> Footprint:
    fp = Footprint()
    fp.entryName = entry
    fp.properties = {"Reference": ref, "Value": value}
    fp.position = Position(X=x, Y=y)
    fp.pads = pads
    return fp


def _smd(num: str, x: float, y: float, w: float, h: float, net: Net) -> Pad:
    return Pad(
        number=num,
        type="smd",
        shape="rect",
        position=Position(X=x, Y=y),
        size=Position(X=w, Y=h),
        layers=["F.Cu"],
        net=net,
    )


def _tht(num: str, x: float, y: float, size: float, net: Net) -> Pad:
    return Pad(
        number=num,
        type="thru_hole",
        shape="circle",
        position=Position(X=x, Y=y),
        size=Position(X=size, Y=size),
        layers=["*.Cu"],
        net=net,
    )


def build_scenario_pcb(key: str, output_dir: Path) -> Path:
    """Create a .kicad_pcb file for the given scenario key and return its path."""
    output_dir.mkdir(parents=True, exist_ok=True)
    pcb_path = output_dir / f"scenario_{key}.kicad_pcb"

    b = Board.create_new()

    if key == "stepper_cnc":
        nets = [
            Net(0, ""), Net(1, "VMOT"), Net(2, "GND"),
            Net(3, "X_1A"), Net(4, "X_1B"), Net(5, "X_2A"), Net(6, "X_2B"),
            Net(7, "STEP_X"), Net(8, "DIR_X"), Net(9, "EN_N"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=75, Y=50), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "DRV8825", "Package_QFN:DRV8825", 22, 25, [
            _smd("1", -4, -5, 0.8, 0.8, nets[1]),
            _smd("2", -4, -3, 0.8, 0.8, nets[2]),
            _smd("3", -4, -1, 0.8, 0.8, nets[3]),
            _smd("4", -4, 1, 0.8, 0.8, nets[4]),
            _smd("5", -4, 3, 0.8, 0.8, nets[5]),
            _smd("6", -4, 5, 0.8, 0.8, nets[6]),
            _smd("7", 4, -2, 0.6, 0.6, nets[7]),
            _smd("8", 4, 0, 0.6, 0.6, nets[8]),
            _smd("9", 4, 2, 0.6, 0.6, nets[9]),
        ])
        j1 = _make_fp("J1", "NEMA17_X", "Connector_PinHeader:PinHeader_1x04", 10, 25, [
            _tht("1", 0, -4.5, 1.7, nets[3]),
            _tht("2", 0, -1.5, 1.7, nets[4]),
            _tht("3", 0, 1.5, 1.7, nets[5]),
            _tht("4", 0, 4.5, 1.7, nets[6]),
        ])
        j2 = _make_fp("J2", "PWR_24V", "Connector_PinHeader:PinHeader_1x02", 10, 8, [
            _tht("1", -2, 0, 1.8, nets[1]),
            _tht("2", 2, 0, 1.8, nets[2]),
        ])
        u2 = _make_fp("U2", "STM32F103", "Package_QFP:LQFP-48", 55, 25, [
            _smd("1", -5, -4, 0.5, 0.5, nets[7]),
            _smd("2", -5, -2, 0.5, 0.5, nets[8]),
            _smd("3", -5, 0, 0.5, 0.5, nets[9]),
            _smd("4", -5, 4, 0.5, 0.5, nets[2]),
        ])
        b.footprints = [u1, j1, j2, u2]

    elif key == "diff_pair_sync":
        nets = [
            Net(0, ""), Net(1, "USB_D+"), Net(2, "USB_D-"),
            Net(3, "CAN_P"), Net(4, "CAN_N"),
            Net(5, "UART_TX"), Net(6, "UART_RX"), Net(7, "GND"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=70, Y=45), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "STM32F405", "Package_QFP:LQFP-64", 16, 22, [
            _smd("1", 5, -6, 0.5, 0.5, nets[1]),
            _smd("2", 5, -4, 0.5, 0.5, nets[2]),
            _smd("3", 5, 0, 0.5, 0.5, nets[3]),
            _smd("4", 5, 2, 0.5, 0.5, nets[4]),
            _smd("5", 5, 6, 0.5, 0.5, nets[5]),
            _smd("6", 5, 8, 0.5, 0.5, nets[6]),
            _smd("7", -5, 0, 0.6, 0.6, nets[7]),
        ])
        j1 = _make_fp("J1", "USB_C", "Connector_USB:USB_C", 54, 12, [
            _smd("1", -3, -1, 0.6, 0.6, nets[1]),
            _smd("2", -3, 3, 0.6, 0.6, nets[2]),
            _tht("3", 2, 0, 1.5, nets[7]),
        ])
        j2 = _make_fp("J2", "CAN_BUS", "Connector_PinHeader:PinHeader_1x03", 54, 26, [
            _tht("1", 0, -2.5, 1.5, nets[3]),
            _tht("2", 0, 2.5, 1.5, nets[4]),
            _tht("3", 0, 5.5, 1.5, nets[7]),
        ])
        j3 = _make_fp("J3", "UART_DBG", "Connector_PinHeader:PinHeader_1x02", 42, 38, [
            _tht("1", -2, 0, 1.5, nets[5]),
            _tht("2", 2, 0, 1.5, nets[6]),
        ])
        b.footprints = [u1, j1, j2, j3]

    elif key == "parallel_bus_spi":
        nets = [
            Net(0, ""),
            Net(1, "D0"), Net(2, "D1"), Net(3, "D2"), Net(4, "D3"),
            Net(5, "D4"), Net(6, "D5"), Net(7, "D6"), Net(8, "D7"),
            Net(9, "SPI_SCK"), Net(10, "SPI_MOSI"), Net(11, "SPI_CS"),
            Net(12, "3V3"), Net(13, "GND"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=80, Y=55), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "ESP32-S3", "Package_QFN:QFN-56", 18, 28, [
            _smd(str(i + 1), 5, -10.5 + i * 2.2, 0.5, 0.5, nets[i + 1])
            for i in range(8)
        ] + [
            _smd("9", 5, 9.0, 0.5, 0.5, nets[9]),
            _smd("10", 5, 11.0, 0.5, 0.5, nets[10]),
            _smd("11", 5, 13.0, 0.5, 0.5, nets[11]),
            _smd("12", -5, -4, 0.7, 0.7, nets[12]),
            _smd("13", -5, 4, 0.7, 0.7, nets[13]),
        ])
        j1 = _make_fp("J1", "TFT_8BIT", "Connector_PinHeader:PinHeader_1x10", 62, 22, [
            _tht(str(i + 1), 0, -10.5 + i * 2.54, 1.4, nets[i + 1])
            for i in range(8)
        ] + [
            _tht("9", 4, -5, 1.5, nets[12]),
            _tht("10", 4, 5, 1.5, nets[13]),
        ])
        u2 = _make_fp("U2", "W25Q128", "Package_SO:SOIC-8", 46, 44, [
            _smd("1", -3, -2, 0.6, 0.6, nets[9]),
            _smd("2", -3, 0, 0.6, 0.6, nets[10]),
            _smd("3", -3, 2, 0.6, 0.6, nets[11]),
            _smd("4", 3, -2, 0.6, 0.6, nets[12]),
            _smd("5", 3, 2, 0.6, 0.6, nets[13]),
        ])
        b.footprints = [u1, j1, u2]

    elif key == "congested_maze":
        nets = [
            Net(0, ""),
            Net(1, "FAST_SIG"),
            Net(2, "FLEX_SIG_A"),
            Net(3, "FLEX_SIG_B"),
            Net(4, "BARRIER_1"),
            Net(5, "BARRIER_2"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=60, Y=40), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "LEFT_IC", "Package_SO:SOIC-8", 12, 20, [
            _smd("1", 0, -8, 0.7, 0.7, nets[1]),
            _smd("2", 0, 0, 0.7, 0.7, nets[2]),
            _smd("3", 0, 6, 0.7, 0.7, nets[3]),
        ])
        u2 = _make_fp("U2", "RIGHT_IC", "Package_SO:SOIC-8", 48, 20, [
            _smd("1", 0, -8, 0.7, 0.7, nets[1]),
            _smd("2", 0, 0, 0.7, 0.7, nets[2]),
            _smd("3", 0, 6, 0.7, 0.7, nets[3]),
        ])
        b.footprints = [u1, u2]
        # Vertical F.Cu barrier walls that block FLEX_SIG_A & FLEX_SIG_B on F.Cu,
        # forcing multi-via transitions to B.Cu and back, while FAST_SIG at y=12 is clear!
        b.traceItems = [
            Segment(start=Position(X=26, Y=13), end=Position(X=26, Y=39), width=0.6, layer="F.Cu", net=4),
            Segment(start=Position(X=34, Y=13), end=Position(X=34, Y=39), width=0.6, layer="F.Cu", net=5),
            Segment(start=Position(X=30, Y=18), end=Position(X=30, Y=32), width=0.6, layer="B.Cu", net=4),
        ]

    elif key == "bldc_foc":
        nets = [
            Net(0, ""), Net(1, "PVDD"), Net(2, "GND"),
            Net(3, "PHASE_A"), Net(4, "PHASE_B"), Net(5, "PHASE_C"),
            Net(6, "HALL_A"), Net(7, "HALL_B"), Net(8, "HALL_C"),
            Net(9, "SPI_SCK"), Net(10, "SPI_MOSI"), Net(11, "SPI_CS"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=80, Y=55), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "DRV8301", "Package_QFP:HTSSOP-56", 25, 22, [
            _smd("1", -6, -6, 0.8, 0.8, nets[1]),
            _smd("2", -6, -3, 0.8, 0.8, nets[2]),
            _smd("3", -6, 0, 0.8, 0.8, nets[3]),
            _smd("4", -6, 3, 0.8, 0.8, nets[4]),
            _smd("5", -6, 6, 0.8, 0.8, nets[5]),
            _smd("6", 6, -3, 0.5, 0.5, nets[9]),
            _smd("7", 6, 0, 0.5, 0.5, nets[10]),
            _smd("8", 6, 3, 0.5, 0.5, nets[11]),
        ])
        j1 = _make_fp("J1", "BLDC_3PH", "Connector_PinHeader:PinHeader_1x03", 10, 22, [
            _tht("1", 0, -4, 2.0, nets[3]),
            _tht("2", 0, 0, 2.0, nets[4]),
            _tht("3", 0, 4, 2.0, nets[5]),
        ])
        u2 = _make_fp("U2", "STM32G431", "Package_QFP:LQFP-48", 55, 22, [
            _smd("1", -5, -3, 0.5, 0.5, nets[9]),
            _smd("2", -5, 0, 0.5, 0.5, nets[10]),
            _smd("3", -5, 3, 0.5, 0.5, nets[11]),
            _smd("4", 5, -3, 0.5, 0.5, nets[6]),
            _smd("5", 5, 0, 0.5, 0.5, nets[7]),
            _smd("6", 5, 3, 0.5, 0.5, nets[8]),
        ])
        j2 = _make_fp("J2", "HALL_SENS", "Connector_PinHeader:PinHeader_1x04", 70, 42, [
            _tht("1", -4, 0, 1.5, nets[6]),
            _tht("2", -1, 0, 1.5, nets[7]),
            _tht("3", 2, 0, 1.5, nets[8]),
            _tht("4", 5, 0, 1.5, nets[2]),
        ])
        b.footprints = [u1, j1, u2, j2]

    else:  # dual_hbridge_robot
        nets = [
            Net(0, ""), Net(1, "12V"), Net(2, "5V"), Net(3, "GND"),
            Net(4, "OUT1"), Net(5, "OUT2"), Net(6, "OUT3"), Net(7, "OUT4"),
            Net(8, "IN1"), Net(9, "IN2"), Net(10, "SDA"), Net(11, "SCL"),
        ]
        b.nets = nets
        b.graphicItems.append(GrRect(start=Position(X=0, Y=0), end=Position(X=75, Y=50), layer="Edge.Cuts"))
        u1 = _make_fp("U1", "L298N", "Package_TO_SOT_THT:Multiwatt-15", 22, 20, [
            _tht("1", -6, -4, 1.6, nets[1]),
            _tht("2", -6, 0, 1.6, nets[3]),
            _tht("3", -6, 4, 1.6, nets[4]),
            _tht("4", -3, 4, 1.6, nets[5]),
            _tht("5", 0, 4, 1.6, nets[6]),
            _tht("6", 3, 4, 1.6, nets[7]),
            _tht("7", 6, -2, 1.4, nets[8]),
            _tht("8", 6, 2, 1.4, nets[9]),
        ])
        j1 = _make_fp("J1", "MOTORS", "Connector_PinHeader:PinHeader_1x04", 10, 38, [
            _tht("1", -4, 0, 1.7, nets[4]),
            _tht("2", -1.5, 0, 1.7, nets[5]),
            _tht("3", 1.5, 0, 1.7, nets[6]),
            _tht("4", 4, 0, 1.7, nets[7]),
        ])
        u2 = _make_fp("U2", "ATMEGA328", "Package_QFP:TQFP-32", 52, 22, [
            _smd("1", -4, -2, 0.5, 0.5, nets[8]),
            _smd("2", -4, 2, 0.5, 0.5, nets[9]),
            _smd("3", 4, -2, 0.5, 0.5, nets[10]),
            _smd("4", 4, 2, 0.5, 0.5, nets[11]),
            _smd("5", 0, -4, 0.6, 0.6, nets[2]),
            _smd("6", 0, 4, 0.6, 0.6, nets[3]),
        ])
        j2 = _make_fp("J2", "I2C_IMU", "Connector_PinHeader:PinHeader_1x04", 66, 38, [
            _tht("1", -3, 0, 1.4, nets[2]),
            _tht("2", -1, 0, 1.4, nets[3]),
            _tht("3", 1, 0, 1.4, nets[10]),
            _tht("4", 3, 0, 1.4, nets[11]),
        ])
        b.footprints = [u1, j1, u2, j2]

    b.to_file(str(pcb_path))
    return pcb_path
