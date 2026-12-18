"""IPC-2152 / IPC-2221 trace width calculator and neck-down safety helper."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

MIL_TO_MM = 0.0254
OZ_TO_MIL_THICKNESS = 1.378


@dataclass(frozen=True)
class TraceWidthResult:
    """Result of an IPC-2152 trace width calculation."""

    width_mm: float
    width_mil: float
    area_mil2: float
    current_a: float
    delta_t_c: float
    copper_oz: float
    is_external: bool
    neck_down_width_mm: float | None = None


def calculate_ipc2152_width(
    current_a: float,
    delta_t_c: float = 10.0,
    copper_oz: float = 1.0,
    is_external: bool = True,
    min_width_mm: float = 0.25,
    max_pad_width_mm: float | None = None,
) -> TraceWidthResult:
    """Calculate minimum safe PCB trace width in mm using IPC-2221/2152 approximation.

    Formula:
        A (mil^2) = (I / (k * dT^b))^(1/c)
        W (mil)   = A / (T_oz * 1.378)
        W (mm)    = W (mil) * 0.0254
    """
    if current_a <= 0:
        return TraceWidthResult(
            width_mm=min_width_mm,
            width_mil=min_width_mm / MIL_TO_MM,
            area_mil2=0.0,
            current_a=current_a,
            delta_t_c=delta_t_c,
            copper_oz=copper_oz,
            is_external=is_external,
            neck_down_width_mm=None,
        )

    dt = max(delta_t_c, 1.0)
    oz = max(copper_oz, 0.5)

    k = 0.048 if is_external else 0.024
    b = 0.44
    c = 0.725

    area_mil2 = (current_a / (k * (dt**b))) ** (1.0 / c)
    width_mil = area_mil2 / (oz * OZ_TO_MIL_THICKNESS)
    width_mm = round(max(width_mil * MIL_TO_MM, min_width_mm), 3)

    neck_down = None
    if max_pad_width_mm is not None and max_pad_width_mm > 0 and width_mm > max_pad_width_mm:
        neck_down = round(max(min_width_mm, max_pad_width_mm * 0.9), 3)

    return TraceWidthResult(
        width_mm=width_mm,
        width_mil=round(width_mm / MIL_TO_MM, 2),
        area_mil2=round(area_mil2, 2),
        current_a=current_a,
        delta_t_c=dt,
        copper_oz=oz,
        is_external=is_external,
        neck_down_width_mm=neck_down,
    )


def load_motor_presets(data_path: Path) -> list[dict]:
    """Load motor and actuator current presets from JSON."""
    with data_path.open("r", encoding="utf-8") as f:
        payload = json.load(f)
    return payload.get("presets", [])
