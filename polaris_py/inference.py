"""4-Tier Net Classification & Part-Aware Inference Engine."""

from __future__ import annotations

import json
import re
from collections import defaultdict
from pathlib import Path

from polaris_py.ipc2152 import calculate_ipc2152_width
from polaris_py.models import (
    BoardData,
    FootprintInfo,
    NetCategory,
    NetInfo,
    PadInfo,
    ViaPolicy,
)

_BUS_PATTERN = re.compile(r"^([A-Za-z_]+?)(?:\[(\d+)\]|_?(\d+))$")
_DIFF_P_PATTERN = re.compile(r"^(.+?)(?:_P|\+|_DP)$", re.IGNORECASE)
_DIFF_N_PATTERN = re.compile(r"^(.+?)(?:_N|-|_DN)$", re.IGNORECASE)

_POWER_KEYWORDS = (
    "VCC", "VDD", "VEE",
    "3V3", "3.3V", "5V", "12V", "24V", "36V", "48V", "VBAT", "VMOT", "VM", "VS", "VIN", "VBUS",
)
_MOTOR_KEYWORDS = (
    "MOT", "MOTOR", "STEPPER", "SERVO", "BLDC", "PHASE", "COIL", "SOLENOID", "VALVE",
    "OUT1", "OUT2", "OUT3", "OUT4", "1A", "1B", "2A", "2B", "OA1", "OA2", "OB1", "OB2",
)
_SPI_KEYWORDS = ("MOSI", "MISO", "SCK", "SCLK", "CS", "NSS", "SS", "SDI", "SDO")
_I2C_KEYWORDS = ("SDA", "SCL")
_UART_KEYWORDS = ("TX", "RX", "TXD", "RXD", "UART_TX", "UART_RX")
_CLOCK_KEYWORDS = ("CLK", "CLOCK", "XTAL", "OSC", "HSE", "LSE", "MCLK", "PCLK")

_VSS_TOKEN_RE = re.compile(r"^(?:[ADPMSE]?VSS[ADPM0-9]*|VSSIO|VSSCORE)$")
_GROUND_EXACT_ALNUM = {"0V", "0VDC", "EARTH", "CHASSIS", "SHIELD", "MASS", "MASSE"}
_GROUND_EXACT_STRIPPED = {"0V", "0_V", "0VDC", "V0", "PE", "FG", "RTN", "RETURN"}
_RTN_CONTEXT_TOKENS = {
    "PWR", "POWER", "DC", "BAT", "BATT", "VBAT", "VIN", "V", "0V",
    "SUPPLY", "MAIN", "SYS", "BUS", "MOT", "MOTOR", "12V", "24V", "5V", "3V3", "48V", "36V",
}
_COM_CONTEXT_TOKENS = {"PWR", "POWER", "DC", "0V", "SUPPLY", "NEG"}
_NEG_CONTEXT_TOKENS = {"PWR", "POWER", "DC", "BAT", "BATT", "VBAT", "VIN", "SUPPLY", "V", "MAIN"}
_POS_SUPPLY_TOKEN_RE = re.compile(
    r"^(?:[ADPM]?(?:VCC|VDD)[A-Z0-9]*|PVDD|VCCIO|VDDIO|VCCA|VDDA|VCCD|VDDD|"
    r"3V3|3\.3V|5V|12V|24V|36V|48V|VIN|VBAT|VBUS|VMOT|PVIN|AVCC|DVCC|AVDD|DVDD)$"
)
_NEG_RAIL_GROUND_RE = re.compile(
    r"^(?:V-|VIN-|VBAT-|BAT-|BATT-|PWR-|POWER-|DC-|DCIN-|SUPPLY-|VCC-|VDD-|5V-|3V3-|3\.3V-|12V-|24V-|36V-|48V-|VBUS-|VMOT-|VS-)$"
)


def is_ground_name(name: str) -> bool:
    """Return True if a net name represents a ground/reference return net."""
    upper = name.upper().strip()
    if not upper:
        return False
    stripped = upper.lstrip("/+~")
    alnum_tokens = [t for t in re.split(r"[^A-Z0-9]+", upper) if t]
    pm_tokens = [t for t in re.split(r"[^A-Z0-9+\-]+", upper) if t]

    if "GND" in upper or "GROUND" in upper:
        return True
    if any(_VSS_TOKEN_RE.fullmatch(tok) for tok in alnum_tokens):
        return True
    if any(tok in _GROUND_EXACT_ALNUM for tok in alnum_tokens):
        return True
    if stripped in _GROUND_EXACT_STRIPPED:
        return True
    if ("RTN" in alnum_tokens or "RETURN" in alnum_tokens) and any(
        tok in _RTN_CONTEXT_TOKENS for tok in alnum_tokens
    ):
        return True
    if ("COM" in alnum_tokens or "COMMON" in alnum_tokens) and any(
        tok in _COM_CONTEXT_TOKENS for tok in alnum_tokens
    ):
        return True
    if _NEG_RAIL_GROUND_RE.fullmatch(stripped) or any(
        _NEG_RAIL_GROUND_RE.fullmatch(tok) for tok in pm_tokens
    ):
        return True
    if "NEG" in alnum_tokens and any(tok in _NEG_CONTEXT_TOKENS for tok in alnum_tokens):
        return True
    return False


def _is_positive_supply_tokens(tokens: list[str]) -> bool:
    return any(_POS_SUPPLY_TOKEN_RE.fullmatch(tok) for tok in tokens)


def detect_ground_net(net: NetInfo) -> tuple[bool, str]:
    """Detect ground nets by net name and connected pad pin names."""
    upper = net.name.upper().strip()
    alnum_tokens = [t for t in re.split(r"[^A-Z0-9]+", upper) if t]
    is_auto_name = upper.startswith(("NET-(", "UNCONNECTED-("))
    name_has_explicit_gnd = (
        "GND" in upper
        or "GROUND" in upper
        or any(tok in _GROUND_EXACT_ALNUM for tok in alnum_tokens)
    )

    has_explicit_gnd_pin = False
    has_vss_pin = False
    has_pos_supply_pin = False
    for pad in net.pads:
        pin_u = (pad.pin_name or "").upper().strip()
        if not pin_u:
            continue
        pin_tokens = [t for t in re.split(r"[^A-Z0-9]+", pin_u) if t]
        if (
            "GND" in pin_u
            or "GROUND" in pin_u
            or any(tok in _GROUND_EXACT_ALNUM for tok in pin_tokens)
        ):
            has_explicit_gnd_pin = True
        if any(_VSS_TOKEN_RE.fullmatch(tok) for tok in pin_tokens):
            has_vss_pin = True
        if _is_positive_supply_tokens(pin_tokens):
            has_pos_supply_pin = True

    if not is_auto_name and is_ground_name(net.name):
        return True, "Tier 1: Ground net"
    if is_auto_name:
        if name_has_explicit_gnd or has_explicit_gnd_pin:
            return True, "Tier 1: Ground net (auto-named / GND pin)"
        if (is_ground_name(net.name) or has_vss_pin) and not has_pos_supply_pin:
            return True, "Tier 1: Ground net (VSS/ground alias)"
        return False, ""
    if has_explicit_gnd_pin and not _is_positive_supply_tokens(alnum_tokens):
        return True, "Tier 1: Ground net (connected to GND pin)"
    return False, ""


def is_ground_net(net: NetInfo) -> bool:
    """Return True if a NetInfo is classified as Ground or looks like Ground before classification."""
    if net.category == NetCategory.GROUND:
        return True
    if net.category == NetCategory.SIGNAL and net.reason == "Default signal net":
        return detect_ground_net(net)[0]
    return False


class InferenceEngine:
    """Applies 4-tier classification and IPC-2152 sizing to a parsed KiCad board."""

    def __init__(self, ic_db_path: Path, motor_presets_path: Path) -> None:
        with ic_db_path.open("r", encoding="utf-8") as f:
            self.ic_drivers: list[dict] = json.load(f).get("drivers", [])
        with motor_presets_path.open("r", encoding="utf-8") as f:
            self.motor_presets: dict[str, dict] = {
                p["name"]: p for p in json.load(f).get("presets", [])
            }

    def classify_board(
        self,
        board: BoardData,
        copper_oz: float = 1.0,
        default_delta_t_c: float = 10.0,
        min_width_mm: float | None = None,
    ) -> None:
        """Run Tiers 1 -> 2 -> 3 classification on all nets in board."""
        # Tier 1: Regex & keyword matching
        self._apply_tier1_naming(board)

        # Tier 2: KiCad Net Class inheritance (already loaded in parser, ensure minimum width)
        for net in board.nets.values():
            if net.net_id == 0 or not net.name:
                continue
            if net.net_class != "Default":
                net.reason += f" | NetClass '{net.net_class}'"

        # Tier 3A: Part-Aware IC Driver Inference
        self._apply_tier3_ic_drivers(board, copper_oz, default_delta_t_c)

        # Tier 3B: Physical Bus detection (3+ adjacent pads between same two components)
        self._apply_tier3_physical_buses(board)

        # Finalize IPC-2152 widths for any high-current or power nets not yet sized
        for net in board.nets.values():
            if net.net_id == 0 or not net.name:
                continue
            if net.current_a > 0:
                min_pad = self._min_pad_dimension(net.pads)
                res = calculate_ipc2152_width(
                    current_a=net.current_a,
                    delta_t_c=net.delta_t_c,
                    copper_oz=copper_oz,
                    min_width_mm=net.track_width_mm,
                    max_pad_width_mm=min_pad,
                )
                net.track_width_mm = res.width_mm
                net.neck_down_width_mm = res.neck_down_width_mm

        self._assign_via_and_length_policies(board)

        if min_width_mm is not None:
            self.recalculate_widths(board, copper_oz=copper_oz, min_width_mm=min_width_mm)

    def recalculate_widths(
        self,
        board: BoardData,
        copper_oz: float = 1.0,
        min_width_mm: float = 0.2,
    ) -> None:
        """Recalculate trace widths for all nets respecting manual overrides, NetClass, IPC-2152, and min_width_mm."""
        for net in board.nets.values():
            if net.net_id == 0 or not net.name:
                continue
            min_pad = self._min_pad_dimension(net.pads)
            if net.manual_track_width_mm is not None:
                eff_w = round(max(net.manual_track_width_mm, min_width_mm), 3)
                net.track_width_mm = eff_w
                net.neck_down_width_mm = (
                    round(max(min_width_mm, min_pad * 0.9), 3)
                    if (min_pad is not None and min_pad > 0 and eff_w > min_pad)
                    else None
                )
                continue

            rule = board.net_classes.get(net.net_class)
            net_floor = (
                max(rule.track_width_mm, min_width_mm)
                if (net.net_class != "Default" and rule is not None)
                else min_width_mm
            )
            if net.current_a > 0:
                res = calculate_ipc2152_width(
                    current_a=net.current_a,
                    delta_t_c=net.delta_t_c,
                    copper_oz=copper_oz,
                    min_width_mm=net_floor,
                    max_pad_width_mm=min_pad,
                )
                net.track_width_mm = res.width_mm
                net.neck_down_width_mm = res.neck_down_width_mm
            else:
                net.track_width_mm = round(net_floor, 3)
                net.neck_down_width_mm = None

    @staticmethod
    def _assign_via_and_length_policies(board: BoardData) -> None:
        """Assign default via policy and simultaneous-signal length matching groups."""
        for net in board.nets.values():
            if net.net_id == 0 or not net.name:
                continue
            tokens = {t for t in re.split(r"[^A-Z0-9]+", net.name.upper()) if t}
            is_clock = any(kw in tokens for kw in _CLOCK_KEYWORDS)
            if is_clock and "High-Speed/Clock" not in net.reason:
                net.reason += " | High-Speed/Clock (minimal via)"

            if net.via_policy == ViaPolicy.AUTO:
                if is_clock or net.category in (
                    NetCategory.HIGH_CURRENT,
                    NetCategory.POWER,
                    NetCategory.DIFF_PAIR,
                    NetCategory.DATA_BUS,
                ):
                    net.via_policy = ViaPolicy.MINIMAL
                elif net.category in (
                    NetCategory.PROTOCOL_SPI,
                    NetCategory.PHYSICAL_BUS,
                    NetCategory.GROUND,
                ):
                    net.via_policy = ViaPolicy.BALANCED
                else:
                    net.via_policy = ViaPolicy.FLEXIBLE

            if net.length_match_group is None and net.bus_group:
                if net.category in (NetCategory.DIFF_PAIR, NetCategory.DATA_BUS):
                    net.length_match_group = net.bus_group

    def apply_manual_override(
        self,
        net: NetInfo,
        category: NetCategory | None = None,
        preset_name: str | None = None,
        current_a: float | None = None,
        delta_t_c: float | None = None,
        copper_oz: float = 1.0,
        via_policy: ViaPolicy | None = None,
        length_match_group: str | None = None,
        track_width_mm: float | None = None,
        min_width_mm: float = 0.2,
    ) -> None:
        """Tier 4: Interactive UI override for a specific net."""
        if category is not None:
            net.category = category
            if net.reason == "Default signal net":
                net.reason = f"Manual override ({net.category.value})"
        if via_policy is not None:
            net.via_policy = via_policy
        if length_match_group is not None:
            cleaned = length_match_group.strip()
            net.length_match_group = cleaned if cleaned else None
        if preset_name and preset_name in self.motor_presets:
            preset = self.motor_presets[preset_name]
            net.preset_name = preset_name
            net.current_a = float(preset["typical_current_a"])
            net.delta_t_c = float(preset["delta_t_c"])
            net.category = NetCategory.HIGH_CURRENT
            net.reason = f"Manual preset: {preset_name}"
        if current_a is not None:
            net.current_a = max(0.0, float(current_a))
        if delta_t_c is not None:
            net.delta_t_c = max(1.0, float(delta_t_c))
        if track_width_mm is not None:
            net.manual_track_width_mm = float(track_width_mm)
            eff_w = round(max(float(track_width_mm), min_width_mm), 3)
            net.track_width_mm = eff_w
            min_pad = self._min_pad_dimension(net.pads)
            net.neck_down_width_mm = (
                round(max(min_width_mm, min_pad * 0.9), 3)
                if (min_pad is not None and min_pad > 0 and eff_w > min_pad)
                else None
            )
            if preset_name is None and current_a is None and delta_t_c is None:
                net.reason = f"Manual width override ({eff_w:.2f} mm)"
        elif current_a is not None or delta_t_c is not None or preset_name is not None:
            net.manual_track_width_mm = None
            min_pad = self._min_pad_dimension(net.pads)
            res = calculate_ipc2152_width(
                current_a=net.current_a,
                delta_t_c=net.delta_t_c,
                copper_oz=copper_oz,
                min_width_mm=min_width_mm,
                max_pad_width_mm=min_pad,
            )
            net.track_width_mm = res.width_mm
            net.neck_down_width_mm = res.neck_down_width_mm
            if preset_name is None:
                net.reason = f"Manual override ({net.current_a:.2f}A, dT={net.delta_t_c:.0f}C)"

    @staticmethod
    def _min_pad_dimension(pads: list[PadInfo]) -> float | None:
        dims = [min(p.width, p.height) for p in pads if p.width > 0 and p.height > 0]
        return min(dims) if dims else None

    def _apply_tier1_naming(self, board: BoardData) -> None:
        bus_candidates: dict[str, list[NetInfo]] = defaultdict(list)
        diff_p: dict[str, NetInfo] = {}
        diff_n: dict[str, NetInfo] = {}

        for net in board.nets.values():
            if net.net_id == 0 or not net.name:
                continue
            upper = net.name.upper().strip()
            tokens = [t for t in re.split(r"[^A-Z0-9+\-]+", upper) if t]

            # Ground (checked before Power so GND/VSS/0V/earth/RTN stay distinct)
            is_gnd, gnd_reason = detect_ground_net(net)
            if is_gnd:
                net.category = NetCategory.GROUND
                net.reason = gnd_reason
                net.current_a = 1.0
                net.delta_t_c = 10.0
                continue

            # Power
            if any(kw == tok or (len(kw) >= 3 and kw in upper) for tok in tokens for kw in _POWER_KEYWORDS):
                net.category = NetCategory.POWER
                net.reason = "Tier 1: Power keyword"
                if "VMOT" in upper or "24V" in upper or "12V" in upper:
                    net.current_a = 2.0
                    net.delta_t_c = 15.0
                else:
                    net.current_a = 1.0
                    net.delta_t_c = 10.0
                continue

            # High-Current Motor / Actuator
            if any(kw in upper for kw in _MOTOR_KEYWORDS):
                net.category = NetCategory.HIGH_CURRENT
                net.reason = "Tier 1: Motor/Actuator keyword"
                net.current_a = 1.5
                net.delta_t_c = 15.0
                continue

            # Protocol Buses
            if any(tok in _SPI_KEYWORDS for tok in tokens):
                net.category = NetCategory.PROTOCOL_SPI
                net.bus_group = "SPI"
                net.reason = "Tier 1: SPI bus"
                continue
            if any(tok in _I2C_KEYWORDS for tok in tokens):
                net.category = NetCategory.PROTOCOL_I2C
                net.bus_group = "I2C"
                net.reason = "Tier 1: I2C bus"
                continue
            if any(tok in _UART_KEYWORDS for tok in tokens):
                net.category = NetCategory.PROTOCOL_UART
                net.bus_group = "UART"
                net.reason = "Tier 1: UART bus"
                continue

            # Diff pairs
            m_p = _DIFF_P_PATTERN.match(net.name)
            m_n = _DIFF_N_PATTERN.match(net.name)
            if m_p:
                diff_p[m_p.group(1).upper()] = net
            elif m_n:
                diff_n[m_n.group(1).upper()] = net

            # Data/Address Bus candidates
            m_bus = _BUS_PATTERN.match(net.name)
            if m_bus:
                prefix = m_bus.group(1).upper()
                bus_candidates[prefix].append(net)

        # Confirm Diff Pairs
        for base, p_net in diff_p.items():
            if base in diff_n:
                n_net = diff_n[base]
                p_net.category = NetCategory.DIFF_PAIR
                n_net.category = NetCategory.DIFF_PAIR
                p_net.bus_group = f"DIFF:{base}"
                n_net.bus_group = f"DIFF:{base}"
                p_net.reason = f"Tier 1: Differential pair ({base})"
                n_net.reason = f"Tier 1: Differential pair ({base})"

        # Confirm Data/Address Bus (>= 2 signals with same prefix & numeric suffix)
        for prefix, group_nets in bus_candidates.items():
            if len(group_nets) >= 2:
                for net in group_nets:
                    if net.category == NetCategory.SIGNAL:
                        net.category = NetCategory.DATA_BUS
                        net.bus_group = f"BUS:{prefix}"
                        net.reason = f"Tier 1: Data/Address bus ({prefix})"

    def _match_ic_driver(self, fp: FootprintInfo) -> tuple[dict, str] | None:
        haystack = f"{fp.value} {fp.footprint_name}".upper()
        for drv in self.ic_drivers:
            for kw in drv["keywords"]:
                if kw.upper() in haystack:
                    return drv, kw
        return None

    def _apply_tier3_ic_drivers(
        self, board: BoardData, copper_oz: float, default_delta_t_c: float
    ) -> None:
        for fp in board.footprints:
            matched = self._match_ic_driver(fp)
            if not matched:
                continue
            drv, kw = matched
            override = drv.get("overrides", {}).get(kw.upper(), {})
            typ_current = float(override.get("typical_current_a", drv["typical_current_a"]))
            delta_t = float(override.get("delta_t_c", drv.get("delta_t_c", default_delta_t_c)))
            preset = override.get("default_preset", drv.get("default_preset"))

            power_pins = {p.upper() for p in drv.get("power_pins", [])}
            logic_pins = {p.upper() for p in drv.get("logic_pins", [])}

            for pad in fp.pads:
                if pad.net_id == 0 or pad.net_id not in board.nets:
                    continue
                net = board.nets[pad.net_id]
                pin_candidates = {pad.pin_name.upper(), pad.pad_number.upper()}
                net_upper = net.name.upper().strip()
                net_tokens = {t for t in re.split(r"[^A-Z0-9+\-]+", net_upper) if t}

                is_power_pin = bool(pin_candidates & power_pins) or bool(net_tokens & power_pins) or any(
                    len(pp) >= 3 and (net_upper == pp or net_upper.endswith("_" + pp) or pp in net_upper)
                    for pp in power_pins
                )
                is_logic_pin = bool(pin_candidates & logic_pins) or bool(net_tokens & logic_pins) or any(
                    len(lp) >= 3 and (net_upper == lp or net_upper.endswith("_" + lp) or lp in net_upper)
                    for lp in logic_pins
                )

                if is_power_pin and not is_logic_pin:
                    net.current_a = max(net.current_a, typ_current)
                    net.delta_t_c = max(net.delta_t_c, delta_t)
                    net.preset_name = preset
                    if net.category == NetCategory.GROUND:
                        net.reason = f"Tier 3: {drv['load_type']} ground return from {fp.ref} ({kw})"
                    else:
                        net.category = NetCategory.HIGH_CURRENT
                        net.reason = f"Tier 3: {drv['load_type']} power pin from {fp.ref} ({kw})"
                elif is_logic_pin and net.category in (
                    NetCategory.SIGNAL,
                    NetCategory.DATA_BUS,
                    NetCategory.HIGH_CURRENT,
                ):
                    net.category = NetCategory.LOGIC_CONTROL
                    net.bus_group = f"CTRL:{fp.ref}"
                    net.current_a = 0.0
                    net.track_width_mm = 0.25
                    net.neck_down_width_mm = None
                    net.reason = f"Tier 3: Driver logic pin from {fp.ref} ({kw})"

    @staticmethod
    def _max_adjacent_run(pads: list[PadInfo], max_gap_mm: float = 3.0) -> int:
        if not pads:
            return 0
        xs = [p.x for p in pads]
        ys = [p.y for p in pads]
        horizontal = (max(xs) - min(xs)) >= (max(ys) - min(ys))
        ordered = sorted(pads, key=lambda p: (p.x, p.y) if horizontal else (p.y, p.x))
        best = 1
        cur = 1
        for i in range(1, len(ordered)):
            d = ((ordered[i].x - ordered[i - 1].x) ** 2 + (ordered[i].y - ordered[i - 1].y) ** 2) ** 0.5
            if d <= max_gap_mm:
                cur += 1
                if cur > best:
                    best = cur
            else:
                cur = 1
        return best

    def _apply_tier3_physical_buses(self, board: BoardData) -> None:
        """Detect 3+ adjacent pads on Component A connecting to 3+ adjacent pads on Component B."""
        pair_nets: dict[tuple[str, str], list[tuple[PadInfo, PadInfo, NetInfo]]] = defaultdict(list)

        for net in board.nets.values():
            if net.net_id == 0 or len(net.pads) != 2:
                continue
            if net.category not in (NetCategory.SIGNAL, NetCategory.DATA_BUS):
                continue
            p1, p2 = net.pads[0], net.pads[1]
            if p1.ref == p2.ref or not p1.ref or not p2.ref:
                continue
            if p1.ref > p2.ref:
                p1, p2 = p2, p1
            pair_nets[(p1.ref, p2.ref)].append((p1, p2, net))

        for (ref_a, ref_b), links in pair_nets.items():
            if len(links) < 3:
                continue
            adj_a = self._max_adjacent_run([item[0] for item in links])
            adj_b = self._max_adjacent_run([item[1] for item in links])
            if adj_a >= 3 and adj_b >= 3:
                group_name = f"PBUS:{ref_a}-{ref_b}"
                for _, _, net in links:
                    if net.category == NetCategory.SIGNAL:
                        net.category = NetCategory.PHYSICAL_BUS
                    net.bus_group = group_name
                    net.reason = f"Tier 3: Physical bus ({ref_a} <-> {ref_b}, {len(links)} pins)"
