#!/usr/bin/env python3
"""4-bit & 8-bit Ramp ADC passive analog macros: builds & verifies `r2r_ladder_{4,8}bit_sum`.

- 4-bit (`r2r_ladder_4bit_sum`): `clkinv_12` drivers and 2-stage `aoi21_1` + `inv_1` comparator in
  `adc/sc_adc_ramp_1ch_4b.v` (instantiated from `adc/adc_ramp.x` via XLS `#[extern_verilog]`).
- 8-bit (`r2r_ladder_8bit_sum`): `tiel` -> `clkbuf_20` + 8x (`clkinv_4` -> `clkbuf_20`) drivers
  and 3-stage `tiel` -> `aoi21_1` -> `inv_1` -> `buf_2` comparator in `adc/sc_adc_ramp_1ch_8b.v`.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import os
from pathlib import Path
import random
import re
import subprocess
import tempfile

try:
    import kfactory as kf
except ImportError:  # pragma: no cover - layout build only needed for GDS generation
    kf = None  # type: ignore[assignment]

import dac
from stuff import analog, gf180, tools

ADC_DIR = Path(__file__).resolve().parent
REPO_ROOT = ADC_DIR.parent
CHANNELS = 4
BITS = 4
CELL_NAME = "r2r_ladder_4bit_sum"
AMS_SUBCKT = "sc_adc_ramp_1ch_4b_ams"
TT_MUX_R_OHM = 0  # Keep 1R summing ratio exact (matching adc_ramp.spice); SPEF in_rc adds route R
TT_PAD_C_PF = 10
W_RES = gf180.HRES_W
L_1R = 6.00  # um; 1R unit finger (~6.3 kOhm)
L_2R = 5.82  # um; 2 * L_2R + clkinv_12 R_on ~= 2 * L_1R across 3.0-5.5 V PVT
CANONICAL_PINS = ["VSS", "term", *[f"in[{b}]" for b in range(BITS - 1, -1, -1)], "out", "sum_in"]

BUF_2_CELL = f"{gf180.SC_LIB}__buf_2"
CLKINV_4_CELL = f"{gf180.SC_LIB}__clkinv_4"
BITS_8 = 8
CELL_NAME_8B = "r2r_ladder_8bit_sum"
AMS_SUBCKT_8B = "sc_adc_ramp_1ch_8b_ams"
W_RES_8B = dac.W_RES
L_1R_8B = dac.L_1R
L_2R_8B = dac.L_2R
CANONICAL_PINS_8B = [
    "VSS",
    "term",
    *[f"in[{b}]" for b in range(BITS_8 - 1, -1, -1)],
    "out",
    "sum_in",
]
ADC_8B_TARGET_CELLS: tuple[str, ...] = (
    gf180.TIEL_CELL,
    CLKINV_4_CELL,
    gf180.CLKBUF_20_CELL,
    gf180.AOI21_1_CELL,
    gf180.INV_1_CELL,
    BUF_2_CELL,
)

_DC_SIM = None  # retain libngspice ctypes callback closures until next ngSpice_Init

_DEFAULT_LINEARITY_LIMITS = (0.25, 0.50)
_CORNER_LINEARITY_LIMITS: dict[tuple[str, str, float], tuple[float, float]] = {
    ("ss", "res_ff", 3.0): (0.50, 0.50),
}

# (corner, rcorner, vdd_V, temp_C, max_dnl_lsb, max_inl_lsb)
PVT_CORNERS: tuple[tuple[str, str, float, float, float, float], ...] = tuple(
    (c, rc, vdd, temp, *_CORNER_LINEARITY_LIMITS.get((c, rc, vdd), _DEFAULT_LINEARITY_LIMITS))
    for c, rc, vdd, temp in gf180.PVT_CORNERS
)

# 7-corner 5.0 V +/- 10% ISHI-KAI PVT matrix for 8-bit summing ramp ADC.
PVT_CORNERS_8B: tuple[tuple[str, str, float, float, float, float], ...] = (
    ("typical", "res_typical", 5.0, 27.0, 0.75, 0.50),
    ("ss", "res_ss", 4.5, 125.0, 0.75, 0.50),
    ("ss", "res_ff", 4.5, 125.0, 0.75, 0.50),
    ("ff", "res_ff", 5.5, -40.0, 0.75, 0.50),
    ("ff", "res_ss", 5.5, -40.0, 0.75, 0.50),
    ("sf", "res_typical", 5.0, 27.0, 0.75, 0.50),
    ("fs", "res_typical", 5.0, 27.0, 0.75, 0.50),
)

TRAN_CORNERS_8B: tuple[tuple[str, str, float, float], ...] = (
    ("typical", "res_typical", 5.0, 27.0),
    ("ss", "res_ss", 4.5, 125.0),
)


def _adc_defaults(bits: int) -> tuple[str, str, float, float, float, list[str]]:
    if bits == BITS:
        return CELL_NAME, AMS_SUBCKT, L_1R, L_2R, W_RES, list(CANONICAL_PINS)
    if bits == BITS_8:
        return CELL_NAME_8B, AMS_SUBCKT_8B, L_1R_8B, L_2R_8B, W_RES_8B, list(CANONICAL_PINS_8B)
    raise ValueError(f"Unsupported ADC resolution bits={bits} (expected 4 or 8)")


@dataclass(frozen=True)
class AdcCornerResult:
    """Structured result of one ngspice ramp-ADC comparator sweep."""

    corner: str
    rcorner: str
    vdd: float
    temp: float
    trips: tuple[float, ...]
    linearity: analog.LinearityResult
    max_dnl_limit: float
    max_inl_limit: float
    bits: int = BITS
    vm_v: float | None = None
    i_off_na: float | None = None
    max_i_off_na: float = 10.0
    min_active_codes: int | None = None

    @property
    def expected_steps(self) -> int:
        return (1 << self.bits) - 1

    @property
    def active_codes(self) -> int:
        return sum(1 for v in self.trips if 0.0 <= v <= self.vdd)

    @property
    def trips_in_range(self) -> bool:
        if not self.trips:
            return False
        if self.bits == BITS:
            if self.corner not in ("typical", "ss", "ff"):
                return True
            return 0.0 < self.trips[0] < self.trips[-1] < self.vdd
        min_active = (
            self.min_active_codes
            if self.min_active_codes is not None
            else (240 if self.corner in ("typical", "ss", "ff") else 210)
        )
        return self.trips[0] < self.trips[-1] and self.active_codes >= min_active

    @property
    def standby_ok(self) -> bool:
        if self.i_off_na is None:
            return True
        limit = (
            min(self.max_i_off_na, 2.0)
            if (self.corner == "typical" and self.vdd == 5.0 and self.temp <= 30.0)
            else self.max_i_off_na
        )
        return self.i_off_na < limit

    @property
    def ok(self) -> bool:
        return (
            len(self.trips) == self.expected_steps
            and self.trips_in_range
            and self.standby_ok
            and self.linearity.monotonic
            and self.linearity.max_dnl < self.max_dnl_limit
            and self.linearity.max_inl < self.max_inl_limit
        )


@dataclass(frozen=True)
class AdcTranResult:
    """Structured result of an 8-bit ramp ADC major-carry transient settling simulation."""

    corner: str
    rcorner: str
    vdd: float
    temp: float
    vin: float
    t_resolve_ns: float
    v_final: float
    v_pre: float | None = None
    max_t_resolve_ns: float = 100.0
    max_v_final: float = 0.05

    @property
    def ok(self) -> bool:
        pre_ok = True if self.v_pre is None else (self.v_pre > self.vdd - self.max_v_final)
        return (
            pre_ok
            and 0.0 < self.t_resolve_ns < self.max_t_resolve_ns
            and self.v_final < self.max_v_final
        )


@dataclass(frozen=True)
class AdcChannelParasitics:
    """Post-PnR SPEF routing R/C for one ADC channel: `ua[ch]` sum_in, `vsum`, and driver nets."""

    in_rc: tuple[float, float] = (0.0, 0.0)
    vsum_rc: tuple[float, float] = (0.0, 0.0)
    term_rc: tuple[float, float] = (0.0, 0.0)
    bit_rc: tuple[tuple[float, float], ...] = ()
    in_net: str | None = None

    @property
    def drv_res_ohms(self) -> list[float]:
        return [self.term_rc[0], *(r for r, _ in self.bit_rc)]


@dataclass(frozen=True)
class AdcSpefCheckResult:
    """Structured result of post-PnR ADC SPEF parasitics verification."""

    spef_path: Path
    channels: dict[int, AdcChannelParasitics]
    violations: tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        return not self.violations


def build_adc(
    l_1r: float | None = None,
    l_2r: float | None = None,
    w: float | None = None,
    *,
    bits: int = BITS,
    name: str | None = None,
) -> tuple[kf.DSchematic, kf.DKCell, list[str]]:
    """Build passive 4-bit or 8-bit summing R-2R ladder for the ramp ADC."""
    default_name, _, default_l1r, default_l2r, default_w, _ = _adc_defaults(bits)
    return dac.build_r2r(
        bits=bits,
        l_1r=default_l1r if l_1r is None else l_1r,
        l_2r=default_l2r if l_2r is None else l_2r,
        w=default_w if w is None else w,
        sum_res=True,
        name=default_name if name is None else name,
    )


def find_spice(
    explicit: Path | None = None,
    prefer_pex: bool = True,
    *,
    bits: int = BITS,
) -> Path | None:
    """Locate the generated passive `r2r_ladder_{4,8}bit_sum` SPICE netlist (preferring PEX)."""
    cell_name = _adc_defaults(bits)[0]
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(Path(explicit))
    env_var = "ADC_R2R_8B_SPICE" if bits == BITS_8 else "ADC_R2R_SPICE"
    env_path = os.environ.get(env_var)
    if env_path:
        candidates.append(Path(env_path))
    suffixes = (".pex.spice", ".spice") if prefer_pex else (".spice", ".pex.spice")
    for suf in suffixes:
        candidates.append(REPO_ROOT / "gen/adc" / f"{cell_name}{suf}")
    for path in candidates:
        if path.is_file():
            return path
    return None


def check_adc_parasitics(
    spef_path: Path,
    channels: int = CHANNELS,
    bits: int = BITS,
    max_in_r_ohm: float | None = None,
    max_in_c_pf: float = 5.0,
    max_vsum_r_ohm: float = 200.0,
    max_vsum_c_pf: float = 2.0,
    max_drv_r_ohm: float | None = None,
    max_drv_c_pf: float = 5.0,
    in_nets: tuple[str, ...] | list[str] | None = None,
) -> AdcSpefCheckResult:
    """Verify post-PnR `ua`/`adc_in`, `vsum`, and `in_drv`/`term_drv` SPEF R/C."""
    resolved_max_in_r = (200.0 if bits >= 8 else 500.0) if max_in_r_ohm is None else max_in_r_ohm
    resolved_max_drv_r = (60.0 if bits >= 8 else 200.0) if max_drv_r_ohm is None else max_drv_r_ohm

    violations: list[str] = []
    if in_nets is not None:
        if len(in_nets) != channels:
            return AdcSpefCheckResult(
                spef_path=spef_path,
                channels={},
                violations=(f"in_nets length {len(in_nets)} != channels {channels}",),
            )
        candidate_in_nets = set(in_nets)
        prefixes_to_check: tuple[str, ...] = ()
    else:
        prefixes_to_check = ("ua", "adc_in")
        candidate_in_nets = {f"{pfx}[{ch}]" for pfx in prefixes_to_check for ch in range(channels)}
    net_re = re.compile(r"^(.+)\.(in_drv\[(\d+)\]|term_drv|vsum)$")

    def _want(net: str) -> bool:
        return net in candidate_in_nets or net_re.match(net) is not None

    parsed = analog.parse_spef_net_rc(spef_path, predicate=_want)

    if in_nets is not None:
        resolved_in_nets = list(in_nets)
    else:
        resolved_prefix = next(
            (
                pfx
                for pfx in prefixes_to_check
                if all(f"{pfx}[{ch}]" in parsed for ch in range(channels))
            ),
            prefixes_to_check[0],
        )
        resolved_in_nets = [f"{resolved_prefix}[{ch}]" for ch in range(channels)]
    missing_in = [name for name in resolved_in_nets if name not in parsed]
    if missing_in:
        violations.append(f"{spef_path}: missing analog ADC input net(s) in SPEF: {missing_in}")
        return AdcSpefCheckResult(spef_path=spef_path, channels={}, violations=tuple(violations))

    by_prefix: dict[str, dict[str, tuple[float, float]]] = {}
    for net, rc in parsed.items():
        m = net_re.match(net)
        if m:
            prefix, pin_name = m.group(1), m.group(2)
            by_prefix.setdefault(prefix, {})[pin_name] = rc

    # Distinguish ADC instances from 8-bit DAC instances (ADCs define `vsum`, DACs do not).
    adc_prefixes = sorted(
        (
            prefix
            for prefix, pins_map in by_prefix.items()
            if "vsum" in pins_map and sum(1 for k in pins_map if k.startswith("in_drv[")) == bits
        ),
        key=dac.macro._natural_key,
    )
    if len(adc_prefixes) != channels:
        violations.append(
            f"{spef_path}: expected {channels} {bits}-bit ADC driver instances in SPEF, "
            f"found {len(adc_prefixes)}: {adc_prefixes}"
        )
        return AdcSpefCheckResult(spef_path=spef_path, channels={}, violations=tuple(violations))

    by_ch: dict[int, AdcChannelParasitics] = {}
    for ch, (prefix, in_name) in enumerate(zip(adc_prefixes, resolved_in_nets, strict=True)):
        in_r, in_c = parsed[in_name]
        if in_r >= resolved_max_in_r:
            violations.append(
                f"{spef_path}: {in_name} routing R={in_r:.2f} Ohm >= {resolved_max_in_r:.1f} Ohm"
            )
        if in_c >= max_in_c_pf:
            violations.append(
                f"{spef_path}: {in_name} routing C={in_c:.4f} pF >= {max_in_c_pf:.2f} pF"
            )
        pins_map = by_prefix[prefix]
        if "term_drv" not in pins_map:
            violations.append(f"{spef_path}: missing {prefix}.term_drv in SPEF")
            continue
        if "vsum" not in pins_map:
            violations.append(f"{spef_path}: missing {prefix}.vsum in SPEF")
            continue
        term_rc = pins_map["term_drv"]
        vsum_rc = pins_map["vsum"]
        if vsum_rc[0] >= max_vsum_r_ohm:
            violations.append(
                f"{spef_path}: adc ch{ch} vsum R={vsum_rc[0]:.2f} Ohm >= {max_vsum_r_ohm:.1f} Ohm"
            )
        if vsum_rc[1] >= max_vsum_c_pf:
            violations.append(
                f"{spef_path}: adc ch{ch} vsum C={vsum_rc[1]:.4f} pF >= {max_vsum_c_pf:.2f} pF"
            )
        bit_rc_list: list[tuple[float, float]] = []
        missing_bits = False
        for b in range(bits):
            key = f"in_drv[{b}]"
            if key not in pins_map:
                violations.append(f"{spef_path}: missing {prefix}.{key} in SPEF")
                missing_bits = True
            else:
                bit_rc_list.append(pins_map[key])
        if missing_bits:
            continue
        for pin_name, (dr, dc) in [("term_drv", term_rc)] + [
            (f"in_drv[{b}]", bit_rc_list[b]) for b in range(bits)
        ]:
            if dr >= resolved_max_drv_r:
                violations.append(
                    f"{spef_path}: adc ch{ch} {pin_name} R={dr:.2f} Ohm >= {resolved_max_drv_r:.1f} Ohm"
                )
            if dc >= max_drv_c_pf:
                violations.append(
                    f"{spef_path}: adc ch{ch} {pin_name} C={dc:.4f} pF >= {max_drv_c_pf:.2f} pF"
                )
        by_ch[ch] = AdcChannelParasitics(
            in_rc=(in_r, in_c),
            vsum_rc=vsum_rc,
            term_rc=term_rc,
            bit_rc=tuple(bit_rc_list),
            in_net=in_name,
        )
    return AdcSpefCheckResult(spef_path=spef_path, channels=by_ch, violations=tuple(violations))


def format_parasitics_summary(parasitics: dict[int, AdcChannelParasitics]) -> str:
    """Format a compact one-line summary of per-channel ADC SPEF parasitics."""
    parts: list[str] = []
    for ch, p in sorted(parasitics.items()):
        label = p.in_net or f"ua[{ch}]"
        in_r, in_c = p.in_rc
        vs_r, vs_c = p.vsum_rc
        if p.bit_rc:
            rs = p.drv_res_ohms
            parts.append(
                f"{label}={in_r:.1f}Ohm/{in_c:.3f}pF "
                f"(vsum={vs_r:.1f}Ohm/{vs_c:.3f}pF, drv={min(rs):.1f}..{max(rs):.1f}Ohm)"
            )
        else:
            parts.append(f"{label}={in_r:.1f}Ohm/{in_c:.3f}pF")
    return ", ".join(parts)


def _subckt_lines(
    bits: int,
    subckt: str,
    cell_name: str,
    in_rc: tuple[float, float] = (0.0, 0.0),
    vsum_rc: tuple[float, float] = (0.0, 0.0),
    term_rc: tuple[float, float] = (0.0, 0.0),
    bit_rc: tuple[tuple[float, float], ...] = (),
) -> list[str]:
    """Emit AMS `.subckt`: `term in[0..bits-1]` (already inverted `u_r2r` pins) -> drivers -> R-2R -> comparator."""
    in_pins = " ".join(f"in{b}" for b in range(bits))
    if bits == BITS_8:
        lines = [
            f".subckt {subckt} term {in_pins} cmp adc_in vsum vdd vss",
            # u_r2r.in is already ~step; clkbuf_20 buffers directly into r2r_ladder_8bit_sum.
            f"X_TERM term drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
            *[f"X_B{b} in{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(bits)],
        ]
    else:
        lines = [
            f".subckt {subckt} term {in_pins} cmp adc_in vsum vdd vss",
            # Linear inversion restores polarity before real BSIM3v3 clkinv_12 drivers (u_r2r.in = ~step).
            "E_PRE_TERM term_inv_s vdd term vss -1.0",
            "R_PRE_TERM term_inv_s term_inv 100",
            f"X_TERM term_inv drv_term vdd vdd vss vss {gf180.CLKINV_12_CELL}",
            *[f"E_PRE_B{b} in_inv_s{b} vdd in{b} vss -1.0" for b in range(bits)],
            *[f"R_PRE_B{b} in_inv_s{b} in_inv{b} 100" for b in range(bits)],
            *[
                f"X_B{b} in_inv{b} drv{b} vdd vdd vss vss {gf180.CLKINV_12_CELL}"
                for b in range(bits)
            ],
        ]

    term_r, term_c = term_rc
    term_node = "drv_term"
    if term_r > 0.0 or term_c > 0.0:
        if term_r > 0.0:
            lines.append(f"R_DRV_TERM drv_term r2r_term {term_r:.4f}")
            term_node = "r2r_term"
        if term_c > 0.0:
            lines.append(f"C_DRV_TERM {term_node} vss {term_c:.6f}p")

    r2r_in_nodes: list[str] = []
    for b in range(bits):
        br, bc = bit_rc[b] if b < len(bit_rc) else (0.0, 0.0)
        node = f"drv{b}"
        if br > 0.0 or bc > 0.0:
            if br > 0.0:
                lines.append(f"R_DRV{b} drv{b} r2r_in{b} {br:.4f}")
                node = f"r2r_in{b}"
            if bc > 0.0:
                lines.append(f"C_DRV{b} {node} vss {bc:.6f}p")
        r2r_in_nodes.append(node)

    # Pad capacitance + optional analog mux / post-PnR top-level route on sum_in.
    in_r, in_c = in_rc
    sum_in_node = "adc_in"
    if TT_MUX_R_OHM > 0:
        lines.append(f"R_MUX adc_in ua_pad {TT_MUX_R_OHM}")
        sum_in_node = "ua_pad"
    if TT_PAD_C_PF > 0:
        lines.append(f"C_PAD {sum_in_node} vss {TT_PAD_C_PF}p")
    if in_r > 0.0:
        lines.append(f"R_IN_ROUTE {sum_in_node} sum_in_int {in_r:.4f}")
        sum_in_node = "sum_in_int"
    if in_c > 0.0:
        lines.append(f"C_IN_ROUTE {sum_in_node} vss {in_c:.6f}p")

    r2r_pins_msb = " ".join(r2r_in_nodes[b] for b in range(bits - 1, -1, -1))
    lines.append(f"XR2R vss {term_node} {r2r_pins_msb} vsum {sum_in_node} {cell_name}")

    vsum_r, vsum_c = vsum_rc
    cmp_in_node = "vsum"
    if vsum_r > 0.0:
        lines.append(f"R_VSUM vsum vsum_cmp {vsum_r:.4f}")
        cmp_in_node = "vsum_cmp"
    if vsum_c > 0.0:
        lines.append(f"C_VSUM {cmp_in_node} vss {vsum_c:.6f}p")

    lines.append(f"X_TIEL cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}")
    lines.append(
        f"X_CMP {cmp_in_node} {cmp_in_node} cmp_lo cmp_raw vdd vdd vss vss {gf180.AOI21_1_CELL}"
    )
    if bits == BITS_8:
        lines += [
            f"X_INV_CMP cmp_raw cmp_mid vdd vdd vss vss {gf180.INV_1_CELL}",
            f"X_POST cmp_mid cmp vdd vdd vss vss {BUF_2_CELL}",
        ]
    else:
        lines.append(f"X_POST cmp_raw cmp vdd vdd vss vss {gf180.INV_1_CELL}")
    lines.append(f".ends {subckt}")
    return lines


def export_ams_spice(
    r2r_ng_spice: Path,
    bits: int = BITS,
    subckt: str | None = None,
    cell_name: str | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
) -> str:
    """Return ngspice `.subckt` wrapper for 4-bit or 8-bit ADC AMS co-simulation."""
    default_cell, default_subckt = _adc_defaults(bits)[:2]
    resolved_subckt = default_subckt if subckt is None else subckt
    resolved_cell = default_cell if cell_name is None else cell_name
    if bits == BITS_8:
        header = (
            f"* cocotbext-ams ADC wrapper: 9x clkbuf_20 + {resolved_cell} "
            "+ aoi21_1 + inv_1 + buf_2 + route/mux RC"
        )
    else:
        header = (
            f"* cocotbext-ams ADC wrapper: 5x clkinv_12 + {resolved_cell} "
            "+ aoi21_1 + inv_1 + route/mux RC"
        )
    lines = [
        header,
        f".include {r2r_ng_spice.resolve()}",
        "",
        *_subckt_lines(bits=bits, subckt=resolved_subckt, cell_name=resolved_cell),
    ]
    if route_rc:
        for ch, p in sorted(route_rc.items()):
            lines.append("")
            lines.extend(
                _subckt_lines(
                    bits=bits,
                    subckt=f"{resolved_subckt}_ch{ch}",
                    cell_name=resolved_cell,
                    in_rc=p.in_rc,
                    vsum_rc=p.vsum_rc,
                    term_rc=p.term_rc,
                    bit_rc=p.bit_rc,
                )
            )
    lines.append("")
    return "\n".join(lines)


def export_cosim_spice(
    channels: int = 4,
    bits: int = BITS,
    subckt: str | None = None,
    cell_name: str | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
) -> str:
    """Return ngspice `.subckt` wrappers for full-chip padring co-sim (`vdd vss s(bits-1)..s0 adc_in cmp`)."""
    default_cell = _adc_defaults(bits)[0]
    resolved_subckt = (
        ("sc_adc_ramp_1ch_8b" if bits == BITS_8 else "sc_adc_ramp_1ch_4b")
        if subckt is None
        else subckt
    )
    resolved_cell = default_cell if cell_name is None else cell_name
    parasitics = route_rc or {}
    s_pins = " ".join(f"s{b}" for b in range(bits - 1, -1, -1))

    def _ch_lines(name: str, p: AdcChannelParasitics | None) -> list[str]:
        if bits == BITS_8:
            lines = [
                f".SUBCKT {name} vdd vss {s_pins} adc_in cmp",
                f"X_TIEL lo vdd vdd vss vss {gf180.TIEL_CELL}",
                f"X_TERM lo drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
                *[f"X_PRE{b} s{b} pre{b} vdd vdd vss vss {CLKINV_4_CELL}" for b in range(bits)],
                *[
                    f"X_B{b} pre{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}"
                    for b in range(bits)
                ],
            ]
        else:
            lines = [
                f".SUBCKT {name} vdd vss {s_pins} adc_in cmp",
                f"X_TIEH hi vdd vdd vss vss {gf180.TIEH_CELL}",
                f"X_TERM hi drv_term vdd vdd vss vss {gf180.CLKINV_12_CELL}",
                *[
                    f"X_I{b} s{b} drv{b} vdd vdd vss vss {gf180.CLKINV_12_CELL}"
                    for b in range(bits)
                ],
            ]
        term_r, term_c = p.term_rc if p is not None else (0.0, 0.0)
        term_node = "drv_term"
        if term_r > 0.0:
            lines.append(f"R_DRV_TERM drv_term r2r_term {term_r:.4f}")
            term_node = "r2r_term"
        if term_c > 0.0:
            lines.append(f"C_DRV_TERM {term_node} vss {term_c:.6f}p")

        r2r_in_nodes: list[str] = []
        bit_rc = p.bit_rc if p is not None else ()
        for b in range(bits):
            br, bc = bit_rc[b] if b < len(bit_rc) else (0.0, 0.0)
            node = f"drv{b}"
            if br > 0.0:
                lines.append(f"R_DRV{b} drv{b} r2r_in{b} {br:.4f}")
                node = f"r2r_in{b}"
            if bc > 0.0:
                lines.append(f"C_DRV{b} {node} vss {bc:.6f}p")
            r2r_in_nodes.append(node)

        in_r, in_c = p.in_rc if p is not None else (0.0, 0.0)
        sum_in_node = "adc_in"
        if in_r > 0.0:
            lines.append(f"R_IN_ROUTE adc_in sum_in_int {in_r:.4f}")
            sum_in_node = "sum_in_int"
        if in_c > 0.0:
            lines.append(f"C_IN_ROUTE {sum_in_node} vss {in_c:.6f}p")

        r2r_pins_msb = " ".join(r2r_in_nodes[b] for b in range(bits - 1, -1, -1))
        lines.append(f"XR2R vss {term_node} {r2r_pins_msb} vsum {sum_in_node} {resolved_cell}")

        vsum_r, vsum_c = p.vsum_rc if p is not None else (0.0, 0.0)
        cmp_in_node = "vsum"
        if vsum_r > 0.0:
            lines.append(f"R_VSUM vsum vsum_cmp {vsum_r:.4f}")
            cmp_in_node = "vsum_cmp"
        if vsum_c > 0.0:
            lines.append(f"C_VSUM {cmp_in_node} vss {vsum_c:.6f}p")

        lines.append(
            f"X_TIEL_C cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}"
            if bits == BITS_8
            else f"X_TIEL cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}"
        )
        lines.append(
            f"X_CMP {cmp_in_node} {cmp_in_node} cmp_lo cmp_raw vdd vdd vss vss {gf180.AOI21_1_CELL}"
        )
        if bits == BITS_8:
            lines += [
                f"X_INV_CMP cmp_raw cmp_mid vdd vdd vss vss {gf180.INV_1_CELL}",
                f"X_POST cmp_mid cmp vdd vdd vss vss {BUF_2_CELL}",
            ]
        else:
            lines.append(f"X_POST cmp_raw cmp vdd vdd vss vss {gf180.INV_1_CELL}")
        lines.append(f".ENDS {name}")
        return lines

    if bits == BITS_8:
        header = (
            f"* Eurorack padring 8-bit ADC wrappers: {bits}x {CLKINV_4_CELL} + "
            f"{bits + 1}x {gf180.CLKBUF_20_CELL} + {resolved_cell} + "
            "aoi21_1 + inv_1 + buf_2 (+ optional SPEF RC)"
        )
    else:
        header = (
            f"* Eurorack padring ADC wrappers: {bits + 1}x {gf180.CLKINV_12_CELL} + "
            f"{resolved_cell} + aoi21_1 + inv_1 (+ optional SPEF RC)"
        )
    out_lines = [header, *_ch_lines(resolved_subckt, None)]
    for ch in range(channels):
        out_lines.append("")
        out_lines.extend(_ch_lines(f"{resolved_subckt}_ch{ch}", parasitics.get(ch)))
    out_lines.append("")
    return "\n".join(out_lines)


def prepare_ams_spice(
    out_dir: Path,
    r2r_spice: Path,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
    tech=gf180,
    *,
    bits: int = BITS,
) -> Path:
    """Emit ngspice-ready `r2r_ladder_{4,8}bit_sum` + AMS subckt wrapper in `out_dir`."""
    cell_name, ams_subckt = _adc_defaults(bits)[:2]
    out_dir.mkdir(parents=True, exist_ok=True)
    r2r_ng = out_dir / f"{cell_name}_ngspice.cir"
    r2r_ng.write_text(analog.spice_to_ngspice(r2r_spice, tech=tech))
    wrapper = out_dir / f"{ams_subckt}.spice"
    wrapper.write_text(
        export_ams_spice(
            r2r_ng,
            bits=bits,
            subckt=ams_subckt,
            cell_name=cell_name,
            route_rc=route_rc,
        )
    )
    return wrapper


def trip_sweep_netlist(
    wrapper_spice: Path,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    subckt: str = AMS_SUBCKT,
    pdk_root: Path | None = None,
    tech=gf180,
) -> list[str]:
    """Return ngspice deck lines for a 15-step DC comparator trip-point sweep via `libngspice0`."""
    n_steps = (1 << BITS) - 1
    inst_lines: list[str] = []
    for step in range(n_steps):
        inv_code = ((1 << BITS) - 1) ^ step
        bits_str = " ".join("vhi" if (inv_code >> b) & 1 else "vlo" for b in range(BITS))
        inst_lines.append(
            f"XADC_{step} vlo {bits_str} cmp_{step} adc_in vsum_{step} vdd vss {subckt}"
        )
    save_line = ".save v(adc_in) " + " ".join(f"v(cmp_{k})" for k in range(n_steps))
    return [
        "* 15-step ADC comparator DC trip-point sweep via libngspice0",
        *analog.ngspice_pdk_lines(
            corner, rcorner, includes=[wrapper_spice], pdk_root=pdk_root, temp=temp, tech=tech
        ),
        f"VDD vdd 0 {vdd}",
        "VSS vss 0 0.0",
        f"VHI vhi 0 {vdd}",
        "VLO vlo 0 0.0",
        "VADC adc_in 0 0.0",
        *inst_lines,
        save_line,
        ".options klu reltol=1e-3 vntol=1e-4 abstol=1e-9",
        ".end",
    ]


def measure_trip_points(
    r2r_spice: Path,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
    channel: int | None = None,
    pdk_root: Path | None = None,
    tech=gf180,
) -> list[float]:
    """Measure the 15 BSIM3v3 + R-2R (+ SPEF RC) comparator trip voltages in-process via `libngspice0`."""
    global _DC_SIM
    from cocotbext.ams._ngspice import NgspiceInterface

    n_steps = (1 << BITS) - 1
    subckt = (
        f"{AMS_SUBCKT}_ch{channel}"
        if (channel is not None and route_rc and channel in route_rc)
        else AMS_SUBCKT
    )
    with tempfile.TemporaryDirectory(prefix="adc_trip_") as tmp:
        wrapper = prepare_ams_spice(Path(tmp), r2r_spice, route_rc=route_rc, tech=tech)
        lines = trip_sweep_netlist(
            wrapper,
            vdd=vdd,
            corner=corner,
            rcorner=rcorner,
            temp=temp,
            subckt=subckt,
            pdk_root=pdk_root,
            tech=tech,
        )
        sim = NgspiceInterface()
        _DC_SIM = sim  # retain callback closures until next ngSpice_Init
        for cmd in gf180.NGSPICE_INIT_COMMANDS:
            sim.command(cmd)
        sim.load_circuit(lines)
        sim.command(f"dc vadc 0.0 {vdd:.3f} 0.015")

        vin_vec = sim._lib.ngGet_Vec_Info(b"adc_in")
        if not vin_vec:
            raise RuntimeError("ngspice ADC trip sweep did not produce adc_in vector")
        vin_vi = vin_vec.contents
        n_pts = vin_vi.v_length
        vin = [float(vin_vi.v_realdata[i]) for i in range(n_pts)]
        vmid = 0.5 * vdd

        trips: list[float] = []
        for k in range(n_steps):
            cvec = sim._lib.ngGet_Vec_Info(f"cmp_{k}".encode())
            if not cvec:
                raise RuntimeError(f"ngspice ADC trip sweep did not produce cmp_{k} vector")
            cvi = cvec.contents
            if cvi.v_length != n_pts:
                raise RuntimeError(
                    f"ngspice ADC trip sweep vector length mismatch: cmp_{k}={cvi.v_length} != {n_pts}"
                )
            vcmp = [float(cvi.v_realdata[i]) for i in range(n_pts)]
            vtrip: float | None = None
            for i in range(n_pts - 1):
                if vcmp[i] <= vmid <= vcmp[i + 1] and vcmp[i + 1] > vcmp[i]:
                    frac = (vmid - vcmp[i]) / (vcmp[i + 1] - vcmp[i])
                    vtrip = vin[i] + frac * (vin[i + 1] - vin[i])
                    break
            if vtrip is None:
                raise RuntimeError(
                    f"ADC step {k} comparator never crossed {vmid:.2f} V "
                    f"(range {min(vcmp):.3f}..{max(vcmp):.3f} V)"
                )
            trips.append(vtrip)
        return trips


def ams_block(
    name: str,
    wrapper_spice: Path,
    handle,
    initial_vin: float = 0.0,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    edge_time_ns: float = 5.0,
    tran_step: str = "2u",
    subckt: str | None = None,
    pdk_root: Path | None = None,
    tech=gf180,
    *,
    bits: int = BITS,
):
    """Build a `cocotbext-ams` `AnalogBlock` binding a 4-bit or 8-bit `u_r2r` handle."""
    from cocotbext.ams import AnalogBlock, DigitalPin

    resolved_subckt = _adc_defaults(bits)[1] if subckt is None else subckt
    return AnalogBlock(
        name=name,
        spice_file=wrapper_spice,
        subcircuit=resolved_subckt,
        digital_pins={
            "term": DigitalPin(direction="input", width=1, vdd=vdd, vss=0.0),
            "in": DigitalPin(direction="input", width=bits, vdd=vdd, vss=0.0),
            "cmp": DigitalPin(direction="output", width=1, vdd=vdd, vss=0.0),
        },
        analog_inputs={"adc_in": initial_vin},
        analog_outputs=["vsum"],
        vdd=vdd,
        vss=0.0,
        tran_step=tran_step,
        extra_lines=[
            *analog.ngspice_pdk_lines(corner, rcorner, pdk_root=pdk_root, temp=temp, tech=tech),
            ".options klu method=gear",
        ],
        init_commands=list(gf180.NGSPICE_INIT_COMMANDS),
        edge_time_ns=edge_time_ns,
        handle=handle,
    )


def _extract_sc_subckts(sc_spice_text: str, target_cells: Iterable[str]) -> str:
    """Extract only `target_cells` `.subckt ... .ends` definitions for faster ngspice startup."""
    targets = {c.lower() for c in target_cells}
    out_lines: list[str] = []
    keep = False
    found: set[str] = set()
    for line in sc_spice_text.splitlines():
        stripped = line.strip()
        lower = stripped.lower()
        if lower.startswith(".subckt "):
            parts = stripped.split()
            name = parts[1].lower() if len(parts) >= 2 else ""
            if name in targets:
                keep = True
                found.add(name)
                out_lines.append(line)
            else:
                keep = False
        elif keep:
            out_lines.append(line)
            if lower.startswith(".ends"):
                keep = False
                out_lines.append("")
    missing = sorted(targets - found)
    assert not missing, f"Missing expected stdcell subcircuits in PDK SPICE: {missing}"
    return "\n".join(out_lines) + "\n"


def _vm_3stg_deck(vdd: float) -> str:
    vlo = 0.30 * vdd
    vhi = 0.70 * vdd
    return "\n".join(
        [
            "* Standalone 16-FET 3-stage comparator threshold V_M (tiel -> aoi21_1 -> inv_1 -> buf_2)",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            "VSUM_T vsum_t 0 0.0",
            f"X_TIEL_C cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_CMP vsum_t vsum_t cmp_lo cmp_raw vdd vdd vss vss {gf180.AOI21_1_CELL}",
            f"X_INV_CMP cmp_raw cmp_mid vdd vdd vss vss {gf180.INV_1_CELL}",
            f"X_POST cmp_mid cmp_out vdd vdd vss vss {BUF_2_CELL}",
            ".options klu reltol=1e-4 vntol=1e-5 abstol=1e-10",
            ".control",
            f"let vmid_v = {vdd} / 2",
            "set vmid = $&vmid_v",
            f"dc VSUM_T {vlo:.3f} {vhi:.3f} 0.050",
            "meas dc vm0 FIND v(vsum_t) WHEN v(cmp_out)=$vmid",
            "let vlo_f = vm0 - 0.055",
            "let vhi_f = vm0 + 0.055",
            "set vlo_s = $&vlo_f",
            "set vhi_s = $&vhi_f",
            "dc VSUM_T $vlo_s $vhi_s 0.005",
            "meas dc vm1 FIND v(vsum_t) WHEN v(cmp_out)=$vmid",
            "let vlo_ff = vm1 - 0.015",
            "let vhi_ff = vm1 + 0.015",
            "set vlo_ss = $&vlo_ff",
            "set vhi_ss = $&vhi_ff",
            "dc VSUM_T $vlo_ss $vhi_ss 0.0005",
            "meas dc vm FIND v(vsum_t) WHEN v(cmp_out)=$vmid",
            "echo $&vm > vm.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _alpha_8b_deck(vdd: float, *, cell_name: str = CELL_NAME_8B) -> str:
    """1-point DC op deck measuring exact summing gain `alpha = d(vsum)/d(adc_in)`."""
    return "\n".join(
        [
            "* 1-point op summing gain alpha = d(vsum)/d(adc_in)",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"XR2R_G1 vss vss vss vdd vdd vdd vdd vdd vdd vdd vsum_g1 vdd {cell_name}",
            f"XR2R_G0 vss vss vss vdd vdd vdd vdd vdd vdd vdd vsum_g0 vss {cell_name}",
            ".control",
            "op",
            f"let alpha_v = (v(vsum_g1) - v(vsum_g0)) / {vdd}",
            "echo $&alpha_v > alpha.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _openloop_8b_deck(
    vdd: float,
    vm_v: float,
    *,
    cell_name: str = CELL_NAME_8B,
    reltol: float = 3e-3,
    vntol: float = 5e-4,
    abstol: float = 1e-8,
) -> str:
    """Open-loop 255-code 8-bit ADC deck driven at V_est(k) ~= V_trip(k) (zero feedback stalls)."""
    b_lines = [
        f"B_D{b} d{b} 0 V = (floor(floor(v(vcode)+0.5)/{1 << b}) "
        f"- 2*floor(floor(v(vcode)+0.5)/{1 << (b + 1)})) > 0.5 ? 0.0 : v(vdd)"
        for b in range(BITS_8)
    ]
    buf_lines = [
        f"X_B{b} d{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(BITS_8)
    ]
    drv_msb = " ".join(f"drv{b}" for b in range(BITS_8 - 1, -1, -1))
    v_offset = 2.0 * vm_v - vdd
    return "\n".join(
        [
            "* Open-loop operating-point linearized 255-code 8-bit summing ADC sweep",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            "VCODE vcode 0 0.0",
            *b_lines,
            f"X_TIEL lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_TERM lo drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
            *buf_lines,
            f"B_VIN adc_in 0 V = {v_offset:.9f} + {vdd} * v(vcode) / 255.0",
            f"XR2R vss drv_term {drv_msb} vsum adc_in {cell_name}",
            f".options klu reltol={reltol} vntol={vntol} abstol={abstol}",
            ".control",
            "set wr_singlescale",
            "dc VCODE 0 254 1",
            "wrdata out.dat v(vsum) v(adc_in)",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _servo_8b_deck(
    vdd: float,
    vm_v: float,
    *,
    cell_name: str = CELL_NAME_8B,
    include_pre_inv: bool = True,
    reltol: float = 1e-4,
    vntol: float = 1e-5,
    abstol: float = 1e-10,
) -> str:
    if include_pre_inv:
        b_lines = [
            f"B_S{b} s{b} 0 V = (floor(floor(v(vcode)+0.5)/{1 << b}) "
            f"- 2*floor(floor(v(vcode)+0.5)/{1 << (b + 1)})) > 0.5 ? v(vdd) : 0.0"
            for b in range(BITS_8)
        ]
        pre_lines = [f"X_PRE{b} s{b} pre{b} vdd vdd vss vss {CLKINV_4_CELL}" for b in range(BITS_8)]
        buf_lines = [
            f"X_B{b} pre{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(BITS_8)
        ]
    else:
        b_lines = [
            f"B_D{b} d{b} 0 V = (floor(floor(v(vcode)+0.5)/{1 << b}) "
            f"- 2*floor(floor(v(vcode)+0.5)/{1 << (b + 1)})) > 0.5 ? 0.0 : v(vdd)"
            for b in range(BITS_8)
        ]
        pre_lines = []
        buf_lines = [
            f"X_B{b} d{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(BITS_8)
        ]
    drv_msb = " ".join(f"drv{b}" for b in range(BITS_8 - 1, -1, -1))
    return "\n".join(
        [
            "* Exact 256-code linear vsum-servo sweep on 8-bit summing ADC",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VREF vref 0 {vm_v:.9f}",
            "VCODE vcode 0 0.0",
            *b_lines,
            f"X_TIEL lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_TERM lo drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
            *pre_lines,
            *buf_lines,
            f"XR2R vss drv_term {drv_msb} vsum adc_in {cell_name}",
            "E_SERVO adc_in 0 vref vsum 1e5",
            f".options klu reltol={reltol} vntol={vntol} abstol={abstol}",
            ".control",
            "set wr_singlescale",
            "dc VCODE 0 255 1",
            "wrdata out.dat v(adc_in) v(vsum)",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _standby_8b_deck(vdd: float, *, cell_name: str = CELL_NAME_8B) -> str:
    pre_lines = [f"X_PRE{b} vdd pre{b} vdd vdd vss vss {CLKINV_4_CELL}" for b in range(BITS_8)]
    buf_lines = [
        f"X_B{b} pre{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(BITS_8)
    ]
    drv_msb = " ".join(f"drv{b}" for b in range(BITS_8 - 1, -1, -1))
    return "\n".join(
        [
            "* Full 8-bit ADC channel standby leakage at step=8'hFF, adc_in=0V",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"X_TIEL lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_TERM lo drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
            *pre_lines,
            *buf_lines,
            f"XR2R vss drv_term {drv_msb} vsum vss {cell_name}",
            f"X_TIEL_C cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_CMP vsum vsum cmp_lo cmp_raw vdd vdd vss vss {gf180.AOI21_1_CELL}",
            f"X_INV_CMP cmp_raw cmp_mid vdd vdd vss vss {gf180.INV_1_CELL}",
            f"X_POST cmp_mid cmp_out vdd vdd vss vss {BUF_2_CELL}",
            ".options klu reltol=1e-4 vntol=1e-5 abstol=1e-12",
            ".control",
            "op",
            "let i_off = abs(i(VDD)) * 1e9",
            "let v_cmp = v(cmp_out)",
            "echo $&i_off $&v_cmp > stby.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _tran_8b_deck(
    vdd: float,
    vin: float,
    *,
    cell_name: str = CELL_NAME_8B,
    c_vsum_pf: float = 0.5,
) -> str:
    # Step 127 (0111_1111) -> 128 (1000_0000) at t=500ns with 2ns edges.
    # Synchronous s7/s6..0 transitions through clkinv_4 -> clkbuf_20 produce ~2.1-2.7 ns
    # settling (via clkinv_4 NMOS/PMOS skew), whereas pure RC-limited / worst-case skew
    # settling is 10-22 ns (>135x margin inside the 3,125 ns 320 kHz ramp step).
    step_pulses = [
        f"VS7 s7 0 PULSE(0.0 {vdd} 500n 2n 2n 5u 10u)",
        *[f"VS{b} s{b} 0 PULSE({vdd} 0.0 500n 2n 2n 5u 10u)" for b in range(6, -1, -1)],
    ]
    pre_lines = [f"X_PRE{b} s{b} pre{b} vdd vdd vss vss {CLKINV_4_CELL}" for b in range(BITS_8)]
    buf_lines = [
        f"X_B{b} pre{b} drv{b} vdd vdd vss vss {gf180.CLKBUF_20_CELL}" for b in range(BITS_8)
    ]
    drv_msb = " ".join(f"drv{b}" for b in range(BITS_8 - 1, -1, -1))
    return "\n".join(
        [
            "* Worst-case 8-bit major-carry (127->128) -0.5 LSB transient settling (3-stage comparator)",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VADC adc_in 0 {vin:.9f}",
            *step_pulses,
            f"X_TIEL lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_TERM lo drv_term vdd vdd vss vss {gf180.CLKBUF_20_CELL}",
            *pre_lines,
            *buf_lines,
            f"XR2R vss drv_term {drv_msb} vsum adc_in {cell_name}",
            f"CVSUM vsum vss {c_vsum_pf}p",
            f"X_TIEL_C cmp_lo vdd vdd vss vss {gf180.TIEL_CELL}",
            f"X_CMP vsum vsum cmp_lo cmp_raw vdd vdd vss vss {gf180.AOI21_1_CELL}",
            f"X_INV_CMP cmp_raw cmp_mid vdd vdd vss vss {gf180.INV_1_CELL}",
            f"X_POST cmp_mid cmp_out vdd vdd vss vss {BUF_2_CELL}",
            ".options klu method=gear reltol=1e-4",
            ".control",
            "tran 5n 2500n",
            f"let vmid_v = {vdd} / 2",
            "set vmid = $&vmid_v",
            "meas tran v_pre FIND v(cmp_out) AT=490n",
            "meas tran t_cross WHEN v(cmp_out)=$vmid CROSS=LAST",
            "meas tran v_final FIND v(cmp_out) AT=2400n",
            "echo $&t_cross $&v_final $&v_pre > tran.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _run_ngspice_batch(td: Path, deck_name: str, expected_out: str, timeout: int = 300) -> Path:
    res = subprocess.run(
        ["ngspice", "-b", deck_name],
        cwd=td,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    out_path = td / expected_out
    if res.returncode != 0 or not out_path.is_file():
        raise RuntimeError(
            f"ngspice failed on {deck_name} (rc={res.returncode}):\n"
            f"{res.stdout[-1000:]}\n{res.stderr[-1000:]}"
        )
    return out_path


def _setup_8b_sim_dir(
    td: Path,
    r2r_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    extra_env_lines: tuple[str, ...] = (),
) -> None:
    (td / ".spiceinit").write_text("\n".join(gf180.NGSPICE_INIT_COMMANDS) + "\n", encoding="utf-8")
    (td / "r2r.cir").write_text(r2r_text, encoding="utf-8")
    (td / "sc.spice").write_text(sc_text, encoding="utf-8")
    env_text = analog.ngspice_env(
        corner,
        rcorner,
        includes=[td / "r2r.cir"],
        vdd=vdd,
        temp=temp,
        sc_spice_override=td / "sc.spice",
        extra_lines=extra_env_lines,
    )
    (td / "env.spice").write_text(env_text, encoding="utf-8")


def _run_adc_8b_dc(
    r2r_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    *,
    measure_standby: bool = False,
    include_pre_inv: bool = True,
    reltol: float = 1e-4,
    vntol: float = 1e-5,
    abstol: float = 1e-10,
    extra_env_lines: tuple[str, ...] = (),
) -> tuple[list[float], float, float | None]:
    with tempfile.TemporaryDirectory(prefix="adc8b_dc_") as tmp:
        td = Path(tmp)
        _setup_8b_sim_dir(
            td, r2r_text, sc_text, corner, rcorner, vdd, temp, extra_env_lines=extra_env_lines
        )

        # Deck 1: standalone 16-FET 3-stage comparator threshold V_M.
        (td / "vm.spice").write_text(_vm_3stg_deck(vdd), encoding="utf-8")
        vm_path = _run_ngspice_batch(td, "vm.spice", "vm.dat")
        vm_v = float(vm_path.read_text(encoding="utf-8").strip().split()[0])

        # Deck 2: 256-code linear vsum-servo sweep using measured 3-stage V_M.
        (td / "servo.spice").write_text(
            _servo_8b_deck(
                vdd,
                vm_v,
                include_pre_inv=include_pre_inv,
                reltol=reltol,
                vntol=vntol,
                abstol=abstol,
            ),
            encoding="utf-8",
        )
        out_path = _run_ngspice_batch(td, "servo.spice", "out.dat")
        trips_all: list[float] = []
        for line in out_path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) >= 2:
                trips_all.append(float(parts[1]))
        assert len(trips_all) == 256, f"Expected 256 sweep points, got {len(trips_all)}"
        trips = trips_all[:255]

        i_off_na: float | None = None
        if measure_standby:
            (td / "stby.spice").write_text(_standby_8b_deck(vdd), encoding="utf-8")
            stby_path = _run_ngspice_batch(td, "stby.spice", "stby.dat")
            stby_parts = stby_path.read_text(encoding="utf-8").strip().split()
            i_off_na = float(stby_parts[0])
            v_cmp_stby = float(stby_parts[1])
            assert v_cmp_stby < 0.05, (
                f"8-bit ADC standby {corner}/{rcorner} {vdd:.1f}V {temp:.0f}C: "
                f"cmp_out={v_cmp_stby:.4f} V >= 0.05 V at step=8'hFF, adc_in=0 V"
            )
        return trips, vm_v, i_off_na


def _run_adc_8b_mc_dc(
    r2r_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    *,
    extra_env_lines: tuple[str, ...] = (),
) -> tuple[list[float], float]:
    """Fast stall-free 2-deck 8-bit MC solver: 3-stage V_M + alpha, then open-loop V_est(k)."""
    with tempfile.TemporaryDirectory(prefix="adc8b_mc_") as tmp:
        td = Path(tmp)
        _setup_8b_sim_dir(
            td, r2r_text, sc_text, corner, rcorner, vdd, temp, extra_env_lines=extra_env_lines
        )
        (td / "vm.spice").write_text(_vm_3stg_deck(vdd), encoding="utf-8")
        vm_path = _run_ngspice_batch(td, "vm.spice", "vm.dat")
        vm_v = float(vm_path.read_text(encoding="utf-8").strip().split()[0])

        (td / "alpha.spice").write_text(_alpha_8b_deck(vdd), encoding="utf-8")
        alpha_path = _run_ngspice_batch(td, "alpha.spice", "alpha.dat")
        alpha = float(alpha_path.read_text(encoding="utf-8").strip().split()[0])

        (td / "lad.spice").write_text(_openloop_8b_deck(vdd, vm_v), encoding="utf-8")
        out_path = _run_ngspice_batch(td, "lad.spice", "out.dat")
        trips_all: list[float] = []
        for line in out_path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) >= 3:
                vsum, v_est = float(parts[1]), float(parts[2])
                trips_all.append(v_est + (vm_v - vsum) / alpha)
        assert len(trips_all) == 255, f"Expected 255 MC sweep points, got {len(trips_all)}"
        return trips_all, vm_v


def simulate_adc_8b_transient(
    spice: Path,
    corner_results: list[AdcCornerResult] | None = None,
    *,
    corners: tuple[tuple[str, str, float, float], ...] = TRAN_CORNERS_8B,
    c_vsum_pf: float = 0.5,
) -> list[AdcTranResult]:
    """Run worst-case major-carry `127 -> 128` `-0.5 LSB` transient settling checks (3-stage cmp)."""
    if not corners:
        return []
    r2r_text = analog.spice_to_ngspice(spice)
    _, _, sc_spice_path = gf180.ngspice_pdk_files()
    sc_subset = _extract_sc_subckts(sc_spice_path.read_text(encoding="utf-8"), ADC_8B_TARGET_CELLS)
    by_key = (
        {(r.corner, r.rcorner, r.vdd, r.temp): r for r in corner_results}
        if corner_results is not None
        else {}
    )

    def _run_one(spec: tuple[str, str, float, float]) -> AdcTranResult:
        corner, rcorner, vdd, temp = spec
        dc_res = by_key.get(spec)
        if dc_res is not None:
            trips = list(dc_res.trips)
        else:
            trips, _, _ = _run_adc_8b_dc(r2r_text, sc_subset, corner, rcorner, vdd, temp)
        vin = 0.5 * (trips[127] + trips[128])
        with tempfile.TemporaryDirectory(prefix="adc8b_tran_") as tmp:
            td = Path(tmp)
            _setup_8b_sim_dir(td, r2r_text, sc_subset, corner, rcorner, vdd, temp)
            (td / "tran.spice").write_text(
                _tran_8b_deck(vdd, vin, c_vsum_pf=c_vsum_pf), encoding="utf-8"
            )
            tran_path = _run_ngspice_batch(td, "tran.spice", "tran.dat")
            parts = tran_path.read_text(encoding="utf-8").strip().split()
            t_cross = float(parts[0])
            v_final = float(parts[1])
            v_pre = float(parts[2])
        return AdcTranResult(
            corner=corner,
            rcorner=rcorner,
            vdd=vdd,
            temp=temp,
            vin=vin,
            t_resolve_ns=(t_cross - 500e-9) * 1e9,
            v_final=v_final,
            v_pre=v_pre,
        )

    with ThreadPoolExecutor(max_workers=min(len(corners), os.cpu_count() or 4)) as ex:
        return list(ex.map(_run_one, corners))


def simulate_adc_corners(
    spice: Path,
    corners: tuple[tuple[str, str, float, float, float, float], ...] | None = None,
    *,
    bits: int = BITS,
) -> list[AdcCornerResult]:
    """Run parallel multi-corner ngspice comparator sweeps (4-bit 10-corner or 8-bit 7-corner)."""
    _adc_defaults(bits)
    resolved_corners = (
        (PVT_CORNERS_8B if bits == BITS_8 else PVT_CORNERS) if corners is None else corners
    )
    if not resolved_corners:
        return []

    if bits == BITS_8:
        r2r_text = analog.spice_to_ngspice(spice)
        _, _, sc_spice_path = gf180.ngspice_pdk_files()
        sc_subset = _extract_sc_subckts(
            sc_spice_path.read_text(encoding="utf-8"), ADC_8B_TARGET_CELLS
        )

        def _run_corner_8b(spec: tuple[str, str, float, float, float, float]) -> AdcCornerResult:
            corner, rcorner, vdd, temp, max_dnl, max_inl = spec
            trips, vm_v, i_off_na = _run_adc_8b_dc(
                r2r_text,
                sc_subset,
                corner,
                rcorner,
                vdd,
                temp,
                measure_standby=True,
            )
            return AdcCornerResult(
                corner=corner,
                rcorner=rcorner,
                vdd=vdd,
                temp=temp,
                trips=tuple(trips),
                linearity=analog.measure_linearity(trips),
                max_dnl_limit=max_dnl,
                max_inl_limit=max_inl,
                bits=BITS_8,
                vm_v=vm_v,
                i_off_na=i_off_na,
            )

        with ThreadPoolExecutor(max_workers=min(len(resolved_corners), os.cpu_count() or 4)) as ex:
            return list(ex.map(_run_corner_8b, resolved_corners))

    def _run_corner(spec: tuple[str, str, float, float, float, float]) -> AdcCornerResult:
        corner, rcorner, vdd, temp, max_dnl, max_inl = spec
        (trips,) = analog.run_ngspice(
            ADC_DIR / "adc_ramp.spice", spice, corner, rcorner, vdd=vdd, temp=temp
        )
        return AdcCornerResult(
            corner=corner,
            rcorner=rcorner,
            vdd=vdd,
            temp=temp,
            trips=tuple(trips),
            linearity=analog.measure_linearity(trips),
            max_dnl_limit=max_dnl,
            max_inl_limit=max_inl,
            bits=BITS,
        )

    with ThreadPoolExecutor(max_workers=min(len(resolved_corners), os.cpu_count() or 4)) as ex:
        return list(ex.map(_run_corner, resolved_corners))


def simulate_adc_mc(
    spice: Path,
    *,
    trials: int = 50,
    vdd: float | None = None,
    temp: float = 27.0,
    ar_pct_um: float = analog.DEFAULT_RES_AR_PCT_UM,
    seed: int = 42,
    include_global: bool = False,
    bits: int = BITS,
) -> analog.MonteCarloSummary:
    """Run `trials` Monte Carlo ADC sweeps with local Pelgrom + FET mismatch.

    Defaults to pure local mismatch on `typical`/`res_typical` (since global PVT skew is covered by
    the multi-corner sweep); set `include_global=True` to also sample `statistical`/`res_statistical`
    global process corners. Supports both 4-bit (default `vdd=3.3`) and 8-bit (default `vdd=5.0`).
    """
    if trials < 1:
        raise ValueError(f"Expected trials >= 1 for Monte Carlo sweep, got {trials}")
    _adc_defaults(bits)
    resolved_vdd = (5.0 if bits == BITS_8 else 3.3) if vdd is None else vdd
    base_netlist = analog.spice_to_ngspice(spice)
    _, _, sc_spice_path = gf180.ngspice_pdk_files()
    sc_base_text = sc_spice_path.read_text(encoding="utf-8")
    corner = "statistical" if include_global else "typical"
    rcorner = "res_statistical" if include_global else "res_typical"

    if bits == BITS_8:
        sc_subset = _extract_sc_subckts(sc_base_text, ADC_8B_TARGET_CELLS)

        def _run_trial_8b(trial_idx: int) -> tuple[analog.LinearityResult, float]:
            rng = random.Random(seed + trial_idx * 1009)
            perturbed_r2r, n_res = analog.inject_resistor_mismatch(
                base_netlist, rng, ar_pct_um=ar_pct_um
            )
            assert n_res > 0, (
                f"Expected >=1 {gf180.RES_MODEL} resistors in {spice}, perturbed {n_res}"
            )
            perturbed_sc, n_fet = analog.inject_fet_mismatch(sc_subset, ADC_8B_TARGET_CELLS, rng)
            assert n_fet > 0, f"Expected >=1 MOSFETs in 8-bit ADC cells ({sc_spice_path})"
            trips, _ = _run_adc_8b_mc_dc(
                perturbed_r2r,
                perturbed_sc,
                corner,
                rcorner,
                resolved_vdd,
                temp,
                extra_env_lines=(f".options seed={seed + trial_idx + 1}",),
            )
            assert len(trips) == (1 << BITS_8) - 1, (
                f"8-bit MC trial {trial_idx}: expected 255 trips, got {len(trips)}"
            )
            return analog.measure_linearity(trips), trips[len(trips) // 2]

        with ThreadPoolExecutor(max_workers=min(trials, os.cpu_count() or 4)) as ex:
            pairs = list(ex.map(_run_trial_8b, range(trials)))
    else:
        target_cells = (
            gf180.CLKINV_12_CELL,
            gf180.AOI21_1_CELL,
            gf180.INV_1_CELL,
            gf180.TIEL_CELL,
        )

        def _run_trial_4b(trial_idx: int) -> tuple[analog.LinearityResult, float]:
            rng = random.Random(seed + trial_idx * 1009)
            perturbed_r2r, n_res = analog.inject_resistor_mismatch(
                base_netlist, rng, ar_pct_um=ar_pct_um
            )
            assert n_res > 0, (
                f"Expected >=1 {gf180.RES_MODEL} resistors in {spice}, perturbed {n_res}"
            )
            perturbed_sc, n_fet = analog.inject_fet_mismatch(sc_base_text, target_cells, rng)
            assert n_fet > 0, f"Expected >=1 MOSFETs in ADC cells ({sc_spice_path})"
            with tempfile.TemporaryDirectory() as sc_tmp:
                sc_override = Path(sc_tmp) / "sc_mc.spice"
                sc_override.write_text(perturbed_sc, encoding="utf-8")
                (trips,) = analog.run_ngspice(
                    ADC_DIR / "adc_ramp.spice",
                    spice,
                    corner,
                    rcorner,
                    vdd=resolved_vdd,
                    temp=temp,
                    spice_text_override=perturbed_r2r,
                    sc_spice_override=sc_override,
                    extra_env_lines=(f".options seed={seed + trial_idx + 1}",),
                )
            assert len(trips) == (1 << BITS) - 1, (
                f"MC trial {trial_idx}: expected 15 trips, got {len(trips)}"
            )
            return analog.measure_linearity(trips), trips[len(trips) // 2]

        with ThreadPoolExecutor(max_workers=min(trials, os.cpu_count() or 4)) as ex:
            pairs = list(ex.map(_run_trial_4b, range(trials)))

    linearities = [p[0] for p in pairs]
    mid_voltages = [p[1] for p in pairs]
    return analog.summarize_mc(
        linearities,
        vdd=resolved_vdd,
        temp=temp,
        ar_pct_um=ar_pct_um,
        include_global=include_global,
        mid_voltages=mid_voltages,
    )


def extract_adc_pex(
    gds: Path,
    out_dir: Path,
    pins: list[str] | None = None,
    *,
    bits: int = BITS,
) -> analog.PexResult:
    """Extract polygon-level Magic PEX (`r2r_ladder_{4,8}bit_sum.pex.spice`) from `gds`."""
    cell_name, _, _, _, _, default_pins = _adc_defaults(bits)
    pex_dir = out_dir / ("pex_8b" if bits == BITS_8 else "pex")
    pex_spice = out_dir / f"{cell_name}.pex.spice"
    return analog.run_magic_pex(gds, cell_name, pins or default_pins, pex_spice, pex_dir)


def _report_adc_corners(results: list[AdcCornerResult], label_prefix: str) -> None:
    for r in results:
        label = f"{label_prefix} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert len(r.trips) == r.expected_steps, (
            f"{label}: measured {len(r.trips)}/{r.expected_steps} trip points!"
        )
        assert r.trips_in_range, (
            f"{label}: trip points [{r.trips[0]:.3f}..{r.trips[-1]:.3f}]V "
            f"(active={r.active_codes}/{r.expected_steps} in [0, {r.vdd:.1f}V]) out of range!"
        )
        assert r.standby_ok, f"{label}: standby I_off={r.i_off_na:.3f} nA exceeds limit!"
        assert r.linearity.monotonic, f"{label}: non-monotonic!"
        assert r.linearity.max_dnl < r.max_dnl_limit and r.linearity.max_inl < r.max_inl_limit, (
            f"{label}: linearity failed "
            f"(max|DNL|={r.linearity.max_dnl:.4f} >= {r.max_dnl_limit}, "
            f"max|INL|={r.linearity.max_inl:.4f} >= {r.max_inl_limit})"
        )
        extra = ""
        if r.bits == BITS_8:
            extra = f", active={r.active_codes}/{r.expected_steps}"
            if r.vm_v is not None:
                extra += f", V_M={r.vm_v:.3f}V"
            if r.i_off_na is not None:
                extra += f", I_off={r.i_off_na:.3f}nA"
        print(
            f"  [{label_prefix} | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"{len(r.trips) + 1}-step ngspice OK: "
            f"Vtrip={r.trips[0]:.3f}V..{r.trips[-1]:.3f}V, "
            f"max|DNL|={r.linearity.max_dnl:.4f} LSB, max|INL|={r.linearity.max_inl:.4f} LSB"
            f"{extra}",
            flush=True,
        )


def _report_adc_8b_transients(results: list[AdcTranResult], label_prefix: str) -> None:
    for r in results:
        label = f"{label_prefix} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert r.ok, (
            f"{label}: transient settling failed "
            f"(t_resolve={r.t_resolve_ns:.2f} ns >= {r.max_t_resolve_ns:.1f} ns or "
            f"v_final={r.v_final:.4f} V >= {r.max_v_final:.2f} V)"
        )
        print(
            f"  [{label_prefix} | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"127->128 -0.5 LSB OK: Vin={r.vin:.4f}V, "
            f"t_resolve={r.t_resolve_ns:.2f} ns, V_final={r.v_final:.6f} V",
            flush=True,
        )


def build(out_dir: Path | None = None, *, bits: int = BITS) -> Path:
    """Build passive 4-bit or 8-bit summing R-2R ADC macro (GDS/LEF/LIB/SPICE) and render PNG."""
    resolved_dir = out_dir or (REPO_ROOT / "gen/adc")
    s, adc, pins = build_adc(bits=bits)
    gds, _, _, _ = analog.emit_macro(s, adc, pins, resolved_dir)

    png = analog.render_gds(gds, resolved_dir / f"{adc.name}.png", width=1600, height=900)
    print(f"[adc] Rendered {png}")
    print(
        f"{adc.name}: {adc.info['width']:.2f} x {adc.info['height']:.2f} um "
        f"({adc.info['area']:.2f} um^2)"
    )
    return resolved_dir


def compare_adc_corners(
    pex_results: list[AdcCornerResult],
    klayout_results: list[AdcCornerResult],
    *,
    max_delta_inl_lsb: float = analog.MAX_DUAL_EXTRACTOR_DELTA_INL_LSB,
) -> list[tuple[AdcCornerResult, analog.DualExtractorInlDelta]]:
    """Pair Magic PEX and KLayout-extracted ADC corners and compute per-step ΔINL."""
    if len(pex_results) != len(klayout_results):
        raise ValueError(
            f"ADC corner count mismatch: pex={len(pex_results)} vs klayout={len(klayout_results)}"
        )
    by_key = {(r.corner, r.rcorner, r.vdd, r.temp): r for r in klayout_results}
    paired: list[tuple[AdcCornerResult, analog.DualExtractorInlDelta]] = []
    for pex_r in pex_results:
        key = (pex_r.corner, pex_r.rcorner, pex_r.vdd, pex_r.temp)
        kl_r = by_key.get(key)
        if kl_r is None:
            raise ValueError(f"Missing KLayout reference corner {key} for ADC ΔINL comparison")
        paired.append(
            (
                pex_r,
                analog.compare_inl(
                    pex_r.trips,
                    kl_r.trips,
                    max_delta_inl_lsb=max_delta_inl_lsb,
                ),
            )
        )
    return paired


def verify(out_dir: Path | None = None, *, bits: int = BITS) -> Path:
    """Verify built 4-bit or 8-bit summing R-2R ADC macro (DRC/LVS, Magic extresist PEX, Netgen, PVT/ΔINL)."""
    cell_name, _, _, _, _, pins = _adc_defaults(bits)
    tool_checks = tools.check_native_tools(("klayout", "magic"))
    bad_tools = [c for c in tool_checks if not c.ok]
    assert not bad_tools, (
        "Native tool version mismatch vs LibreLane "
        f"{tools.LIBRELANE_VERSION}: "
        + ", ".join(f"{c.name}={c.actual} (expected {c.expected})" for c in bad_tools)
    )

    resolved_dir = out_dir or (REPO_ROOT / "gen/adc")
    gds = resolved_dir / f"{cell_name}.gds"
    spice = resolved_dir / f"{cell_name}.spice"
    assert gds.is_file(), f"Missing built ADC GDS: {gds} (run adc.build(bits={bits}) first)"
    assert spice.is_file(), f"Missing built ADC SPICE: {spice} (run adc.build(bits={bits}) first)"

    drc_dir = resolved_dir / ("drc_8b" if bits == BITS_8 else "drc")
    lvs_dir = resolved_dir / ("lvs_8b" if bits == BITS_8 else "lvs")
    netgen_dir = resolved_dir / ("netgen_8b" if bits == BITS_8 else "netgen")

    drc = analog.run_klayout_drc(gds, drc_dir)
    assert drc.clean, f"KLayout DRC failed on {gds}:\n{drc.log}"
    print(f"  [Analog check | {cell_name}] KLayout DRC clean.")

    lvs = analog.run_klayout_lvs(gds, spice, lvs_dir, cell_name, pins=pins)
    assert lvs.matched, f"KLayout LVS mismatch on {cell_name}:\n{lvs.log}"
    assert lvs.pins_match, (
        f"LVS extracted pin mismatch on {cell_name}: "
        f"extracted={sorted(lvs.ext_pins)} vs expected={sorted(lvs.expected_pins)}"
    )
    assert lvs.cir_path is not None and lvs.cir_path.is_file(), (
        f"KLayout LVS did not emit extracted netlist for {cell_name}"
    )
    print(f"  [Analog check | {cell_name}] KLayout LVS (component-graph schematic vs GDS) matched.")

    klayout_spice = resolved_dir / f"{cell_name}.klayout.spice"
    klayout_spice.write_text(
        analog.normalize_klayout_lvs_spice(
            lvs.cir_path.read_text(encoding="utf-8"), cell_name, pins
        ),
        encoding="utf-8",
    )

    pex = extract_adc_pex(gds, resolved_dir, pins=pins, bits=bits)
    assert pex.ok and pex.has_extresist and pex.lvs_spice_path is not None, (
        f"Magic RC PEX extraction on {cell_name} incomplete: "
        f"n_res={pex.n_res}, n_par_res={pex.n_par_res}, n_cap={pex.n_cap}, "
        f"lvs_spice_path={pex.lvs_spice_path}"
    )
    print(
        f"  [Magic PEX | {cell_name}] Extracted {pex.spice_path} "
        f"(R={pex.n_res}, R_par={pex.n_par_res}, C={pex.n_cap}, bleed={pex.n_float_bleed})"
    )

    netgen = analog.run_netgen_lvs(pex.lvs_spice_path, klayout_spice, cell_name, netgen_dir)
    assert netgen.bulk_ok, (
        f"Dual-extractor bulk terminal mismatch on {cell_name}: "
        f"magic={sorted(set(netgen.magic_bulk_nodes))} vs "
        f"klayout={sorted(set(netgen.klayout_bulk_nodes))} (expected {{'VSS'}})"
    )
    assert netgen.matched_uniquely, (
        f"Netgen dual-extractor LVS (Magic vs KLayout) failed on {cell_name}:\n{netgen.report}"
    )
    print(
        f"  [Dual-extractor | {cell_name}] Netgen LVS matched uniquely "
        f"(Magic vs KLayout, bulk=VSS across {len(netgen.magic_bulk_nodes)} resistors)."
    )

    kl_prefix = "ADC8 KLayout" if bits == BITS_8 else "ADC KLayout"
    kl_results = simulate_adc_corners(klayout_spice, bits=bits)
    _report_adc_corners(kl_results, label_prefix=kl_prefix)
    if bits == BITS_8:
        _report_adc_8b_transients(
            simulate_adc_8b_transient(klayout_spice, kl_results), label_prefix="ADC8 tran"
        )

    pex_prefix = "ADC8 PEX check" if bits == BITS_8 else "ADC PEX check"
    pex_results = simulate_adc_corners(pex.spice_path, bits=bits)
    _report_adc_corners(pex_results, label_prefix=pex_prefix)
    if bits == BITS_8:
        _report_adc_8b_transients(
            simulate_adc_8b_transient(pex.spice_path, pex_results), label_prefix="ADC8 PEX tran"
        )

    steps = 1 << bits
    for r, delta in compare_adc_corners(pex_results, kl_results):
        label = f"{cell_name} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert delta.ok, (
            f"{label}: dual-extractor ΔINL failed "
            f"(max|INL_Magic_PEX - INL_KLayout|={delta.max_delta_inl:.4f} LSB "
            f">= {delta.limit_lsb:.2f} LSB at step={delta.worst_code})"
        )
        print(
            f"  [Dual-extractor | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"{steps}-step ΔINL OK: max|ΔINL|={delta.max_delta_inl:.4f} LSB "
            f"(< {delta.limit_lsb:.2f} LSB, step={delta.worst_code}, "
            f"KLayout={delta.ref_max_inl:.4f}, MagicPEX={delta.pex_max_inl:.4f})",
            flush=True,
        )
    return resolved_dir


def main() -> None:
    ap = argparse.ArgumentParser(description="Build & verify 4-bit or 8-bit Ramp ADC macro.")
    ap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "gen/adc")
    ap.add_argument(
        "--bits",
        type=int,
        choices=(BITS, BITS_8),
        default=BITS,
        help=f"ADC resolution in bits (4 or 8, default: {BITS})",
    )
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument(
        "--build-only",
        action="store_true",
        help="Build GDS/LEF/LIB/SPICE and PNG without running DRC/LVS/ngspice/PEX",
    )
    mode.add_argument(
        "--verify-only",
        action="store_true",
        help="Run DRC/LVS/ngspice/PEX verification against existing artifacts in --out-dir",
    )
    ap.add_argument(
        "--check-spef",
        type=Path,
        default=None,
        help="Verify post-PnR ua/adc_in, vsum, and in_drv/term_drv routing parasitics in SPEF",
    )
    ap.add_argument(
        "--channels",
        type=int,
        default=CHANNELS,
        help=f"Number of ADC channels expected by --check-spef (default: {CHANNELS})",
    )
    ap.add_argument(
        "--in-nets",
        type=str,
        default=None,
        help="Comma-separated analog input net names for --check-spef (e.g. ua[12],ua[13],ua[14],ua[15])",
    )
    ap.add_argument(
        "--mc",
        type=int,
        default=0,
        help="Run N-trial Monte Carlo local-mismatch sweep and exit (e.g. 50)",
    )
    ap.add_argument(
        "--mc-ar",
        type=float,
        default=analog.DEFAULT_RES_AR_PCT_UM,
        help=f"Pelgrom resistor mismatch A_R in %%*um (default: {analog.DEFAULT_RES_AR_PCT_UM})",
    )
    ap.add_argument(
        "--mc-global",
        action="store_true",
        help="Include global statistical/res_statistical process corners in addition to local mismatch",
    )
    args = ap.parse_args()

    if args.mc < 0:
        ap.error(f"--mc must be >= 0 (got {args.mc})")

    if args.mc > 0:
        cell_name = _adc_defaults(args.bits)[0]
        pex_cand = args.out_dir / f"{cell_name}.pex.spice"
        spice_cand = pex_cand if pex_cand.is_file() else (args.out_dir / f"{cell_name}.spice")
        spice = find_spice(
            explicit=spice_cand if spice_cand.is_file() else None,
            prefer_pex=True,
            bits=args.bits,
        )
        assert spice is not None, (
            f"Missing built {args.bits}-bit ADC SPICE/PEX netlist "
            f"(run uv run python -m adc --bits {args.bits} first)"
        )
        if args.bits == BITS_8:
            dnl_limit = 1.75 if args.mc_global else 1.5
            s = simulate_adc_mc(
                spice,
                trials=args.mc,
                vdd=5.0,
                ar_pct_um=args.mc_ar,
                include_global=args.mc_global,
                bits=BITS_8,
            )
            mc_mode = "global+local" if s.include_global else "local"
            off_str = f", Vmid_std={s.offset_mv_std:.2f} mV" if s.offset_mv_std is not None else ""
            print(
                f"  [ADC8 MC | {spice.name} 5.0V N={s.n_trials} {mc_mode} "
                f"A_R={s.ar_pct_um:.2f}%*um] "
                f"monotonic={s.monotonic_count}/{s.n_trials} ({s.monotonic_yield * 100:.1f}%), "
                f"|DNL| mean={s.dnl_mean:.4f} (+3s={s.dnl_p3sigma:.4f}, max={s.dnl_max:.4f}) LSB, "
                f"min_dnl={s.min_dnl_mean:+.4f} (-3s={s.min_dnl_m3sigma:+.4f}, "
                f"min={s.min_dnl_min:+.4f}) LSB, "
                f"|INL| mean={s.inl_mean:.4f} (+3s={s.inl_p3sigma:.4f}, max={s.inl_max:.4f}) LSB"
                f"{off_str}",
                flush=True,
            )
            assert s.monotonic_yield >= 0.96, (
                f"ADC8 5.0V MC monotonic yield {s.monotonic_yield * 100:.1f}% < 96%"
            )
            assert s.min_dnl_m3sigma > -1.0, (
                f"ADC8 5.0V MC signed min_dnl mu-3sigma={s.min_dnl_m3sigma:+.4f} LSB <= -1.0 LSB"
            )
            assert s.dnl_p3sigma < dnl_limit, (
                f"ADC8 5.0V MC |DNL| mu+3sigma={s.dnl_p3sigma:.4f} LSB >= {dnl_limit} LSB"
            )
            assert s.inl_p3sigma < 1.0, (
                f"ADC8 5.0V MC |INL| mu+3sigma={s.inl_p3sigma:.4f} LSB >= 1.0 LSB"
            )
            return

        dnl_limit = 0.75 if args.mc_global else 0.5
        for vdd in (3.3, 5.0):
            s = simulate_adc_mc(
                spice,
                trials=args.mc,
                vdd=vdd,
                ar_pct_um=args.mc_ar,
                include_global=args.mc_global,
                bits=BITS,
            )
            mc_mode = "global+local" if s.include_global else "local"
            off_str = f", Vmid_std={s.offset_mv_std:.2f} mV" if s.offset_mv_std is not None else ""
            print(
                f"  [ADC MC | {spice.name} {vdd:.1f}V N={s.n_trials} {mc_mode} "
                f"A_R={s.ar_pct_um:.2f}%*um] "
                f"monotonic={s.monotonic_count}/{s.n_trials} ({s.monotonic_yield * 100:.1f}%), "
                f"|DNL| mean={s.dnl_mean:.4f} (+3s={s.dnl_p3sigma:.4f}, max={s.dnl_max:.4f}, "
                f"min_dnl={s.min_dnl_min:+.4f}) LSB, "
                f"|INL| mean={s.inl_mean:.4f} (+3s={s.inl_p3sigma:.4f}, max={s.inl_max:.4f}) LSB"
                f"{off_str}",
                flush=True,
            )
            assert s.monotonic_yield == 1.0, (
                f"ADC {vdd:.1f}V MC monotonic yield {s.monotonic_yield * 100:.1f}% < 100%"
            )
            assert s.dnl_p3sigma < dnl_limit, (
                f"ADC {vdd:.1f}V MC |DNL| mu+3sigma={s.dnl_p3sigma:.4f} LSB >= {dnl_limit} LSB"
            )
            assert s.inl_p3sigma < 0.5, (
                f"ADC {vdd:.1f}V MC |INL| mu+3sigma={s.inl_p3sigma:.4f} LSB >= 0.5 LSB"
            )
        return

    if args.check_spef is not None:
        spef_files = (
            [args.check_spef]
            if args.check_spef.is_file()
            else sorted(args.check_spef.rglob("*.spef"))
        )
        assert spef_files, f"No SPEF files found under {args.check_spef}"
        in_nets = (
            tuple(n.strip() for n in args.in_nets.split(",") if n.strip()) if args.in_nets else None
        )
        channels = len(in_nets) if in_nets is not None else args.channels
        tag = f"ADC{args.bits} SPEF check" if args.bits == BITS_8 else "ADC SPEF check"
        for spef in spef_files:
            res = check_adc_parasitics(spef, channels=channels, bits=args.bits, in_nets=in_nets)
            assert res.ok, "; ".join(res.violations)
            print(f"  [{tag} | {spef.name}] OK: {format_parasitics_summary(res.channels)}")
        return

    if not args.verify_only:
        build(out_dir=args.out_dir, bits=args.bits)
    if not args.build_only:
        verify(out_dir=args.out_dir, bits=args.bits)


if __name__ == "__main__":
    main()
