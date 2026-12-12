"""GF180MCU technology enablement on kfactory: PDK paths, layer map, and `ppolyf_u_1k_6p0` pcells."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
import functools
import os
from pathlib import Path

try:
    import kfactory as kf
    from kfactory import kdb
    from kfactory.layer import constant
except ImportError:  # pragma: no cover - layout pcells only needed for GDS generation
    kf = None  # type: ignore[assignment]
    kdb = None  # type: ignore[assignment]
    constant = None  # type: ignore[assignment]

PDK_ROOT = Path(os.environ.get("PDK_ROOT", "/home/exedev/workspace/pdk"))
GF180_DIR = PDK_ROOT / "gf180mcuD"
SC_LIB = "gf180mcu_fd_sc_mcu7t5v0"
SC_DIR = GF180_DIR / "libs.ref" / SC_LIB
SC_SPICE = SC_DIR / f"spice/{SC_LIB}.spice"
SC_CDL = SC_DIR / f"cdl/{SC_LIB}.cdl"
SC_GDS = SC_DIR / f"gds/{SC_LIB}.gds"
SC_LEF = SC_DIR / f"lef/{SC_LIB}.lef"
IO_SPICE = GF180_DIR / "libs.ref/gf180mcu_fd_io/spice/gf180mcu_fd_io.spice"
DRC_SCRIPT = GF180_DIR / "libs.tech/klayout/drc/run_drc.py"
DRC_ARGS = ("--variant=D",)
LVS_SCRIPT = GF180_DIR / "libs.tech/klayout/lvs/run_lvs.py"
LVS_ARGS = ("--variant=D", "--lvs_sub=VSS", "--top_lvl_pins")
NETGEN_SETUP = GF180_DIR / "libs.tech/netgen/gf180mcuD_setup.tcl"
NG_DESIGN = GF180_DIR / "libs.tech/ngspice/design.ngspice"
NG_LIB = GF180_DIR / "libs.tech/ngspice/sm141064.ngspice"
LYP_PATH = GF180_DIR / "libs.tech/klayout/tech/gf180mcu.lyp"

# Ordered bottom-to-top GF180MCU silicon die-shot palette:
# (layer, datatype, fill_hex, frame_hex, dither_pattern, line_width, transparent, name)
# Omits blanket wells, implants, dualgate, labels, and PR boundaries so the
# analog resistor ladders (SAB/Poly2), active stdcell routing (M1-M3), and
# semi-translucent copper/gold M4/M5 PDN ring & stripes pop cleanly.
SILICON_LAYER_STACK: tuple[tuple[int, int, int, int, int, int, bool, str], ...] = (
    (22, 0, 0x182536, 0x203147, 0, 0, False, "COMP"),
    (30, 0, 0xB83B5E, 0xD44D73, 0, 0, False, "Poly2"),
    (49, 0, 0xFF7B54, 0xFFA372, 0, 1, False, "SAB"),
    (34, 0, 0x2B5C8F, 0x3B78B8, 0, 0, False, "Metal1"),
    (36, 0, 0x2EC4B6, 0x45DFD0, 0, 0, False, "Metal2"),
    (42, 0, 0x9B5DE5, 0xB57EF5, 0, 0, False, "Metal3"),
    (46, 0, 0xD98A4E, 0xF4A261, 5, 1, True, "Metal4"),
    (81, 0, 0xD4AF55, 0xE9C46A, 5, 1, True, "Metal5"),
    (35, 0, 0x72EFDD, 0x72EFDD, 0, 0, False, "Via1"),
    (38, 0, 0xD0A9F5, 0xD0A9F5, 0, 0, False, "Via2"),
    (40, 0, 0xFFCFA3, 0xFFCFA3, 0, 0, False, "Via3"),
    (41, 0, 0xFFF1C1, 0xFFF1C1, 0, 0, False, "Via4"),
)

# GF180MCU 7T 5V0 standard cells used by mixed-signal ADC/DAC macros and wrappers
CLKBUF_20_CELL = f"{SC_LIB}__clkbuf_20"
CLKINV_12_CELL = f"{SC_LIB}__clkinv_12"
CLKINV_4_CELL = f"{SC_LIB}__clkinv_4"
CLKBUF_4_CELL = f"{SC_LIB}__clkbuf_4"
TIEH_CELL = f"{SC_LIB}__tieh"
TIEL_CELL = f"{SC_LIB}__tiel"
AOI21_1_CELL = f"{SC_LIB}__aoi21_1"
INV_1_CELL = f"{SC_LIB}__inv_1"
BUF_2_CELL = f"{SC_LIB}__buf_2"
ENDCAP_CELL = f"{SC_LIB}__endcap"
FILLTIE_CELL = f"{SC_LIB}__filltie"
FILL_1_CELL = f"{SC_LIB}__fill_1"
FILL_2_CELL = f"{SC_LIB}__fill_2"
FILL_4_CELL = f"{SC_LIB}__fill_4"
FILL_8_CELL = f"{SC_LIB}__fill_8"

# ngspice initialization for GF180MCU BSIM3v3/HSA models
NGSPICE_INIT_COMMANDS: tuple[str, ...] = ("set ngbehavior=hsa", "set ng_nomodcheck")

# Shared GF180MCU PVT corners: (corner, rcorner, vdd_V, temp_C)
PVT_CORNERS: tuple[tuple[str, str, float, float], ...] = (
    # TTGF26c 3.3 V +/- 10% PVT (correlated, skewed, and uncorrelated MOS/res cross-corners)
    ("typical", "res_typical", 3.3, 27.0),
    ("ss", "res_ss", 3.0, 125.0),
    ("ff", "res_ff", 3.6, -40.0),
    ("sf", "res_typical", 3.3, 27.0),
    ("fs", "res_typical", 3.3, 27.0),
    ("ss", "res_ff", 3.0, 125.0),
    ("ff", "res_ss", 3.6, -40.0),
    # wafer.space 5.0 V +/- 10% PVT
    ("typical", "res_typical", 5.0, 27.0),
    ("ss", "res_ss", 4.5, 125.0),
    ("ff", "res_ff", 5.5, -40.0),
)

RES_MODEL = "ppolyf_u_1k_6p0"
RES_CELL = "horiz_hres_6p0"
HRES_W = 1.00  # um; nominal ppolyf_u_1k_6p0 finger width
HRES_GUARD_X = 1.20  # 0.45 dualgate->dummy + 0.40 dummy + 0.35 dummy->resistor (DV.8 / HRES.5)
HRES_HEAD_X = 0.81  # 0.61 poly head + 0.20 pplus overhang past res_mk end
HRES_GAP_X = 0.50  # minimum inter-finger pplus-to-pplus spacing
GRID = 0.005  # 5 nm manufacturing grid (um)
SITE_W = 0.56  # 7t5v0 placement/routing grid pitch (um)
ROW_H = 3.92  # 7t5v0 standard-cell row height (um)
ENDCAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__endcap (2 sites)
TAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__filltie (2 sites)
TAP_PITCH = 39.20  # 70 sites (GF180MCU 7T 5V0 well-tap pitch)
CLKBUF20_W = 34.72  # gf180mcu_fd_sc_mcu7t5v0__clkbuf_20 (62 sites)
M3_PITCH = 0.56  # Metal3 horizontal pin track pitch (GF180MCU 7T)

# GF180MCU 7T 5V0 delay cells excluded from hold repair
DLY_EXCLUDED_CELLS: tuple[str, ...] = tuple(
    f"{SC_LIB}__dly{grp}_{drv}" for grp in "abcd" for drv in (1, 2, 4)
)

# Measured GF180MCU 7T 5V0 `fillcap_4` MOS decap (ngspice BSIM3v3: 5.18 fF @ 5.0 V, 5.22 fF @ 3.3 V)
FILLCAP_4_CAP_FF = 5.18
FILLCAP_UNIT_WEIGHTS: dict[str, int] = {
    "fillcap_4": 1,
    "fillcap_8": 2,
    "fillcap_16": 4,
    "fillcap_32": 8,
    "fillcap_64": 16,
}


@dataclass(frozen=True)
class StdcellInfo:
    """Canonical GF180MCU 7T 5V0 stdcell dimensions, M1 pin rects, and LEF antenna areas."""

    name: str
    width: float
    height: float
    pins: dict[str, tuple[float, float, float, float]]  # best M1 landing rect per signal pin
    antenna_gate: dict[str, float]
    antenna_diff: dict[str, float]


# Exact foundry metadata from `gf180mcu_fd_sc_mcu7t5v0.lef` (cross-checked when PDK is present).
STDCELL_INFO: dict[str, StdcellInfo] = {
    TIEH_CELL: StdcellInfo(
        name=TIEH_CELL,
        width=2.24,
        height=ROW_H,
        pins={"Z": (1.220, 2.305, 1.580, 3.390)},
        antenna_gate={},
        antenna_diff={},
    ),
    TIEL_CELL: StdcellInfo(
        name=TIEL_CELL,
        width=2.24,
        height=ROW_H,
        pins={"ZN": (1.220, 0.530, 1.595, 1.650)},
        antenna_gate={},
        antenna_diff={},
    ),
    CLKINV_12_CELL: StdcellInfo(
        name=CLKINV_12_CELL,
        width=14.56,
        height=ROW_H,
        pins={
            "I": (0.620, 1.765, 5.820, 2.150),
            "ZN": (1.265, 2.570, 12.695, 3.045),
        },
        antenna_gate={"I": 10.776000},
        antenna_diff={"ZN": 6.036000},
    ),
    CLKINV_4_CELL: StdcellInfo(
        name=CLKINV_4_CELL,
        width=5.60,
        height=ROW_H,
        pins={
            "I": (0.650, 1.765, 2.710, 2.150),
            "ZN": (3.450, 1.535, 3.835, 2.385),
        },
        antenna_gate={"I": 3.592000},
        antenna_diff={"ZN": 2.256000},
    ),
    CLKBUF_20_CELL: StdcellInfo(
        name=CLKBUF_20_CELL,
        width=34.72,
        height=ROW_H,
        pins={
            "I": (0.630, 1.740, 9.900, 2.120),
            "Z": (12.745, 2.270, 33.135, 3.000),
        },
        antenna_gate={"I": 5.924000},
        antenna_diff={"Z": 10.130000},
    ),
    AOI21_1_CELL: StdcellInfo(
        name=AOI21_1_CELL,
        width=4.48,
        height=ROW_H,
        pins={
            "A2": (0.115, 1.770, 1.010, 2.150),
            "A1": (1.775, 1.770, 2.680, 2.150),
            "B": (2.910, 1.770, 3.815, 2.150),
            "ZN": (1.240, 0.870, 1.545, 2.725),
        },
        antenna_gate={"A1": 1.099500, "A2": 1.099500, "B": 0.913500},
        antenna_diff={"ZN": 1.145600},
    ),
    INV_1_CELL: StdcellInfo(
        name=INV_1_CELL,
        width=2.24,
        height=ROW_H,
        pins={
            "I": (0.710, 1.200, 1.035, 2.200),
            "ZN": (1.265, 0.530, 1.595, 3.390),
        },
        antenna_gate={"I": 1.102000},
        antenna_diff={"ZN": 0.897600},
    ),
    BUF_2_CELL: StdcellInfo(
        name=BUF_2_CELL,
        width=4.48,
        height=ROW_H,
        pins={
            "I": (0.705, 1.625, 1.650, 2.150),
            "Z": (2.675, 2.210, 3.800, 2.700),
        },
        antenna_gate={"I": 1.102000},
        antenna_diff={"Z": 1.182800},
    ),
    ENDCAP_CELL: StdcellInfo(
        name=ENDCAP_CELL, width=1.12, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
    FILLTIE_CELL: StdcellInfo(
        name=FILLTIE_CELL, width=1.12, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
    FILL_1_CELL: StdcellInfo(
        name=FILL_1_CELL, width=0.56, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
    FILL_2_CELL: StdcellInfo(
        name=FILL_2_CELL, width=1.12, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
    FILL_4_CELL: StdcellInfo(
        name=FILL_4_CELL, width=2.24, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
    FILL_8_CELL: StdcellInfo(
        name=FILL_8_CELL, width=4.48, height=ROW_H, pins={}, antenna_gate={}, antenna_diff={}
    ),
}


def resolve_pdk_root(pdk_root: Path | None = None) -> Path:
    """Resolve GF180MCU PDK root from explicit arg, live `PDK_ROOT` env var, or module default."""
    if pdk_root is not None:
        return Path(pdk_root)
    env_pdk = os.environ.get("PDK_ROOT", "").strip()
    return Path(env_pdk) if env_pdk else PDK_ROOT


def ngspice_pdk_files(pdk_root: Path | None = None) -> tuple[Path, Path, Path]:
    """Return `(design.ngspice, sm141064.ngspice, sc_spice)` under `pdk_root` (or `PDK_ROOT`)."""
    gf180_dir = resolve_pdk_root(pdk_root) / "gf180mcuD"
    return (
        gf180_dir / "libs.tech/ngspice/design.ngspice",
        gf180_dir / "libs.tech/ngspice/sm141064.ngspice",
        gf180_dir / f"libs.ref/{SC_LIB}/spice/{SC_LIB}.spice",
    )


def sc_pdk_files(pdk_root: Path | None = None) -> tuple[Path, Path, Path, Path]:
    """Return `(sc_gds, sc_lef, sc_cdl, sc_spice)` under `pdk_root` (or `PDK_ROOT`)."""
    sc_dir = resolve_pdk_root(pdk_root) / f"gf180mcuD/libs.ref/{SC_LIB}"
    return (
        sc_dir / f"gds/{SC_LIB}.gds",
        sc_dir / f"lef/{SC_LIB}.lef",
        sc_dir / f"cdl/{SC_LIB}.cdl",
        sc_dir / f"spice/{SC_LIB}.spice",
    )


def extract_sc_subckts(sc_text: str, target_cells: Iterable[str]) -> str:
    """Extract only `target_cells` `.subckt ... .ends` blocks from a PDK SPICE/CDL library."""
    targets = {c.lower() for c in target_cells}
    out_lines: list[str] = []
    keep = False
    found: set[str] = set()
    for line in sc_text.splitlines():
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
    assert not missing, f"Missing expected stdcell subcircuits in PDK netlist: {missing}"
    return "\n".join(out_lines) + "\n"


if kf is not None:

    class LAYER(kf.LayerEnum):
        """GF180MCU GDSII layer/datatype map used by passive & active analog layouts."""

        layout = constant(kf.kcl.layout)
        pr_bndry = (0, 0)
        nwell = (21, 0)
        nwell_label = (21, 10)
        poly2 = (30, 0)
        pplus = (31, 0)
        nplus = (32, 0)
        contact = (33, 0)
        metal1 = (34, 0)
        metal1_label = (34, 10)
        via1 = (35, 0)
        metal2 = (36, 0)
        metal2_label = (36, 10)
        via2 = (38, 0)
        via3 = (40, 0)
        metal3 = (42, 0)
        metal3_label = (42, 10)
        metal4 = (46, 0)
        metal4_label = (46, 10)
        sab = (49, 0)
        dualgate = (55, 0)
        resistor = (62, 0)
        res_mk = (110, 5)
        pwell = (204, 0)
        pwell_label = (204, 10)

    _STDCELL_STRIP_LAYERS: frozenset[tuple[int, int]] = frozenset(
        {
            (0, 0),  # stdcell pr_bndry
            (21, 10),  # internal Nwell label (VNW)
            (34, 10),  # internal Metal1 pin labels (I, Z, ZN, VDD, VSS)
            (204, 10),  # internal Pwell label (VPW)
        }
    )

    @functools.lru_cache(maxsize=4)
    def _load_sc_gds(gds_path_str: str) -> kdb.Layout:
        ly = kdb.Layout()
        ly.read(gds_path_str)
        return ly

    def stdcell_trans(x: float, y: float, orient: str = "N", height: float = ROW_H) -> kdb.DTrans:
        """Return KLayout `DTrans` placing a stdcell at `(x, y)` with orientation `N` or `FS`."""
        if orient == "N":
            return kdb.DTrans(0, False, round(x, 3), round(y, 3))
        if orient == "FS":
            return kdb.DTrans(0, True, round(x, 3), round(y + height, 3))
        raise ValueError(f"Unsupported stdcell orientation: {orient!r} (expected 'N' or 'FS')")

    def transform_rect(
        rect: tuple[float, float, float, float],
        x: float,
        y: float,
        orient: str = "N",
        height: float = ROW_H,
    ) -> tuple[float, float, float, float]:
        """Transform a local stdcell rectangle `(x0, y0, x1, y1)` by `(x, y, orient)`."""
        t = stdcell_trans(x, y, orient=orient, height=height)
        b = kdb.DBox(*rect).transformed(t)
        return (round(b.left, 3), round(b.bottom, 3), round(b.right, 3), round(b.top, 3))

    def copy_stdcell_shapes(
        dst_cell: kf.DKCell,
        cell_name: str,
        x: float,
        y: float,
        orient: str = "N",
        *,
        pdk_root: Path | None = None,
        require_pdk: bool = True,
    ) -> bool:
        """Copy flattened physical GDS shapes of GF180MCU stdcell `cell_name` into `dst_cell`.

        Strips internal stdcell labels (`34/10`, `21/10`, `204/10`) and internal `pr_bndry` (`0/0`)
        so the parent macro owns all top-level LVS/PEX pins and boundary geometry cleanly.
        Returns True if real PDK GDS shapes were copied, False if `require_pdk=False` and absent.
        """
        sc_gds = sc_pdk_files(pdk_root)[0]
        if not sc_gds.is_file():
            if require_pdk:
                raise FileNotFoundError(f"Missing GF180MCU stdcell GDS {sc_gds} (set PDK_ROOT)")
            return False

        src_ly = _load_sc_gds(str(sc_gds.resolve()))
        src_cell = src_ly.cell(cell_name)
        if src_cell is None:
            raise KeyError(f"Stdcell {cell_name!r} not found in {sc_gds}")

        dst_ly = dst_cell.kcl.layout
        dst_kcell = dst_cell.kdb_cell
        trans_dbu = kdb.Trans(
            0,
            orient == "FS",
            round(x / dst_ly.dbu),
            round((y + (ROW_H if orient == "FS" else 0.0)) / dst_ly.dbu),
        )
        assert abs(src_ly.dbu - dst_ly.dbu) < 1e-12, (
            f"DBU mismatch between {sc_gds} ({src_ly.dbu}) and kfactory ({dst_ly.dbu})"
        )
        for src_li in src_ly.layer_indexes():
            info = src_ly.get_info(src_li)
            if (info.layer, info.datatype) in _STDCELL_STRIP_LAYERS:
                continue
            shapes = src_cell.shapes(src_li)
            if shapes.is_empty():
                continue
            dst_li = dst_ly.layer(info.layer, info.datatype)
            dst_shapes = dst_kcell.shapes(dst_li)
            reg = kdb.Region(shapes)
            if not reg.is_empty():
                dst_shapes.insert(reg.transformed(trans_dbu))
        return True

    def _box(c: kf.DKCell, x0: float, y0: float, x1: float, y1: float, layer: int) -> None:
        c.shapes(layer).insert(kdb.DBox(round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3)))

    @kf.cell
    def horiz_hres_6p0(w: float = 1.00, length: float = 10.00) -> kf.DKCell:
        """Bare horizontal GF180MCU `ppolyf_u_1k_6p0` unit finger with r0/r1 electrical Ports."""
        c = kf.DKCell()
        hl, hw = round(length / 2, 3), round(w / 2, 3)
        poly_end = round(hl + 0.61, 3)
        _box(c, -hl, -hw, hl, hw, LAYER.res_mk)
        _box(c, -poly_end, -hw, poly_end, hw, LAYER.poly2)
        _box(c, -(hl + 0.10), -(hw + 0.28), hl + 0.10, hw + 0.28, LAYER.sab)
        _box(c, -(poly_end + 0.20), -(hw + 0.20), -hl, hw + 0.20, LAYER.pplus)
        _box(c, hl, -(hw + 0.20), poly_end + 0.20, hw + 0.20, LAYER.pplus)
        for sign, pname, ori in ((-1, "r0", 180), (1, "r1", 0)):
            cx = round(sign * (hl + 0.43), 3)
            _box(c, cx - 0.11, -0.11, cx + 0.11, 0.11, LAYER.contact)
            _box(c, cx - 0.17, -0.30, cx + 0.17, 0.30, LAYER.metal1)
            c.create_port(
                name=pname,
                center=(cx, 0.0),
                width=0.34,
                orientation=ori,
                layer=LAYER.metal1,
                port_type="electrical",
            )
        return c

    def add_hres_row_guard(c: kf.DKCell, x0: float, x1: float, y: float, w: float = 1.00) -> None:
        """Draw GF180MCU dualgate, resistor, and flanking dummy poly2 enclosure for a row of fingers."""
        hw = round(w / 2, 3)
        res_x0 = round(x0 + HRES_GUARD_X, 3)
        res_x1 = round(x1 - HRES_GUARD_X, 3)
        _box(c, x0, y - (hw + 0.45), x1, y + (hw + 0.45), LAYER.dualgate)
        _box(c, res_x0, y - (hw + 0.40), res_x1, y + (hw + 0.40), LAYER.resistor)
        for dx0 in (res_x0 - 0.75, res_x1 + 0.35):
            _box(c, dx0, y - hw, dx0 + 0.40, y + hw, LAYER.poly2)
