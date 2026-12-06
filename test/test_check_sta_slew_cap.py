"""Unit tests for src/check_sta_slew_cap.py and ishikai/stage_bundle.py STA gating."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ishikai import stage_bundle  # noqa: E402
from src import check_sta_slew_cap as sta  # noqa: E402

TT_DAC0 = (
    "u_megabytebeat.__megabytebeat__MegaBytebeat__1_2_next_inst"
    ".__dac__r2r_dac_8bit_map_r2r_dac_8bit_call_inst"
)
TT_ADC0 = (
    "u_megabytebeat.__megabytebeat__MegaBytebeat__1_2_next_inst"
    ".__adc_ramp__adc_ramp_1ch_cmp_hi_inst"
)
ISHIKAI_DAC0 = (
    "u_megabytebeat.__megabytebeat__MegaBytebeat__0_5_next_inst"
    ".__dac__r2r_dac_8bit_map_r2r_dac_8bit_call_inst"
)


def make_checks_rpt(
    corner: str,
    *,
    body: str,
    slew_count: int,
    fanout_count: int,
    cap_count: int,
    include_footers: tuple[str, ...] = ("slew", "fanout", "cap"),
    include_banner: bool = True,
) -> str:
    """Build a realistic LibreLane OpenROAD.STAPostPNR checks.rpt fixture."""
    parts = [
        "===========================================================================",
        "report_checks -unconstrained",
        "============================================================================",
        "No paths found.",
        "",
    ]
    if include_banner:
        parts.extend(
            [
                "===========================================================================",
                " report_check_types -max_slew -max_cap -max_fanout -violators",
                "============================================================================",
                f"======================= {corner} Corner ===================================",
                "",
                body,
                "",
            ]
        )
    parts.extend(
        [
            "===========================================================================",
            "report_parasitic_annotation -report_unannotated",
            "============================================================================",
            "Found 0 unannotated drivers.",
            "",
            "===========================================================================",
        ]
    )
    if "slew" in include_footers:
        parts.append(f"max slew violation count {slew_count}")
    if "fanout" in include_footers:
        parts.append(f"max fanout violation count {fanout_count}")
    if "cap" in include_footers:
        parts.append(f"max cap violation count {cap_count}")
    parts.extend(
        [
            "============================================================================",
            "",
        ]
    )
    return "\n".join(parts)


def _write_corner(sta_dir: Path, corner: str, content: str) -> Path:
    corner_dir = sta_dir / corner
    corner_dir.mkdir(parents=True, exist_ok=True)
    rpt = corner_dir / "checks.rpt"
    rpt.write_text(content, encoding="utf-8")
    return rpt


def _make_mock_ishikai_bundle(
    bundle_dir: Path,
    metrics: dict,
) -> Path:
    """Create a minimal valid staged ISHI-KAI bundle directory for validate_bundle()."""
    final_dir = bundle_dir / "final"
    for rel in (
        "def/megabytebeat_macro.def",
        "gds/megabytebeat_macro.gds",
        "lef/megabytebeat_macro.lef",
        "nl/megabytebeat_macro.nl.v",
        "pnl/megabytebeat_macro.pnl.v",
        "sdc/megabytebeat_macro.sdc",
        "spice/megabytebeat_macro.spice",
        "vh/megabytebeat_macro.vh",
    ):
        p = final_dir / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")

    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lib_path = final_dir / "lib" / corner / f"megabytebeat_macro__{corner}.lib"
        lib_path.parent.mkdir(parents=True, exist_ok=True)
        lib_path.write_text("library(stub) {}\n", encoding="utf-8")

    (bundle_dir / "src").mkdir(parents=True, exist_ok=True)
    (bundle_dir / "src" / "megabytebeat_macro.sv").write_text("// stub\n", encoding="utf-8")
    (bundle_dir / "config.yaml").write_text(
        "DESIGN_NAME: megabytebeat_macro\n"
        "VERILOG_FILES:\n"
        "  - dir::src/megabytebeat_macro.sv\n"
        "MACROS:\n"
        "  r2r_ladder_8bit:\n"
        "    instances: {}\n"
        "MANUAL_GLOBAL_PLACEMENTS: {}\n",
        encoding="utf-8",
    )
    (final_dir / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
    return bundle_dir


def _clean_ishikai_metrics(corner_counts: dict[str, tuple[int, int, int]]) -> dict:
    """Create clean base ISHI-KAI signoff metrics with custom per-corner STA counts."""
    metrics: dict = {
        "design__die__bbox": "0.0 0.0 960.0 960.0",
        "design__instance__utilization": 0.42,
        "design__instance__count__stdcell": 1234,
        "flow__errors__count": 0,
        "route__drc_errors": 0,
        "design__xor_difference__count": 0,
        "magic__drc_error__count": 0,
        "klayout__drc_error__count": 0,
        "design__lvs_error__count": 0,
        "route__antenna_violation__count": 0,
        "timing__setup__wns": 0.0,
        "timing__hold__wns": 0.0,
        "timing__setup__ws": 50.0,
        "timing__hold__ws": 0.25,
    }
    max_slew = max((v[0] for v in corner_counts.values()), default=0)
    max_cap = max((v[1] for v in corner_counts.values()), default=0)
    max_fanout = max((v[2] for v in corner_counts.values()), default=0)
    metrics["design__max_slew_violation__count"] = max_slew
    metrics["design__max_cap_violation__count"] = max_cap
    metrics["design__max_fanout_violation__count"] = max_fanout
    for corner, (slew, cap, fanout) in corner_counts.items():
        metrics[f"design__max_slew_violation__count__corner:{corner}"] = slew
        metrics[f"design__max_cap_violation__count__corner:{corner}"] = cap
        metrics[f"design__max_fanout_violation__count__corner:{corner}"] = fanout
    return metrics


# ---------------------------------------------------------------------------
# 1. OpenSTA checks.rpt parsing tests
# ---------------------------------------------------------------------------


def test_parse_full_realistic_checks_rpt(tmp_path: Path) -> None:
    """Parse multi-row max_slew, blank-line-separated max_cap, max_fanout, MET/VIOLATED,
    escaped names, long (>36 char) names, wrapped 2-line rows, and min sections."""
    wrapped_pin = rf"{TT_DAC0}.gen_drv\[7\].u_buf/Z"
    body = "\n".join(
        [
            "max slew",
            "",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            f"{TT_DAC0}.u_tiel/ZN 3.000000 4.123456 -1.123456 (VIOLATED)",
            f"{TT_ADC0}.u_term/I 3.000000 2.500000 0.500000 (MET)",
            wrapped_pin,
            "                                    3.000000 3.456789 -0.456789 (VIOLATED)",
            "",
            "max fanout",
            "",
            "Pin                                   Limit Fanout  Slack",
            "---------------------------------------------------------",
            f"{TT_DAC0}.u_tiel/ZN                      16     20        (VIOLATED)",
            "u_megabytebeat._09048_/Y                 16     18     -2 (VIOLATED)",
            "u_clk_div.cnt_reg/Q                      16      4     12 (MET)",
            "",
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{TT_DAC0}.u_tiel/ZN 0.012345 0.145678 -0.133333 (VIOLATED)",
            "",
            rf"{TT_ADC0}.gen_drv\[3\].u_inv/ZN 0.050000 0.062000 -0.012000 (VIOLATED)",
            "",
            r"\u_foo/bar                              0.050000 0.075000 -0.025000 (VIOLATED)",
            "",
            "min slew",
            "",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "ignored_min_pin/Z                       0.010000 0.005000 -0.005000 (VIOLATED)",
        ]
    )
    rpt = _write_corner(
        tmp_path,
        "max_ss_125C_3v00",
        make_checks_rpt(
            "max_ss_125C_3v00",
            body=body,
            slew_count=2,
            fanout_count=2,
            cap_count=3,
        ),
    )

    audit = sta.parse_checks_rpt(rpt, target="tinytapeout")
    assert audit.corner == "max_ss_125C_3v00"
    assert audit.counts == {"max_slew": 2, "max_cap": 3, "max_fanout": 2}

    slew_rows = audit.violations_for("max_slew")
    assert len(slew_rows) == 2
    assert slew_rows[0].pin == f"{TT_DAC0}.u_tiel/ZN"
    assert slew_rows[0].classification == "expected_analog"
    assert slew_rows[1].raw_pin == wrapped_pin
    assert slew_rows[1].pin == f"{TT_DAC0}.gen_drv[7].u_buf/Z"
    assert slew_rows[1].classification == "expected_analog"
    assert slew_rows[1].actual == pytest.approx(3.456789)
    assert slew_rows[1].slack == pytest.approx(-0.456789)

    fanout_rows = audit.violations_for("max_fanout")
    assert len(fanout_rows) == 2
    assert fanout_rows[0].slack is None
    assert fanout_rows[0].classification == "expected_analog"
    assert fanout_rows[1].slack == pytest.approx(-2.0)
    assert fanout_rows[1].classification == "unexpected_digital"

    # All 3 max capacitance rows must survive blank lines between every row.
    cap_rows = audit.violations_for("max_cap")
    assert len(cap_rows) == 3
    assert [v.pin for v in cap_rows] == [
        f"{TT_DAC0}.u_tiel/ZN",
        f"{TT_ADC0}.gen_drv[3].u_inv/ZN",
        "u_foo/bar",
    ]
    assert cap_rows[2].raw_pin == r"\u_foo/bar"
    assert cap_rows[2].classification == "unexpected_digital"


def test_parse_zero_violation_corner(tmp_path: Path) -> None:
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    audit = sta.parse_checks_rpt(rpt, target="tinytapeout")
    assert audit.counts == {"max_slew": 0, "max_cap": 0, "max_fanout": 0}
    assert audit.violations == []


# ---------------------------------------------------------------------------
# 2. Strict integrity failure tests
# ---------------------------------------------------------------------------


def test_parse_missing_footer_raises(tmp_path: Path) -> None:
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt(
            "nom_tt_025C_3v30",
            body="",
            slew_count=0,
            fanout_count=0,
            cap_count=0,
            include_footers=("slew", "fanout"),
        ),
    )
    with pytest.raises(
        ValueError, match="missing required OpenSTA violation count footer.*max_cap"
    ):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


def test_parse_missing_banner_raises(tmp_path: Path) -> None:
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt(
            "nom_tt_025C_3v30",
            body="",
            slew_count=0,
            fanout_count=0,
            cap_count=0,
            include_banner=False,
        ),
    )
    with pytest.raises(ValueError, match="missing 'report_check_types'"):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


def test_parse_footer_count_mismatch_raises(tmp_path: Path) -> None:
    body = "\n".join(
        [
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{TT_DAC0}.u_tiel/ZN 0.010000 0.050000 -0.040000 (VIOLATED)",
        ]
    )
    rpt = _write_corner(
        tmp_path,
        "max_ss_125C_3v00",
        make_checks_rpt(
            "max_ss_125C_3v00",
            body=body,
            slew_count=0,
            fanout_count=0,
            cap_count=2,  # footer says 2, only 1 row parsed
        ),
    )
    with pytest.raises(ValueError, match="max_cap: parsed=1 != footer=2"):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


def test_validate_against_metrics_missing_corner_and_mismatch(tmp_path: Path) -> None:
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    audit = sta.parse_checks_rpt(rpt, target="tinytapeout")

    # Missing corner in checks.rpt
    with pytest.raises(ValueError, match="missing from parsed checks.rpt"):
        sta.validate_against_metrics(
            [audit],
            {
                "design__max_slew_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_cap_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_fanout_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_slew_violation__count__corner:max_ss_125C_3v00": 1,
                "design__max_cap_violation__count__corner:max_ss_125C_3v00": 0,
                "design__max_fanout_violation__count__corner:max_ss_125C_3v00": 0,
            },
        )

    # Count disagreement
    with pytest.raises(ValueError, match="checks.rpt=0 != metrics.json=3"):
        sta.validate_against_metrics(
            [audit],
            {
                "design__max_slew_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_cap_violation__count__corner:nom_tt_025C_3v30": 3,
                "design__max_fanout_violation__count__corner:nom_tt_025C_3v30": 0,
            },
        )


def test_parse_standalone_indented_metrics_rejected(tmp_path: Path) -> None:
    """BUG-1 (2j): Indented continuation metrics without a pending pin must raise."""
    body = "\n".join(
        [
            "max slew",
            "",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "                                    1.500000 2.250000 -0.750000 (VIOLATED)",
        ]
    )
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body=body, slew_count=1, fanout_count=0, cap_count=0),
    )
    with pytest.raises(ValueError, match="unparseable line inside 'max_slew' table"):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


@pytest.mark.parametrize(
    ("case_id", "body", "slew_count", "cap_count", "expected_match"),
    [
        (
            "2h-i_blank_after_dangling_pin_in_cap",
            "\n".join(
                [
                    "max capacitance",
                    "",
                    "Pin                                    Limit     Cap   Slack",
                    "------------------------------------------------------------",
                    "u_core/orphan_cap_pin/Z",
                    "",
                    "u_core/good_cap/Z 0.50 0.80 -0.30 (VIOLATED)",
                ]
            ),
            0,
            1,
            "dangling wrapped pin 'u_core/orphan_cap_pin/Z'.*blank line",
        ),
        (
            "2h-ii_dangling_pin_before_eq_border",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/good_slew/Z 0.50 0.80 -0.30 (VIOLATED)",
                    "u_core/orphan_before_border/Z",
                    "===========================================================================",
                ]
            ),
            1,
            0,
            "dangling wrapped pin 'u_core/orphan_before_border/Z'.*section end",
        ),
        (
            "2h-iii_dangling_pin_before_next_section",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/good_slew/Z 0.50 0.80 -0.30 (VIOLATED)",
                    "u_core/orphan_before_cap/Z",
                    "max capacitance",
                    "Pin                                    Limit     Cap   Slack",
                    "------------------------------------------------------------",
                    "u_core/good_cap/Z 0.50 0.80 -0.30 (VIOLATED)",
                ]
            ),
            1,
            1,
            "dangling wrapped pin 'u_core/orphan_before_cap/Z'.*section header",
        ),
        (
            "2h-iv_blank_between_wrapped_pin_and_metrics",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/wrapped_pin/Z",
                    "",
                    "                                    0.50     0.80   -0.30 (VIOLATED)",
                ]
            ),
            1,
            0,
            "dangling wrapped pin 'u_core/wrapped_pin/Z'.*blank line",
        ),
        (
            "dangling_pin_before_min_section",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/orphan_before_min/Z",
                    "min slew",
                ]
            ),
            0,
            0,
            "dangling wrapped pin 'u_core/orphan_before_min/Z'.*section header",
        ),
        (
            "dangling_pin_before_col_header",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/orphan_before_header/Z",
                    "Pin                                    Limit    Slew   Slack",
                ]
            ),
            0,
            0,
            "dangling wrapped pin 'u_core/orphan_before_header/Z'.*table header",
        ),
        (
            "dangling_pin_before_parasitic_annotation",
            "\n".join(
                [
                    "max slew",
                    "",
                    "Pin                                    Limit    Slew   Slack",
                    "------------------------------------------------------------",
                    "u_core/orphan_before_par/Z",
                    "report_parasitic_annotation -report_unannotated",
                ]
            ),
            0,
            0,
            "dangling wrapped pin 'u_core/orphan_before_par/Z'.*section end",
        ),
    ],
)
def test_parse_dangling_pending_pin_raises(
    tmp_path: Path,
    case_id: str,
    body: str,
    slew_count: int,
    cap_count: int,
    expected_match: str,
) -> None:
    """BUG-1 & BUG-2: Dangling pending_pin must never be silently cleared."""
    rpt = _write_corner(
        tmp_path,
        case_id,
        make_checks_rpt(
            case_id, body=body, slew_count=slew_count, fanout_count=0, cap_count=cap_count
        ),
    )
    with pytest.raises(ValueError, match=expected_match):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


def test_parse_dangling_pending_pin_before_footer_and_eof_raises(tmp_path: Path) -> None:
    """BUG-2 (2k): Dangling pending_pin immediately before a footer or EOF must raise."""
    before_footer = "\n".join(
        [
            "report_check_types -max_slew -max_cap -max_fanout -violators",
            "max slew",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "u_core/orphan_before_footer/Z",
            "max slew violation count 0",
            "max fanout violation count 0",
            "max cap violation count 0",
        ]
    )
    rpt_footer = _write_corner(tmp_path, "before_footer", before_footer)
    with pytest.raises(ValueError, match="dangling wrapped pin.*footer line"):
        sta.parse_checks_rpt(rpt_footer, target="tinytapeout")

    at_eof = "\n".join(
        [
            "max slew violation count 0",
            "max fanout violation count 0",
            "max cap violation count 0",
            "report_check_types -max_slew -max_cap -max_fanout -violators",
            "max slew",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "u_core/orphan_at_eof/Z",
        ]
    )
    rpt_eof = _write_corner(tmp_path, "at_eof", at_eof)
    with pytest.raises(ValueError, match="dangling wrapped pin.*EOF"):
        sta.parse_checks_rpt(rpt_eof, target="tinytapeout")


def test_parse_duplicate_footer_raises(tmp_path: Path) -> None:
    """BUG-6a (2i): Duplicate violation count footers must raise ValueError."""
    base = make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0)
    dup = base.replace(
        "max slew violation count 0",
        "max slew violation count 5\nmax slew violation count 0",
    )
    rpt = _write_corner(tmp_path, "nom_tt_025C_3v30", dup)
    with pytest.raises(ValueError, match="duplicate violation count footer for 'max_slew'"):
        sta.parse_checks_rpt(rpt, target="tinytapeout")


def test_validate_against_metrics_bidirectional_and_required_keys(tmp_path: Path) -> None:
    """BUG-3 (3b, 3e): Reject extra corners in checks.rpt and omitted check-type keys."""
    rpt1 = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    rpt2 = _write_corner(
        tmp_path,
        "max_ss_125C_3v00",
        make_checks_rpt("max_ss_125C_3v00", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    audit1 = sta.parse_checks_rpt(rpt1, target="tinytapeout")
    audit2 = sta.parse_checks_rpt(rpt2, target="tinytapeout")

    # 3b: Extra corner present in checks.rpt but missing from metrics.json
    with pytest.raises(
        ValueError,
        match="corner 'max_ss_125C_3v00' present in parsed checks.rpt is missing from metrics.json",
    ):
        sta.validate_against_metrics(
            [audit1, audit2],
            {
                "design__max_slew_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_cap_violation__count__corner:nom_tt_025C_3v30": 0,
                "design__max_fanout_violation__count__corner:nom_tt_025C_3v30": 0,
            },
        )

    # 3e: Partial metrics.json missing max_cap and max_fanout keys
    with pytest.raises(
        ValueError,
        match="corner 'nom_tt_025C_3v30' in metrics.json is missing required check key\\(s\\): max_cap, max_fanout",
    ):
        sta.validate_against_metrics(
            [audit1],
            {
                "design__max_slew_violation__count__corner:nom_tt_025C_3v30": 0,
            },
        )


def test_validate_against_metrics_strict_nonneg_int_parsing(tmp_path: Path) -> None:
    """BUG-4 (3d): Accept integer-valued floats; reject bool, str, None, negative, fractional/non-finite floats."""
    rpt = _write_corner(
        tmp_path,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    audit = sta.parse_checks_rpt(rpt, target="tinytapeout")

    # Integer-valued floats (0.0) are valid
    sta.validate_against_metrics(
        [audit],
        {
            "design__max_slew_violation__count__corner:nom_tt_025C_3v30": 0.0,
            "design__max_cap_violation__count__corner:nom_tt_025C_3v30": 0.0,
            "design__max_fanout_violation__count__corner:nom_tt_025C_3v30": 0.0,
        },
    )

    for bad_val in (True, False, "0", None, -1, -2.0, 0.4, 2.7, math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError, match="metrics.json key"):
            sta.validate_against_metrics(
                [audit],
                {
                    "design__max_slew_violation__count__corner:nom_tt_025C_3v30": bad_val,
                    "design__max_cap_violation__count__corner:nom_tt_025C_3v30": 0,
                    "design__max_fanout_violation__count__corner:nom_tt_025C_3v30": 0,
                },
            )


# ---------------------------------------------------------------------------
# 3. Discovery tests
# ---------------------------------------------------------------------------


def test_discover_sta_dir_latest_run_and_highest_step(tmp_path: Path) -> None:
    runs_dir = tmp_path / "runs"
    old_sta = runs_dir / "RUN_2026-12-05_10-00-00" / "55-openroad-stapostpnr"
    new_sta_55 = runs_dir / "RUN_2026-12-06_14-41-52" / "55-openroad-stapostpnr"
    new_sta_58 = runs_dir / "RUN_2026-12-06_14-41-52" / "58-openroad-stapostpnr"
    for d in (old_sta, new_sta_55, new_sta_58):
        _write_corner(
            d,
            "nom_tt_025C_3v30",
            make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
        )

    assert sta.discover_sta_dir(runs_dir=runs_dir) == new_sta_58
    # Pointing directly at a RUN_* directory also works.
    assert sta.discover_sta_dir(runs_dir=runs_dir / "RUN_2026-12-06_14-41-52") == new_sta_58
    # Explicit sta_dir overrides runs_dir.
    assert sta.discover_sta_dir(sta_dir=old_sta, runs_dir=runs_dir) == old_sta


def test_discover_sta_dir_unprefixed_and_incomplete_corner(tmp_path: Path) -> None:
    """BUG-5 (4g-ii) & BUG-6b (4h): Support unprefixed openroad-stapostpnr and reject incomplete corner dirs."""
    # 4h: Unprefixed openroad-stapostpnr matches STA_STEP_DIR_RE
    run_unprefixed = tmp_path / "run_unprefixed" / "RUN_2026-12-06_15-00-00"
    unprefixed_sta = run_unprefixed / "openroad-stapostpnr"
    _write_corner(
        unprefixed_sta,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    # Regular metadata files alongside corner subdirs must be ignored
    (unprefixed_sta / "or_metrics_out.json").write_text("{}\n", encoding="utf-8")
    # Non-matching prefix directory must be ignored
    (run_unprefixed / "foo-openroad-stapostpnr").mkdir()
    assert sta.discover_sta_dir(runs_dir=tmp_path / "run_unprefixed") == unprefixed_sta

    # 4g-ii: Partial/crashed corner subdirectory missing checks.rpt must raise FileNotFoundError
    crashed_corner = unprefixed_sta / "max_ss_125C_3v00"
    crashed_corner.mkdir()
    (crashed_corner / "sta.log").write_text("killed\n", encoding="utf-8")
    with pytest.raises(
        FileNotFoundError,
        match="Incomplete STA corner subdirectories missing 'checks.rpt'.*max_ss_125C_3v00",
    ):
        sta.discover_corner_reports(unprefixed_sta)
    with pytest.raises(
        FileNotFoundError,
        match="Incomplete STA corner subdirectories missing 'checks.rpt'.*max_ss_125C_3v00",
    ):
        sta.discover_sta_dir(runs_dir=tmp_path / "run_unprefixed")


def test_discover_sta_dir_errors(tmp_path: Path) -> None:
    empty_run = tmp_path / "runs" / "RUN_2026-12-06_14-41-52"
    (empty_run / "54-openroad-rcx").mkdir(parents=True)
    with pytest.raises(FileNotFoundError, match="No '\\*-openroad-stapostpnr' directory"):
        sta.discover_sta_dir(runs_dir=tmp_path / "runs")

    no_corners = empty_run / "55-openroad-stapostpnr"
    no_corners.mkdir()
    with pytest.raises(FileNotFoundError, match="No corner subdirectories containing 'checks.rpt'"):
        sta.discover_sta_dir(runs_dir=tmp_path / "runs")


# ---------------------------------------------------------------------------
# 4. Pin normalization & classification tests
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("raw_pin", "expected"),
    [
        (r"gen_drv\[0\].u_buf/Z", "gen_drv[0].u_buf/Z"),
        (r"\u_foo/bar", "u_foo/bar"),
        (r"u_dac_bank\/g_ch\[0\]\.u_dac\/u_drv\[7\]\/Z", "u_dac_bank/g_ch[0].u_dac/u_drv[7]/Z"),
        (r"\$abc\$123/Y", "$abc$123/Y"),
    ],
)
def test_normalize_pin_name(raw_pin: str, expected: str) -> None:
    assert sta.normalize_pin_name(raw_pin) == expected


@pytest.mark.parametrize(
    "pin",
    [
        f"{TT_ADC0}.u_tiel/ZN",
        f"{TT_ADC0}.u_tieh/Z",
        f"{TT_DAC0}.u_term/I",
        f"{TT_DAC0}.gen_drv[7].u_buf/Z",
        rf"{TT_ADC0}.gen_drv\[3\].u_inv/ZN",
        f"{TT_ADC0}.u_cmp/B",
        f"{TT_DAC0}.u_r2r/in[0]",
        "ua[0]",
        "ua[5]",
    ],
)
@pytest.mark.parametrize("target", ["tinytapeout", "ishikai"])
def test_classify_expected_analog_common(pin: str, target: str) -> None:
    cls, _reason = sta.classify_pin(pin, target)
    assert cls == "expected_analog"


@pytest.mark.parametrize(
    "pin",
    [
        "u_bufh_s/Z",
        "u_bufl_s/Z",
        "u_tieh_s/Z",
        "u_tiel_s/ZN",
    ],
)
def test_classify_ishikai_only_static_ties(pin: str) -> None:
    cls_ishikai, _ = sta.classify_pin(pin, "ishikai")
    cls_tt, _ = sta.classify_pin(pin, "tinytapeout")
    assert cls_ishikai == "expected_analog"
    assert cls_tt == "unexpected_digital"


@pytest.mark.parametrize(
    "pin",
    [
        f"{TT_DAC0}.gen_drv[0].u_pre/Z",
        f"{TT_ADC0}.u_post/ZN",
        "u_icg/Q",
        "u_icg/CLK",
        "u_megabytebeat._09048_/Y",
        "u_clk_div.cnt_reg/Q",
        "u_pwm0.out/Q",
        "u_sync_rst.sync_reg[0]/Q",
        "clk",
        "gclk",
        "uo_out[0]",
        "ui_in[3]",
        "uio_in[1]",
        "ena",
        "rst_n",
        "vdd_bb_hi_s",
        "vss_lo_s",
    ],
)
@pytest.mark.parametrize("target", ["tinytapeout", "ishikai"])
def test_classify_never_allowlisted_digital_pins(pin: str, target: str) -> None:
    cls, _reason = sta.classify_pin(pin, target)
    assert cls == "unexpected_digital"


@pytest.mark.parametrize(
    ("raw_pin", "target", "expected_cls", "expected_reason_sub"),
    [
        # Challenger #2 Bug 1: Escaped delimiters inside identifiers must never spoof allowlist
        (r"u_megabytebeat.sub\/u_buf/Y", "tinytapeout", "unexpected_digital", "sub/u_buf"),
        (r"u_megabytebeat.sub\.u_buf/Y", "tinytapeout", "unexpected_digital", "sub.u_buf"),
        (r"u_buf\/Z", "tinytapeout", "unexpected_digital", "top-level port 'u_buf/Z'"),
        (r"foo\/u_tieh_s/Z", "ishikai", "unexpected_digital", "foo/u_tieh_s"),
        (r"foo\.u_tieh_s/Z", "ishikai", "unexpected_digital", "foo.u_tieh_s"),
        (r"\u_megabytebeat.sub\.u_tiel/ZN", "tinytapeout", "unexpected_digital", "sub.u_tiel"),
        # Malformed / empty pin or instance segments must never be allowlisted
        ("u_megabytebeat.u_buf/", "tinytapeout", "unexpected_digital", "malformed pin token"),
        ("/Z", "tinytapeout", "unexpected_digital", "malformed pin token"),
        ("u_megabytebeat.u_buf./Z", "tinytapeout", "unexpected_digital", "malformed pin token"),
        # Escaped slash inside pin name still resolves leaf instance u_buf properly
        (r"u_megabytebeat.u_buf/A\/B", "tinytapeout", "expected_analog", "u_buf"),
        # Escaped Verilog identifier on leaf instance hits EXPLICIT_DIGITAL_REASONS
        (
            r"u_megabytebeat.\u_icg/Q",
            "tinytapeout",
            "unexpected_digital",
            sta.EXPLICIT_DIGITAL_REASONS["u_icg"],
        ),
        (
            r"u_megabytebeat.\u_icg/Q",
            "ishikai",
            "unexpected_digital",
            sta.EXPLICIT_DIGITAL_REASONS["u_icg"],
        ),
        # Legitimate slash-separated and escaped-bracket pins still classify identically
        (r"u_megabytebeat/gen_drv\[0\]/u_buf/Z", "tinytapeout", "expected_analog", "u_buf"),
        (r"ua\[0\]", "tinytapeout", "expected_analog", "ua[*]"),
        (r"u_megabytebeat.u_r2r/in\[3\]", "ishikai", "expected_analog", "u_r2r"),
    ],
)
def test_classify_escaped_delimiters_and_malformed_pins(
    raw_pin: str,
    target: str,
    expected_cls: str,
    expected_reason_sub: str,
) -> None:
    cls, reason = sta.classify_pin(raw_pin, target)
    assert cls == expected_cls
    assert expected_reason_sub in reason


# ---------------------------------------------------------------------------
# 5. CLI & exit-code tests
# ---------------------------------------------------------------------------


def test_cli_pass_on_analog_only_writes_json_and_summary(tmp_path: Path) -> None:
    sta_dir = tmp_path / "runs" / "RUN_2026-12-06_15-00-00" / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{TT_DAC0}.u_tiel/ZN 0.012000 0.040000 -0.028000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "max_ss_125C_3v00",
        make_checks_rpt("max_ss_125C_3v00", body=body, slew_count=0, fanout_count=0, cap_count=1),
    )
    metrics_path = tmp_path / "metrics.json"
    metrics_path.write_text(
        json.dumps(
            {
                "design__max_slew_violation__count__corner:max_ss_125C_3v00": 0,
                "design__max_cap_violation__count__corner:max_ss_125C_3v00": 1,
                "design__max_fanout_violation__count__corner:max_ss_125C_3v00": 0,
            }
        ),
        encoding="utf-8",
    )
    json_out = tmp_path / "out" / "audit.json"
    summary_file = tmp_path / "summary.md"
    summary_file.write_text("# Existing Header\n\n", encoding="utf-8")

    rc = sta.main(
        [
            "--target",
            "tinytapeout",
            "--runs-dir",
            str(tmp_path / "runs"),
            "--metrics",
            str(metrics_path),
            "--json-out",
            str(json_out),
            "--summary-file",
            str(summary_file),
        ]
    )
    assert rc == 0
    payload = json.loads(json_out.read_text(encoding="utf-8"))
    assert payload["gate_passed"] is True
    assert payload["totals"]["max_cap"]["expected_analog_corner_violations"] == 1
    assert payload["totals"]["max_cap"]["unexpected_digital_corner_violations"] == 0
    summary_text = summary_file.read_text(encoding="utf-8")
    assert "# Existing Header" in summary_text
    assert "expected_analog" in summary_text
    assert f"{TT_DAC0}.u_tiel/ZN" in summary_text


def test_cli_fail_on_digital_and_report_only_override(tmp_path: Path) -> None:
    sta_dir = tmp_path / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max slew",
            "",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "u_megabytebeat._09048_/Y 3.000000 3.550000 -0.550000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "max_ss_125C_4v50",
        make_checks_rpt("max_ss_125C_4v50", body=body, slew_count=1, fanout_count=0, cap_count=0),
    )

    # Strict mode exits 1
    assert sta.main(["--target", "ishikai", "--sta-dir", str(sta_dir)]) == 1
    # Report-only mode exits 0
    assert sta.main(["--target", "ishikai", "--sta-dir", str(sta_dir), "--report-only"]) == 0


def test_cli_gate_fanout_flag(tmp_path: Path) -> None:
    sta_dir = tmp_path / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max fanout",
            "",
            "Pin                                   Limit Fanout  Slack",
            "---------------------------------------------------------",
            "u_megabytebeat._09048_/Y                 16     20        (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "nom_ss_125C_4v50",
        make_checks_rpt("nom_ss_125C_4v50", body=body, slew_count=0, fanout_count=1, cap_count=0),
    )
    # Default only gates max_slew and max_cap
    assert sta.main(["--target", "ishikai", "--sta-dir", str(sta_dir)]) == 0
    # --gate-fanout fails on unexpected digital max_fanout
    assert sta.main(["--target", "ishikai", "--sta-dir", str(sta_dir), "--gate-fanout"]) == 1


def test_cli_subprocess_runs_under_system_python3(tmp_path: Path) -> None:
    sta_dir = tmp_path / "55-openroad-stapostpnr"
    _write_corner(
        sta_dir,
        "nom_tt_025C_3v30",
        make_checks_rpt("nom_tt_025C_3v30", body="", slew_count=0, fanout_count=0, cap_count=0),
    )
    proc = subprocess.run(
        [
            "python3",
            str(REPO_ROOT / "src" / "check_sta_slew_cap.py"),
            "--target",
            "tinytapeout",
            "--sta-dir",
            str(sta_dir),
        ],
        cwd=str(tmp_path),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    assert "Verdict: PASS" in proc.stdout


# ---------------------------------------------------------------------------
# 6. ishikai/stage_bundle.py integration tests
# ---------------------------------------------------------------------------


def test_stage_bundle_validate_with_analog_only_passes(tmp_path: Path) -> None:
    sta_dir = tmp_path / "runs" / "RUN_2026-12-06_15-00-00" / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{ISHIKAI_DAC0}.u_tiel/ZN 0.012000 0.045000 -0.033000 (VIOLATED)",
            "",
            "u_bufh_s/Z 0.050000 0.060000 -0.010000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "nom_ss_125C_4v50",
        make_checks_rpt("nom_ss_125C_4v50", body=body, slew_count=0, fanout_count=0, cap_count=2),
    )
    metrics = _clean_ishikai_metrics({"nom_ss_125C_4v50": (0, 2, 0)})
    bundle_dir = _make_mock_ishikai_bundle(tmp_path / "bundle", metrics)

    # Backward-compatible call without STA args still passes
    result_compat = stage_bundle.validate_bundle(bundle_dir)
    assert result_compat["design__max_cap_violation__count"] == 2
    compat_md = stage_bundle.format_summary(result_compat)
    assert "Post-PnR STA MaxSlew / MaxCap Audit" not in compat_md

    # Passing --sta-runs-dir equivalent passes because both violations are expected_analog
    result_with_sta = stage_bundle.validate_bundle(bundle_dir, sta_runs_dir=tmp_path / "runs")
    assert result_with_sta["design__max_cap_violation__count"] == 2

    sta_audit = sta.audit_sta_dir(
        "ishikai",
        runs_dir=tmp_path / "runs",
        metrics_path=bundle_dir / "final" / "metrics.json",
    )
    summary_md = stage_bundle.format_summary(result_with_sta, sta_audit=sta_audit)
    assert "Post-PnR STA MaxSlew / MaxCap Audit (`ishikai`) — PASS" in summary_md
    assert "expected_analog" in summary_md
    assert "u_bufh_s/Z" in summary_md


def test_stage_bundle_validate_fails_on_unexpected_digital_violation(tmp_path: Path) -> None:
    sta_dir = tmp_path / "runs" / "RUN_2026-12-06_15-00-00" / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max slew",
            "",
            "Pin                                    Limit    Slew   Slack",
            "------------------------------------------------------------",
            "u_megabytebeat._09048_/Y 3.000000 3.700000 -0.700000 (VIOLATED)",
            "",
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            "u_icg/Q 0.050000 0.090000 -0.040000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "max_ss_125C_4v50",
        make_checks_rpt("max_ss_125C_4v50", body=body, slew_count=1, fanout_count=0, cap_count=1),
    )
    metrics = _clean_ishikai_metrics({"max_ss_125C_4v50": (1, 1, 0)})
    bundle_dir = _make_mock_ishikai_bundle(tmp_path / "bundle", metrics)

    with pytest.raises(
        RuntimeError,
        match=r"unexpected_digital_max_slew=1.*u_megabytebeat\._09048_/Y.*unexpected_digital_max_cap=1.*u_icg/Q",
    ):
        stage_bundle.validate_bundle(bundle_dir, sta_runs_dir=tmp_path / "runs")


def test_stage_bundle_validate_fails_if_sta_audit_errors(tmp_path: Path) -> None:
    metrics = _clean_ishikai_metrics({"max_ss_125C_4v50": (0, 0, 0)})
    bundle_dir = _make_mock_ishikai_bundle(tmp_path / "bundle", metrics)
    missing_runs = tmp_path / "does_not_exist"

    with pytest.raises(RuntimeError, match="sta_audit_failed="):
        stage_bundle.validate_bundle(bundle_dir, sta_runs_dir=missing_runs)


def test_stage_bundle_cli_subprocess_with_sta_runs_dir(tmp_path: Path) -> None:
    """Invoke ishikai/stage_bundle.py under system python3 from outside repo root."""
    repo_root = tmp_path / "mock_repo"
    for name in stage_bundle.REQUIRED_SRC_FILES:
        p = repo_root / "src" / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")
    for rel in stage_bundle.REQUIRED_MACRO_FILES:
        p = repo_root / "gen" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")
    for name in (
        "megabytebeat_macro.sv",
        "megabytebeat_macro.sdc",
        "pdn_cfg.tcl",
        "pin_order.cfg",
    ):
        p = repo_root / "ishikai" / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")

    cfg_path = repo_root / "gen" / "ishikai_config.yaml"
    cfg_path.write_text(
        "DESIGN_NAME: megabytebeat_macro\n"
        "VERILOG_FILES:\n"
        "  - dir::../ishikai/megabytebeat_macro.sv\n"
        "MACROS:\n"
        "  r2r_ladder_8bit:\n"
        "    instances: {}\n"
        "MANUAL_GLOBAL_PLACEMENTS: {}\n",
        encoding="utf-8",
    )

    metrics = _clean_ishikai_metrics({"nom_ss_125C_4v50": (0, 1, 0)})
    final_dir = tmp_path / "final"
    _make_mock_ishikai_bundle(tmp_path / "staging_template", metrics)
    # Copy the mock final views into final_dir and add metrics.csv
    import shutil

    shutil.copytree(tmp_path / "staging_template" / "final", final_dir)
    (final_dir / "metrics.csv").write_text("metric,value\n", encoding="utf-8")

    sta_dir = tmp_path / "runs" / "RUN_2026-12-06_15-00-00" / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{ISHIKAI_DAC0}.u_tiel/ZN 0.012000 0.045000 -0.033000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "nom_ss_125C_4v50",
        make_checks_rpt("nom_ss_125C_4v50", body=body, slew_count=0, fanout_count=0, cap_count=1),
    )

    out_dir = tmp_path / "out_bundle"
    summary_file = tmp_path / "summary.md"
    proc = subprocess.run(
        [
            "python3",
            str(REPO_ROOT / "ishikai" / "stage_bundle.py"),
            "--repo-root",
            str(repo_root),
            "--final-dir",
            str(final_dir),
            "--config",
            str(cfg_path),
            "--out-dir",
            str(out_dir),
            "--sta-runs-dir",
            str(tmp_path / "runs"),
            "--summary-file",
            str(summary_file),
        ],
        cwd=str(tmp_path),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    assert not list(out_dir.rglob("checks.rpt"))
    summary_text = summary_file.read_text(encoding="utf-8")
    assert "Post-PnR STA MaxSlew / MaxCap Audit (`ishikai`) — PASS" in summary_text
    assert f"{ISHIKAI_DAC0}.u_tiel/ZN" in summary_text


def test_stage_bundle_cli_immune_to_src_package_shadowing(tmp_path: Path) -> None:
    """Challenger #2 Bug 2: A competing src/__init__.py on PYTHONPATH/CWD must not break stage_bundle."""
    repo_root = tmp_path / "mock_repo"
    for name in stage_bundle.REQUIRED_SRC_FILES:
        p = repo_root / "src" / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")
    for rel in stage_bundle.REQUIRED_MACRO_FILES:
        p = repo_root / "gen" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")
    for name in (
        "megabytebeat_macro.sv",
        "megabytebeat_macro.sdc",
        "pdn_cfg.tcl",
        "pin_order.cfg",
    ):
        p = repo_root / "ishikai" / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")

    cfg_path = repo_root / "gen" / "ishikai_config.yaml"
    cfg_path.write_text(
        "DESIGN_NAME: megabytebeat_macro\n"
        "VERILOG_FILES:\n"
        "  - dir::../ishikai/megabytebeat_macro.sv\n"
        "MACROS:\n"
        "  r2r_ladder_8bit:\n"
        "    instances: {}\n"
        "MANUAL_GLOBAL_PLACEMENTS: {}\n",
        encoding="utf-8",
    )

    metrics = _clean_ishikai_metrics({"nom_ss_125C_4v50": (0, 1, 0)})
    final_dir = tmp_path / "final"
    _make_mock_ishikai_bundle(tmp_path / "staging_template", metrics)
    import shutil

    shutil.copytree(tmp_path / "staging_template" / "final", final_dir)
    (final_dir / "metrics.csv").write_text("metric,value\n", encoding="utf-8")

    sta_dir = tmp_path / "runs" / "RUN_2026-12-06_15-00-00" / "55-openroad-stapostpnr"
    body = "\n".join(
        [
            "max capacitance",
            "",
            "Pin                                    Limit     Cap   Slack",
            "------------------------------------------------------------",
            f"{ISHIKAI_DAC0}.u_tiel/ZN 0.012000 0.045000 -0.033000 (VIOLATED)",
        ]
    )
    _write_corner(
        sta_dir,
        "nom_ss_125C_4v50",
        make_checks_rpt("nom_ss_125C_4v50", body=body, slew_count=0, fanout_count=0, cap_count=1),
    )

    # Create a regular 'src' package on PYTHONPATH & CWD that would shadow PEP 420 repo/src
    shadow_dir = tmp_path / "shadow_cwd"
    (shadow_dir / "src").mkdir(parents=True)
    (shadow_dir / "src" / "__init__.py").write_text("SHADOW = True\n", encoding="utf-8")

    env = os.environ.copy()
    env["PYTHONPATH"] = str(shadow_dir)
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    out_dir = tmp_path / "out_bundle"
    proc = subprocess.run(
        [
            "python3",
            str(REPO_ROOT / "ishikai" / "stage_bundle.py"),
            "--repo-root",
            str(repo_root),
            "--final-dir",
            str(final_dir),
            "--config",
            str(cfg_path),
            "--out-dir",
            str(out_dir),
            "--sta-runs-dir",
            str(tmp_path / "runs"),
        ],
        cwd=str(shadow_dir),
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    assert "Post-PnR STA MaxSlew / MaxCap Audit (`ishikai`) — PASS" in proc.stdout
