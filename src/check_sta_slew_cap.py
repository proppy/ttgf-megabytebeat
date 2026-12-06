#!/usr/bin/env python3
"""Audit post-PnR OpenSTA MaxSlew / MaxCap / MaxFanout violations.

Parses LibreLane ``OpenROAD.STAPostPNR`` per-corner ``checks.rpt`` reports,
cross-validates violation counts against both ``checks.rpt`` footers and
``metrics.json``, classifies every violating pin into intentional
``RSZ_DONT_TOUCH_RX`` analog/static-tie pins (``expected_analog``) versus
digital/clock pins (``unexpected_digital``), and gates CI on zero unexpected
digital ``max_slew`` / ``max_cap`` violations.

Uses Python standard library only so it runs cleanly under both ``uv run
python`` and system ``python3`` (e.g. from ``ishikai/stage_bundle.py``).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

VALID_TARGETS = ("tinytapeout", "ishikai")
CHECK_TYPES = ("max_slew", "max_cap", "max_fanout")

# Intentional RSZ_DONT_TOUCH_RX analog & static-tie leaf instances verified in
# src/sc_adc_ramp_1ch_4b.v, src/sc_r2r_dac_8bit.v, and ishikai/megabytebeat_macro.sv.
# NEVER allowlist u_pre (digital pre-driver), u_post (digital post-comparator),
# u_icg (clock gate), or any digital core / clock-tree / digital-port pins.
COMMON_ANALOG_LEAF_INSTS = frozenset(
    {
        "u_tieh",
        "u_tiel",
        "u_term",
        "u_buf",
        "u_inv",
        "u_cmp",
        "u_r2r",
    }
)

ISHIKAI_STATIC_TIE_LEAF_INSTS = frozenset(
    {
        "u_tieh_s",
        "u_tiel_s",
        "u_bufh_s",
        "u_bufl_s",
    }
)

EXPLICIT_DIGITAL_REASONS: dict[str, str] = {
    "u_pre": "digital pre-driver instance 'u_pre' (must not be allowlisted)",
    "u_post": "digital post-comparator instance 'u_post' (must not be allowlisted)",
    "u_icg": "clock-gating cell 'u_icg' (clock-tree violations must not be allowlisted)",
}

ANALOG_PORT_RE = re.compile(r"^ua\[\d+\]$")
STA_STEP_DIR_RE = re.compile(r"^(?:(?P<step>\d+)-)?openroad-stapostpnr$")
UNESCAPE_RE = re.compile(r"\\([/\[\].$])")

_FLOAT_RE = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?"
_SECTION_MAX_RE = re.compile(r"^max\s+(slew|fanout|capacitance)\s*$")
_SECTION_MIN_RE = re.compile(r"^min\s+(slew|fanout|capacitance)\s*$")
_COL_HEADER_RE = re.compile(r"^Pin\s+Limit\b")
_DASH_LINE_RE = re.compile(r"^-{5,}$")
_EQ_BORDER_RE = re.compile(r"^={10,}$")
_CORNER_BANNER_RE = re.compile(r"^=+.*\bCorner\b.*=+$", re.IGNORECASE)
_FOOTER_COUNT_RE = re.compile(r"^max\s+(slew|fanout|cap)\s+violation\s+count\s+(\d+)\s*$")

_SINGLE_LINE_ROW_RE = re.compile(
    rf"^(?P<pin>\S+)\s+(?P<limit>{_FLOAT_RE})\s+(?P<actual>{_FLOAT_RE})"
    rf"(?:\s+(?P<slack>{_FLOAT_RE}))?\s+\((?P<status>VIOLATED|MET)\)\s*$"
)
_WRAPPED_CONT_RE = re.compile(
    rf"^\s+(?P<limit>{_FLOAT_RE})\s+(?P<actual>{_FLOAT_RE})"
    rf"(?:\s+(?P<slack>{_FLOAT_RE}))?\s+\((?P<status>VIOLATED|MET)\)\s*$"
)
_PIN_ONLY_LINE_RE = re.compile(r"^(?P<pin>\S+)\s*$")

_SECTION_NAME_MAP = {
    "slew": "max_slew",
    "fanout": "max_fanout",
    "capacitance": "max_cap",
}

_FOOTER_NAME_MAP = {
    "slew": "max_slew",
    "fanout": "max_fanout",
    "cap": "max_cap",
}

_METRICS_PREFIX_MAP = {
    "design__max_slew_violation__count__corner:": "max_slew",
    "design__max_cap_violation__count__corner:": "max_cap",
    "design__max_fanout_violation__count__corner:": "max_fanout",
}


@dataclass(frozen=True)
class StaViolation:
    """Single OpenSTA DRV violation row parsed from a corner checks.rpt."""

    corner: str
    check_type: str
    raw_pin: str
    pin: str
    limit: float
    actual: float
    slack: float | None
    classification: str
    reason: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "corner": self.corner,
            "check_type": self.check_type,
            "raw_pin": self.raw_pin,
            "pin": self.pin,
            "limit": self.limit,
            "actual": self.actual,
            "slack": self.slack,
            "classification": self.classification,
            "reason": self.reason,
        }


@dataclass
class CornerAudit:
    """Parsed & classified OpenSTA DRV violations for one timing corner."""

    corner: str
    checks_rpt: str
    counts: dict[str, int]
    violations: list[StaViolation] = field(default_factory=list)

    def violations_for(
        self, check_type: str, classification: str | None = None
    ) -> list[StaViolation]:
        return [
            v
            for v in self.violations
            if v.check_type == check_type
            and (classification is None or v.classification == classification)
        ]

    def count_for(self, check_type: str, classification: str | None = None) -> int:
        return len(self.violations_for(check_type, classification))

    def to_dict(self) -> dict[str, Any]:
        return {
            "corner": self.corner,
            "checks_rpt": self.checks_rpt,
            "counts": dict(self.counts),
            "expected_analog_counts": {
                ct: self.count_for(ct, "expected_analog") for ct in CHECK_TYPES
            },
            "unexpected_digital_counts": {
                ct: self.count_for(ct, "unexpected_digital") for ct in CHECK_TYPES
            },
            "violations": [v.to_dict() for v in self.violations],
        }


@dataclass(frozen=True)
class PinSummary:
    """Deduplicated per-pin violation summary across corners."""

    check_type: str
    pin: str
    raw_pins: tuple[str, ...]
    classification: str
    reason: str
    corners: tuple[str, ...]
    worst_corner: str
    limit: float
    worst_actual: float
    worst_slack: float | None

    def to_dict(self) -> dict[str, Any]:
        return {
            "check_type": self.check_type,
            "pin": self.pin,
            "raw_pins": list(self.raw_pins),
            "classification": self.classification,
            "reason": self.reason,
            "corners": list(self.corners),
            "worst_corner": self.worst_corner,
            "limit": self.limit,
            "worst_actual": self.worst_actual,
            "worst_slack": self.worst_slack,
        }


@dataclass
class StaAuditResult:
    """Aggregated multi-corner post-PnR STA audit result."""

    target: str
    sta_dir: str
    metrics_path: str | None
    corners: list[CornerAudit]
    pins: list[PinSummary]

    def unexpected_digital_count(self, check_type: str) -> int:
        return sum(c.count_for(check_type, "unexpected_digital") for c in self.corners)

    def expected_analog_count(self, check_type: str) -> int:
        return sum(c.count_for(check_type, "expected_analog") for c in self.corners)

    def total_count(self, check_type: str) -> int:
        return sum(c.count_for(check_type) for c in self.corners)

    def worst_corner_count(self, check_type: str, classification: str | None = None) -> int:
        if not self.corners:
            return 0
        return max(c.count_for(check_type, classification) for c in self.corners)

    def unique_pin_count(self, check_type: str, classification: str | None = None) -> int:
        return sum(
            1
            for p in self.pins
            if p.check_type == check_type
            and (classification is None or p.classification == classification)
        )

    def gate_passed(self, *, gate_fanout: bool = False) -> bool:
        if self.unexpected_digital_count("max_slew") > 0:
            return False
        if self.unexpected_digital_count("max_cap") > 0:
            return False
        if gate_fanout and self.unexpected_digital_count("max_fanout") > 0:
            return False
        return True

    def unexpected_pins(self, check_type: str) -> list[PinSummary]:
        return [
            p
            for p in self.pins
            if p.check_type == check_type and p.classification == "unexpected_digital"
        ]

    def to_dict(self, *, gate_fanout: bool = False) -> dict[str, Any]:
        totals: dict[str, dict[str, int]] = {}
        for ct in CHECK_TYPES:
            totals[ct] = {
                "total_corner_violations": self.total_count(ct),
                "expected_analog_corner_violations": self.expected_analog_count(ct),
                "unexpected_digital_corner_violations": self.unexpected_digital_count(ct),
                "worst_corner_total": self.worst_corner_count(ct),
                "worst_corner_expected_analog": self.worst_corner_count(ct, "expected_analog"),
                "worst_corner_unexpected_digital": self.worst_corner_count(
                    ct, "unexpected_digital"
                ),
                "unique_pins": self.unique_pin_count(ct),
                "unique_expected_analog_pins": self.unique_pin_count(ct, "expected_analog"),
                "unique_unexpected_digital_pins": self.unique_pin_count(ct, "unexpected_digital"),
            }
        return {
            "target": self.target,
            "sta_dir": self.sta_dir,
            "metrics_path": self.metrics_path,
            "corners_audited": [c.corner for c in self.corners],
            "gate_fanout": gate_fanout,
            "gate_passed": self.gate_passed(gate_fanout=gate_fanout),
            "totals": totals,
            "pins": [p.to_dict() for p in self.pins],
            "corners": [c.to_dict() for c in self.corners],
        }


def _is_escaped_at(text: str, idx: int) -> bool:
    """Return True if ``text[idx]`` is preceded by an odd number of backslashes."""
    backslashes = 0
    pos = idx - 1
    while pos >= 0 and text[pos] == "\\":
        backslashes += 1
        pos -= 1
    return (backslashes % 2) == 1


def _rfind_unescaped(text: str, delimiters: str) -> int:
    """Return the highest index of any char in ``delimiters`` that is not escaped, or -1."""
    for idx in range(len(text) - 1, -1, -1):
        if text[idx] in delimiters and not _is_escaped_at(text, idx):
            return idx
    return -1


def _unescape_segment(raw_segment: str) -> str:
    """Unescape OpenSTA special chars in one identifier segment and strip a single leading '\\'."""
    unescaped = UNESCAPE_RE.sub(r"\1", raw_segment)
    if unescaped.startswith("\\"):
        unescaped = unescaped[1:]
    return unescaped


def normalize_pin_name(raw_pin: str) -> str:
    """Unescape OpenSTA/Verilog pin names while keeping hierarchy intact."""
    cleaned = UNESCAPE_RE.sub(r"\1", raw_pin.strip())
    return cleaned.lstrip("\\")


def classify_pin(raw_pin: str, target: str) -> tuple[str, str]:
    """Classify an OpenSTA pin as ``expected_analog`` or ``unexpected_digital``.

    Splits hierarchy and pin separators on unescaped ``/`` and ``.`` BEFORE
    unescaping so escaped delimiters inside a single Verilog/OpenSTA identifier
    cannot spoof an allowlisted leaf instance.

    Returns ``(classification, reason)``.
    """
    if target not in VALID_TARGETS:
        raise ValueError(f"Unsupported target {target!r}; expected one of {VALID_TARGETS}")

    stripped = raw_pin.strip()
    pin_sep = _rfind_unescaped(stripped, "/")
    if pin_sep == -1:
        port_name = _unescape_segment(stripped)
        if ANALOG_PORT_RE.match(port_name):
            return ("expected_analog", "top-level analog port ua[*]")
        return ("unexpected_digital", f"digital top-level port '{port_name}'")

    raw_inst_path = stripped[:pin_sep]
    raw_pin_name = stripped[pin_sep + 1 :]
    if not raw_inst_path or not raw_pin_name:
        return ("unexpected_digital", f"malformed pin token {raw_pin!r}")

    # Handle both OpenDB dot-flattened hierarchy and slash-separated paths on unescaped delimiters.
    hier_sep = _rfind_unescaped(raw_inst_path, "/.")
    raw_leaf_inst = raw_inst_path if hier_sep == -1 else raw_inst_path[hier_sep + 1 :]
    if not raw_leaf_inst:
        return ("unexpected_digital", f"malformed pin token {raw_pin!r}")

    leaf_inst = _unescape_segment(raw_leaf_inst)

    if leaf_inst in COMMON_ANALOG_LEAF_INSTS:
        return (
            "expected_analog",
            f"intentional RSZ_DONT_TOUCH_RX analog/static-tie instance '{leaf_inst}'",
        )

    if leaf_inst in ISHIKAI_STATIC_TIE_LEAF_INSTS:
        if target == "ishikai":
            return (
                "expected_analog",
                f"intentional ISHI-KAI static padring tie driver '{leaf_inst}'",
            )
        return (
            "unexpected_digital",
            f"instance '{leaf_inst}' is only allowlisted for target 'ishikai', not '{target}'",
        )

    if leaf_inst in EXPLICIT_DIGITAL_REASONS:
        return ("unexpected_digital", EXPLICIT_DIGITAL_REASONS[leaf_inst])

    return ("unexpected_digital", f"digital instance '{leaf_inst}'")


def discover_corner_reports(sta_dir: Path) -> list[tuple[str, Path]]:
    """Return sorted ``(corner_name, checks_rpt_path)`` pairs inside an STA step dir."""
    if not sta_dir.is_dir():
        raise FileNotFoundError(f"STA step directory does not exist: {sta_dir}")

    corners: list[tuple[str, Path]] = []
    incomplete_corners: list[str] = []
    for entry in sorted(sta_dir.iterdir(), key=lambda p: p.name):
        if entry.is_dir():
            rpt = entry / "checks.rpt"
            if rpt.is_file():
                corners.append((entry.name, rpt))
            else:
                incomplete_corners.append(entry.name)

    if incomplete_corners:
        raise FileNotFoundError(
            f"Incomplete STA corner subdirectories missing 'checks.rpt' in {sta_dir}: "
            f"{incomplete_corners}"
        )

    if not corners:
        available = sorted(p.name for p in sta_dir.iterdir())
        raise FileNotFoundError(
            f"No corner subdirectories containing 'checks.rpt' found in {sta_dir}. "
            f"Available entries: {available}"
        )
    return corners


def _step_sort_key(path: Path) -> tuple[int, str]:
    match = STA_STEP_DIR_RE.match(path.name)
    if match and match.group("step") is not None:
        return (int(match.group("step")), path.name)
    return (-1, path.name)


def discover_sta_dir(
    sta_dir: Path | None = None,
    runs_dir: Path | None = None,
) -> Path:
    """Locate the post-PnR OpenROAD STA step directory and verify corners exist.

    Accepts either an explicit ``sta_dir`` (``*-openroad-stapostpnr``) or a
    ``runs_dir`` (default ``gen/runs``; also works if pointed directly at a
    ``RUN_*`` directory).
    """
    if sta_dir is not None:
        resolved = Path(sta_dir)
        if not resolved.is_dir():
            raise FileNotFoundError(f"Explicit STA directory does not exist: {resolved}")
        discover_corner_reports(resolved)
        return resolved

    search_root = Path("gen/runs") if runs_dir is None else Path(runs_dir)
    if not search_root.is_dir():
        raise FileNotFoundError(f"STA runs directory does not exist: {search_root}")

    run_subdirs = [d for d in search_root.iterdir() if d.is_dir() and d.name.startswith("RUN_")]
    if run_subdirs:
        run_dir = max(run_subdirs, key=lambda d: (d.name, d.stat().st_mtime))
    else:
        run_dir = search_root

    sta_candidates = [d for d in run_dir.iterdir() if d.is_dir() and STA_STEP_DIR_RE.match(d.name)]
    if not sta_candidates:
        available_dirs = sorted(d.name for d in run_dir.iterdir() if d.is_dir())
        raise FileNotFoundError(
            f"No '*-openroad-stapostpnr' directory found under {run_dir}. "
            f"Available directories: {available_dirs}"
        )

    resolved = max(sta_candidates, key=_step_sort_key)
    discover_corner_reports(resolved)
    return resolved


def parse_checks_rpt(
    checks_rpt: Path,
    *,
    target: str,
    corner: str | None = None,
) -> CornerAudit:
    """Parse one corner's OpenSTA ``checks.rpt`` and validate footer counts."""
    if target not in VALID_TARGETS:
        raise ValueError(f"Unsupported target {target!r}; expected one of {VALID_TARGETS}")

    path = Path(checks_rpt)
    corner_name = corner if corner is not None else path.parent.name
    text = path.read_text(encoding="utf-8", errors="replace")

    lines = text.splitlines()
    state = "SEEK_BANNER"
    found_block = False
    active_section: str | None = None
    pending_pin: str | None = None

    violations: list[StaViolation] = []
    footer_counts: dict[str, int] = {}

    def _record_row(
        check_type: str,
        raw_pin: str,
        limit_s: str,
        actual_s: str,
        slack_s: str | None,
        status: str,
    ) -> None:
        if status != "VIOLATED":
            return
        normalized = normalize_pin_name(raw_pin)
        classification, reason = classify_pin(raw_pin, target)
        violations.append(
            StaViolation(
                corner=corner_name,
                check_type=check_type,
                raw_pin=raw_pin,
                pin=normalized,
                limit=float(limit_s),
                actual=float(actual_s),
                slack=float(slack_s) if slack_s is not None else None,
                classification=classification,
                reason=reason,
            )
        )

    def _reject_dangling_pending(context: str, line_no: int | None = None) -> None:
        if pending_pin is not None:
            loc = f"{path}:{line_no}" if line_no is not None else f"{path}:EOF"
            raise ValueError(
                f"{loc}: dangling wrapped pin {pending_pin!r} in section "
                f"{active_section!r} with no continuation metrics before {context}"
            )

    for line_no, raw_line in enumerate(lines, start=1):
        stripped = raw_line.strip()

        footer_match = _FOOTER_COUNT_RE.match(stripped)
        if footer_match:
            _reject_dangling_pending(f"footer line {raw_line!r}", line_no)
            key = _FOOTER_NAME_MAP[footer_match.group(1)]
            count_val = int(footer_match.group(2))
            if key in footer_counts:
                raise ValueError(
                    f"{path}:{line_no}: duplicate violation count footer for {key!r}: "
                    f"first={footer_counts[key]}, duplicate={count_val}"
                )
            footer_counts[key] = count_val
            if state in ("SEEK_CORNER_HEADER", "IN_BLOCK"):
                state = "AFTER_BLOCK"
                active_section = None
            continue

        if state == "SEEK_BANNER":
            if "report_check_types" in stripped:
                state = "SEEK_CORNER_HEADER"
                found_block = True
            continue

        if state == "SEEK_CORNER_HEADER":
            if not stripped or _EQ_BORDER_RE.match(stripped):
                continue
            if _CORNER_BANNER_RE.match(stripped):
                state = "IN_BLOCK"
                continue
            if "report_parasitic_annotation" in stripped:
                state = "AFTER_BLOCK"
                continue
            # Handle minimal fixtures that omit the Corner banner line.
            state = "IN_BLOCK"

        if state != "IN_BLOCK":
            continue

        if "report_parasitic_annotation" in stripped or _EQ_BORDER_RE.match(stripped):
            _reject_dangling_pending(f"section end {raw_line!r}", line_no)
            state = "AFTER_BLOCK"
            active_section = None
            continue

        if not stripped:
            _reject_dangling_pending("blank line", line_no)
            # CRITICAL: Do NOT reset active_section on blank lines because
            # OpenSTA Sta::reportCapacitanceChecks emits a blank line after
            # every single max capacitance violator row.
            continue

        max_sec = _SECTION_MAX_RE.match(stripped)
        if max_sec:
            _reject_dangling_pending(f"section header {raw_line!r}", line_no)
            active_section = _SECTION_NAME_MAP[max_sec.group(1)]
            continue

        if _SECTION_MIN_RE.match(stripped):
            _reject_dangling_pending(f"section header {raw_line!r}", line_no)
            active_section = None
            continue

        if active_section is None:
            continue

        if _COL_HEADER_RE.match(stripped) or _DASH_LINE_RE.match(stripped):
            _reject_dangling_pending(f"table header {raw_line!r}", line_no)
            continue

        if pending_pin is not None:
            cont_match = _WRAPPED_CONT_RE.match(raw_line)
            if cont_match:
                _record_row(
                    active_section,
                    pending_pin,
                    cont_match.group("limit"),
                    cont_match.group("actual"),
                    cont_match.group("slack"),
                    cont_match.group("status"),
                )
                pending_pin = None
                continue
            raise ValueError(
                f"{path}:{line_no}: expected wrapped continuation metrics for pin "
                f"{pending_pin!r} in section {active_section!r}, got: {raw_line!r}"
            )

        # OpenSTA single-line rows and wrapped pin tokens always start at column 0;
        # indented lines without a pending_pin must never be misparsed as rows.
        if not raw_line[0].isspace():
            row_match = _SINGLE_LINE_ROW_RE.match(stripped)
            if row_match:
                _record_row(
                    active_section,
                    row_match.group("pin"),
                    row_match.group("limit"),
                    row_match.group("actual"),
                    row_match.group("slack"),
                    row_match.group("status"),
                )
                continue

            # Support 2-line wrapped rows (non-indented pin token on line N,
            # indented metrics + status on line N+1).
            pin_only = _PIN_ONLY_LINE_RE.match(stripped)
            if pin_only:
                pending_pin = pin_only.group("pin")
                continue

        raise ValueError(
            f"{path}:{line_no}: unparseable line inside {active_section!r} table: {raw_line!r}"
        )

    _reject_dangling_pending("EOF")

    if not found_block:
        raise ValueError(f"{path}: missing 'report_check_types' section banner")

    missing_footers = [ct for ct in CHECK_TYPES if ct not in footer_counts]
    if missing_footers:
        raise ValueError(
            f"{path}: missing required OpenSTA violation count footer(s): "
            f"{', '.join(missing_footers)}"
        )

    audit = CornerAudit(
        corner=corner_name,
        checks_rpt=str(path),
        counts={ct: footer_counts[ct] for ct in CHECK_TYPES},
        violations=violations,
    )

    mismatches = []
    for ct in CHECK_TYPES:
        parsed_count = audit.count_for(ct)
        expected_count = audit.counts[ct]
        if parsed_count != expected_count:
            mismatches.append(f"{ct}: parsed={parsed_count} != footer={expected_count}")
    if mismatches:
        raise ValueError(
            f"{path} ({corner_name}): parsed violation count mismatch against checks.rpt footer: "
            + "; ".join(mismatches)
        )

    return audit


def _parse_nonneg_int(key: str, val: Any) -> int:
    """Strictly parse a non-negative integer violation count from ``metrics.json``."""
    if val is None:
        raise ValueError(f"metrics.json key {key!r} has null value")
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(
            f"metrics.json key {key!r} has invalid non-integer value {val!r} "
            f"(type {type(val).__name__})"
        )
    if isinstance(val, float) and (not math.isfinite(val) or not val.is_integer()):
        raise ValueError(f"metrics.json key {key!r} has non-integer float value {val!r}")
    parsed = int(val)
    if parsed < 0:
        raise ValueError(f"metrics.json key {key!r} has negative value {parsed}")
    return parsed


def validate_against_metrics(
    corners: list[CornerAudit],
    metrics: dict[str, Any] | Path,
) -> None:
    """Cross-validate parsed corner counts against LibreLane ``metrics.json``."""
    if isinstance(metrics, Path):
        metrics_data = json.loads(metrics.read_text(encoding="utf-8"))
    else:
        metrics_data = metrics

    by_corner = {c.corner: c for c in corners}
    expected_by_corner: dict[str, dict[str, int]] = {}

    for key, val in metrics_data.items():
        for prefix, check_type in _METRICS_PREFIX_MAP.items():
            if key.startswith(prefix):
                corner_name = key[len(prefix) :]
                expected_by_corner.setdefault(corner_name, {})[check_type] = _parse_nonneg_int(
                    key, val
                )

    if not expected_by_corner:
        raise ValueError(
            "metrics.json contains no per-corner max_slew / max_cap / max_fanout violation keys"
        )

    errors: list[str] = []
    for corner_name in sorted(set(expected_by_corner) | set(by_corner)):
        if corner_name not in by_corner:
            errors.append(
                f"corner {corner_name!r} present in metrics.json is missing from parsed checks.rpt"
            )
            continue
        if corner_name not in expected_by_corner:
            errors.append(
                f"corner {corner_name!r} present in parsed checks.rpt is missing from metrics.json"
            )
            continue
        corner_expected = expected_by_corner[corner_name]
        missing_keys = [ct for ct in CHECK_TYPES if ct not in corner_expected]
        if missing_keys:
            errors.append(
                f"corner {corner_name!r} in metrics.json is missing required check key(s): "
                f"{', '.join(missing_keys)}"
            )
        parsed_corner = by_corner[corner_name]
        for check_type in CHECK_TYPES:
            if check_type not in corner_expected:
                continue
            expected_count = corner_expected[check_type]
            parsed_count = parsed_corner.counts.get(check_type)
            if parsed_count != expected_count:
                errors.append(
                    f"corner {corner_name!r} {check_type}: "
                    f"checks.rpt={parsed_count} != metrics.json={expected_count}"
                )

    if errors:
        raise ValueError("STA metrics.json cross-validation failed: " + "; ".join(errors))


def _summarize_pins(corners: list[CornerAudit]) -> list[PinSummary]:
    grouped: dict[tuple[str, str, str], list[StaViolation]] = {}
    for corner_audit in corners:
        for violation in corner_audit.violations:
            grouped.setdefault(
                (violation.check_type, violation.pin, violation.classification), []
            ).append(violation)

    summaries: list[PinSummary] = []
    check_order = {ct: idx for idx, ct in enumerate(CHECK_TYPES)}
    for (check_type, pin, _classification), rows in sorted(
        grouped.items(),
        key=lambda item: (
            0 if item[0][2] == "unexpected_digital" else 1,
            check_order[item[0][0]],
            item[0][1],
        ),
    ):
        # Pick worst row by most negative slack (or highest actual - limit if slack omitted).
        def _severity(v: StaViolation) -> tuple[float, float, str]:
            margin = v.slack if v.slack is not None else (v.limit - v.actual)
            return (margin, -v.actual, v.corner)

        worst = min(rows, key=_severity)
        raw_pins = tuple(sorted({v.raw_pin for v in rows}))
        corner_names = tuple(sorted({v.corner for v in rows}))
        summaries.append(
            PinSummary(
                check_type=check_type,
                pin=pin,
                raw_pins=raw_pins,
                classification=worst.classification,
                reason=worst.reason,
                corners=corner_names,
                worst_corner=worst.corner,
                limit=worst.limit,
                worst_actual=worst.actual,
                worst_slack=worst.slack,
            )
        )
    return summaries


def audit_sta_dir(
    target: str,
    *,
    sta_dir: Path | None = None,
    runs_dir: Path | None = None,
    metrics_path: Path | None = None,
) -> StaAuditResult:
    """Discover STA corner reports, parse & classify all violations, and validate."""
    if target not in VALID_TARGETS:
        raise ValueError(f"Unsupported target {target!r}; expected one of {VALID_TARGETS}")

    resolved_sta_dir = discover_sta_dir(sta_dir=sta_dir, runs_dir=runs_dir)
    corner_reports = discover_corner_reports(resolved_sta_dir)
    corners = [
        parse_checks_rpt(rpt_path, target=target, corner=corner_name)
        for corner_name, rpt_path in corner_reports
    ]

    if metrics_path is not None:
        validate_against_metrics(corners, Path(metrics_path))

    pins = _summarize_pins(corners)
    return StaAuditResult(
        target=target,
        sta_dir=str(resolved_sta_dir),
        metrics_path=str(metrics_path) if metrics_path is not None else None,
        corners=corners,
        pins=pins,
    )


def _fmt_num(value: float | None, check_type: str) -> str:
    if value is None:
        return "-"
    if check_type == "max_fanout" and float(value).is_integer():
        return str(int(value))
    return f"{value:.6f}"


def _unit_for(check_type: str) -> str:
    return {
        "max_slew": "ns",
        "max_cap": "pF",
        "max_fanout": "fo",
    }[check_type]


def format_text_report(result: StaAuditResult, *, gate_fanout: bool = False) -> str:
    """Format a full human-readable stdout report with per-corner & per-pin tables."""
    lines = [
        f"=== Post-PnR STA MaxSlew/MaxCap Audit ({result.target}) ===",
        f"STA dir: {result.sta_dir}",
        f"Corners audited ({len(result.corners)}): {', '.join(c.corner for c in result.corners)}",
        f"Metrics cross-check: {result.metrics_path or 'skipped'}",
        "",
        "Per-corner violation counts (total = expected_analog + unexpected_digital):",
        f"{'Corner':<24} {'max_slew':<18} {'max_cap':<18} {'max_fanout':<18}",
        "-" * 80,
    ]
    for c in result.corners:

        def _cell(ct: str) -> str:
            tot = c.count_for(ct)
            ana = c.count_for(ct, "expected_analog")
            dig = c.count_for(ct, "unexpected_digital")
            return f"{tot} ({ana}a/{dig}d)"

        lines.append(
            f"{c.corner:<24} {_cell('max_slew'):<18} {_cell('max_cap'):<18} {_cell('max_fanout'):<18}"
        )

    lines.append("")
    if not result.pins:
        lines.append("Violating pins: NONE (0 violations across all corners)")
    else:
        lines.append(f"Classified violating pins ({len(result.pins)} unique check/pin entries):")
        for p in result.pins:
            unit = _unit_for(p.check_type)
            raw_note = (
                f" raw={p.raw_pins[0]}" if len(p.raw_pins) == 1 and p.raw_pins[0] != p.pin else ""
            )
            lines.append(
                f"  [{p.classification}] {p.check_type:<10} {p.pin}{raw_note} | "
                f"limit={_fmt_num(p.limit, p.check_type)} {unit} "
                f"actual={_fmt_num(p.worst_actual, p.check_type)} {unit} "
                f"slack={_fmt_num(p.worst_slack, p.check_type)} | "
                f"worst={p.worst_corner} corners={len(p.corners)} ({', '.join(p.corners)}) | "
                f"reason={p.reason}"
            )

    passed = result.gate_passed(gate_fanout=gate_fanout)
    verdict = "PASS" if passed else "FAIL"
    lines.extend(
        [
            "",
            (
                f"Verdict: {verdict} "
                f"(unexpected_digital: max_slew={result.unexpected_digital_count('max_slew')}, "
                f"max_cap={result.unexpected_digital_count('max_cap')}, "
                f"max_fanout={result.unexpected_digital_count('max_fanout')}; "
                f"expected_analog: max_slew={result.expected_analog_count('max_slew')}, "
                f"max_cap={result.expected_analog_count('max_cap')}, "
                f"max_fanout={result.expected_analog_count('max_fanout')})"
            ),
        ]
    )
    return "\n".join(lines)


def format_markdown_summary(result: StaAuditResult, *, gate_fanout: bool = False) -> str:
    """Format a compact Markdown summary suitable for ``$GITHUB_STEP_SUMMARY``."""
    passed = result.gate_passed(gate_fanout=gate_fanout)
    status_badge = "PASS" if passed else "FAIL"
    lines = [
        f"### Post-PnR STA MaxSlew / MaxCap Audit (`{result.target}`) — {status_badge}",
        "",
        "| Check | Worst Corner Total | Expected Analog (unique pins) | Unexpected Digital (unique pins) |",
        "| --- | --- | --- | --- |",
    ]
    for ct in CHECK_TYPES:
        worst_tot = result.worst_corner_count(ct)
        ana_uniq = result.unique_pin_count(ct, "expected_analog")
        ana_tot = result.expected_analog_count(ct)
        dig_uniq = result.unique_pin_count(ct, "unexpected_digital")
        dig_tot = result.unexpected_digital_count(ct)
        lines.append(
            f"| `{ct}` | `{worst_tot}` | `{ana_uniq}` (`{ana_tot}` corner-hits) | "
            f"`{dig_uniq}` (`{dig_tot}` corner-hits) |"
        )

    lines.append("")
    if not result.pins:
        lines.append("No `max_slew`, `max_cap`, or `max_fanout` violations across any corner.")
    else:
        lines.extend(
            [
                "| Class | Check | Pin | Limit | Worst Actual | Worst Slack | Worst Corner | Corners |",
                "| --- | --- | --- | --- | --- | --- | --- | --- |",
            ]
        )
        for p in result.pins:
            unit = _unit_for(p.check_type)
            corners_str = (
                f"all {len(p.corners)}"
                if len(p.corners) == len(result.corners) and len(result.corners) > 1
                else ", ".join(p.corners)
            )
            lines.append(
                f"| `{p.classification}` | `{p.check_type}` | `{p.pin}` | "
                f"`{_fmt_num(p.limit, p.check_type)} {unit}` | "
                f"`{_fmt_num(p.worst_actual, p.check_type)} {unit}` | "
                f"`{_fmt_num(p.worst_slack, p.check_type)}` | "
                f"`{p.worst_corner}` | {corners_str} |"
            )
    lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--target",
        choices=VALID_TARGETS,
        required=True,
        help="Design target controlling analog/static-tie allowlist.",
    )
    parser.add_argument(
        "--sta-dir",
        type=Path,
        default=None,
        help="Direct path to a '*-openroad-stapostpnr' step directory.",
    )
    parser.add_argument(
        "--runs-dir",
        type=Path,
        default=Path("gen/runs"),
        help="LibreLane runs directory (or specific RUN_* directory). Ignored if --sta-dir is set.",
    )
    parser.add_argument(
        "--metrics",
        type=Path,
        default=None,
        help="Optional LibreLane final/metrics.json for corner count cross-validation.",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional path to write structured JSON audit report.",
    )
    parser.add_argument(
        "--summary-file",
        type=Path,
        default=None,
        help="Optional Markdown summary file to append to (e.g. $GITHUB_STEP_SUMMARY).",
    )
    parser.add_argument(
        "--report-only",
        action="store_true",
        help="Exit 0 even if unexpected digital violations exist.",
    )
    parser.add_argument(
        "--gate-fanout",
        action="store_true",
        help="Also fail gate on unexpected digital max_fanout violations.",
    )
    args = parser.parse_args(argv)

    result = audit_sta_dir(
        args.target,
        sta_dir=args.sta_dir,
        runs_dir=args.runs_dir if args.sta_dir is None else None,
        metrics_path=args.metrics,
    )

    print(format_text_report(result, gate_fanout=args.gate_fanout))

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(
            json.dumps(result.to_dict(gate_fanout=args.gate_fanout), indent=2) + "\n",
            encoding="utf-8",
        )

    if args.summary_file is not None:
        args.summary_file.parent.mkdir(parents=True, exist_ok=True)
        md = format_markdown_summary(result, gate_fanout=args.gate_fanout)
        with args.summary_file.open("a", encoding="utf-8") as fh:
            fh.write(md + "\n")

    if args.report_only:
        return 0
    return 0 if result.gate_passed(gate_fanout=args.gate_fanout) else 1


if __name__ == "__main__":
    sys.exit(main())
