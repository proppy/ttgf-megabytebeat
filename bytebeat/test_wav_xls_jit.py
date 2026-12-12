# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Lowering-integrity WAV tests (`model <-> ir-jit`) via `libxls.so` C API (`ctypes`).

Compiles `bytebeat/bytebeat.x` (`__bytebeat__all_samples`) through XLS's DSLX -> IR -> LLVM JIT
pipeline via `lib/libxls.so` bundled in the `proppy/xls` release archive and asserts bit-exact
parity against the Python reference model (`bytebeat/formulas.py`) across:
  - 24 tracks x 8,000 samples (1.000 s @ 8 kHz) at default `INIT_PARAMS` -> `gen/output/dslx/`
  - 24 tracks x 256 samples across 16 diverse `(a, b, c, d)` knob combinations
  - 24 tracks deterministic CV-step parameter-transition sweep -> `gen/output/dslx/param_sweep/`
"""

from __future__ import annotations

import ctypes
import filecmp
import os
from pathlib import Path
import shutil
import sys

import pytest

BYTEBEAT_DIR = Path(__file__).resolve().parent
REPO_ROOT = BYTEBEAT_DIR.parent
OUTPUT_DIR = REPO_ROOT / "gen" / "output"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bytebeat.formulas import TRACK_NAMES_24, eval_tracks_24  # noqa: E402
from stuff import find_xls_stdlib as _find_xls_stdlib, xls_version_key  # noqa: E402
from stuff.wav import (  # noqa: E402
    DEFAULT_PARAM_SWEEP_DWELL,
    PARAM_SWEEP_INIT,
    SAMPLE_RATE,
    param_sweep_schedule,
    render_param_sweep_golden,
    write_wav,
)

INIT_PARAMS = PARAM_SWEEP_INIT
DEFAULT_JIT_WAV_SAMPLES = SAMPLE_RATE  # 1.000 s @ 8 kHz


def _find_libxls() -> Path | None:
    """Locate `libxls.{so,dylib}` via `LIBXLS_PATH`, inside the XLS dist dir, or `/tmp/xls-*`."""
    explicit = os.environ.get("LIBXLS_PATH", "").strip()
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"LIBXLS_PATH set but not found: {path}")
        return path.resolve()

    candidates: list[Path] = []
    interp = shutil.which("interpreter_main")
    if interp:
        xls_dir = Path(interp).resolve().parent
        candidates.extend(
            [
                xls_dir / "lib/libxls.so",
                xls_dir / "lib/libxls.dylib",
                xls_dir / "libxls.so",
            ]
        )
    for xls_dir in sorted(
        Path("/tmp").glob("xls-*"),
        key=lambda p: xls_version_key(p.name),
        reverse=True,
    ):
        candidates.extend([xls_dir / "lib/libxls.so", xls_dir / "lib/libxls.dylib"])
    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    return None


class _XlsBytebeatJit:
    """Minimal stdlib-`ctypes` wrapper around `libxls.so` for `__bytebeat__all_samples` IR-JIT."""

    def __init__(self, libxls_path: Path, stdlib_path: Path) -> None:
        lib = ctypes.CDLL(str(libxls_path))
        c_vp = ctypes.c_void_p
        c_cp = ctypes.c_char_p

        lib.xls_c_str_free.argtypes = [c_vp]
        lib.xls_value_free.argtypes = [c_vp]
        lib.xls_bits_free.argtypes = [c_vp]
        lib.xls_package_free.argtypes = [c_vp]
        lib.xls_function_jit_free.argtypes = [c_vp]
        lib.xls_trace_messages_free.argtypes = [c_vp, ctypes.c_size_t]
        lib.xls_c_strs_free.argtypes = [c_vp, ctypes.c_size_t]

        lib.xls_convert_dslx_path_to_ir.argtypes = [
            c_cp,
            c_cp,
            ctypes.POINTER(c_cp),
            ctypes.c_size_t,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_convert_dslx_path_to_ir.restype = ctypes.c_bool

        lib.xls_parse_ir_package.argtypes = [
            c_cp,
            c_cp,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_parse_ir_package.restype = ctypes.c_bool

        lib.xls_package_get_function.argtypes = [
            c_vp,
            c_cp,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_package_get_function.restype = ctypes.c_bool

        lib.xls_make_function_jit.argtypes = [c_vp, ctypes.POINTER(c_vp), ctypes.POINTER(c_vp)]
        lib.xls_make_function_jit.restype = ctypes.c_bool

        lib.xls_function_jit_run.argtypes = [
            c_vp,
            ctypes.c_size_t,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
            ctypes.POINTER(ctypes.c_size_t),
            ctypes.POINTER(c_vp),
            ctypes.POINTER(ctypes.c_size_t),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_function_jit_run.restype = ctypes.c_bool

        lib.xls_value_make_ubits.argtypes = [
            ctypes.c_int64,
            ctypes.c_uint64,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_value_make_ubits.restype = ctypes.c_bool

        lib.xls_value_make_tuple.argtypes = [ctypes.c_size_t, ctypes.POINTER(c_vp)]
        lib.xls_value_make_tuple.restype = c_vp

        lib.xls_value_get_element.argtypes = [
            c_vp,
            ctypes.c_size_t,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(c_vp),
        ]
        lib.xls_value_get_element.restype = ctypes.c_bool

        lib.xls_value_get_bits.argtypes = [c_vp, ctypes.POINTER(c_vp), ctypes.POINTER(c_vp)]
        lib.xls_value_get_bits.restype = ctypes.c_bool

        lib.xls_bits_to_uint64.argtypes = [
            c_vp,
            ctypes.POINTER(c_vp),
            ctypes.POINTER(ctypes.c_uint64),
        ]
        lib.xls_bits_to_uint64.restype = ctypes.c_bool

        self._lib = lib
        self._pkg = c_vp()
        self._jit = c_vp()

        err, ir_ptr = c_vp(), c_vp()
        search = (c_cp * 1)(str(BYTEBEAT_DIR).encode())
        self._check(
            lib.xls_convert_dslx_path_to_ir(
                str(BYTEBEAT_DIR / "bytebeat.x").encode(),
                str(stdlib_path).encode(),
                search,
                1,
                ctypes.byref(err),
                ctypes.byref(ir_ptr),
            ),
            err,
        )
        try:
            ir_bytes = ctypes.string_at(ir_ptr.value)
        finally:
            lib.xls_c_str_free(ir_ptr)

        self._check(
            lib.xls_parse_ir_package(
                ir_bytes, b"bytebeat.ir", ctypes.byref(err), ctypes.byref(self._pkg)
            ),
            err,
        )
        fn = c_vp()
        self._check(
            lib.xls_package_get_function(
                self._pkg, b"__bytebeat__all_samples", ctypes.byref(err), ctypes.byref(fn)
            ),
            err,
        )
        self._check(
            lib.xls_make_function_jit(fn, ctypes.byref(err), ctypes.byref(self._jit)),
            err,
        )

    def _check(self, ok: bool, err: ctypes.c_void_p) -> None:
        if not ok:
            msg = ctypes.string_at(err.value).decode() if err.value else "unknown libxls error"
            if err.value:
                self._lib.xls_c_str_free(err)
            raise RuntimeError(msg)

    def _make_params_tuple(self, params: tuple[int, int, int, int]) -> ctypes.c_void_p:
        c_vp = ctypes.c_void_p
        err = c_vp()
        elems: list[ctypes.c_void_p] = []
        try:
            for val in params:
                vp = c_vp()
                self._check(
                    self._lib.xls_value_make_ubits(
                        5, val & 0x1F, ctypes.byref(err), ctypes.byref(vp)
                    ),
                    err,
                )
                elems.append(vp)
            arr = (c_vp * 4)(*elems)
            return self._lib.xls_value_make_tuple(4, arr)
        finally:
            for vp in elems:
                self._lib.xls_value_free(vp)

    def _eval_one(
        self,
        t: int,
        p_tup: ctypes.c_void_p,
        tracks: list[bytearray],
    ) -> None:
        c_vp = ctypes.c_void_p
        lib = self._lib
        err = c_vp()
        tv = c_vp()
        self._check(
            lib.xls_value_make_ubits(32, t & 0xFFFFFFFF, ctypes.byref(err), ctypes.byref(tv)),
            err,
        )
        args = (c_vp * 2)(tv, p_tup)
        traces, n_traces = c_vp(), ctypes.c_size_t()
        asserts, n_asserts = c_vp(), ctypes.c_size_t()
        res = c_vp()
        try:
            self._check(
                lib.xls_function_jit_run(
                    self._jit,
                    2,
                    args,
                    ctypes.byref(err),
                    ctypes.byref(traces),
                    ctypes.byref(n_traces),
                    ctypes.byref(asserts),
                    ctypes.byref(n_asserts),
                    ctypes.byref(res),
                ),
                err,
            )
        finally:
            lib.xls_value_free(tv)
            if traces.value:
                lib.xls_trace_messages_free(traces, n_traces)
            if asserts.value:
                lib.xls_c_strs_free(asserts, n_asserts)
        try:
            for idx in range(24):
                el, bits, u64 = c_vp(), c_vp(), ctypes.c_uint64()
                self._check(
                    lib.xls_value_get_element(res, idx, ctypes.byref(err), ctypes.byref(el)),
                    err,
                )
                try:
                    self._check(
                        lib.xls_value_get_bits(el, ctypes.byref(err), ctypes.byref(bits)),
                        err,
                    )
                    try:
                        self._check(
                            lib.xls_bits_to_uint64(bits, ctypes.byref(err), ctypes.byref(u64)),
                            err,
                        )
                    finally:
                        lib.xls_bits_free(bits)
                finally:
                    lib.xls_value_free(el)
                tracks[idx].append(u64.value)
        finally:
            lib.xls_value_free(res)

    def eval_stream(
        self,
        t_values: range | list[int],
        params: tuple[int, int, int, int],
    ) -> list[bytearray]:
        """Evaluate all 24 tracks over `t_values` at `params` using the compiled LLVM IR-JIT."""
        p_tup = self._make_params_tuple(params)
        tracks = [bytearray() for _ in range(24)]
        try:
            for t in t_values:
                self._eval_one(t, p_tup, tracks)
        finally:
            self._lib.xls_value_free(p_tup)
        return tracks

    def eval_schedule(
        self,
        schedule: list[tuple[int, int, int, int]],
    ) -> list[bytearray]:
        """Evaluate all 24 tracks over a per-sample `(a, b, c, d)` parameter-transition schedule."""
        cached_params: dict[tuple[int, int, int, int], ctypes.c_void_p] = {}
        tracks = [bytearray() for _ in range(24)]
        try:
            for t, params in enumerate(schedule):
                p_tup = cached_params.get(params)
                if p_tup is None:
                    p_tup = self._make_params_tuple(params)
                    cached_params[params] = p_tup
                self._eval_one(t, p_tup, tracks)
        finally:
            for p_tup in cached_params.values():
                self._lib.xls_value_free(p_tup)
        return tracks

    def close(self) -> None:
        if self._jit.value:
            self._lib.xls_function_jit_free(self._jit)
            self._jit = ctypes.c_void_p()
        if self._pkg.value:
            self._lib.xls_package_free(self._pkg)
            self._pkg = ctypes.c_void_p()


@pytest.fixture(scope="module")
def bytebeat_jit():
    libxls = _find_libxls()
    stdlib = _find_xls_stdlib()
    if libxls is None or stdlib is None:
        if os.environ.get("CI", "").lower() == "true":
            raise RuntimeError(
                f"CI requires libxls.so + XLS stdlib for IR-JIT WAV tests "
                f"(LIBXLS_PATH={libxls}, XLS_STDLIB_PATH={stdlib})"
            )
        pytest.skip("Set LIBXLS_PATH and XLS_STDLIB_PATH to run DSLX IR-JIT WAV parity tests")
    jit = _XlsBytebeatJit(libxls, stdlib)
    try:
        yield jit
    finally:
        jit.close()


def test_wav_xls_jit_default_tracks(bytebeat_jit: _XlsBytebeatJit) -> None:
    """Verify 24 tracks x 8,000 samples (1.0 s) bit-exact between `bytebeat.x` IR-JIT and `model`."""
    num_samples = int(os.environ.get("JIT_WAV_SAMPLES", str(DEFAULT_JIT_WAV_SAMPLES)))
    jit_tracks = bytebeat_jit.eval_stream(range(num_samples), INIT_PARAMS)

    golden = [bytearray() for _ in range(24)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx, val in enumerate(vals):
            golden[idx].append(val)

    out_dir = OUTPUT_DIR / "dslx"
    for idx in range(24):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        jit_wav = out_dir / f"{stem}_jit.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(jit_wav, bytes(jit_tracks[idx]))
        assert filecmp.cmp(jit_wav, golden_wav, shallow=False), (
            f"[dslx-jit] {jit_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )


def test_wav_xls_jit_knob_sweep(bytebeat_jit: _XlsBytebeatJit) -> None:
    """Verify bit-exact `bytebeat.x` IR-JIT vs `model` across 16 diverse `(a, b, c, d)` LUT/knob states."""
    knob_vectors = [
        (0x0, 0x0, 0x0, 0x0),
        (0xF, 0xF, 0xF, 0xF),
        (0xA, 0x2, 0xA, 0x0),
        (0xF, 0x0, 0xA, 0x0),
        (0x9, 0xD, 0x0, 0x0),
        (0x9, 0xD, 0xA, 0x0),
        (0x5, 0x1, 0x3, 0x2),
        (0x1, 0x7, 0xB, 0xE),
        (0x2, 0x4, 0x6, 0x8),
        (0x3, 0x9, 0xC, 0x5),
        (0x4, 0xE, 0x1, 0xB),
        (0x6, 0x3, 0x8, 0xD),
        (0x7, 0xC, 0x5, 0x1),
        (0x8, 0x5, 0xE, 0x4),
        (0xB, 0x6, 0x2, 0x9),
        (0xD, 0xA, 0x7, 0xC),
    ]
    t_window = [t * 37 for t in range(256)]
    for params in knob_vectors:
        jit_tracks = bytebeat_jit.eval_stream(t_window, params)
        for sample_i, t in enumerate(t_window):
            exp = eval_tracks_24(t, *params)
            got = [jit_tracks[idx][sample_i] for idx in range(24)]
            assert got == exp, (
                f"[dslx-jit] mismatch at params={params} t={t}: got {got}, expected {exp}"
            )


def test_wav_xls_jit_param_sweep(bytebeat_jit: _XlsBytebeatJit) -> None:
    """Export and golden-verify 24-track CV-step parameter-transition WAVs via XLS LLVM IR-JIT."""
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    schedule = param_sweep_schedule(frames_per_step=dwell)
    jit_tracks = bytebeat_jit.eval_schedule(schedule)
    golden = render_param_sweep_golden(schedule, 24, eval_tracks_24)
    static_golden = render_param_sweep_golden([INIT_PARAMS] * len(schedule), 24, eval_tracks_24)

    out_dir = OUTPUT_DIR / "dslx" / "param_sweep"
    for idx in range(24):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        jit_wav = out_dir / f"{stem}_jit.wav"
        write_wav(golden_wav, golden[idx])
        write_wav(jit_wav, bytes(jit_tracks[idx]))
        assert filecmp.cmp(jit_wav, golden_wav, shallow=False), (
            f"[dslx-jit] param-sweep {jit_wav.name} differs from {golden_wav.name} "
            f"({len(schedule)} samples)"
        )
        if idx < 23:
            assert bytes(jit_tracks[idx]) != static_golden[idx], (
                f"[dslx-jit] param-sweep track {stem} did not diverge from static INIT_PARAMS"
            )
