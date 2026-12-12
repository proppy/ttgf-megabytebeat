# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI renderers for ISHI-KAI die shot PNGs and 24-track 8 kHz WAV previews."""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import re

from bytebeat.formulas import (
    DEFAULT_PARAMS_24,
    TRACK_NAMES_24,
    eval_tracks_24,
    unpack_params,
)
from stuff.wav import SAMPLE_RATE, write_wav

DEFAULT_PREVIEW_DURATION_S = 8.0
_SIDE_OFFSET = {"A": 0, "B": 8, "C": 16}


def track_filename(idx: int) -> str:
    """Return the canonical release asset filename for track `idx` (`track_NN_<id>.wav`)."""
    return f"track_{idx:02d}_{TRACK_NAMES_24[idx]}.wav"


def parse_readme_liner_notes(readme_path: Path) -> tuple[str, dict[int, tuple[str, str]]]:
    """Extract the ASCII/Unicode banner and 24-track `(title, artist)` metadata from `README.md`."""
    readme = readme_path.read_text(encoding="utf-8")
    logo_match = re.search(r"```\n(.*?)\n```", readme, re.S)
    ascii_logo = logo_match.group(1) if logo_match else ""
    liner_meta: dict[int, tuple[str, str]] = {}
    for line in readme.splitlines():
        m = re.match(
            r"^\|\s*\*\*([ABC])([1-8])\*\*\s*\|\s*\*\*(.+?)\*\*\s*\|\s*([^|]+?)\s*\|",
            line,
        )
        if m:
            idx = _SIDE_OFFSET[m.group(1)] + int(m.group(2)) - 1
            liner_meta[idx] = (m.group(3).strip(), m.group(4).strip())
    return ascii_logo, liner_meta


def _render_single_track(args: tuple[int, Path, int]) -> dict[str, object]:
    idx, out_dir, n_samples = args
    packed = DEFAULT_PARAMS_24[idx]
    a, b, c, d = unpack_params(packed)
    pcm = bytes(eval_tracks_24(t, a, b, c, d)[idx] for t in range(n_samples))
    fname = track_filename(idx)
    wav_path = out_dir / fname
    write_wav(wav_path, pcm)
    return {
        "index": idx,
        "name": TRACK_NAMES_24[idx],
        "filename": fname,
        "packed_params": packed,
        "samples": n_samples,
        "sample_rate": SAMPLE_RATE,
        "bytes": wav_path.stat().st_size,
    }


def render_wav_previews(
    out_dir: Path,
    duration_s: float = DEFAULT_PREVIEW_DURATION_S,
) -> list[dict[str, object]]:
    """Render all 24 ISHI-KAI bytebeat preview WAVs (`track_00_*.wav`..`track_23_*.wav`)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    n_samples = max(1, round(duration_s * SAMPLE_RATE))
    jobs = [(idx, out_dir, n_samples) for idx in range(len(TRACK_NAMES_24))]
    with ProcessPoolExecutor(mp_context=multiprocessing.get_context("spawn")) as pool:
        rendered = list(pool.map(_render_single_track, jobs))
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(
        json.dumps(
            {
                "duration_s": duration_s,
                "sample_rate": SAMPLE_RATE,
                "tracks": rendered,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    return rendered


def _append_summary(summary_file: Path | None, markdown: str) -> None:
    if summary_file is None:
        return
    summary_file.parent.mkdir(parents=True, exist_ok=True)
    with summary_file.open("a", encoding="utf-8") as fh:
        fh.write(markdown)
        if not markdown.endswith("\n"):
            fh.write("\n")


def _cmd_dieshot(args: argparse.Namespace) -> int:
    from stuff import analog

    png_path = analog.render_gds(
        args.gds,
        args.out,
        width=args.width,
        height=args.height,
        margin_um=args.margin,
        style="silicon",
    )
    size_kb = png_path.stat().st_size / 1024.0
    print(f"Rendered die shot: {png_path} ({args.width}x{args.height}, {size_kb:.1f} KiB)")
    _append_summary(
        args.summary_file,
        (
            "### ISHI-KAI Die Shot Render\n\n"
            "| Field | Value |\n"
            "|---|---|\n"
            f"| GDS | `{args.gds}` |\n"
            f"| Output | `{png_path.name}` |\n"
            f"| Resolution | `{args.width}×{args.height}` |\n"
            f"| Size | `{size_kb:.1f} KiB` |\n"
        ),
    )
    return 0


def _cmd_wav(args: argparse.Namespace) -> int:
    rendered = render_wav_previews(args.out_dir, duration_s=args.duration)
    total_kb = sum(int(t["bytes"]) for t in rendered) / 1024.0
    print(
        f"Rendered {len(rendered)} preview WAVs ({args.duration:g} s @ {SAMPLE_RATE} Hz, "
        f"{total_kb:.1f} KiB total) -> {args.out_dir}"
    )
    lines = [
        f"### ISHI-KAI WAV Previews ({len(rendered)} tracks × {args.duration:g} s @ {SAMPLE_RATE} Hz)",
        "",
        "| # | Track | Params | File | Size |",
        "|:---:|---|:---:|---|---:|",
    ]
    for item in rendered:
        lines.append(
            f"| `{int(item['index']):02d}` | `{item['name']}` | "
            f"`0x{int(item['packed_params']):04x}` | `{item['filename']}` | "
            f"{int(item['bytes']) / 1024.0:.1f} KiB |"
        )
    _append_summary(args.summary_file, "\n".join(lines) + "\n")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_die = sub.add_parser("dieshot", help="Render high-contrast GF180MCU silicon die shot PNG.")
    p_die.add_argument("--gds", type=Path, required=True, help="Input macro GDSII path.")
    p_die.add_argument("--out", type=Path, required=True, help="Output PNG path.")
    p_die.add_argument("--width", type=int, default=2048, help="Output image width in pixels.")
    p_die.add_argument("--height", type=int, default=2048, help="Output image height in pixels.")
    p_die.add_argument("--margin", type=float, default=18.0, help="Bounding-box margin in um.")
    p_die.add_argument("--summary-file", type=Path, default=None, help="Optional Markdown summary.")
    p_die.set_defaults(func=_cmd_dieshot)

    p_wav = sub.add_parser("wav", help="Render 24-track 8 kHz bytebeat WAV previews.")
    p_wav.add_argument("--out-dir", type=Path, required=True, help="Output directory for WAVs.")
    p_wav.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_PREVIEW_DURATION_S,
        help="Preview duration per track in seconds.",
    )
    p_wav.add_argument("--summary-file", type=Path, default=None, help="Optional Markdown summary.")
    p_wav.set_defaults(func=_cmd_wav)

    parsed = parser.parse_args(argv)
    return int(parsed.func(parsed))


if __name__ == "__main__":
    raise SystemExit(main())
