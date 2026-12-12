# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI renderer for ISHI-KAI high-contrast GF180MCU silicon die shot PNGs."""

from __future__ import annotations

import argparse
from pathlib import Path

from stuff import analog


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gds", type=Path, required=True, help="Input macro GDSII path.")
    parser.add_argument("--out", type=Path, required=True, help="Output PNG path.")
    parser.add_argument("--width", type=int, default=2048, help="Output image width in pixels.")
    parser.add_argument("--height", type=int, default=2048, help="Output image height in pixels.")
    parser.add_argument("--margin", type=float, default=18.0, help="Bounding-box margin in um.")
    parser.add_argument(
        "--summary-file", type=Path, default=None, help="Optional Markdown summary."
    )
    args = parser.parse_args(argv)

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
    if args.summary_file is not None:
        args.summary_file.parent.mkdir(parents=True, exist_ok=True)
        with args.summary_file.open("a", encoding="utf-8") as fh:
            fh.write(
                "### ISHI-KAI Die Shot Render\n\n"
                "| Field | Value |\n"
                "|---|---|\n"
                f"| GDS | `{args.gds}` |\n"
                f"| Output | `{png_path.name}` |\n"
                f"| Resolution | `{args.width}×{args.height}` |\n"
                f"| Size | `{size_kb:.1f} KiB` |\n"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
