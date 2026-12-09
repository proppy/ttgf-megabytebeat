#!/usr/bin/env python3
# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Generate RTL-verified 8000 Hz 8-bit unsigned PCM WAV previews, manifest.json, and GF180MCU area report.

Pipeline:
1. Compiles `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai16`) -> `megabytebeat16.v` via XLS
   (`ir_converter_main`, `opt_main`, `codegen_main`) into a temporary build directory (keeping `src/` clean).
2. Builds a native Verilator C++ harness around `megabytebeat16` and simulates all 16 tracks at their
   canonical `DEFAULT_PARAMS_16` (swept through the 4-bit ramp ADC) for 16 seconds (128,000 samples
   @ 8000 Hz each = 2,048,000 total RTL samples), asserting 100% sample-for-sample equality against
   `test/formulas.py`.
3. Writes 16 RTL-verified `.wav` files (`00_the42melody.wav` .. `15_child_swings.wav`) + 4 bonus
   audition candidate `.wav` files into the output directory.
4. Measures GF180MCU stdcell cell counts & um^2 area via `pyosys` (`tt_025C_5v00.lib` & `tt_025C_3v30.lib`)
   for every individual formula (0..15), 5-track `all5` vs 16-track `samples_16` (showing XLS CSE savings),
   frozen 5-track `MegaBytebeatTT` (3v3), 5-DAC direct `MegaBytebeatIshikai` (5v0), and 16-track muxed
   `MegaBytebeatIshikai16` (5v0).
5. Exports `manifest.json` with exact SHA-256 digests of raw PCM bytes, metadata, and area numbers.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import wave

REPO_ROOT = Path(__file__).resolve().parent.parent
TEST_DIR = REPO_ROOT / "test"
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from formulas import (  # noqa: E402
    DEFAULT_PARAMS_16,
    eval_tracks_16,
    unpack_params,
)

SAMPLE_RATE = 8000
DEFAULT_DURATION_S = 16
U32_MASK = 0xFFFFFFFF

DEFAULT_XLS_DIR = Path("/tmp/xls-v0.0.0-11264-g628b096fe-linux-x64")
DEFAULT_VERILATOR_ROOT = Path("/home/antigravity/.cache/verilator/v5.054")
DEFAULT_PDK_LIB_DIR = Path("/home/antigravity/.ciel/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/lib")
DEFAULT_OUT_DIR = Path(
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox"
    "/32198408-90a9-44d5-b756-42d20ffce7e7/wav_previews"
)


# 4 Bonus audition candidates (not in 16-track RTL)
def bonus_stephth_drums(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= U32_MASK
    v0 = (t * (a + 1)) & (t >> 4)
    v1 = (t * (b + 1)) & (t >> 7)
    v2 = (t * (c + 1)) & (t >> d)
    return ((v0 | v1 | v2) - 1) & 0xFF


def bonus_tejeez_123(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= U32_MASK
    m = (d << 3) | 3
    return (t * (((t >> a) & (t >> b)) & (m & (t >> c)))) & 0xFF


def bonus_eight_bit_echo(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= U32_MASK
    return ((((t - ((t >> a) & (t >> b))) & U32_MASK) & (t >> c)) - (d + 1)) & 0xFF


def bonus_hard_level(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= U32_MASK
    neg_t = (-t) & U32_MASK
    p = (a + 1) if (t & 16384) != 0 else (b + 1)
    env = 5 - (3 & (t >> c))
    sh = 3 & (neg_t >> (2 if (t & 4096) != 0 else (d + 8)))
    dr = t >> (4 if ((t & 16384) != 0 and (t & 4096) == 0) else 3)
    return ((((t * p * env) & U32_MASK) >> sh) | dr) & 0xFF


TRACKS = [
    {
        "index": 0,
        "id": "the42melody",
        "filename": "00_the42melody.wav",
        "title": "The 42 Melody",
        "author": "people on irc",
        "year": "2011",
        "category": "existing",
        "source": "music_formula_collection.txt:119",
        "orig_c": "t*(42&t>>10)",
        "dslx": "the42melody(t, THE42_MASK_LUT[a], c as u8)",
        "default_params": DEFAULT_PARAMS_16[0],
        "implemented": True,
    },
    {
        "index": 1,
        "id": "fractaltrees",
        "filename": "01_fractaltrees.wav",
        "title": "Fractal Trees",
        "author": "danharaj",
        "year": "2011",
        "category": "existing",
        "source": "music_formula_collection.txt:120",
        "orig_c": "t|t%255|t%257",
        "dslx": "fractaltrees(t, FRACTAL_M0_LUT[a], FRACTAL_M1_LUT[c])",
        "default_params": DEFAULT_PARAMS_16[1],
        "implemented": True,
    },
    {
        "index": 2,
        "id": "untitleddroid",
        "filename": "02_untitleddroid.wav",
        "title": "Untitled",
        "author": "droid",
        "year": "2011",
        "category": "existing",
        "source": "music_formula_collection.txt:123",
        "orig_c": "t>>6&1?t>>5:-t>>4",
        "dslx": "if ((t >> a) & b) != 0 { t >> c } else { ((!t) + 1) >> d }",
        "default_params": DEFAULT_PARAMS_16[2],
        "implemented": True,
    },
    {
        "index": 3,
        "id": "atunetoshare",
        "filename": "03_atunetoshare.wav",
        "title": "A Tune to Share",
        "author": "Niklas_Roy",
        "year": "2011",
        "category": "existing",
        "source": "music_formula_collection.txt:126",
        "orig_c": "t*(t>>9|t>>13)&16",
        "dslx": "atunetoshare(t, a, b, ATUNE_MASK_LUT[c])",
        "default_params": DEFAULT_PARAMS_16[3],
        "implemented": True,
    },
    {
        "index": 4,
        "id": "sierpinskiharmony",
        "filename": "04_sierpinskiharmony.wav",
        "title": "Sierpinski Harmony",
        "author": "miiro / viznut",
        "year": "2011",
        "category": "existing",
        "source": "music_formula_collection.txt:132",
        "orig_c": "(t*5&t>>7)|(t*3&t>>10)",
        "dslx": "(((t * a) & (t >> b)) | ((t * c) & (t >> d))) as u8",
        "default_params": DEFAULT_PARAMS_16[4],
        "implemented": True,
    },
    {
        "index": 5,
        "id": "viznut_orig",
        "filename": "05_viznut_orig.wav",
        "title": "Algorithmic Symphony #1",
        "author": "viznut",
        "year": "2011",
        "category": "canonical",
        "source": "1st Video #1 (GtQdIYUtAHg)",
        "orig_c": "t*(((t>>12)|(t>>8))&(63&(t>>4)))",
        "dslx": "(t as u8) * ((ta | tb) & ((((d as u8)<<2)|3) & tc))",
        "default_params": DEFAULT_PARAMS_16[5],
        "implemented": True,
    },
    {
        "index": 6,
        "id": "lost_in_space",
        "filename": "06_lost_in_space.wav",
        "title": "Lost in Space",
        "author": "xpansive",
        "year": "2011",
        "category": "canonical",
        "source": "2nd Video #7 (qlrs2Vorw2Y)",
        "orig_c": "((t*(t>>8|t>>9)&46&t>>8))^(t&t>>13|t>>6)",
        "dslx": "((t0*(ta|tb)) & (((d<<2)|2) & ta)) ^ ((t0 & tc) | (t>>6))",
        "default_params": DEFAULT_PARAMS_16[6],
        "implemented": True,
    },
    {
        "index": 7,
        "id": "viznut_melody",
        "filename": "07_viznut_melody.wav",
        "title": "Another Attempt at Melody Construction",
        "author": "viznut",
        "year": "2011",
        "category": "canonical",
        "source": "pouet #8357 (Dollchan R=2)",
        "orig_c": "(t*((3+(1^t>>10&5))*(5+(3&t>>14))))>>(t>>8&3)",
        "dslx": "((t[0+:u11] * (((((a+1)+(1^(t>>b&5))) as u9)*(((c+1)+(3&t>>d)) as u9)) as u11)) >> t[8+:u2]) as u8",
        "default_params": DEFAULT_PARAMS_16[7],
        "implemented": True,
    },
    {
        "index": 8,
        "id": "rrrola_ca98",
        "filename": "08_rrrola_ca98.wav",
        "title": "CA98 Packed-Hex Sequencer",
        "author": "rrrola / ryg",
        "year": "2011",
        "category": "canonical",
        "source": "pouet #8357 (Dollchan R=2)",
        "orig_c": "t*(0xCA98CA98>>(t>>9&30)&15)|t>>8",
        "dslx": "(t0 * (((pat32 >> ((t>>9)&30)) & 15) as u8)) | (t>>8)",
        "default_params": DEFAULT_PARAMS_16[8],
        "implemented": True,
    },
    {
        "index": 9,
        "id": "street_surfer",
        "filename": "09_street_surfer.wav",
        "title": "Street Surfer",
        "author": "skurk, raer",
        "year": "2011",
        "category": "canonical",
        "source": "2nd Video #6 (Dollchan R=2)",
        "orig_c": "(t&4096)?((t*(t^t%255)|(t>>4))>>1):(t>>3)|((t&8192)?t<<2:t)",
        "dslx": "if gate0 { ((t9*(t9^mod255_u32(t)))|(t>>a))>>1 } else { (t>>c)|(if gate1 { t<<(d&3) } else { t }) }",
        "default_params": DEFAULT_PARAMS_16[9],
        "implemented": True,
    },
    {
        "index": 10,
        "id": "viznut_xpansive_varjo",
        "filename": "10_viznut_xpansive_varjo.wav",
        "title": "Combined xpansive + varjohukka",
        "author": "viznut",
        "year": "2011",
        "category": "canonical",
        "source": "2nd Video #5 (Dollchan R=2)",
        "orig_c": "(t>>7|t|t>>6)*10+4*(t&t>>13|t>>6)",
        "dslx": "((ta|t0|tb)*(d+1)) + (((t0&tc)|tb)<<2)",
        "default_params": DEFAULT_PARAMS_16[10],
        "implemented": True,
    },
    {
        "index": 11,
        "id": "stimmer_melody",
        "filename": "11_stimmer_melody.wav",
        "title": "Stimmer's Melody",
        "author": "stimmer",
        "year": "2011",
        "category": "canonical",
        "source": "Arduino Classic (Dollchan R=2)",
        "orig_c": "(t*(4|7&t>>13)>>((~t>>11)&1)&128)+(t*(t>>11&t>>13)*((~t>>9)&3)&127)",
        "dslx": "(((t9*(4|(7&ta)))>>(!tb[0]))&128) + ((t0*(tb&ta)*((!tc4)&dm))&127)",
        "default_params": DEFAULT_PARAMS_16[11],
        "implemented": True,
    },
    {
        "index": 12,
        "id": "crowd",
        "filename": "12_crowd.wav",
        "title": "Crowd",
        "author": "kragen / erlehmann",
        "year": "2011",
        "category": "canonical",
        "source": "algorithmic-symphonies (0-mul)",
        "orig_c": "((t<<1)^((t<<1)+(t>>7)&t>>12))|t>>(4-(1^7&(t>>19)))|t>>7",
        "dslx": "((t<<1) ^ (((t<<1)+ta) & tb)) | (t >> ((c - (1 ^ (7&(t>>(d+8))))) & 31)) | ta",
        "default_params": DEFAULT_PARAMS_16[12],
        "implemented": True,
    },
    {
        "index": 13,
        "id": "neurofunk",
        "filename": "13_neurofunk.wav",
        "title": "Neurofunk",
        "author": "SthephanShi",
        "year": "2022",
        "category": "dollchan",
        "source": "Dollchan classic.json[53] (R=2)",
        "orig_c": "t*((t&4096?t%65536<59392?7:t&7:16)+(1&t>>14))>>(3&-t>>(t&2048?2:10))|t>>(t&16384?t&4096?10:3:2)",
        "dslx": "((t11 * mult) >> sh0) | (t >> sh1)",
        "default_params": DEFAULT_PARAMS_16[13],
        "implemented": True,
    },
    {
        "index": 14,
        "id": "aliens_encounter_drums",
        "filename": "14_aliens_encounter_drums.wav",
        "title": "Aliens Encounter + Drums",
        "author": "SthephanShi",
        "year": "2017",
        "category": "dollchan",
        "source": "Dollchan classic.json[37] (R=2)",
        "orig_c": "t*(t&16384?6:5)*(4-(1&t>>8))>>(3&t>>(t&4096?2:9))|t>>(t&4096?3:4)",
        "dslx": "((t11 * pe) >> sh) | dr",
        "default_params": DEFAULT_PARAMS_16[14],
        "implemented": True,
    },
    {
        "index": 15,
        "id": "child_swings",
        "filename": "15_child_swings.wav",
        "title": "Child Swings",
        "author": "SthephanShi",
        "year": "2017",
        "category": "dollchan",
        "source": "Dollchan classic.json[13] (R=2)",
        "orig_c": "t>>9&2*t&10*t|t>>5&6*t",
        "dslx": "((t>>a) & (t0<<1) & (t0*(b+1))) | ((t>>c) & (t0*(d+1)))",
        "default_params": DEFAULT_PARAMS_16[15],
        "implemented": True,
    },
    {
        "index": 16,
        "id": "bonus_01_stephth_drums",
        "filename": "bonus_01_stephth_drums.wav",
        "title": "Sierpinski Drums",
        "author": "stephth",
        "year": "2011",
        "category": "bonus",
        "source": "3rd Video #7 (Dollchan R=1)",
        "orig_c": "(t*9&t>>4|t*5&t>>7|t*3&t/1024)-1",
        "dslx": "((t0*(a+1)&(t>>4)) | (t0*(b+1)&(t>>7)) | (t0*(c+1)&(t>>d))) - 1",
        "default_params": 0xA248,
        "implemented": False,
        "fn": bonus_stephth_drums,
    },
    {
        "index": 17,
        "id": "bonus_02_tejeez_123",
        "filename": "bonus_02_tejeez_123.wav",
        "title": "Tejeez 123 (1st Iteration #4)",
        "author": "tejeez",
        "year": "2011",
        "category": "bonus",
        "source": "1st Video #4 (GtQdIYUtAHg)",
        "orig_c": "t*(((t>>11)&(t>>8))&(123&(t>>3)))",
        "dslx": "(t * (((t>>a)&(t>>b)) & (((d<<3)|3) & (t>>c)))) as u8",
        "default_params": 0xF38B,
        "implemented": False,
        "fn": bonus_tejeez_123,
    },
    {
        "index": 18,
        "id": "bonus_03_eight_bit_echo",
        "filename": "bonus_03_eight_bit_echo.wav",
        "title": "The 8-Bit Echo",
        "author": "r/bytebeat",
        "year": "2014",
        "category": "bonus",
        "source": "Dollchan classic.json[124] (R=1, 0-mul)",
        "orig_c": "(t-(t>>4&t>>8)&t>>12)-1",
        "dslx": "(((t - ((t>>a)&(t>>b))) & (t>>c)) - (d+1)) as u8",
        "default_params": 0x0C84,
        "implemented": False,
        "fn": bonus_eight_bit_echo,
    },
    {
        "index": 19,
        "id": "bonus_04_hard_level",
        "filename": "bonus_04_hard_level.wav",
        "title": "Hard Level",
        "author": "SthephanShi",
        "year": "2017",
        "category": "bonus",
        "source": "Dollchan classic.json[40] (R=2)",
        "orig_c": "t*(t&16384?7:5)*(5-(3&t>>8))>>(3&-t>>(t&4096?2:16))|t>>(t&16384?t&4096?3:4:3)",
        "dslx": "(((t * p * (5-(3&t>>c))) >> (3&(-t)>>(t&4096?2:d+8))) | dr) as u8",
        "default_params": 0x8846,
        "implemented": False,
        "fn": bonus_hard_level,
    },
]


def write_wav(path: Path, samples: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


def run_cmd(cmd: list[str], *, env: dict[str, str] | None = None, stdout_path: Path | None = None):
    if stdout_path is not None:
        with open(stdout_path, "wb") as fh:
            subprocess.run(cmd, check=True, stdout=fh, env=env)
    else:
        subprocess.run(cmd, check=True, env=env)


def codegen_proc(
    xls_dir: Path,
    dslx_file: Path,
    top: str,
    module_name: str,
    model: str,
    use_sv: bool,
    out_v: Path,
    work_dir: Path,
) -> None:
    ir_path = work_dir / f"{top}.ir"
    opt_path = work_dir / f"{top}.opt.ir"
    run_cmd(
        [
            str(xls_dir / "ir_converter_main"),
            f"--dslx_stdlib_path={xls_dir / 'xls/dslx/stdlib'}",
            f"--dslx_path={REPO_ROOT / 'src'}",
            f"--top={top}",
            str(dslx_file),
        ],
        stdout_path=ir_path,
    )
    run_cmd(
        [
            str(xls_dir / "opt_main"),
            f"--delay_model={model}",
            f"--area_model={model}",
            str(ir_path),
        ],
        stdout_path=opt_path,
    )
    run_cmd(
        [
            str(xls_dir / "codegen_main"),
            f"--module_name={module_name}",
            f"--use_system_verilog={'true' if use_sv else 'false'}",
            "--clock_period_ps=31250000",
            f"--delay_model={model}",
            "--reset=reset",
            "--ffi_fallback_delay_ps=500",
            str(opt_path),
        ],
        stdout_path=out_v,
    )


def codegen_comb_fn(
    xls_dir: Path,
    dslx_file: Path,
    top: str,
    model: str,
    out_v: Path,
    work_dir: Path,
) -> None:
    ir_path = work_dir / f"comb_{top}.ir"
    opt_path = work_dir / f"comb_{top}.opt.ir"
    run_cmd(
        [
            str(xls_dir / "ir_converter_main"),
            f"--dslx_stdlib_path={xls_dir / 'xls/dslx/stdlib'}",
            f"--dslx_path={REPO_ROOT / 'src'}",
            f"--top={top}",
            str(dslx_file),
        ],
        stdout_path=ir_path,
    )
    run_cmd(
        [
            str(xls_dir / "opt_main"),
            f"--delay_model={model}",
            f"--area_model={model}",
            str(ir_path),
        ],
        stdout_path=opt_path,
    )
    run_cmd(
        [
            str(xls_dir / "codegen_main"),
            "--generator=combinational",
            f"--module_name={top}",
            "--use_system_verilog=false",
            f"--delay_model={model}",
            str(opt_path),
        ],
        stdout_path=out_v,
    )


_RTL_HARNESS_CPP = r"""
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#include "Vmegabytebeat16.h"
#include "verilated.h"

static const uint16_t DEFAULT_PARAMS_16[16] = {
    0x0a2a, 0x0a0f, 0x4516, 0x00d9, 0xa375, 0xf48c, 0xbd98, 0xe4a2,
    0xca98, 0x2384, 0x9d67, 0x39bd, 0xb4c7, 0x3af6, 0x9845, 0x5599,
};

static uint16_t pack_adc_cmp(int step, uint16_t packed_params) {
    uint16_t out = 0;
    for (int ch = 0; ch < 4; ++ch) {
        int code = (packed_params >> (4 * ch)) & 0xF;
        if (step < code) out |= static_cast<uint16_t>(1u << (4 * ch));
    }
    return out;
}

static void tick(Vmegabytebeat16* top) {
    top->clk = 1;
    top->eval();
    top->clk = 0;
    top->eval();
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "Usage: %s <num_samples> <out_bin_dir>\n", argv[0]);
        return 1;
    }
    const int num_samples = std::atoi(argv[1]);
    const std::string out_dir = argv[2];
    Verilated::commandArgs(argc, argv);
    auto* top = new Vmegabytebeat16;

    std::vector<uint8_t> buf(num_samples);
    for (int track = 0; track < 16; ++track) {
        const uint16_t params = DEFAULT_PARAMS_16[track];
        top->clk = 0;
        top->reset = 1;
        top->_en_r = 1;
        top->_en_r_vld = 1;
        top->_step_r = 0;
        top->_step_r_vld = 1;
        top->_step_mode_r = 0;
        top->_step_mode_r_vld = 1;
        top->_t_rst_r = 1;
        top->_t_rst_r_vld = 1;
        top->_adc_in_r = 0;
        top->_adc_in_r_vld = 1;
        top->_dac_sel_r = static_cast<uint32_t>(track & 0xF);
        top->_dac_sel_r_vld = 1;
        top->_pcm_s_rdy = 1;
        top->_dac_s_rdy = 1;
        top->eval();
        for (int i = 0; i < 4; ++i) tick(top);

        top->reset = 0;
        // Ticks 0..15: sweep 4-bit ramp ADC while holding t=0 via _t_rst_r=1.
        for (int k = 0; k < 16; ++k) {
            top->_t_rst_r = 1;
            top->_adc_in_r = pack_adc_cmp(k & 15, params);
            top->eval();
            tick(top);
        }
        // Ticks 16..19: adc_vld latches params on tick 16 (phase 0); tick 19 latches t=0 PCM.
        top->_t_rst_r = 0;
        for (int k = 0; k < 4; ++k) {
            top->_adc_in_r = pack_adc_cmp(k & 15, params);
            top->eval();
            tick(top);
        }

        int clk_idx = 4;
        for (int s = 0; s < num_samples; ++s) {
            top->eval();
            buf[s] = static_cast<uint8_t>(top->_pcm_s & 0xFFu);
            for (int ph = 0; ph < 4; ++ph) {
                top->_adc_in_r = pack_adc_cmp(clk_idx & 15, params);
                top->eval();
                tick(top);
                clk_idx = (clk_idx + 1) & 15;
            }
        }

        const std::string path = out_dir + "/rtl_track_" + std::to_string(track) + ".bin";
        std::ofstream ofs(path, std::ios::binary);
        ofs.write(reinterpret_cast<const char*>(buf.data()), buf.size());
    }

    delete top;
    return 0;
}
"""


def run_verilator_rtl_dump(
    xls_dir: Path,
    verilator_root: Path,
    num_samples: int,
    work_dir: Path,
) -> dict[int, bytes]:
    v_path = work_dir / "megabytebeat16.v"
    codegen_proc(
        xls_dir,
        REPO_ROOT / "ishikai/ishikai_megabytebeat.x",
        "MegaBytebeatIshikai16",
        "megabytebeat16",
        "gf180mcu_5v0",
        False,
        v_path,
        work_dir,
    )

    cpp_path = work_dir / "rtl_dump.cpp"
    cpp_path.write_text(_RTL_HARNESS_CPP)

    env = os.environ.copy()
    env["VERILATOR_ROOT"] = str(verilator_root)
    env["PATH"] = f"{verilator_root / 'bin'}:{env.get('PATH', '')}"

    obj_dir = work_dir / "obj_dir"
    run_cmd(
        [
            str(verilator_root / "bin/verilator"),
            "--cc",
            "--exe",
            "--build",
            "-j",
            str(os.cpu_count() or 4),
            "-O2",
            "--no-timing",
            "-DSIM",
            "-Wno-UNUSEDSIGNAL",
            "-Wno-UNDRIVEN",
            "-Wno-PINCONNECTEMPTY",
            "-Wno-DECLFILENAME",
            "--Mdir",
            str(obj_dir),
            "--top-module",
            "megabytebeat16",
            str(v_path),
            str(REPO_ROOT / "src/sc_adc_ramp_1ch_4b.v"),
            str(REPO_ROOT / "src/sc_r2r_dac_8bit.v"),
            str(REPO_ROOT / "src/r2r_ladder_4bit_sum.v"),
            str(REPO_ROOT / "src/r2r_ladder_8bit.v"),
            str(cpp_path),
        ],
        env=env,
    )

    bin_dir = work_dir / "rtl_bins"
    bin_dir.mkdir(parents=True, exist_ok=True)
    run_cmd([str(obj_dir / "Vmegabytebeat16"), str(num_samples), str(bin_dir)], env=env)

    return {idx: (bin_dir / f"rtl_track_{idx}.bin").read_bytes() for idx in range(16)}


_BLACKBOX_STUBS_V = """\
(* blackbox *)
module sc_adc_ramp_1ch_4b (
    input  wire [3:0] step,
    input  wire       adc_in,
    output wire       cmp
);
endmodule

(* blackbox *)
module sc_r2r_dac_8bit (
    input  wire [7:0] d,
    output wire       out
);
endmodule
"""


def yosys_synth_area(
    verilog_files: list[Path],
    top: str,
    lib_path: Path,
    work_dir: Path,
    *,
    is_sequential: bool = False,
    tag: str = "",
) -> dict[str, float | int]:
    """Run pyosys + ABC GF180MCU mapping and return exact mapped cell count & um^2 area."""
    suffix = f"_{tag}" if tag else ""
    stat_json = work_dir / f"stat_{top}_{'seq' if is_sequential else 'comb'}{suffix}.json"
    files_arg = [str(p) for p in verilog_files]
    script = f"""
from pyosys import libyosys as ys
d = ys.Design()
for f in {files_arg!r}:
    ys.run_pass(f"read_verilog {{f}}", d)
ys.run_pass("hierarchy -check -top {top}", d)
ys.run_pass("flatten", d)
ys.run_pass("proc; opt; fsm; opt; memory; opt; techmap; opt", d)
if {is_sequential!r}:
    ys.run_pass("dfflibmap -liberty {lib_path}", d)
ys.run_pass("abc -liberty {lib_path} -D 31250000", d)
ys.run_pass("opt_clean -purge", d)
ys.run_pass("tee -q -o {stat_json} stat -json -liberty {lib_path}", d)
"""
    subprocess.run([sys.executable, "-c", script], check=True, capture_output=True, text=True)
    data = json.loads(stat_json.read_text())["design"]
    return {
        "cells": int(data["num_cells"]),
        "area_um2": round(float(data["area"]), 2),
        "seq_area_um2": round(float(data.get("sequential_area", 0.0)), 2),
    }


def measure_gf180mcu_areas(xls_dir: Path, pdk_lib_dir: Path, work_dir: Path) -> dict:
    lib_5v0 = pdk_lib_dir / "gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib"
    lib_3v3 = pdk_lib_dir / "gf180mcu_fd_sc_mcu7t5v0__tt_025C_3v30.lib"
    bb_path = work_dir / "analog_bb.v"
    bb_path.write_text(_BLACKBOX_STUBS_V)

    per_formula: dict[str, dict[str, float | int]] = {}
    for tr in TRACKS:
        if not tr["implemented"]:
            continue
        fn_name = tr["id"]
        out_v = work_dir / f"comb_{fn_name}.v"
        codegen_comb_fn(
            xls_dir, REPO_ROOT / "src/bytebeat.x", fn_name, "gf180mcu_5v0", out_v, work_dir
        )
        per_formula[fn_name] = yosys_synth_area(
            [out_v], fn_name, lib_5v0, work_dir, is_sequential=False
        )

    all5_x = work_dir / "bench_all5.x"
    all5_x.write_text(
        """\
import bytebeat;
pub fn all5(t: u32, packed_params: u16) -> u8[5] {
    let a = packed_params[0+:u4];
    let b = packed_params[4+:u4];
    let c = packed_params[8+:u4];
    let d = packed_params[12+:u4];
    u8[5]:[
        bytebeat::the42melody(t, bytebeat::THE42_MASK_LUT[a], c as u8),
        bytebeat::fractaltrees(t, bytebeat::FRACTAL_M0_LUT[a], bytebeat::FRACTAL_M1_LUT[c]),
        bytebeat::untitleddroid(t, a, b, c, d),
        bytebeat::atunetoshare(t, a, b, bytebeat::ATUNE_MASK_LUT[c]),
        bytebeat::sierpinskiharmony(t, a, b, c, d),
    ]
}
"""
    )
    all5_v = work_dir / "comb_all5.v"
    codegen_comb_fn(xls_dir, all5_x, "all5", "gf180mcu_5v0", all5_v, work_dir)
    all5_stat = yosys_synth_area([all5_v], "all5", lib_5v0, work_dir, is_sequential=False)

    all16_v = work_dir / "comb_samples_16.v"
    codegen_comb_fn(
        xls_dir, REPO_ROOT / "src/bytebeat.x", "samples_16", "gf180mcu_5v0", all16_v, work_dir
    )
    all16_stat = yosys_synth_area([all16_v], "samples_16", lib_5v0, work_dir, is_sequential=False)

    tt_v = work_dir / "tt_megabytebeat.v"
    codegen_proc(
        xls_dir,
        REPO_ROOT / "src/tt_megabytebeat.x",
        "MegaBytebeatTT",
        "megabytebeat",
        "gf180mcu_3v3",
        False,
        tt_v,
        work_dir,
    )
    tt_stat = yosys_synth_area(
        [bb_path, tt_v], "megabytebeat", lib_3v3, work_dir, is_sequential=True, tag="tt_5track"
    )

    ishi_v = work_dir / "ishi_megabytebeat.v"
    codegen_proc(
        xls_dir,
        REPO_ROOT / "ishikai/ishikai_megabytebeat.x",
        "MegaBytebeatIshikai",
        "megabytebeat",
        "gf180mcu_5v0",
        False,
        ishi_v,
        work_dir,
    )
    ishi_stat = yosys_synth_area(
        [bb_path, ishi_v], "megabytebeat", lib_5v0, work_dir, is_sequential=True, tag="ishi_5track"
    )

    ishi16_v = work_dir / "ishi16_megabytebeat.v"
    codegen_proc(
        xls_dir,
        REPO_ROOT / "ishikai/ishikai_megabytebeat.x",
        "MegaBytebeatIshikai16",
        "megabytebeat16",
        "gf180mcu_5v0",
        False,
        ishi16_v,
        work_dir,
    )
    ishi16_stat = yosys_synth_area(
        [bb_path, ishi16_v],
        "megabytebeat16",
        lib_5v0,
        work_dir,
        is_sequential=True,
        tag="ishi_16track",
    )

    sum_16 = round(sum(float(v["area_um2"]) for v in per_formula.values()), 2)
    cse_saved = round(sum_16 - float(all16_stat["area_um2"]), 2)
    cse_pct = round(100.0 * cse_saved / sum_16, 1) if sum_16 else 0.0
    return {
        "per_formula_5v0": per_formula,
        "sum_16_individual_um2": sum_16,
        "all5_comb_5v0": all5_stat,
        "all16_comb_5v0": all16_stat,
        "cse_savings_um2": cse_saved,
        "cse_savings_pct": cse_pct,
        "delta_all16_vs_all5_um2": round(
            float(all16_stat["area_um2"]) - float(all5_stat["area_um2"]), 2
        ),
        "tt_megabytebeat_5track_3v3": tt_stat,
        "ishikai_5dac_direct_5v0": ishi_stat,
        "ishikai_5dac_16track_muxed_5v0": ishi16_stat,
        "ishikai_16track_delta_um2": round(
            float(ishi16_stat["area_um2"]) - float(ishi_stat["area_um2"]), 2
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--duration", type=int, default=DEFAULT_DURATION_S)
    parser.add_argument("--xls-dir", type=Path, default=DEFAULT_XLS_DIR)
    parser.add_argument("--verilator-root", type=Path, default=DEFAULT_VERILATOR_ROOT)
    parser.add_argument("--pdk-lib-dir", type=Path, default=DEFAULT_PDK_LIB_DIR)
    parser.add_argument("--skip-area", action="store_true", help="Skip pyosys GF180MCU synthesis")
    args = parser.parse_args()

    num_samples = args.duration * SAMPLE_RATE
    args.out_dir.mkdir(parents=True, exist_ok=True)
    work_dir = Path(tempfile.mkdtemp(prefix="render_previews_"))

    try:
        print(
            f"[1/4] Compiling MegaBytebeatIshikai16 RTL and simulating 16 tracks x {num_samples} samples..."
        )
        rtl_pcm = run_verilator_rtl_dump(args.xls_dir, args.verilator_root, num_samples, work_dir)

        print(f"[2/4] Verifying 100% RTL parity and writing 20 WAV files to {args.out_dir}...")
        manifest_tracks = []
        for tr in TRACKS:
            params = unpack_params(tr["default_params"])
            if tr["implemented"]:
                idx = tr["index"]
                py_bytes = bytes(eval_tracks_16(t, *params)[idx] for t in range(num_samples))
                rtl_bytes = rtl_pcm[idx]
                if rtl_bytes != py_bytes:
                    for sample_t, (r_b, p_b) in enumerate(zip(rtl_bytes, py_bytes, strict=True)):
                        if r_b != p_b:
                            raise AssertionError(
                                f"RTL mismatch on Track {idx} ({tr['id']}) at t={sample_t}: "
                                f"RTL=0x{r_b:02x} != Python=0x{p_b:02x}"
                            )
                pcm_bytes = rtl_bytes
                rtl_verified = True
            else:
                fn = tr["fn"]
                pcm_bytes = bytes(fn(t, *params) for t in range(num_samples))
                rtl_verified = False

            write_wav(args.out_dir / tr["filename"], pcm_bytes)
            sha256 = hashlib.sha256(pcm_bytes).hexdigest()
            manifest_tracks.append(
                {
                    "index": tr["index"],
                    "id": tr["id"],
                    "filename": tr["filename"],
                    "title": tr["title"],
                    "author": tr["author"],
                    "year": tr["year"],
                    "category": tr["category"],
                    "source": tr["source"],
                    "orig_c": tr["orig_c"],
                    "dslx": tr["dslx"],
                    "default_hex": f"0x{tr['default_params']:04x}",
                    "default_params": list(params),
                    "implemented": tr["implemented"],
                    "rtl_verified": rtl_verified,
                    "sample_rate": SAMPLE_RATE,
                    "num_samples": num_samples,
                    "duration_s": args.duration,
                    "pcm_sha256": sha256,
                }
            )
            tag = "RTL Bit-Exact" if rtl_verified else "Audition Candidate"
            print(f"  [{tr['index']:02d}] {tr['filename']:32s} {tag:18s} sha256={sha256[:16]}...")

        area_report = None
        if not args.skip_area:
            print("[3/4] Measuring GF180MCU stdcell areas via pyosys (5v0 & 3v3)...")
            area_report = measure_gf180mcu_areas(args.xls_dir, args.pdk_lib_dir, work_dir)
            for item in manifest_tracks:
                if item["implemented"]:
                    st = area_report["per_formula_5v0"][item["id"]]
                    item["gf180_cells"] = st["cells"]
                    item["gf180_area_um2"] = st["area_um2"]
            print(
                f"  all5={area_report['all5_comb_5v0']['area_um2']:.1f} um^2 -> "
                f"all16={area_report['all16_comb_5v0']['area_um2']:.1f} um^2 "
                f"(CSE saved {area_report['cse_savings_um2']:.1f} um^2 / {area_report['cse_savings_pct']}%)"
            )
            print(
                f"  MegaBytebeatTT (5-track frozen, 3v3): "
                f"{area_report['tt_megabytebeat_5track_3v3']['cells']} cells, "
                f"{area_report['tt_megabytebeat_5track_3v3']['area_um2']:.1f} um^2"
            )
            print(
                f"  MegaBytebeatIshikai (5-track direct, 5v0): "
                f"{area_report['ishikai_5dac_direct_5v0']['cells']} cells, "
                f"{area_report['ishikai_5dac_direct_5v0']['area_um2']:.1f} um^2"
            )
            print(
                f"  MegaBytebeatIshikai16 (16-track muxed, 5v0): "
                f"{area_report['ishikai_5dac_16track_muxed_5v0']['cells']} cells, "
                f"{area_report['ishikai_5dac_16track_muxed_5v0']['area_um2']:.1f} um^2 "
                f"(delta +{area_report['ishikai_16track_delta_um2']:.1f} um^2)"
            )
        else:
            print("[3/4] Skipping pyosys area synthesis (--skip-area).")

        manifest = {
            "sample_rate": SAMPLE_RATE,
            "bit_depth": 8,
            "encoding": "unsigned_pcm_mono",
            "duration_s": args.duration,
            "num_samples": num_samples,
            "tracks": manifest_tracks,
            "area_report": area_report,
        }
        manifest_path = args.out_dir / "manifest.json"
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        print(f"[4/4] Wrote {manifest_path}")
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
