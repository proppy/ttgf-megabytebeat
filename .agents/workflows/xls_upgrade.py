"""Dynamic Workflow: benchmark and apply a `proppy/xls` release upgrade.

Usage:
  /run-workflow Run .agents/workflows/xls_upgrade.py
  /run-workflow Run .agents/workflows/xls_upgrade.py with xls_version=v0.0.0-...
"""

phase("Discover")
target = await agent(
    f"Determine current `proppy/xls` xls-version in `.github/workflows/*.yaml` and target "
    f"release version (use args['xls_version']={args.get('xls_version')!r} if provided, else "
    f"latest `proppy/xls` release via `gh release list`). Download both tarballs to `/tmp` if "
    f"missing and return old_version, new_version, old_dir, new_dir.",
    schema={
        "type": "object",
        "properties": {
            "old_version": {"type": "string"},
            "new_version": {"type": "string"},
            "old_dir": {"type": "string"},
            "new_dir": {"type": "string"},
        },
        "required": ["old_version", "new_version", "old_dir", "new_dir"],
    },
    role="Discover XLS Versions",
    model="flash",
)
log("Comparing", target["old_version"], "->", target["new_version"])

TARGETS = [
    ("TT", "src/tt_megabytebeat.x", "MegaBytebeatTT", "31250000", "gf180mcu_3v3", "500"),
    (
        "ISHIKAI",
        "ishikai/ishikai_megabytebeat.x",
        "MegaBytebeatIshikai",
        "31250000",
        "gf180mcu_5v0",
        "500",
    ),
    ("ClkDiv250", "src/clk_div.x", "ClkDiv250", "125000", "gf180mcu_5v0", ""),
]

phase("Benchmark & Changelog")
bench_results = await parallel(
    TARGETS,
    lambda t: agent(
        f"Compile {t[0]} (`{t[1]}`, top `{t[2]}`, clk={t[3]}ps, model={t[4]}, ffi={t[5]!r}) with "
        f"both `{target['old_dir']}` and `{target['new_dir']}`. Compare opt_main IR line count, "
        f"op counts (umul/smul, add/sub, sel), and whether generated SV is structurally identical "
        f"(ignoring internal node-ID suffixes). Clean up temp files.",
        schema={
            "type": "object",
            "properties": {
                "target": {"type": "string"},
                "sv_structurally_identical": {"type": "boolean"},
                "opt_lines_delta": {"type": "integer"},
                "mul_delta": {"type": "integer"},
                "summary": {"type": "string"},
            },
            "required": [
                "target",
                "sv_structurally_identical",
                "opt_lines_delta",
                "mul_delta",
                "summary",
            ],
        },
        role=f"Benchmark {t[0]}",
        model="flash",
    ),
)

changelog = await agent(
    f"Read `proppy/xls` release notes and compare `{target['old_version']}...{target['new_version']}` "
    f"via `gh api`. Highlight commits affecting DSLX, IR opt passes, JIT/libxls, or codegen.",
    schema={"type": "string"},
    role="Analyze Changelog",
    model="flash",
)

for r in bench_results:
    log(
        f"{r['target']}: identical={r['sv_structurally_identical']} opt_delta={r['opt_lines_delta']} mul_delta={r['mul_delta']} | {r['summary']}"
    )
log("Changelog highlights:", changelog)

phase("Verify Tests")
verify = await agent(
    f"Run `interpreter_main --compare=jit` on all `src/*.x` and `ishikai/*.x` using `{target['new_dir']}` "
    f"and run `PATH={target['new_dir']}:$PATH uv run pytest -v test/test_wav_xls_jit.py` (removing `test/output` afterward). "
    f"Report pass/fail without committing.",
    schema={"type": "string"},
    role="Verify DSLX & IR-JIT",
    model="flash",
)
log("Verification:", verify)
