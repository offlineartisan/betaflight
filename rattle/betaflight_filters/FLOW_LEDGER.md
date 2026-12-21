# Rattle DSP Flow Ledger — `betaflight_filters`

- **Upstream:** `betaflight/betaflight` (`src/main/common/filter.c`, commit `533e61e`), GPL-3.0
- **Target hardware:** `x86_64-linux`
- **Locked numerical contract:** **Regime B** (`0 ULP` Rattle vs pure-Rust; frozen `f32`/`i32` baselines for PT1/PT2/PT3, TPT SVF LP/Notch, 3-axis RPM Notch, Phase Compensator, Slew Filter, Lagged Moving Average, and `simpleLowpassFilter`).

## Stage 1 — Oracle Freeze
- **Status:** `done` (lead coordinator)
- **Build:** `gcc -O2 -fno-fast-math -Ishim -I../upstream/src/main gen_oracle.c filter.c maths.c -lm`
- **Fixtures:** 4 inputs + 10 goldens under `dsp_flow/betaflight_filters/oracle/` (`manifest.json`, `sha256sums.txt`), verified deterministic across 2 runs, `0` NaN/Inf.
- **Key Upstream Finding:** `laggedMovingAverageUpdate` (`f32` telescoping sum) leaks a permanent **`9.060e-5`** DC residual during exact zero silence after a `500 deg/s` burst (`lma_burst_65k`).

## Stage 2 — GEDK Pure-Rust Port
- **Status:** `done` (delegated to [stage2-gedk: betaflight\_filters](t3-thread://v2/1b5c15e2-c8bc-4fd4-a262-ad855a7ed409/thread:delegated-task:command%3Amcp%3A96770c81-b5c7-41b6-8bb0-f05d99b43fa3%3Adelegate-task%3A0e0f0f71-1eee-4e36-b866-5fe60dca828a))
- **Parity:** `11/11` tests passed; **`0 ULP` (`0.000e0`, `0` bit mismatches)** across all 10/10 frozen golden files (`pt1/2/3`, `svf_lp/notch`, `rpm_notch`, `phase_comp`, `slew`, `lma_burst_65k`, `simple_lp`) + zero-drift Q24 `LaggedMovingAverageFixed` (`0.000000e0`, `0` non-zero samples on silence tail `i >= 544`).
- **Snapshot:** `gedk_app/orig_snapshot/dsp.rs` (`cmp -s` verified).
- **Pinned baseline (`taskset -c 0`, 31 rounds):** `pt1/2/3 = 1.82 ns/samp`, `svf_lp/notch = 4.23 ns/samp`, `rpm_notch_3axis = 4.86 ns/samp`, `lma_f32_65k = 1.22 ns/samp`, `all_kernels_e2e = 444.42 us`.

## Stage 3 — Proved Rattle Baseline
- **Status:** `done` (`//betaflight_filters/bf_core:bf_core`, `//betaflight_filters:bf_bridge`, `libbetaflight_filters_rattle.so` — `#![total]`, `proved = True`, **0 axioms**, 6 mechanized AnTT theorems in `proofs/FilterTheorems.antt`: `pt1_dc_fixed_point_q`, `pt1_affine_blend_q`, `svf_trapezoid_midpoint_q`, `svf_notch_resonance_null_q`, `lma_telescoping_conservation_q`, `lma_zero_drift_cancel_q`).

## Stage 4 — Proved Rattle Optimization
- **Status:** `done` (`//betaflight_filters/bf_opt:bf_opt` — safe verified `f32x4` SIMD 3-axis `opt_rpm_notch_3axis_simd_block` & 4-axis `opt_pt3_4axis_block` + warmup-split zero-div reciprocal `opt_lma_f32_w32_block` & `opt_lma_fixed_q24_w32_block`).
- **Planted-bug rejections verified (all restored & re-passed via `bazel test //betaflight_filters/... --nocache_test_results`)**:
  - `bf_core_bounds`: dropping `output.len()` guard in `pt1_block` -> Bazel exit `1`.
  - `bf_core_thm`: breaking `lma_step_q` by `+ 1` -> Bazel exit `1` (`SidesDifferBy`).
  - `bf_opt_ring`: removing `& 31` bitmask in `opt_lma_f32_w32_block` -> Bazel exit `1` (`opt_lma_f32_w32_block-loop-j-preserved`).
- **`objdump -d` Audit (`libbetaflight_filters_rattle.so`)**: **`0` `ud2` traps** and **`0` leaf `call`s** across every proved kernel; `bf_opt::opt_pt3_4axis_block` (87 insns, `rsp=0`, 64 `xmm`, `ud2=0`), `bf_opt::opt_rpm_notch_3axis_simd_block` (142 insns, `rsp=1`, 89 `xmm`, `ud2=0`), `bf_svf_lp_block` (113 insns, `rsp=0`, `ud2=0`), `bf_svf_notch_block` (115 insns, `rsp=0`, `ud2=0`).

## Stage 5 — Backport & 3-Way Benchmark
- **Status:** `done` (`dsp_flow/betaflight_filters/bench/{timings.csv,run.json}`).
- **Bucket A (backported to zero-Rattle pure Rust)**: SSE2 4-lane 3-axis `RpmNotch::apply_interleaved`, warmup-split bitmask & exact power-of-2 reciprocal `* 0.03125` / `* 2^-29` in 32-sample `LaggedMovingAverage` & `LaggedMovingAverageFixed`, register-hoisted PT1/PT2/PT3/SVF block loops.
- **Bucket B (Rattle-only)**: 6 mechanized 0-axiom AnTT theorems, `#![total]` slice & bitmask-ring discharge (`0` `ud2`, `rsp=0` hot loops), and 100% safe verified `f32x4` SIMD without `unsafe`.
- **3-Way Pinned Benchmark (`taskset -c 0`, 35 seeded-shuffled rounds, seed `0xBF175eed12345678`, all `0 ULP` / exact `0.0` Q24 tail)**:

| Workload | `gedk-rust-orig` med (p99) ns/op | `gedk-rattle-opt` med (p99) ns/op | `gedk-rust-backport` med (p99) ns/op | `opt` vs `orig` | `backport` vs `orig` | Capture % |
|---|---:|---:|---:|---:|---:|---:|
| `rpm_notch_3axis` (16,384 × 3-axis) | 5.012 (5.220) | **4.237** (4.373) | **4.242** (4.842) | **1.18×** | **1.18×** | **99.4%** |
| `lma_f32_65k` (65,536) | 1.219 (1.284) | **1.209** (1.327) | 1.212 (1.336) | 1.01× | 1.01× | 70.0% |
| `lma_fixed_q24_65k` (65,536) | 2.422 (2.641) | **0.583** (0.631) | 2.136 (2.326) | **4.15×** | **1.13×** | — |
| `pt3_4axis_ch` (16,384 × 4-ch) | 0.967 (1.031) | **0.488** (0.525) | 0.743 (0.805) | **1.98×** | **1.30×** | 46.8% |
| `svf_lp_16k` (16,384) | 4.704 (4.959) | **4.295** (4.509) | 4.712 (4.880) | **1.10×** | 1.00× | — |

- **Gap attribution**: On `rpm_notch_3axis`, pure-Rust SSE2 backport captures **99.4%** of Rattle's `1.18×` speedup (`4.242` vs `4.237 ns/op`). On `pt3_4axis_ch` (**1.98×**) and `svf_lp_16k` (**1.10×**), Rattle leads via explicit verified `f32x4` vectorization + `rsp=0`/`ud2=0` whole-program codegen. On `lma_fixed_q24_65k`, `rattle-opt` (`0.583 ns/op`, **4.15×**) operates directly on pre-quantized Q24 `i64` streams whereas `orig`/`backport` include per-sample `f32::round()` quantization (`2.422 -> 2.136 ns/op`, `1.13×` from bitmask + reciprocal multiply).

## Stage 6 — Final Check
- **Status:** `done` (`./dsp_flow/betaflight_filters/check` exit `0`, 0 warnings in `betaflight_filters_gedk`, 0 axioms, all 4 `BETAFLIGHT_FILTERS_RATTLE` selectors `rust`/`core`/`all`/`opt` verified).
