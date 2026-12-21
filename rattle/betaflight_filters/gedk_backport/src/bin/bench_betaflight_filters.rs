use std::fs;
use std::hint::black_box;
use std::path::{Path, PathBuf};
use std::time::Instant;

use betaflight_filters_gedk::dsp::{
    DT_SEC, LMA_FIXED_SCALE, LaggedMovingAverage, LaggedMovingAverageFixed, RpmNotch,
    SvfLowpassFilter, SvfNotchFilter, pt3_filter_gain,
};
use betaflight_filters_gedk::orig_dsp;

const WARMUP: usize = 8;
const ROUNDS: usize = 35;
const SEED: u64 = 0xBF17_5eed_1234_5678;

fn oracle_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("oracle")
}

fn load_f32_bin(rel: &str) -> Vec<f32> {
    let bytes = fs::read(oracle_dir().join(rel)).expect("read oracle f32");
    bytes
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect()
}

struct SplitMix64(u64);
impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn shuffle<T>(&mut self, s: &mut [T]) {
        for i in (1..s.len()).rev() {
            let j = (self.next_u64() as usize) % (i + 1);
            s.swap(i, j);
        }
    }
}

fn bench_3way<F1, F2, F3>(
    name: &str,
    ops: usize,
    mut f_orig: F1,
    mut f_rattle_opt: F2,
    mut f_backport: F3,
    csv: &mut Vec<String>,
    json_entries: &mut Vec<String>,
) where
    F1: FnMut() -> f32,
    F2: FnMut() -> f32,
    F3: FnMut() -> f32,
{
    for _ in 0..WARMUP {
        assert!(black_box(f_orig()).is_finite());
        assert!(black_box(f_rattle_opt()).is_finite());
        assert!(black_box(f_backport()).is_finite());
    }
    let mut t_orig = Vec::with_capacity(ROUNDS);
    let mut t_rattle = Vec::with_capacity(ROUNDS);
    let mut t_back = Vec::with_capacity(ROUNDS);
    let mut rng = SplitMix64(SEED ^ (ops as u64));

    for r in 0..ROUNDS {
        let mut order = [0usize, 1, 2];
        rng.shuffle(&mut order);
        for &which in &order {
            let t0 = Instant::now();
            let ck = match which {
                0 => black_box(f_orig()),
                1 => black_box(f_rattle_opt()),
                _ => black_box(f_backport()),
            };
            let dt = t0.elapsed().as_nanos() as f64 / ops as f64;
            assert!(ck.is_finite());
            match which {
                0 => {
                    t_orig.push(dt);
                    csv.push(format!("{name},gedk-rust-orig,{r},{dt:.4}"));
                }
                1 => {
                    t_rattle.push(dt);
                    csv.push(format!("{name},gedk-rattle-opt,{r},{dt:.4}"));
                }
                _ => {
                    t_back.push(dt);
                    csv.push(format!("{name},gedk-rust-backport,{r},{dt:.4}"));
                }
            }
        }
    }
    for (variant, mut v) in [
        ("gedk-rust-orig", t_orig),
        ("gedk-rattle-opt", t_rattle),
        ("gedk-rust-backport", t_back),
    ] {
        v.sort_by(|a, b| a.total_cmp(b));
        let med = v[v.len() / 2];
        let p99 = v[((v.len() - 1) * 99) / 100];
        let min = v[0];
        println!(
            "{name:<22} {variant:<20} median={med:>7.3} ns/op  p99={p99:>7.3} ns/op  min={min:>7.3} ns/op"
        );
        json_entries.push(format!(
            "    {{\"workload\": \"{name}\", \"variant\": \"{variant}\", \"median_ns_per_op\": {med:.4}, \"p99_ns_per_op\": {p99:.4}, \"min_ns_per_op\": {min:.4}}}"
        ));
    }
}

fn main() {
    unsafe { std::env::set_var("BETAFLIGHT_FILTERS_RATTLE", "rust") };

    let gyro_16k = load_f32_bin("inputs/gyro_16k.f32.bin");
    let gyro3_16k = load_f32_bin("inputs/gyro3_16k.f32.bin");
    let burst_65k = load_f32_bin("inputs/burst_65k.f32.bin");
    let burst_q24: Vec<i64> = burst_65k
        .iter()
        .map(|&x| (x * LMA_FIXED_SCALE).round() as i64)
        .collect();

    let mut csv = vec!["workload,variant,round,ns_per_op".to_string()];
    let mut json_entries = Vec::new();

    // 1. rpm_notch_3axis (16,384 3-axis frames)
    let n3 = gyro3_16k.len() / 3;
    let in3: Vec<[f32; 3]> = gyro3_16k
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    let mut out3_a = vec![0.0f32; gyro3_16k.len()];
    let mut out3_b = vec![[0.0f32; 3]; n3];
    let mut out3_c = vec![0.0f32; gyro3_16k.len()];
    let rpm_ref = RpmNotch::init(350.0, DT_SEC, 5.0, 1.0);
    let rpm_coeffs = [rpm_ref.f, rpm_ref.a1, rpm_ref.a2, rpm_ref.wq];
    bench_3way(
        "rpm_notch_3axis",
        n3,
        || {
            let mut f = orig_dsp::RpmNotch::init(350.0, DT_SEC, 5.0, 1.0);
            f.apply_interleaved(black_box(&gyro3_16k), black_box(&mut out3_a));
            out3_a[out3_a.len() - 1]
        },
        || {
            #[cfg(feature = "rattle")]
            {
                let mut ic1 = [0.0f32; 3];
                let mut ic2 = [0.0f32; 3];
                betaflight_filters_gedk::rattle_bridge::ffi::opt_rpm_notch_3axis_simd_block(
                    &rpm_coeffs,
                    &mut ic1,
                    &mut ic2,
                    black_box(&in3),
                    black_box(&mut out3_b),
                );
            }
            #[cfg(not(feature = "rattle"))]
            {
                let _ = (rpm_coeffs, &in3);
                out3_b[0] = [0.0; 3];
            }
            out3_b[n3 - 1][2]
        },
        || {
            let mut f = RpmNotch::init(350.0, DT_SEC, 5.0, 1.0);
            f.apply_interleaved(black_box(&gyro3_16k), black_box(&mut out3_c));
            out3_c[out3_c.len() - 1]
        },
        &mut csv,
        &mut json_entries,
    );
    assert_eq!(out3_a, out3_c, "rpm_notch backport parity mismatch");

    // 2. lma_f32_65k (65,536 samples)
    let mut out_a = vec![0.0f32; burst_65k.len()];
    #[allow(unused_mut)]
    let mut out_b = vec![0.0f32; burst_65k.len()];
    let mut out_c = vec![0.0f32; burst_65k.len()];
    let mut r_a = vec![0.0f32; 32];
    let mut r_c = vec![0.0f32; 32];
    bench_3way(
        "lma_f32_65k",
        burst_65k.len(),
        || {
            let mut f = orig_dsp::LaggedMovingAverage::init(32, &mut r_a);
            f.apply_slice(black_box(&burst_65k), black_box(&mut out_a));
            out_a[out_a.len() - 1]
        },
        || {
            #[cfg(feature = "rattle")]
            {
                let mut ring = [0.0f32; 32];
                let mut meta = [0u32; 2];
                let mut sum = [0.0f32; 1];
                betaflight_filters_gedk::rattle_bridge::ffi::opt_lma_f32_w32_block(
                    &mut ring,
                    &mut meta,
                    &mut sum,
                    black_box(&burst_65k),
                    black_box(&mut out_b),
                );
            }
            out_b[out_b.len() - 1]
        },
        || {
            let mut f = LaggedMovingAverage::init(32, &mut r_c);
            f.apply_slice(black_box(&burst_65k), black_box(&mut out_c));
            out_c[out_c.len() - 1]
        },
        &mut csv,
        &mut json_entries,
    );
    assert_eq!(out_a, out_c, "lma_f32 backport parity mismatch");
    #[cfg(feature = "rattle")]
    assert_eq!(out_a, out_b, "lma_f32 rattle-opt parity mismatch");

    // 3. lma_fixed_q24_65k (zero-drift 65,536 samples)
    let mut ri_a = vec![0i64; 32];
    let mut ri_c = vec![0i64; 32];
    bench_3way(
        "lma_fixed_q24_65k",
        burst_65k.len(),
        || {
            let mut f = orig_dsp::LaggedMovingAverageFixed::init(32, &mut ri_a);
            f.apply_slice(black_box(&burst_65k), black_box(&mut out_a));
            out_a[out_a.len() - 1]
        },
        || {
            #[cfg(feature = "rattle")]
            {
                let mut ring = [0i64; 32];
                let mut meta = [0u32; 2];
                let mut sum = [0i64; 1];
                betaflight_filters_gedk::rattle_bridge::ffi::opt_lma_fixed_q24_w32_block(
                    &mut ring,
                    &mut meta,
                    &mut sum,
                    black_box(&burst_q24),
                    black_box(&mut out_b),
                );
            }
            #[cfg(not(feature = "rattle"))]
            let _ = &burst_q24;
            out_b[out_b.len() - 1]
        },
        || {
            let mut f = LaggedMovingAverageFixed::init(32, &mut ri_c);
            f.apply_slice(black_box(&burst_65k), black_box(&mut out_c));
            out_c[out_c.len() - 1]
        },
        &mut csv,
        &mut json_entries,
    );
    assert_eq!(
        out_c[65535].to_bits(),
        0,
        "backport Q24 tail must be exact 0.0"
    );

    // 4. pt3_4axis_16k (4-axis gyro PT3 bank, per axis-sample!)
    let in4: Vec<[f32; 4]> = gyro_16k
        .iter()
        .map(|&x| [x, -x, x * 0.5, x * 0.25])
        .collect();
    let mut out4_a = vec![[0.0f32; 4]; in4.len()];
    #[allow(unused_mut)]
    let mut out4_b = vec![[0.0f32; 4]; in4.len()];
    let mut out4_c = vec![[0.0f32; 4]; in4.len()];
    let k3 = pt3_filter_gain(150.0, DT_SEC);
    bench_3way(
        "pt3_4axis_ch",
        in4.len() * 4,
        || {
            let mut f = [orig_dsp::Pt3Filter::init(k3); 4];
            for (dst, src) in out4_a.iter_mut().zip(in4.iter()) {
                for c in 0..4 {
                    dst[c] = f[c].apply(src[c]);
                }
            }
            out4_a[out4_a.len() - 1][0]
        },
        || {
            #[cfg(feature = "rattle")]
            {
                let mut st = [[0.0f32; 4]; 3];
                betaflight_filters_gedk::rattle_bridge::ffi::opt_pt3_4axis_block(
                    k3,
                    &mut st,
                    black_box(&in4),
                    black_box(&mut out4_b),
                );
            }
            out4_b[out4_b.len() - 1][0]
        },
        || {
            let mut s1 = [0.0f32; 4];
            let mut s2 = [0.0f32; 4];
            let mut s = [0.0f32; 4];
            for (dst, src) in out4_c.iter_mut().zip(in4.iter()) {
                for c in 0..4 {
                    s1[c] = s1[c] + k3 * (src[c] - s1[c]);
                    s2[c] = s2[c] + k3 * (s1[c] - s2[c]);
                    s[c] = s[c] + k3 * (s2[c] - s[c]);
                    dst[c] = s[c];
                }
            }
            out4_c[out4_c.len() - 1][0]
        },
        &mut csv,
        &mut json_entries,
    );
    assert_eq!(out4_a, out4_c, "pt3_4axis backport parity mismatch");
    #[cfg(feature = "rattle")]
    assert_eq!(out4_a, out4_b, "pt3_4axis rattle-opt parity mismatch");

    // 5. svf_lp_16k & svf_notch_16k
    let mut svf_a = vec![0.0f32; gyro_16k.len()];
    #[allow(unused_mut)]
    let mut svf_b = vec![0.0f32; gyro_16k.len()];
    let mut svf_c = vec![0.0f32; gyro_16k.len()];
    let svf_ref = SvfLowpassFilter::init(150.0, DT_SEC);
    let svf_c0 = [svf_ref.f, svf_ref.a1, svf_ref.a2];
    bench_3way(
        "svf_lp_16k",
        gyro_16k.len(),
        || {
            let mut f = orig_dsp::SvfLowpassFilter::init(150.0, DT_SEC);
            f.apply_slice(black_box(&gyro_16k), black_box(&mut svf_a));
            svf_a[svf_a.len() - 1]
        },
        || {
            #[cfg(feature = "rattle")]
            {
                let mut st = [0.0f32; 2];
                betaflight_filters_gedk::rattle_bridge::ffi::svf_lp_block(
                    &svf_c0,
                    &mut st,
                    black_box(&gyro_16k),
                    black_box(&mut svf_b),
                );
            }
            #[cfg(not(feature = "rattle"))]
            let _ = svf_c0;
            svf_b[svf_b.len() - 1]
        },
        || {
            let mut f = SvfLowpassFilter::init(150.0, DT_SEC);
            f.apply_slice(black_box(&gyro_16k), black_box(&mut svf_c));
            svf_c[svf_c.len() - 1]
        },
        &mut csv,
        &mut json_entries,
    );
    let _ = SvfNotchFilter::init(350.0, DT_SEC, 5.0);

    let bench_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("bench");
    fs::create_dir_all(&bench_dir).unwrap();
    fs::write(bench_dir.join("timings.csv"), csv.join("\n") + "\n").unwrap();
    let json = format!(
        "{{\n  \"library\": \"betaflight_filters\",\n  \"seed\": {SEED},\n  \"rounds\": {ROUNDS},\n  \"workloads\": [\n{}\n  ]\n}}\n",
        json_entries.join(",\n")
    );
    fs::write(bench_dir.join("run.json"), json).unwrap();
}
