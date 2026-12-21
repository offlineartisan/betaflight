use std::fs;
use std::path::{Path, PathBuf};

use betaflight_filters_gedk::dsp::{
    BiquadFilter, BiquadFilterType, DT_SEC, LOOPTIME_US, MeanAccumulator, filter_get_notch_q,
    null_filter_apply, run_lma_batch, run_lma_fixed_batch, run_phase_comp_batch, run_pt1_batch,
    run_pt2_batch, run_pt3_batch, run_rpm_notch_batch, run_simple_lp_batch, run_slew_batch,
    run_svf_lp_batch, run_svf_notch_batch,
};

fn oracle_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("betaflight_filters dir")
        .join("oracle")
}

fn load_f32_bin(rel: &str) -> Vec<f32> {
    let path = oracle_dir().join(rel);
    let bytes = fs::read(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
    assert_eq!(bytes.len() % 4, 0, "unaligned f32 bin: {}", path.display());
    bytes
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect()
}

fn load_i32_bin(rel: &str) -> Vec<i32> {
    let path = oracle_dir().join(rel);
    let bytes = fs::read(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
    assert_eq!(bytes.len() % 4, 0, "unaligned i32 bin: {}", path.display());
    bytes
        .chunks_exact(4)
        .map(|c| i32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect()
}

fn f32_ulp_diff(a: f32, b: f32) -> u32 {
    if a.is_nan() || b.is_nan() {
        return u32::MAX;
    }
    let to_ordered = |x: f32| -> i32 {
        let bits = x.to_bits() as i32;
        if bits < 0 { i32::MIN - bits } else { bits }
    };
    let oa = to_ordered(a);
    let ob = to_ordered(b);
    oa.wrapping_sub(ob).unsigned_abs()
}

fn assert_zero_ulp_f32(name: &str, got: &[f32], expected: &[f32]) {
    assert_eq!(got.len(), expected.len(), "{name}: length mismatch");
    let mut max_abs = 0.0f32;
    let mut max_ulp = 0u32;
    let mut bit_mismatches = 0usize;
    let mut non_finite = 0usize;
    let mut first_mismatch = None;

    for (i, (&g, &e)) in got.iter().zip(expected.iter()).enumerate() {
        if !g.is_finite() || !e.is_finite() {
            non_finite += 1;
        }
        let abs = (g - e).abs();
        if abs > max_abs {
            max_abs = abs;
        }
        let ulp = f32_ulp_diff(g, e);
        if ulp > max_ulp {
            max_ulp = ulp;
        }
        if g.to_bits() != e.to_bits() {
            bit_mismatches += 1;
            if first_mismatch.is_none() {
                first_mismatch = Some((i, g, e, ulp));
            }
        }
    }

    println!(
        "[PARITY] {name:<22} elems={:<6} non_finite={non_finite} max_abs={max_abs:.3e} max_ulp={max_ulp:<4} bit_mismatch={bit_mismatches}",
        got.len()
    );
    if let Some((i, g, e, ulp)) = first_mismatch {
        println!(
            "  first diff @{i}: got={g:.9e} (0x{:08x}) exp={e:.9e} (0x{:08x}) ulp={ulp}",
            g.to_bits(),
            e.to_bits()
        );
    }

    assert_eq!(non_finite, 0, "{name}: non-finite values observed");
    assert_eq!(max_ulp, 0, "{name}: expected 0 ULP parity, got {max_ulp}");
    assert_eq!(
        bit_mismatches, 0,
        "{name}: expected 0 bit mismatches, got {bit_mismatches}"
    );
}

fn assert_exact_i32(name: &str, got: &[i32], expected: &[i32]) {
    assert_eq!(got.len(), expected.len(), "{name}: length mismatch");
    let mut mismatches = 0usize;
    let mut max_diff = 0i64;
    let mut first_mismatch = None;

    for (i, (&g, &e)) in got.iter().zip(expected.iter()).enumerate() {
        let diff = (g as i64 - e as i64).abs();
        if diff > max_diff {
            max_diff = diff;
        }
        if g != e {
            mismatches += 1;
            if first_mismatch.is_none() {
                first_mismatch = Some((i, g, e));
            }
        }
    }

    println!(
        "[PARITY] {name:<22} elems={:<6} max_diff={max_diff:<4} mismatches={mismatches}",
        got.len()
    );
    if let Some((i, g, e)) = first_mismatch {
        println!("  first diff @{i}: got={g} exp={e}");
    }
    assert_eq!(mismatches, 0, "{name}: expected exact i32 parity");
}

#[test]
fn parity_pt1() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/pt1_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_pt1_batch(&input, 150.0, DT_SEC, &mut got);
    assert_zero_ulp_f32("pt1", &got, &expected);
}

#[test]
fn parity_pt2() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/pt2_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_pt2_batch(&input, 150.0, DT_SEC, &mut got);
    assert_zero_ulp_f32("pt2", &got, &expected);
}

#[test]
fn parity_pt3() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/pt3_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_pt3_batch(&input, 150.0, DT_SEC, &mut got);
    assert_zero_ulp_f32("pt3", &got, &expected);
}

#[test]
fn parity_svf_lp() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/svf_lp_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_svf_lp_batch(&input, 150.0, DT_SEC, &mut got);
    assert_zero_ulp_f32("svf_lp", &got, &expected);
}

#[test]
fn parity_svf_notch() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/svf_notch_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_svf_notch_batch(&input, 350.0, DT_SEC, 5.0, &mut got);
    assert_zero_ulp_f32("svf_notch", &got, &expected);
}

#[test]
fn parity_rpm_notch() {
    let input = load_f32_bin("inputs/gyro3_16k.f32.bin");
    let expected = load_f32_bin("golden/rpm_notch_3x16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_rpm_notch_batch(&input, 350.0, DT_SEC, 5.0, 1.0, &mut got);
    assert_zero_ulp_f32("rpm_notch", &got, &expected);
}

#[test]
fn parity_phase_comp() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/phase_comp_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_phase_comp_batch(&input, 100.0, 30.0, LOOPTIME_US, &mut got);
    assert_zero_ulp_f32("phase_comp", &got, &expected);
}

#[test]
fn parity_slew() {
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    let expected = load_f32_bin("golden/slew_16k.f32.bin");
    let mut got = vec![0.0f32; input.len()];
    run_slew_batch(&input, 15.0, 100.0, &mut got);
    assert_zero_ulp_f32("slew", &got, &expected);
}

#[test]
fn parity_lma_burst_65k_and_zero_drift_variant() {
    let input = load_f32_bin("inputs/burst_65k.f32.bin");
    let expected = load_f32_bin("golden/lma_burst_65k.f32.bin");

    // 1. Exact upstream f32 telescoping variant (preserves 0 ULP including drift)
    let mut got_f32 = vec![0.0f32; input.len()];
    let mut ring_f32 = vec![0.0f32; 32];
    run_lma_batch(&input, &mut ring_f32, 32, &mut got_f32);
    assert_zero_ulp_f32("lma_burst_65k", &got_f32, &expected);

    // Silence begins at sample 512, ring drains completely by sample 544.
    let f32_tail_max = got_f32[544..]
        .iter()
        .fold(0.0f32, |acc, &v| acc.max(v.abs()));
    println!("[DRIFT ] lma_f32_tail_max={f32_tail_max:.6e}");
    assert!(
        (f32_tail_max - 9.06e-5).abs() < 5e-7,
        "expected upstream f32 drift ~9.060e-5, got {f32_tail_max:.6e}"
    );

    // 2. Zero-drift Q24 fixed-point telescoping variant
    let mut got_fixed = vec![0.0f32; input.len()];
    let mut ring_i64 = vec![0i64; 32];
    run_lma_fixed_batch(&input, &mut ring_i64, 32, &mut got_fixed);
    assert!(got_fixed.iter().all(|v| v.is_finite()));

    let active_max_diff = got_fixed[..544]
        .iter()
        .zip(&expected[..544])
        .fold(0.0f32, |acc, (&a, &b)| acc.max((a - b).abs()));
    let fixed_tail_max = got_fixed[544..]
        .iter()
        .fold(0.0f32, |acc, &v| acc.max(v.abs()));
    let fixed_tail_nonzero = got_fixed[544..].iter().filter(|&&v| v != 0.0).count();
    println!(
        "[DRIFT ] lma_fixed_q24 active_max_diff={active_max_diff:.6e} tail_max={fixed_tail_max:.6e} tail_nonzero={fixed_tail_nonzero}"
    );
    assert!(
        active_max_diff < 2e-4,
        "Q24 LMA deviated too far during burst: {active_max_diff:.6e}"
    );
    assert_eq!(
        fixed_tail_nonzero, 0,
        "Q24 LMA must be exact 0.0 in silence"
    );
    assert_eq!(fixed_tail_max, 0.0);
    assert!(got_fixed[544..].iter().all(|&v| v.to_bits() == 0));
}

#[test]
fn parity_simple_lp() {
    let input = load_i32_bin("inputs/simple_lp_16k.i32.bin");
    let expected = load_i32_bin("golden/simple_lp_16k.i32.bin");
    let mut got = vec![0i32; input.len()];
    run_simple_lp_batch(&input, 3, 8, &mut got);
    assert_exact_i32("simple_lp", &got, &expected);
}

#[test]
fn auxiliary_filters_sanity() {
    assert_eq!(null_filter_apply(42.5).to_bits(), 42.5f32.to_bits());
    let q = filter_get_notch_q(350.0, 280.0);
    assert!(q.is_finite() && q > 0.0);

    let mut acc = MeanAccumulator::init();
    assert_eq!(acc.calc(7), 7);
    acc.add(10);
    acc.add(20);
    acc.add(30);
    assert_eq!(acc.calc(0), 20);
    assert_eq!(acc.calc(-1), -1);

    // Confirm RBJ Biquad DF1 and DF2 agree closely across LPF, Notch, BPF
    let input = load_f32_bin("inputs/gyro_16k.f32.bin");
    for &(kind, freq, q_val) in &[
        (
            BiquadFilterType::Lpf,
            150.0,
            core::f32::consts::FRAC_1_SQRT_2,
        ),
        (BiquadFilterType::Notch, 350.0, 5.0),
        (BiquadFilterType::Bpf, 350.0, 5.0),
    ] {
        let mut f1 = BiquadFilter::init(kind, freq, LOOPTIME_US, q_val);
        let mut f2 = BiquadFilter::init(kind, freq, LOOPTIME_US, q_val);
        let mut y1 = vec![0.0f32; input.len()];
        let mut y2 = vec![0.0f32; input.len()];
        f1.apply_df1_slice(&input, &mut y1);
        f2.apply_df2_slice(&input, &mut y2);
        let max_diff = y1
            .iter()
            .zip(&y2)
            .fold(0.0f32, |acc, (&a, &b)| acc.max((a - b).abs()));
        assert!(y1.iter().all(|v| v.is_finite()));
        assert!(y2.iter().all(|v| v.is_finite()));
        assert!(
            max_diff < 1e-2,
            "biquad {kind:?} DF1 vs DF2 diff too large: {max_diff:.3e}"
        );
    }
}
