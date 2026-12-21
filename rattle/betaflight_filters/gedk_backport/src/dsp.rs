//! Pure-Rust port of Betaflight `src/main/common/filter.c` (commit `533e61e`).
//!
//! Uses `std` only (zero `gedk` dependency) so hot kernels remain cleanly
//! separable for proof/acceleration in Rattle.
//!
//! All 10 frozen oracle kernels from `oracle/manifest.json` are preserved with
//! exact IEEE-754 `f32`/`i32` arithmetic (Regime B, 0 ULP). In addition:
//! - [`LaggedMovingAverageFixed`] provides a zero-drift fixed-point Q24
//!   telescoping moving average addressing the documented `9.060e-5` DC drift
//!   residual in upstream `f32` [`LaggedMovingAverage`].
//! - [`BiquadFilter`] provides standard RBJ Direct Form 1 & 2 LPF/Notch/BPF
//!   helpers for completeness (upstream commit `533e61e` replaced biquads
//!   with TPT SVF filters).

/// Pi constant matching Betaflight `M_PIf`.
pub const M_PIF: f32 = core::f32::consts::PI;

/// `2.0f / M_PIf` matching Betaflight `INV_PIO2`.
const INV_PIO2: f32 = 2.0 / M_PIF;

/// Degrees-to-radians factor matching Betaflight `RAD`.
const RAD: f32 = M_PIF / 180.0;

/// PTn cutoff correction = `1 / sqrt(2^(1/n) - 1)`.
const CUTOFF_CORRECTION_PT2: f32 = 1.553_774;
const CUTOFF_CORRECTION_PT3: f32 = 1.961_459_2;

/// Active compute backend selector (extended when `rattle` feature is wired).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    Rust,
}

impl Backend {
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Backend::Rust => "rust",
        }
    }
}

/// Summary telemetry snapshot for the minimal GEDK UI view.
#[derive(Clone, Copy, Debug, Default)]
pub struct FilterTelemetry {
    pub pt1_last: f32,
    pub pt2_last: f32,
    pub pt3_last: f32,
    pub svf_lp_last: f32,
    pub svf_notch_last: f32,
    pub rpm_notch_last: [f32; 3],
    pub phase_comp_last: f32,
    pub slew_last: f32,
    pub lma_f32_tail_max: f32,
    pub lma_fixed_tail_max: f32,
    pub simple_lp_last: i32,
}

// ---------------------------------------------------------------------------
// Betaflight FAST_MATH approximations (exact bit parity with maths.c)
// ---------------------------------------------------------------------------

#[inline]
fn sin_poly5_r(r: f32, s: f32) -> f32 {
    // 0x1.921f1cp0f, -0x1.4a974p-1f, 0x1.3db294p-4f
    let c0 = f32::from_bits(0x3fc9_0f8e);
    let c1 = f32::from_bits(0xbf25_4ba0);
    let c2 = f32::from_bits(0x3d9e_d94a);
    r * ((c2 * s + c1) * s + c0)
}

#[inline]
fn cos_poly6_r(s: f32) -> f32 {
    // -0x1.3bd39cp0f, 0x1.03bp-2f, -0x1.4e5eecp-6f
    let d1 = f32::from_bits(0xbf9d_e9ce);
    let d2 = f32::from_bits(0x3e81_d800);
    let d3 = f32::from_bits(0xbca7_2f76);
    ((d3 * s + d2) * s + d1) * s + 1.0
}

#[inline]
fn range_reduce(x: f32) -> (f32, i32) {
    let t = x * INV_PIO2;
    let qf = t.round();
    let q = qf as i32;
    let r = t - qf;
    (r, q)
}

/// Exact port of Betaflight `sin_approx`.
#[inline]
pub fn sin_approx(x: f32) -> f32 {
    let (r, mut q) = range_reduce(x);
    let s = r * r;
    q &= 3;
    if (q & 1) != 0 {
        let v = cos_poly6_r(s);
        if (q & 2) != 0 { -v } else { v }
    } else {
        let v = sin_poly5_r(r, s);
        if (q & 2) != 0 { -v } else { v }
    }
}

/// Exact port of Betaflight `sincosf_approx`.
#[inline]
pub fn sincosf_approx(x: f32) -> (f32, f32) {
    let (r, mut q) = range_reduce(x);
    let s = r * r;
    q &= 3;
    let sb = sin_poly5_r(r, s);
    let cb = cos_poly6_r(s);
    let mut sv = if (q & 1) != 0 { cb } else { sb };
    let mut cv = if (q & 1) != 0 { -sb } else { cb };
    if (q & 2) != 0 {
        sv = -sv;
        cv = -cv;
    }
    (sv, cv)
}

// ---------------------------------------------------------------------------
// Null filter
// ---------------------------------------------------------------------------

/// Exact port of Betaflight `nullFilterApply`.
#[inline]
pub fn null_filter_apply(input: f32) -> f32 {
    input
}

// ---------------------------------------------------------------------------
// PT1 / PT2 / PT3 lowpass filters
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct Pt1Filter {
    pub state: f32,
    pub k: f32,
}

#[inline]
pub fn pt1_filter_gain(f_cut: f32, dt: f32) -> f32 {
    let omega = 2.0 * M_PIF * f_cut * dt;
    omega / (omega + 1.0)
}

#[inline]
pub fn pt1_filter_gain_from_delay(delay: f32, dt: f32) -> f32 {
    if delay <= 0.0 {
        return 1.0;
    }
    dt / (dt + delay)
}

impl Pt1Filter {
    #[inline]
    pub fn init(k: f32) -> Self {
        Self { state: 0.0, k }
    }

    #[inline]
    pub fn update_cutoff(&mut self, k: f32) {
        self.k = k;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        self.state = self.state + self.k * (input - self.state);
        self.state
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let mut st = [self.state];
                crate::rattle_bridge::ffi::pt1_block(self.k, &mut st, input, output);
                self.state = st[0];
                return;
            }
        }
        let k = self.k;
        let mut s = self.state;
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            s = s + k * (x - s);
            *y = s;
        }
        self.state = s;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Pt2Filter {
    pub state: f32,
    pub state1: f32,
    pub k: f32,
}

#[inline]
pub fn pt2_filter_gain(f_cut: f32, dt: f32) -> f32 {
    pt1_filter_gain(f_cut * CUTOFF_CORRECTION_PT2, dt)
}

#[inline]
pub fn pt2_filter_gain_from_delay(delay: f32, dt: f32) -> f32 {
    if delay <= 0.0 {
        return 1.0;
    }
    dt / (dt + delay * CUTOFF_CORRECTION_PT2)
}

impl Pt2Filter {
    #[inline]
    pub fn init(k: f32) -> Self {
        Self {
            state: 0.0,
            state1: 0.0,
            k,
        }
    }

    #[inline]
    pub fn update_cutoff(&mut self, k: f32) {
        self.k = k;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        self.state1 = self.state1 + self.k * (input - self.state1);
        self.state = self.state + self.k * (self.state1 - self.state);
        self.state
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let mut st = [self.state1, self.state];
                crate::rattle_bridge::ffi::pt2_block(self.k, &mut st, input, output);
                self.state1 = st[0];
                self.state = st[1];
                return;
            }
        }
        let k = self.k;
        let (mut s1, mut s) = (self.state1, self.state);
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            s1 = s1 + k * (x - s1);
            s = s + k * (s1 - s);
            *y = s;
        }
        self.state1 = s1;
        self.state = s;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Pt3Filter {
    pub state: f32,
    pub state1: f32,
    pub state2: f32,
    pub k: f32,
}

#[inline]
pub fn pt3_filter_gain(f_cut: f32, dt: f32) -> f32 {
    pt1_filter_gain(f_cut * CUTOFF_CORRECTION_PT3, dt)
}

#[inline]
pub fn pt3_filter_gain_from_delay(delay: f32, dt: f32) -> f32 {
    if delay <= 0.0 {
        return 1.0;
    }
    dt / (dt + delay * CUTOFF_CORRECTION_PT3)
}

impl Pt3Filter {
    #[inline]
    pub fn init(k: f32) -> Self {
        Self {
            state: 0.0,
            state1: 0.0,
            state2: 0.0,
            k,
        }
    }

    #[inline]
    pub fn update_cutoff(&mut self, k: f32) {
        self.k = k;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        self.state1 = self.state1 + self.k * (input - self.state1);
        self.state2 = self.state2 + self.k * (self.state1 - self.state2);
        self.state = self.state + self.k * (self.state2 - self.state);
        self.state
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let mut st = [self.state1, self.state2, self.state];
                crate::rattle_bridge::ffi::pt3_block(self.k, &mut st, input, output);
                self.state1 = st[0];
                self.state2 = st[1];
                self.state = st[2];
                return;
            }
        }
        let k = self.k;
        let (mut s1, mut s2, mut s) = (self.state1, self.state2, self.state);
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            s1 = s1 + k * (x - s1);
            s2 = s2 + k * (s1 - s2);
            s = s + k * (s2 - s);
            *y = s;
        }
        self.state1 = s1;
        self.state2 = s2;
        self.state = s;
    }
}

// ---------------------------------------------------------------------------
// TPT State Variable Filters (SVF Lowpass, SVF Notch, 3-axis RPM Notch)
// ---------------------------------------------------------------------------

/// Exact port of Betaflight `filterGetNotchQ`.
#[inline]
pub fn filter_get_notch_q(center_freq: f32, cutoff_freq: f32) -> f32 {
    center_freq * cutoff_freq / (center_freq * center_freq - cutoff_freq * cutoff_freq)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SvfLowpassFilter {
    pub f: f32,
    pub a1: f32,
    pub a2: f32,
    pub ic1: f32,
    pub ic2: f32,
}

impl SvfLowpassFilter {
    #[inline]
    pub fn init(filter_freq: f32, dt: f32) -> Self {
        let mut s = Self::default();
        s.update(filter_freq, dt);
        s.ic2 = 0.0;
        s.ic1 = 0.0;
        s
    }

    #[inline]
    pub fn update(&mut self, filter_freq: f32, dt: f32) {
        let inv_butterworth_q: f32 = 1.414_213_5; // 1.41421356237f
        let (sn, cs) = sincosf_approx(M_PIF * filter_freq * dt);
        let f = sn / cs;
        let inv_denom = 1.0 / (1.0 + f * (f + inv_butterworth_q));
        self.a1 = inv_denom;
        self.a2 = f * inv_denom;
        self.f = f;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        let a1 = self.a1;
        let a2 = self.a2;
        let f = self.f;
        let ic1 = self.ic1;
        let ic2 = self.ic2;

        let v3 = input - ic2;
        let v1 = a1 * ic1 + a2 * v3;
        let v2 = ic2 + f * v1;

        self.ic1 = 2.0 * v1 - ic1;
        self.ic2 = 2.0 * v2 - ic2;

        v2
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let coeffs = [self.f, self.a1, self.a2];
                let mut st = [self.ic1, self.ic2];
                crate::rattle_bridge::ffi::svf_lp_block(&coeffs, &mut st, input, output);
                self.ic1 = st[0];
                self.ic2 = st[1];
                return;
            }
        }
        let (f, a1, a2) = (self.f, self.a1, self.a2);
        let (mut ic1, mut ic2) = (self.ic1, self.ic2);
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            let v3 = x - ic2;
            let v1 = a1 * ic1 + a2 * v3;
            let v2 = ic2 + f * v1;
            ic1 = 2.0 * v1 - ic1;
            ic2 = 2.0 * v2 - ic2;
            *y = v2;
        }
        self.ic1 = ic1;
        self.ic2 = ic2;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SvfNotchFilter {
    pub a1: f32,
    pub a2q: f32,
    pub fq: f32,
    pub ic1q: f32,
    pub ic2: f32,
}

impl SvfNotchFilter {
    #[inline]
    pub fn init(filter_freq: f32, dt: f32, q: f32) -> Self {
        let mut s = Self::default();
        s.update(filter_freq, dt, q);
        s.ic1q = 0.0;
        s.ic2 = 0.0;
        s
    }

    #[inline]
    pub fn update(&mut self, filter_freq: f32, dt: f32, q_param: f32) {
        let (sn, cs) = sincosf_approx(M_PIF * filter_freq * dt);
        let f = sn / cs;
        let q = 1.0 / q_param;
        let inv_denom = 1.0 / (1.0 + f * (f + q));

        self.a1 = inv_denom;
        self.a2q = (f * inv_denom) * q;
        self.fq = f * q_param;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        let a1 = self.a1;
        let a2q = self.a2q;
        let fq = self.fq;

        let v3 = input - self.ic2;
        let v1q = a1 * self.ic1q + a2q * v3;
        let v2 = self.ic2 + fq * v1q;
        self.ic1q = 2.0 * v1q - self.ic1q;
        self.ic2 = 2.0 * v2 - self.ic2;

        input - v1q
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let coeffs = [self.a1, self.a2q, self.fq];
                let mut st = [self.ic1q, self.ic2];
                crate::rattle_bridge::ffi::svf_notch_block(&coeffs, &mut st, input, output);
                self.ic1q = st[0];
                self.ic2 = st[1];
                return;
            }
        }
        let (a1, a2q, fq) = (self.a1, self.a2q, self.fq);
        let (mut ic1q, mut ic2) = (self.ic1q, self.ic2);
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            let v3 = x - ic2;
            let v1q = a1 * ic1q + a2q * v3;
            let v2 = ic2 + fq * v1q;
            ic1q = 2.0 * v1q - ic1q;
            ic2 = 2.0 * v2 - ic2;
            *y = x - v1q;
        }
        self.ic1q = ic1q;
        self.ic2 = ic2;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RpmNotch {
    pub f: f32,
    pub a1: f32,
    pub a2: f32,
    pub wq: f32,
    pub ic1: [f32; 3],
    pub ic2: [f32; 3],
}

impl RpmNotch {
    #[inline]
    pub fn init(filter_freq: f32, dt: f32, q: f32, weight: f32) -> Self {
        let mut s = Self::default();
        s.update(filter_freq, dt, q, weight);
        s.ic1 = [0.0; 3];
        s.ic2 = [0.0; 3];
        s
    }

    #[inline]
    pub fn update(&mut self, filter_freq: f32, dt: f32, q_param: f32, weight: f32) {
        let (sn, cs) = sincosf_approx(M_PIF * filter_freq * dt);
        let f = sn / cs;
        let q = 1.0 / q_param;
        let a1 = 1.0 / (1.0 + f * (f + q));

        self.f = f;
        self.a1 = a1;
        self.a2 = f * a1;
        self.wq = q * weight;
    }

    #[inline]
    pub fn apply(&mut self, input: &mut [f32; 3]) {
        let a1 = self.a1;
        let a2 = self.a2;
        let f = self.f;
        let wq = self.wq;

        for i in 0..3 {
            let v3 = input[i] - self.ic2[i];
            let v1 = a1 * self.ic1[i] + a2 * v3;
            let v2 = self.ic2[i] + f * v1;
            self.ic1[i] = 2.0 * v1 - self.ic1[i];
            self.ic2[i] = 2.0 * v2 - self.ic2[i];
            input[i] -= wq * v1;
        }
    }

    /// Processes interleaved 3-axis samples (`len % 3 == 0`) with optional Rattle SIMD dispatch
    /// and Bucket A pure-Rust SSE2 `f32x4` backport (`0 ULP` exact).
    pub fn apply_interleaved(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        assert_eq!(input.len() % 3, 0);
        let n = input.len() / 3;
        let in3: &[[f32; 3]] =
            unsafe { core::slice::from_raw_parts(input.as_ptr() as *const [f32; 3], n) };
        let out3: &mut [[f32; 3]] =
            unsafe { core::slice::from_raw_parts_mut(output.as_mut_ptr() as *mut [f32; 3], n) };
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            let coeffs = [self.f, self.a1, self.a2, self.wq];
            if sel.use_opt() {
                crate::rattle_bridge::ffi::opt_rpm_notch_3axis_simd_block(
                    &coeffs,
                    &mut self.ic1,
                    &mut self.ic2,
                    in3,
                    out3,
                );
                return;
            } else if sel.use_base() {
                crate::rattle_bridge::ffi::rpm_notch_3axis_block(
                    &coeffs,
                    &mut self.ic1,
                    &mut self.ic2,
                    in3,
                    out3,
                );
                return;
            }
        }
        #[cfg(target_arch = "x86_64")]
        if std::arch::is_x86_feature_detected!("sse2") {
            unsafe {
                self.apply_interleaved_sse2(in3, out3);
            }
            return;
        }
        for (src, dst) in in3.iter().zip(out3.iter_mut()) {
            let mut frame = *src;
            self.apply(&mut frame);
            *dst = frame;
        }
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "sse2")]
    unsafe fn apply_interleaved_sse2(&mut self, input: &[[f32; 3]], output: &mut [[f32; 3]]) {
        use std::arch::x86_64::*;
        let vf = _mm_set1_ps(self.f);
        let va1 = _mm_set1_ps(self.a1);
        let va2 = _mm_set1_ps(self.a2);
        let vwq = _mm_set1_ps(self.wq);
        let vtwo = _mm_set1_ps(2.0_f32);
        let mut vc1 = _mm_set_ps(0.0, self.ic1[2], self.ic1[1], self.ic1[0]);
        let mut vc2 = _mm_set_ps(0.0, self.ic2[2], self.ic2[1], self.ic2[0]);
        let mut tmp = [0.0f32; 4];
        for (src, dst) in input.iter().zip(output.iter_mut()) {
            let vx = _mm_set_ps(0.0, src[2], src[1], src[0]);
            let vv3 = _mm_sub_ps(vx, vc2);
            let vv1 = _mm_add_ps(_mm_mul_ps(va1, vc1), _mm_mul_ps(va2, vv3));
            let vv2 = _mm_add_ps(vc2, _mm_mul_ps(vf, vv1));
            vc1 = _mm_sub_ps(_mm_mul_ps(vtwo, vv1), vc1);
            vc2 = _mm_sub_ps(_mm_mul_ps(vtwo, vv2), vc2);
            let vy = _mm_sub_ps(vx, _mm_mul_ps(vwq, vv1));
            unsafe { _mm_storeu_ps(tmp.as_mut_ptr(), vy) };
            *dst = [tmp[0], tmp[1], tmp[2]];
        }
        unsafe { _mm_storeu_ps(tmp.as_mut_ptr(), vc1) };
        self.ic1 = [tmp[0], tmp[1], tmp[2]];
        unsafe { _mm_storeu_ps(tmp.as_mut_ptr(), vc2) };
        self.ic2 = [tmp[0], tmp[1], tmp[2]];
    }
}

// ---------------------------------------------------------------------------
// Phase Compensator (Lead-Lag Compensator)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct PhaseComp {
    pub b0: f32,
    pub b1: f32,
    pub a1: f32,
    pub x1: f32,
    pub y1: f32,
}

impl PhaseComp {
    #[inline]
    pub fn init(center_freq_hz: f32, center_phase_deg: f32, looptime_us: u32) -> Self {
        let mut s = Self::default();
        s.update(center_freq_hz, center_phase_deg, looptime_us);
        s.x1 = 0.0;
        s.y1 = 0.0;
        s
    }

    #[inline]
    pub fn update(&mut self, center_freq_hz: f32, center_phase_deg: f32, looptime_us: u32) {
        let omega = 2.0 * M_PIF * center_freq_hz * (looptime_us as f32) * 1e-6;
        let sn = sin_approx(center_phase_deg * RAD);
        let gain = (1.0 + sn) / (1.0 - sn);
        let alpha = (12.0 - omega * omega) / (6.0 * omega * gain.sqrt());

        self.b0 = 1.0 + alpha * gain;
        self.b1 = 2.0 - self.b0;
        self.a1 = 1.0 - alpha;

        let a0 = 1.0 / (1.0 + alpha);

        self.b0 *= a0;
        self.b1 *= a0;
        self.a1 *= a0;
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        let result = self.b0 * input + self.b1 * self.x1 - self.a1 * self.y1;
        self.x1 = input;
        self.y1 = result;
        result
    }

    #[inline]
    pub fn reset(&mut self) {
        self.x1 = 0.0;
        self.y1 = 0.0;
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let coeffs = [self.b0, self.b1, self.a1];
                let mut st = [self.x1, self.y1];
                crate::rattle_bridge::ffi::phase_comp_block(&coeffs, &mut st, input, output);
                self.x1 = st[0];
                self.y1 = st[1];
                return;
            }
        }
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.apply(x);
        }
    }
}

// ---------------------------------------------------------------------------
// Slew filter with limit
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct SlewFilter {
    pub state: f32,
    pub slew_limit: f32,
    pub threshold: f32,
}

impl SlewFilter {
    #[inline]
    pub fn init(slew_limit: f32, threshold: f32) -> Self {
        Self {
            state: 0.0,
            slew_limit,
            threshold,
        }
    }

    #[inline]
    pub fn apply(&mut self, input: f32) -> f32 {
        if self.state >= self.threshold {
            if input >= self.state - self.slew_limit {
                self.state = input;
            }
        } else if self.state <= -self.threshold {
            if input <= self.state + self.slew_limit {
                self.state = input;
            }
        } else {
            self.state = input;
        }
        self.state
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let mut st = [self.state];
                crate::rattle_bridge::ffi::slew_block(
                    self.slew_limit,
                    self.threshold,
                    &mut st,
                    input,
                    output,
                );
                self.state = st[0];
                return;
            }
        }
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.apply(x);
        }
    }
}

// ---------------------------------------------------------------------------
// Lagged Moving Average (upstream f32 + zero-drift Q24 fixed-point variant)
// ---------------------------------------------------------------------------

/// Exact port of Betaflight `laggedMovingAverage_t` (`f32` telescoping sum).
///
/// Reproduces the upstream `9.060e-5` DC residual during exact zero silence
/// after a `500 deg/s` burst (`lma_burst_65k`).
#[derive(Debug)]
pub struct LaggedMovingAverage<'a> {
    pub moving_window_index: u16,
    pub window_size: u16,
    pub moving_sum: f32,
    pub buf: &'a mut [f32],
    pub primed: bool,
}

impl<'a> LaggedMovingAverage<'a> {
    pub fn init(window_size: u16, buf: &'a mut [f32]) -> Self {
        assert!(window_size > 0);
        assert!(buf.len() >= window_size as usize);
        buf[..window_size as usize].fill(0.0);
        Self {
            moving_window_index: 0,
            window_size,
            moving_sum: 0.0,
            buf,
            primed: false,
        }
    }

    #[inline]
    pub fn update(&mut self, input: f32) -> f32 {
        let idx = self.moving_window_index as usize;
        self.moving_sum -= self.buf[idx];
        self.buf[idx] = input;
        self.moving_sum += input;

        self.moving_window_index += 1;
        if self.moving_window_index == self.window_size {
            self.moving_window_index = 0;
            self.primed = true;
        }

        let denom = if self.primed {
            self.window_size
        } else {
            self.moving_window_index
        };
        self.moving_sum / (denom as f32)
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        if self.window_size == 32 && self.buf.len() >= 32 {
            let mut ring = [0.0f32; 32];
            ring.copy_from_slice(&self.buf[..32]);
            #[allow(unused_mut)]
            let mut meta = [self.moving_window_index as u32, u32::from(self.primed)];
            #[allow(unused_mut)]
            let mut sum = [self.moving_sum];
            #[cfg(feature = "rattle")]
            {
                let sel = crate::rattle_bridge::RattleSelector::from_env();
                if sel.use_opt() {
                    crate::rattle_bridge::ffi::opt_lma_f32_w32_block(
                        &mut ring, &mut meta, &mut sum, input, output,
                    );
                    self.buf[..32].copy_from_slice(&ring);
                    self.moving_window_index = meta[0] as u16;
                    self.primed = meta[1] != 0;
                    self.moving_sum = sum[0];
                    return;
                } else if sel.use_base() {
                    crate::rattle_bridge::ffi::lma_f32_w32_block(
                        &mut ring, &mut meta, &mut sum, input, output,
                    );
                    self.buf[..32].copy_from_slice(&ring);
                    self.moving_window_index = meta[0] as u16;
                    self.primed = meta[1] != 0;
                    self.moving_sum = sum[0];
                    return;
                }
            }
            // Bucket A pure-Rust backport: split warmup + power-of-2 bitmask & reciprocal * 0.03125
            let mut idx = (meta[0] as usize) & 31;
            let mut primed = meta[1] != 0;
            let mut s = sum[0];
            let mut i = 0;
            let n = input.len();
            while i < n && !primed {
                let x = input[i];
                s = (s - ring[idx]) + x;
                ring[idx] = x;
                let next_idx = idx + 1;
                let denom = if next_idx == 32 {
                    idx = 0;
                    primed = true;
                    32u32
                } else {
                    idx = next_idx;
                    next_idx as u32
                };
                output[i] = s / (denom as f32);
                i += 1;
            }
            while i < n {
                let x = input[i];
                s = (s - ring[idx]) + x;
                ring[idx] = x;
                idx = (idx + 1) & 31;
                output[i] = s * 0.03125_f32;
                i += 1;
            }
            self.buf[..32].copy_from_slice(&ring);
            self.moving_window_index = idx as u16;
            self.primed = primed;
            self.moving_sum = s;
            return;
        }
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.update(x);
        }
    }
}

/// Fixed-point fractional bits for [`LaggedMovingAverageFixed`].
///
/// Q24 (`16_777_216`) preserves full `f32` precision for `|x| >= 0.5` and
/// supports window sizes up to `65535` without `i64` overflow for
/// `|x| <= 8.38e6` (more than 2000x typical gyro full scale).
pub const LMA_FIXED_SHIFT: u32 = 24;

/// Scale factor matching [`LMA_FIXED_SHIFT`].
pub const LMA_FIXED_SCALE: f32 = (1u64 << LMA_FIXED_SHIFT) as f32;

/// Zero-drift fixed-point telescoping lagged moving average.
///
/// Stores quantized `i64` Q24 samples in the ring buffer and maintains an exact
/// integer `i64` telescoping sum. Because integer addition/subtraction is
/// strictly associative and exact (no rounding loss on cancellation), once the
/// ring buffer drains during silence the sum returns to **exact `0i64`** and
/// output returns to **exact `0.0f32`**, eliminating the upstream `9.060e-5`
/// floating-point DC drift bug permanently.
#[derive(Debug)]
pub struct LaggedMovingAverageFixed<'a> {
    pub moving_window_index: u16,
    pub window_size: u16,
    pub moving_sum: i64,
    pub buf: &'a mut [i64],
    pub primed: bool,
}

impl<'a> LaggedMovingAverageFixed<'a> {
    pub fn init(window_size: u16, buf: &'a mut [i64]) -> Self {
        assert!(window_size > 0);
        assert!(buf.len() >= window_size as usize);
        buf[..window_size as usize].fill(0);
        Self {
            moving_window_index: 0,
            window_size,
            moving_sum: 0,
            buf,
            primed: false,
        }
    }

    #[inline]
    pub fn update(&mut self, input: f32) -> f32 {
        let idx = self.moving_window_index as usize;
        let q = (input * LMA_FIXED_SCALE).round() as i64;
        self.moving_sum = self.moving_sum.wrapping_sub(self.buf[idx]);
        self.buf[idx] = q;
        self.moving_sum = self.moving_sum.wrapping_add(q);

        self.moving_window_index += 1;
        if self.moving_window_index == self.window_size {
            self.moving_window_index = 0;
            self.primed = true;
        }

        let denom = if self.primed {
            self.window_size
        } else {
            self.moving_window_index
        };
        if self.moving_sum == 0 {
            return 0.0;
        }
        (self.moving_sum as f32) / ((denom as f32) * LMA_FIXED_SCALE)
    }

    pub fn apply_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        if self.window_size == 32 && self.buf.len() >= 32 {
            let mut ring = [0i64; 32];
            ring.copy_from_slice(&self.buf[..32]);
            #[allow(unused_mut)]
            let mut meta = [self.moving_window_index as u32, u32::from(self.primed)];
            #[allow(unused_mut)]
            let mut sum = [self.moving_sum];
            #[cfg(feature = "rattle")]
            {
                let sel = crate::rattle_bridge::RattleSelector::from_env();
                if sel.use_opt() || sel.use_base() {
                    let q_in: Vec<i64> = input
                        .iter()
                        .map(|&x| (x * LMA_FIXED_SCALE).round() as i64)
                        .collect();
                    if sel.use_opt() {
                        crate::rattle_bridge::ffi::opt_lma_fixed_q24_w32_block(
                            &mut ring, &mut meta, &mut sum, &q_in, output,
                        );
                    } else {
                        crate::rattle_bridge::ffi::lma_fixed_q24_w32_block(
                            &mut ring, &mut meta, &mut sum, &q_in, output,
                        );
                    }
                    self.buf[..32].copy_from_slice(&ring);
                    self.moving_window_index = meta[0] as u16;
                    self.primed = meta[1] != 0;
                    self.moving_sum = sum[0];
                    return;
                }
            }
            // Bucket A pure-Rust backport: split warmup + power-of-2 bitmask & exact 2^-29 multiply
            let inv_32_q24 = f32::from_bits(0x3100_0000);
            let mut idx = (meta[0] as usize) & 31;
            let mut primed = meta[1] != 0;
            let mut s = sum[0];
            let mut i = 0;
            let n = input.len();
            while i < n && !primed {
                let q = (input[i] * LMA_FIXED_SCALE).round() as i64;
                s = s.wrapping_sub(ring[idx]).wrapping_add(q);
                ring[idx] = q;
                let next_idx = idx + 1;
                let denom = if next_idx == 32 {
                    idx = 0;
                    primed = true;
                    32u32
                } else {
                    idx = next_idx;
                    next_idx as u32
                };
                output[i] = if s == 0 {
                    0.0
                } else {
                    (s as f32) / ((denom as f32) * LMA_FIXED_SCALE)
                };
                i += 1;
            }
            while i < n {
                let q = (input[i] * LMA_FIXED_SCALE).round() as i64;
                s = s.wrapping_sub(ring[idx]).wrapping_add(q);
                ring[idx] = q;
                idx = (idx + 1) & 31;
                output[i] = (s as f32) * inv_32_q24;
                i += 1;
            }
            self.buf[..32].copy_from_slice(&ring);
            self.moving_window_index = idx as u16;
            self.primed = primed;
            self.moving_sum = s;
            return;
        }
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.update(x);
        }
    }
}

// ---------------------------------------------------------------------------
// Simple fixed-point lowpass filter
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct SimpleLowpassFilter {
    pub fp: i32,
    pub beta: i32,
    pub fp_shift: i32,
}

impl SimpleLowpassFilter {
    #[inline]
    pub fn init(beta: i32, fp_shift: i32) -> Self {
        Self {
            fp: 0,
            beta,
            fp_shift,
        }
    }

    #[inline]
    pub fn update(&mut self, new_val: i32) -> i32 {
        self.fp = (self.fp << self.beta) - self.fp;
        self.fp += new_val << self.fp_shift;
        self.fp >>= self.beta;
        self.fp >> self.fp_shift
    }

    pub fn apply_slice(&mut self, input: &[i32], output: &mut [i32]) {
        assert_eq!(input.len(), output.len());
        #[cfg(feature = "rattle")]
        {
            let sel = crate::rattle_bridge::RattleSelector::from_env();
            if sel.use_base() || sel.use_opt() {
                let mut st = [self.fp];
                crate::rattle_bridge::ffi::simple_lp_i32_block(
                    self.beta as u32,
                    self.fp_shift as u32,
                    &mut st,
                    input,
                    output,
                );
                self.fp = st[0];
                return;
            }
        }
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.update(x);
        }
    }
}

// ---------------------------------------------------------------------------
// Mean accumulator
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct MeanAccumulator {
    pub accumulator: i32,
    pub count: i32,
}

impl MeanAccumulator {
    #[inline]
    pub fn init() -> Self {
        Self {
            accumulator: 0,
            count: 0,
        }
    }

    #[inline]
    pub fn add(&mut self, new_val: i8) {
        self.accumulator += new_val as i32;
        self.count += 1;
    }

    #[inline]
    pub fn calc(&mut self, default_value: i8) -> i8 {
        if self.count != 0 {
            let ret_val = (self.accumulator / self.count) as i8;
            *self = Self::init();
            return ret_val;
        }
        default_value
    }
}

// ---------------------------------------------------------------------------
// Classic RBJ Biquad helpers (DF1 & DF2: LPF / Notch / BPF)
//
// Note: Upstream Betaflight commit `533e61e` replaced `biquadFilter` with the
// TPT SVF filters above (`SvfLowpassFilter`, `SvfNotchFilter`, `RpmNotch`).
// These helpers are provided for classic Betaflight API coverage and are not
// part of the frozen `oracle/manifest.json` fixture set.
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BiquadFilterType {
    Lpf,
    Notch,
    Bpf,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BiquadFilter {
    pub b0: f32,
    pub b1: f32,
    pub b2: f32,
    pub a1: f32,
    pub a2: f32,
    pub x1: f32,
    pub x2: f32,
    pub y1: f32,
    pub y2: f32,
}

impl BiquadFilter {
    /// Initializes an RBJ biquad filter (LPF, Notch, or BPF).
    pub fn init(
        filter_type: BiquadFilterType,
        filter_freq: f32,
        refresh_rate_us: u32,
        q: f32,
    ) -> Self {
        let mut s = Self::default();
        s.update(filter_type, filter_freq, refresh_rate_us, q);
        s
    }

    /// Recomputes normalized RBJ coefficients while preserving delay state.
    pub fn update(
        &mut self,
        filter_type: BiquadFilterType,
        filter_freq: f32,
        refresh_rate_us: u32,
        q: f32,
    ) {
        let omega = 2.0 * M_PIF * filter_freq * (refresh_rate_us as f32) * 1e-6;
        let (sn, cs) = sincosf_approx(omega);
        let alpha = sn / (2.0 * q);

        let (b0, b1, b2) = match filter_type {
            BiquadFilterType::Lpf => {
                let b1 = 1.0 - cs;
                (b1 * 0.5, b1, b1 * 0.5)
            }
            BiquadFilterType::Notch => (1.0, -2.0 * cs, 1.0),
            BiquadFilterType::Bpf => (sn * 0.5, 0.0, -sn * 0.5),
        };
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cs;
        let a2 = 1.0 - alpha;

        self.b0 = b0 / a0;
        self.b1 = b1 / a0;
        self.b2 = b2 / a0;
        self.a1 = a1 / a0;
        self.a2 = a2 / a0;
    }

    /// Direct Form 1 update.
    #[inline]
    pub fn apply_df1(&mut self, input: f32) -> f32 {
        let result = self.b0 * input + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = input;
        self.y2 = self.y1;
        self.y1 = result;
        result
    }

    /// Transposed Direct Form 2 update.
    #[inline]
    pub fn apply_df2(&mut self, input: f32) -> f32 {
        let result = self.b0 * input + self.x1;
        self.x1 = self.b1 * input - self.a1 * result + self.x2;
        self.x2 = self.b2 * input - self.a2 * result;
        result
    }

    pub fn apply_df1_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.apply_df1(x);
        }
    }

    pub fn apply_df2_slice(&mut self, input: &[f32], output: &mut [f32]) {
        assert_eq!(input.len(), output.len());
        for (&x, y) in input.iter().zip(output.iter_mut()) {
            *y = self.apply_df2(x);
        }
    }
}

// ---------------------------------------------------------------------------
// End-to-end batch helpers (matching oracle/manifest.json parameters)
// ---------------------------------------------------------------------------

pub const SAMPLE_RATE_HZ: f32 = 8000.0;
pub const DT_SEC: f32 = 1.0 / SAMPLE_RATE_HZ;
pub const LOOPTIME_US: u32 = 125;

pub fn run_pt1_batch(input: &[f32], fc_hz: f32, dt: f32, output: &mut [f32]) {
    let mut f = Pt1Filter::init(pt1_filter_gain(fc_hz, dt));
    f.apply_slice(input, output);
}

pub fn run_pt2_batch(input: &[f32], fc_hz: f32, dt: f32, output: &mut [f32]) {
    let mut f = Pt2Filter::init(pt2_filter_gain(fc_hz, dt));
    f.apply_slice(input, output);
}

pub fn run_pt3_batch(input: &[f32], fc_hz: f32, dt: f32, output: &mut [f32]) {
    let mut f = Pt3Filter::init(pt3_filter_gain(fc_hz, dt));
    f.apply_slice(input, output);
}

pub fn run_svf_lp_batch(input: &[f32], fc_hz: f32, dt: f32, output: &mut [f32]) {
    let mut f = SvfLowpassFilter::init(fc_hz, dt);
    f.apply_slice(input, output);
}

pub fn run_svf_notch_batch(input: &[f32], f0_hz: f32, dt: f32, q: f32, output: &mut [f32]) {
    let mut f = SvfNotchFilter::init(f0_hz, dt, q);
    f.apply_slice(input, output);
}

pub fn run_rpm_notch_batch(
    input: &[f32],
    f0_hz: f32,
    dt: f32,
    q: f32,
    weight: f32,
    output: &mut [f32],
) {
    let mut f = RpmNotch::init(f0_hz, dt, q, weight);
    f.apply_interleaved(input, output);
}

pub fn run_phase_comp_batch(
    input: &[f32],
    fc_hz: f32,
    phase_deg: f32,
    looptime_us: u32,
    output: &mut [f32],
) {
    let mut f = PhaseComp::init(fc_hz, phase_deg, looptime_us);
    f.apply_slice(input, output);
}

pub fn run_slew_batch(input: &[f32], limit: f32, threshold: f32, output: &mut [f32]) {
    let mut f = SlewFilter::init(limit, threshold);
    f.apply_slice(input, output);
}

pub fn run_lma_batch(input: &[f32], ring_buf: &mut [f32], window: u16, output: &mut [f32]) {
    let mut f = LaggedMovingAverage::init(window, ring_buf);
    f.apply_slice(input, output);
}

pub fn run_lma_fixed_batch(input: &[f32], ring_buf: &mut [i64], window: u16, output: &mut [f32]) {
    let mut f = LaggedMovingAverageFixed::init(window, ring_buf);
    f.apply_slice(input, output);
}

pub fn run_simple_lp_batch(input: &[i32], beta: i32, fp_shift: i32, output: &mut [i32]) {
    let mut f = SimpleLowpassFilter::init(beta, fp_shift);
    f.apply_slice(input, output);
}
