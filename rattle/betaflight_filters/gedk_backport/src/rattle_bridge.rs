//! Optional runtime-selectable Rattle FFI bridge for `betaflight_filters`.

#[cfg(feature = "rattle")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RattleSelector {
    Rust,
    Core,
    All,
    Opt,
}

#[cfg(feature = "rattle")]
impl RattleSelector {
    pub fn from_env() -> Self {
        match std::env::var("BETAFLIGHT_FILTERS_RATTLE") {
            Ok(v) => match v.as_str() {
                "rust" | "off" | "0" => Self::Rust,
                "core" => Self::Core,
                "all" => Self::All,
                "opt" => Self::Opt,
                _ => Self::Opt,
            },
            Err(_) => Self::Opt,
        }
    }

    pub fn use_base(self) -> bool {
        matches!(self, Self::Core | Self::All)
    }

    pub fn use_opt(self) -> bool {
        matches!(self, Self::Opt)
    }
}

#[cfg(feature = "rattle")]
pub mod ffi {
    unsafe extern "C" {
        fn bf_pt1_block(
            k: f32,
            state: *mut [f32; 1],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_pt2_block(
            k: f32,
            state: *mut [f32; 2],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_pt3_block(
            k: f32,
            state: *mut [f32; 3],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_svf_lp_block(
            coeffs: *const [f32; 3],
            state: *mut [f32; 2],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_svf_notch_block(
            coeffs: *const [f32; 3],
            state: *mut [f32; 2],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_rpm_notch_3axis_block(
            coeffs: *const [f32; 4],
            ic1: *mut [f32; 3],
            ic2: *mut [f32; 3],
            in_ptr: *const [f32; 3],
            in_len: usize,
            out_ptr: *mut [f32; 3],
            out_len: usize,
        );
        fn bf_phase_comp_block(
            coeffs: *const [f32; 3],
            state: *mut [f32; 2],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_slew_block(
            slew_limit: f32,
            threshold: f32,
            state: *mut [f32; 1],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_lma_f32_w32_block(
            ring: *mut [f32; 32],
            meta: *mut [u32; 2],
            sum_out: *mut [f32; 1],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_lma_fixed_q24_w32_block(
            ring: *mut [i64; 32],
            meta: *mut [u32; 2],
            sum_out: *mut [i64; 1],
            in_ptr: *const i64,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_simple_lp_i32_block(
            beta: u32,
            fp_shift: u32,
            fp_state: *mut [i32; 1],
            in_ptr: *const i32,
            in_len: usize,
            out_ptr: *mut i32,
            out_len: usize,
        );
        fn bf_opt_rpm_notch_3axis_simd_block(
            coeffs: *const [f32; 4],
            ic1: *mut [f32; 3],
            ic2: *mut [f32; 3],
            in_ptr: *const [f32; 3],
            in_len: usize,
            out_ptr: *mut [f32; 3],
            out_len: usize,
        );
        fn bf_opt_pt3_4axis_block(
            k: f32,
            states: *mut [[f32; 4]; 3],
            in_ptr: *const [f32; 4],
            in_len: usize,
            out_ptr: *mut [f32; 4],
            out_len: usize,
        );
        fn bf_opt_lma_f32_w32_block(
            ring: *mut [f32; 32],
            meta: *mut [u32; 2],
            sum_out: *mut [f32; 1],
            in_ptr: *const f32,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
        fn bf_opt_lma_fixed_q24_w32_block(
            ring: *mut [i64; 32],
            meta: *mut [u32; 2],
            sum_out: *mut [i64; 1],
            in_ptr: *const i64,
            in_len: usize,
            out_ptr: *mut f32,
            out_len: usize,
        );
    }

    pub fn pt1_block(k: f32, state: &mut [f32; 1], input: &[f32], output: &mut [f32]) {
        unsafe {
            bf_pt1_block(
                k,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn pt2_block(k: f32, state: &mut [f32; 2], input: &[f32], output: &mut [f32]) {
        unsafe {
            bf_pt2_block(
                k,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn pt3_block(k: f32, state: &mut [f32; 3], input: &[f32], output: &mut [f32]) {
        unsafe {
            bf_pt3_block(
                k,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn svf_lp_block(
        coeffs: &[f32; 3],
        state: &mut [f32; 2],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_svf_lp_block(
                coeffs,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn svf_notch_block(
        coeffs: &[f32; 3],
        state: &mut [f32; 2],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_svf_notch_block(
                coeffs,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn rpm_notch_3axis_block(
        coeffs: &[f32; 4],
        ic1: &mut [f32; 3],
        ic2: &mut [f32; 3],
        input: &[[f32; 3]],
        output: &mut [[f32; 3]],
    ) {
        unsafe {
            bf_rpm_notch_3axis_block(
                coeffs,
                ic1,
                ic2,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn phase_comp_block(
        coeffs: &[f32; 3],
        state: &mut [f32; 2],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_phase_comp_block(
                coeffs,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn slew_block(
        slew_limit: f32,
        threshold: f32,
        state: &mut [f32; 1],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_slew_block(
                slew_limit,
                threshold,
                state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn lma_f32_w32_block(
        ring: &mut [f32; 32],
        meta: &mut [u32; 2],
        sum_out: &mut [f32; 1],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_lma_f32_w32_block(
                ring,
                meta,
                sum_out,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn lma_fixed_q24_w32_block(
        ring: &mut [i64; 32],
        meta: &mut [u32; 2],
        sum_out: &mut [i64; 1],
        input_q24: &[i64],
        output: &mut [f32],
    ) {
        unsafe {
            bf_lma_fixed_q24_w32_block(
                ring,
                meta,
                sum_out,
                input_q24.as_ptr(),
                input_q24.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn simple_lp_i32_block(
        beta: u32,
        fp_shift: u32,
        fp_state: &mut [i32; 1],
        input: &[i32],
        output: &mut [i32],
    ) {
        unsafe {
            bf_simple_lp_i32_block(
                beta,
                fp_shift,
                fp_state,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn opt_rpm_notch_3axis_simd_block(
        coeffs: &[f32; 4],
        ic1: &mut [f32; 3],
        ic2: &mut [f32; 3],
        input: &[[f32; 3]],
        output: &mut [[f32; 3]],
    ) {
        unsafe {
            bf_opt_rpm_notch_3axis_simd_block(
                coeffs,
                ic1,
                ic2,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn opt_pt3_4axis_block(
        k: f32,
        states: &mut [[f32; 4]; 3],
        input: &[[f32; 4]],
        output: &mut [[f32; 4]],
    ) {
        unsafe {
            bf_opt_pt3_4axis_block(
                k,
                states,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn opt_lma_f32_w32_block(
        ring: &mut [f32; 32],
        meta: &mut [u32; 2],
        sum_out: &mut [f32; 1],
        input: &[f32],
        output: &mut [f32],
    ) {
        unsafe {
            bf_opt_lma_f32_w32_block(
                ring,
                meta,
                sum_out,
                input.as_ptr(),
                input.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
    pub fn opt_lma_fixed_q24_w32_block(
        ring: &mut [i64; 32],
        meta: &mut [u32; 2],
        sum_out: &mut [i64; 1],
        input_q24: &[i64],
        output: &mut [f32],
    ) {
        unsafe {
            bf_opt_lma_fixed_q24_w32_block(
                ring,
                meta,
                sum_out,
                input_q24.as_ptr(),
                input_q24.len(),
                output.as_mut_ptr(),
                output.len(),
            );
        }
    }
}
