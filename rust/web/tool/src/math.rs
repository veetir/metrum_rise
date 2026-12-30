// SPDX-License-Identifier: GPL-3.0-or-later

//! The C library's sines, roots and powers, answered by the `libm` crate that WebAssembly has.
//!
//! The game calls the operating system's in some 300 places, and those differ in the last bit
//! from one system to the next (`docs/simulation.md`, `SIM-03`). A program's own functions come
//! before a library's, so this tool computes as the web version does and any difference left
//! between the two is a mistake. The game itself is not touched.

macro_rules! portable {
    ($number:ty: $($name:ident($($arg:ident),+))*) => {$(
        #[unsafe(no_mangle)]
        extern "C" fn $name($($arg: $number),+) -> $number {
            libm::$name($($arg),+)
        }
    )*};
}

portable!(f32: sinf(x) cosf(x) tanf(x) asinf(x) acosf(x) atanf(x) atan2f(y, x) sinhf(x) coshf(x)
    tanhf(x) expf(x) exp2f(x) expm1f(x) logf(x) log2f(x) log10f(x) log1pf(x) powf(x, y) cbrtf(x)
    hypotf(x, y) fmodf(x, y));
portable!(f64: sin(x) cos(x) tan(x) asin(x) acos(x) atan(x) atan2(y, x) sinh(x) cosh(x) tanh(x)
    exp(x) exp2(x) expm1(x) log(x) log2(x) log10(x) log1p(x) pow(x, y) cbrt(x)
    fmod(x, y));

#[path = "../../src/hypot.rs"]
mod hypot;

// What the compiler makes of a sine and a cosine of the same angle on macOS.
#[cfg(target_os = "macos")]
mod both {
    #[repr(C)]
    struct Both<T>(T, T);

    #[unsafe(no_mangle)]
    extern "C" fn __sincosf_stret(x: f32) -> Both<f32> {
        Both(libm::sinf(x), libm::cosf(x))
    }

    #[unsafe(no_mangle)]
    extern "C" fn __sincos_stret(x: f64) -> Both<f64> {
        Both(libm::sin(x), libm::cos(x))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_length_is_right_to_the_last_place() {
        let places = |a: f64, b: f64| a.to_bits().abs_diff(b.to_bits());
        let mut seed = 1u64;
        let mut next = |size: i32| {
            seed = seed.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
            (seed >> 11) as f64 / (1u64 << 53) as f64 * 10f64.powi(size)
        };
        for size in [-300, -121, -3, 0, 3, 139, 141, 307] {
            for _ in 0..20_000 {
                for (x, y) in [(next(size), next(size)), (next(size), next(size - 7))] {
                    assert!(places(x.hypot(-y), libm::hypot(x, y)) <= 1, "{x} {y}");
                }
            }
        }
        assert_eq!(f64::NAN.hypot(f64::NEG_INFINITY), f64::INFINITY);
        assert!(f64::NAN.hypot(1.0).is_nan());
        assert_eq!(0f64.hypot(0.0), 0.0);
    }
}
