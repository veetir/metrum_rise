// SPDX-License-Identifier: GPL-3.0-or-later

//! The length of (x, y), for the module and its native twin alike.
//!
//! The one WebAssembly comes with multiplies and adds in one rounding, which it has no
//! instruction for: loading a town spent nine tenths of its time there.

// The square of `x` and what its rounding lost.
fn square(x: f64) -> (f64, f64) {
    let split = x * 134_217_729.0;
    let high = x - split + split;
    let low = x - high;
    let square = x * x;
    (square, high * high - square + 2.0 * high * low + low * low)
}

/// Less than one unit in the last place off.
#[unsafe(no_mangle)]
extern "C" fn hypot(x: f64, y: f64) -> f64 {
    let (x, y) = (x.abs(), y.abs());
    if x.is_infinite() || y.is_infinite() {
        return f64::INFINITY;
    }
    let (long, short) = if x < y { (y, x) } else { (x, y) };
    if long.is_nan() || short.is_nan() || short <= long * 1e-20 {
        return long + short;
    }
    // Squares neither overflow nor vanish.
    let scale = match long {
        1e140.. => 2f64.powi(-600),
        ..1e-120 => 2f64.powi(600),
        _ => 1.0,
    };
    let ((a, a_lost), (b, b_lost)) = (square(long * scale), square(short * scale));
    (a_lost + b_lost + b + a).sqrt() / scale
}
