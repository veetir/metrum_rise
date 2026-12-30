// SPDX-License-Identifier: GPL-3.0-or-later

//! An index or `usize::MAX`, for none, in 64 bits on every target.
//!
//! WebAssembly's `usize` has 32 bits, so its `usize::MAX as u64` is another number than a 64-bit
//! computer's. What is mixed into a seed or written to a save goes through here.

use serde::{Deserialize, Deserializer, Serializer, de::Error};

/// `index` in 64 bits, none as `u64::MAX`.
pub const fn wide(index: usize) -> u64 {
    if index == usize::MAX { u64::MAX } else { index as u64 }
}

/// Writes [`wide`], for `#[serde(with = "wide")]`.
pub fn serialize<S: Serializer>(index: &usize, to: S) -> Result<S::Ok, S::Error> {
    to.serialize_u64(wide(*index))
}

/// Reads what [`serialize`] wrote.
pub fn deserialize<'de, D: Deserializer<'de>>(from: D) -> Result<usize, D::Error> {
    match u64::deserialize(from)? {
        u64::MAX => Ok(usize::MAX),
        index => usize::try_from(index).map_err(D::Error::custom),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(serde::Serialize, Deserialize, PartialEq, Debug)]
    struct Next(#[serde(with = "super")] usize);

    #[test]
    fn none_is_saved_as_a_64_bit_computer_writes_it() {
        for (index, text) in [(usize::MAX, "18446744073709551615"), (7, "7")] {
            assert_eq!(serde_json::to_string(&Next(index)).unwrap(), text);
            assert_eq!(serde_json::from_str::<Next>(text).unwrap(), Next(index));
        }
    }
}
