// SPDX-License-Identifier: GPL-3.0-or-later

//! The wall clock behind every timing in the logs and reports. No result of the simulation
//! depends on it. WebAssembly has no clock of its own and `std`'s panics there, so in the web
//! version it stands still: whoever runs the simulation times it from outside.

#[cfg(not(target_arch = "wasm32"))]
pub use std::time::Instant;

#[cfg(target_arch = "wasm32")]
pub use still::Instant;

#[cfg(target_arch = "wasm32")]
mod still {
    use std::time::Duration;

    /// `std::time::Instant` with every moment the same.
    #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
    pub struct Instant;

    impl Instant {
        /// The one moment.
        pub fn now() -> Self {
            Self
        }

        /// Nothing.
        pub fn elapsed(&self) -> Duration {
            Duration::ZERO
        }

        /// Nothing.
        pub fn duration_since(&self, _: Self) -> Duration {
            Duration::ZERO
        }

        /// Nothing.
        pub fn saturating_duration_since(&self, _: Self) -> Duration {
            Duration::ZERO
        }
    }

    impl std::ops::Sub for Instant {
        type Output = Duration;

        fn sub(self, _: Self) -> Duration {
            Duration::ZERO
        }
    }

    impl std::ops::Add<Duration> for Instant {
        type Output = Self;

        fn add(self, _: Duration) -> Self {
            self
        }
    }

    impl std::ops::Sub<Duration> for Instant {
        type Output = Self;

        fn sub(self, _: Duration) -> Self {
            self
        }
    }
}
