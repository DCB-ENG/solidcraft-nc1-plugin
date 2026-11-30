//! The kernel uses web_time::Instant solely for optional profiling. This
//! workspace supplies the desktop host's clock in place of browser performance.now().
use std::time::Duration;

wit_bindgen::generate!({
    inline: "package craft:plugin@0.2.0; interface clock { now: func() -> u64; } world timing { import clock; }",
    world: "timing",
});

pub struct Instant(u64);

impl Instant {
    pub fn now() -> Self {
        Self(craft::plugin::clock::now())
    }

    pub fn elapsed(&self) -> Duration {
        Duration::from_secs(craft::plugin::clock::now().saturating_sub(self.0))
    }
}
