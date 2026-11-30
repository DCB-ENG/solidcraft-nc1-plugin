//! Opt-in native diagnostics. No geometry, writer or browser behaviour changes.
//! Set SOLIDCRAFT_DSTV_TIMING=1 before running the local probe. Durations are
//! nested/inclusive and go to stderr so NC1/JSON stdout remains unchanged.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) struct Stage {
    label: &'static str,
    start: Option<std::time::Instant>,
}
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn stage(label: &'static str) -> Stage {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let enabled = *ENABLED.get_or_init(|| std::env::var("SOLIDCRAFT_DSTV_TIMING").is_ok_and(|v| v == "1"));
    Stage { label, start: enabled.then(std::time::Instant::now) }
}
#[cfg(not(target_arch = "wasm32"))]
impl Drop for Stage {
    fn drop(&mut self) {
        if let Some(start) = self.start {
            eprintln!("CHECK_TIMING {} {:.6}", self.label, start.elapsed().as_secs_f64());
        }
    }
}
#[cfg(target_arch = "wasm32")]
pub(crate) struct Stage;
#[cfg(target_arch = "wasm32")]
pub(crate) fn stage(_: &'static str) -> Stage {
    Stage
}
