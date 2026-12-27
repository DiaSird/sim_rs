//! Runs the cabin air simulation in the background.

use super::cabin::{Cabin, CabinField};
use crate::aircraft::AircraftSpec;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

/// Cell size in metres.
const CELL: f64 = 0.04;
/// Seconds simulated between two published results, and in total.
const INTERVAL: f64 = 4.0;
const END: f64 = 600.0;

/// One running simulation. Dropping it stops the thread.
pub struct CabinHandle {
    latest: Arc<Mutex<Option<Arc<CabinField>>>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl CabinHandle {
    /// Starts from still air. `skin` is the temperature of the outer skin in K.
    pub fn spawn(spec: &AircraftSpec, skin: f64, on_update: impl Fn() + Send + 'static) -> Self {
        let mut cabin = Cabin::new(spec, skin, CELL);
        let latest = Arc::new(Mutex::new(None));
        let stop = Arc::new(AtomicBool::new(false));
        let (shared, stopped) = (Arc::clone(&latest), Arc::clone(&stop));
        let thread = std::thread::spawn(move || {
            let mut end = 0.0;
            while end < END && !stopped.load(Ordering::Relaxed) {
                cabin.advance(INTERVAL);
                end += INTERVAL;
                let field = Some(Arc::new(cabin.field()));
                *shared.lock().unwrap_or_else(PoisonError::into_inner) = field;
                on_update();
            }
        });
        Self {
            latest,
            stop,
            thread: Some(thread),
        }
    }

    pub fn latest(&self) -> Option<Arc<CabinField>> {
        self.latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }
}

impl Drop for CabinHandle {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
