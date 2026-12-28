//! Recorded flight that keeps its whole length in limited memory.

use sim_core::flight::Sample;
use std::collections::VecDeque;

/// Most samples kept.
pub const LIMIT: usize = 6000;

/// Samples at even intervals, followed by the present one.
///
/// When the memory is full every second sample is dropped, so a long flight is recorded more
/// coarsely instead of losing its beginning.
#[derive(Default)]
pub struct History {
    pub samples: VecDeque<Sample>,
    interval: f64,
}

impl History {
    /// Starts with the given sample and records the next ones every `interval` seconds.
    pub fn new(first: Option<Sample>, interval: f64) -> Self {
        Self {
            samples: first.into_iter().collect(),
            interval,
        }
    }

    pub fn push(&mut self, sample: Sample) {
        let n = self.samples.len();
        if n >= 2 && self.samples[n - 1].time - self.samples[n - 2].time < 0.999 * self.interval {
            self.samples.pop_back();
        }
        self.samples.push_back(sample);
        if self.samples.len() > LIMIT {
            let mut index = 0;
            self.samples.retain(|_| {
                index += 1;
                index % 2 == 1
            });
            self.interval *= 2.0;
        }
    }

    pub fn last(&self) -> Option<&Sample> {
        self.samples.back()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::flight::FlightSim;

    #[test]
    fn long_flights_keep_their_beginning() {
        let sim = FlightSim::new(&Catalog::load(None).aircraft[0], 8000.0, 0.7).unwrap();
        let at = |time| Sample {
            time,
            ..sim.sample()
        };
        let mut history = History::new(Some(at(0.0)), 0.1);
        for i in 1..=50_000 {
            history.push(at(f64::from(i) * 0.05));
            assert!(history.samples.len() <= LIMIT);
        }
        assert!(history.samples[0].time.abs() < 1e-12);
        assert!((history.last().unwrap().time - 2500.0).abs() < 1e-9);
        assert!(history.samples.len() > LIMIT / 3);
        let times: Vec<f64> = history.samples.iter().map(|s| s.time).collect();
        assert!(times.windows(2).all(|w| w[1] > w[0] && w[1] - w[0] < 1.0));
    }
}
