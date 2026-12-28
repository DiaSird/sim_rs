//! The ground track of a flight: straight lines joined by turns of constant radius.

use glam::DVec2;
use std::f64::consts::{PI, TAU};

/// Radius of the turns in m, wide enough for a gentle bank.
const RADIUS: f64 = 9000.0;
/// Straight part after the start, and before the threshold of the destination.
const STRAIGHT: (f64, f64) = (8000.0, 22_000.0);
/// The track goes on over the runway.
const BEYOND: f64 = 6000.0;

/// A point on the ground in m east (x) and north (y), and a direction clockwise from north.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Place {
    pub position: DVec2,
    pub heading: f64,
}

impl Place {
    pub fn ahead(&self) -> DVec2 {
        DVec2::new(self.heading.sin(), self.heading.cos())
    }

    pub fn right(&self) -> DVec2 {
        DVec2::new(self.heading.cos(), -self.heading.sin())
    }

    /// Goes `ahead` and to the `right` by some metres.
    pub fn moved(&self, ahead: f64, right: f64) -> Self {
        Self {
            position: self.position + self.ahead() * ahead + self.right() * right,
            ..*self
        }
    }
}

fn wrapped(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Segment {
    from: Place,
    length: f64,
    /// Change of heading per m, positive to the right.
    curvature: f64,
}

impl Segment {
    fn at(&self, along: f64) -> Place {
        let k = self.curvature;
        if k == 0.0 {
            return self.from.moved(along, 0.0);
        }
        let heading = k.mul_add(along, self.from.heading);
        let end = Place {
            heading,
            ..self.from
        };
        Place {
            position: self.from.position + (self.from.right() - end.right()) / k,
            heading,
        }
    }

    /// Distance along the segment of the point next to `position`.
    fn project(&self, position: DVec2) -> f64 {
        let k = self.curvature;
        let along = if k == 0.0 {
            (position - self.from.position).dot(self.from.ahead())
        } else {
            let center = self.from.position + self.from.right() / k;
            let right = (center - position) * k.signum();
            let heading = (-right.y).atan2(right.x);
            let half = 0.5 * k * self.length;
            (wrapped(heading - self.from.heading - half) + half) / k
        };
        along.clamp(0.0, self.length)
    }
}

/// Where an aircraft is, seen from its track.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fix {
    /// Distance flown along the track in m.
    pub along: f64,
    /// Distance to the right of the track in m.
    pub offset: f64,
    /// Direction of the track, and its change per m.
    pub course: f64,
    pub curvature: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Track {
    segments: [Segment; 5],
    /// From the start to the threshold of the destination in m.
    pub distance: f64,
}

impl Track {
    /// Straight to the north.
    pub fn straight(distance: f64) -> Self {
        let mut segments = [Segment::default(); 5];
        segments[0].length = distance + BEYOND;
        for s in &mut segments[1..] {
            s.from.position.y = distance + BEYOND;
        }
        Self { segments, distance }
    }

    /// The shortest track that leaves `start` and reaches the threshold `end` straight ahead.
    ///
    /// Of the four ways to join two circles with a line, the shortest is taken.
    pub fn between(start: Place, end: Place) -> Self {
        let (first, last) = (start.moved(STRAIGHT.0, 0.0), end.moved(-STRAIGHT.1, 0.0));
        let angle = |a: f64| {
            let a = a.rem_euclid(TAU);
            if a > TAU - 1e-9 { 0.0 } else { a }
        };
        let mut best: Option<(f64, [Segment; 5])> = None;
        for (a, b) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let centers = [(first, a), (last, b)].map(|(p, side)| p.moved(0.0, side * RADIUS));
            let between = centers[1].position - centers[0].position;
            // Turns to different sides are joined by a line that crosses between the circles.
            let cross = RADIUS * (a - b);
            let line = cross.mul_add(-cross, between.length_squared());
            if line <= 0.0 {
                continue;
            }
            let heading =
                between.x.atan2(between.y) + (cross / between.length()).clamp(-1.0, 1.0).asin();
            let turns = [
                angle(a * (heading - first.heading)),
                angle(b * (last.heading - heading)),
            ];
            let mut from = start;
            let mut total = 0.0;
            let segments = [
                (STRAIGHT.0, 0.0),
                (turns[0] * RADIUS, a / RADIUS),
                (line.sqrt(), 0.0),
                (turns[1] * RADIUS, b / RADIUS),
                (STRAIGHT.1 + BEYOND, 0.0),
            ]
            .map(|(length, curvature)| {
                let segment = Segment {
                    from,
                    length,
                    curvature,
                };
                from = segment.at(length);
                total += length;
                segment
            });
            if best.as_ref().is_none_or(|(t, _)| total < *t) {
                best = Some((total, segments));
            }
        }
        best.map_or_else(
            || Self::straight(start.position.distance(end.position)),
            |(total, segments)| Self {
                segments,
                distance: total - BEYOND,
            },
        )
    }

    /// The place `along` the track, straight on beyond both ends.
    pub fn at(&self, along: f64) -> Place {
        let mut rest = along;
        for (i, s) in self.segments.iter().enumerate() {
            if rest <= s.length || i + 1 == self.segments.len() {
                return s.at(rest);
            }
            rest -= s.length;
        }
        self.segments[0].from
    }

    /// The nearest place on the track.
    pub fn fix(&self, position: DVec2) -> Fix {
        let mut before = 0.0;
        let mut best = (
            f64::INFINITY,
            Fix {
                along: 0.0,
                offset: 0.0,
                course: 0.0,
                curvature: 0.0,
            },
        );
        for s in &self.segments {
            let along = s.project(position);
            let place = s.at(along);
            let off = position - place.position;
            if off.length_squared() < best.0 {
                best = (
                    off.length_squared(),
                    Fix {
                        along: before + along,
                        offset: off.dot(place.right()),
                        course: place.heading,
                        curvature: s.curvature,
                    },
                );
            }
            before += s.length;
        }
        best.1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracks_are_smooth_and_end_on_the_runway() {
        let start = Place {
            position: DVec2::new(1000.0, -500.0),
            heading: 0.4,
        };
        for i in 0..12 {
            for j in 0..6 {
                let (to, heading) = (f64::from(i) * TAU / 12.0, f64::from(j) * TAU / 6.0);
                let end = Place {
                    position: DVec2::new(to.sin(), to.cos()) * 300_000.0,
                    heading,
                };
                let track = Track::between(start, end);
                let reached = track.at(track.distance);
                assert!(reached.position.distance(end.position) < 1e-3);
                assert!(wrapped(reached.heading - heading).abs() < 1e-9);
                assert!(track.distance < 450_000.0, "{}", track.distance);
                let mut last = track.at(0.0);
                for k in 1..400 {
                    let s = track.distance * f64::from(k) / 400.0;
                    let place = track.at(s);
                    let step = place.position.distance(last.position);
                    assert!(step < track.distance / 400.0 + 1e-6);
                    let fix = track.fix(place.moved(0.0, 50.0).position);
                    let near = track.at(fix.along).position.distance(place.position);
                    assert!((fix.offset - 50.0).abs() < 1e-3 || near > 1000.0, "{fix:?}");
                    last = place;
                }
            }
        }
    }
}
