//! Flights between airports in Japan.
//!
//! The runway ends come from the public domain data of ourairports.com. The ground stays flat and
//! at sea level: the airports used here lie between 3 and 25 m high.

use super::{Place, Plan, Track};
use glam::DVec2;

/// Mean radius of the Earth in m.
const EARTH: f64 = 6_371_000.0;
/// The aircraft starts this far from the beginning of the runway, in m.
const LINE_UP: f64 = 60.0;

/// A runway in the direction in which it is used.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strip {
    /// Code of the airport by the ICAO.
    pub airport: &'static str,
    pub name: &'static str,
    /// Latitude and longitude of both ends in degrees.
    ends: [[f64; 2]; 2],
    pub width: f64,
}

/// A runway on the flat map of a flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Runway {
    pub start: Place,
    pub length: f64,
    pub width: f64,
}

/// A flat map around a point. Distances from that point are exact, and so are directions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Map {
    /// Latitude and longitude in radians.
    center: [f64; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Route {
    pub id: &'static str,
    pub from: Strip,
    pub to: Strip,
    /// Cruise altitude in m.
    pub altitude: f64,
    pub mach: f64,
}

const HANEDA: [[f64; 2]; 2] = [[35.559_986, 139.769_067], [35.5366, 139.785_669]];

impl Route {
    /// To the north, to the west and to the south of Japan.
    pub const ALL: [Self; 3] = [
        Self {
            id: "north",
            from: Strip {
                airport: "RJTT",
                name: "34L",
                ends: [HANEDA[1], HANEDA[0]],
                width: 60.0,
            },
            to: Strip {
                airport: "RJCC",
                name: "01L",
                ends: [[42.7616, 141.692_993], [42.788_399, 141.688_004]],
                width: 60.0,
            },
            altitude: 10_000.0,
            mach: 0.76,
        },
        Self {
            id: "west",
            from: Strip {
                airport: "RJTT",
                name: "16R",
                ends: HANEDA,
                width: 60.0,
            },
            to: Strip {
                airport: "RJOO",
                name: "32L",
                ends: [[34.772_202, 135.451_996], [34.791_325, 135.428_706]],
                width: 60.0,
            },
            altitude: 7000.0,
            mach: 0.70,
        },
        Self {
            id: "south",
            from: Strip {
                airport: "RJFF",
                name: "16L",
                ends: [[33.596_901, 130.442_993], [33.575_001, 130.457_993]],
                width: 60.0,
            },
            to: Strip {
                airport: "ROAH",
                name: "18L",
                ends: [[26.209_342, 127.645_233], [26.182_289, 127.646_503]],
                width: 45.0,
            },
            altitude: 10_000.0,
            mach: 0.76,
        },
    ];

    /// The map of this flight, around the middle between the airports.
    pub fn map(&self) -> Map {
        let [a, b] = [self.from, self.to].map(|s| {
            let [lat, lon] = s.ends[0].map(f64::to_radians);
            [lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin()]
        });
        let [x, y, z] = [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
        Map {
            center: [z.atan2(x.hypot(y)), y.atan2(x)],
        }
    }

    /// Runways of the start and of the destination.
    pub fn runways(&self) -> [Runway; 2] {
        let map = self.map();
        [self.from, self.to].map(|s| {
            let [start, end] = s.ends.map(|[lat, lon]| map.place(lat, lon));
            let along = end - start;
            Runway {
                start: Place {
                    position: start,
                    heading: along.x.atan2(along.y),
                },
                length: along.length(),
                width: s.width,
            }
        })
    }

    pub fn plan(&self) -> Plan {
        let [from, to] = self.runways();
        Plan {
            altitude: self.altitude,
            mach: self.mach,
            track: Track::between(from.start.moved(LINE_UP, 0.0), to.start),
        }
    }
}

impl Map {
    /// Metres east and north of the centre for a latitude and longitude in degrees.
    pub fn place(&self, latitude: f64, longitude: f64) -> DVec2 {
        let (sin0, cos0) = self.center[0].sin_cos();
        let (sin, cos) = latitude.to_radians().sin_cos();
        let (sin_l, cos_l) = (longitude.to_radians() - self.center[1]).sin_cos();
        let east = cos * sin_l;
        let north = cos0.mul_add(sin, -(sin0 * cos * cos_l));
        let up = sin0.mul_add(sin, cos0 * cos * cos_l);
        let across = east.hypot(north);
        if across < 1e-12 {
            return DVec2::ZERO;
        }
        DVec2::new(east, north) * (EARTH * across.atan2(up) / across)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_and_runways_match_the_published_ones() {
        // Great-circle distances between the airports in km.
        for (route, km) in Route::ALL.iter().zip([820.0, 403.0, 862.0]) {
            let [from, to] = route.runways();
            let direct = from.start.position.distance(to.start.position) / 1000.0;
            assert!((direct - km).abs() < 12.0, "{} {direct}", route.id);
            for (runway, strip) in [(from, route.from), (to, route.to)] {
                assert!((2700.0..3100.0).contains(&runway.length), "{runway:?}");
                // The name gives the magnetic direction, which is up to 10 degrees more than the true
                // one here, rounded to 10 degrees.
                let named = strip.name[..2].parse::<f64>().unwrap() * 10.0;
                let off = (runway.start.heading.to_degrees() - named + 180.0).rem_euclid(360.0);
                assert!((off - 180.0).abs() < 20.0, "{strip:?} {off}");
            }
            let plan = route.plan();
            assert!(
                plan.track.distance < 1000.0_f64.mul_add(direct, 45_000.0),
                "{plan:?}"
            );
        }
    }
}
