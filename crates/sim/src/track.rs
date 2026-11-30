//! Closed-loop centripetal Catmull-Rom spline track, surface zones (asphalt, kerbs,
//! run-off, grass, gravel), minimum-curvature racing line, DRS zones, and sector/lap delta timing.

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

/// Arc-length spacing between resampled centerline stations (metres).
pub const STATION_SPACING: f64 = 2.0;

/// Number of timing sectors per lap.
pub const SECTORS: usize = 3;

/// Distance from the centerline to the outer safety barrier (added to `half_width`).
pub const BARRIER_MARGIN: f64 = 12.0;

/// Width of painted red/white kerbs outside the asphalt edge (metres).
pub const KERB_WIDTH: f64 = 1.35;

/// Width of tarmac run-off strip outside kerbs (metres).
pub const RUNOFF_WIDTH: f64 = 2.2;

/// Contact-patch speed at which loose-surface plough drag reaches full strength (m/s).
/// Ported from `librecorsa/src/lib/sim/track-surfaces.ts`.
pub const SURFACE_DRAG_FULL_SPEED_MS: f64 = 20.0;

/// Surface type under a tyre contact patch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SurfaceKind {
    Asphalt,
    Kerb,
    Runoff,
    Grass,
    Gravel,
}

impl SurfaceKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Asphalt => "ASPHALT",
            Self::Kerb => "KERB",
            Self::Runoff => "RUN-OFF",
            Self::Grass => "GRASS",
            Self::Gravel => "GRAVEL",
        }
    }

    /// Physical surface properties ported from `librecorsa/src/lib/sim/track-surfaces.ts`.
    pub fn props(self) -> SurfaceProps {
        match self {
            Self::Asphalt => SurfaceProps {
                friction: 1.00,
                rolling_resistance: 0.0,
                bump_height_m: 0.0005,
                bump_length_m: 1.8,
                roughness: 0.0,
            },
            Self::Kerb => SurfaceProps {
                friction: 0.96,
                rolling_resistance: 0.002,
                bump_height_m: 0.0028,
                bump_length_m: 0.65,
                roughness: 0.70,
            },
            Self::Runoff => SurfaceProps {
                friction: 0.75,
                rolling_resistance: 0.002,
                bump_height_m: 0.001,
                bump_length_m: 1.5,
                roughness: 0.15,
            },
            Self::Grass => SurfaceProps {
                friction: 0.60,
                rolling_resistance: 0.04,
                bump_height_m: 0.010,
                bump_length_m: 2.4,
                roughness: 0.55,
            },
            Self::Gravel => SurfaceProps {
                friction: 0.45,
                rolling_resistance: 0.50,
                bump_height_m: 0.0085,
                bump_length_m: 1.1,
                roughness: 0.90,
            },
        }
    }
}

/// Physical friction, plough drag, and micro-roughness parameters for a surface.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceProps {
    /// Dry tyre grip multiplier (`1.0` on racing asphalt).
    pub friction: f64,
    /// Plough drag coefficient per newton of vertical load (`0.50` on deep gravel).
    pub rolling_resistance: f64,
    /// Sinusoidal surface ripple amplitude (metres).
    pub bump_height_m: f64,
    /// Sinusoidal ripple wavelength along the track (metres).
    pub bump_length_m: f64,
    /// Camera / chassis vibration gain (`0..1`).
    pub roughness: f64,
}

/// Plough drag of a loose surface on one tyre (N), eased in smoothly from standstill.
/// Ported from `librecorsa/src/lib/sim/track-surfaces.ts::surfaceDragN`.
pub fn surface_drag_n(rolling_resistance: f64, fz_n: f64, patch_speed_ms: f64) -> f64 {
    if rolling_resistance <= 0.0 || fz_n <= 0.0 || patch_speed_ms <= 0.0 {
        return 0.0;
    }
    let x = (patch_speed_ms / SURFACE_DRAG_FULL_SPEED_MS).min(1.0);
    rolling_resistance * fz_n * x * x * (3.0 - 2.0 * x)
}

/// Kerb cross-section height (metres) `outward_m` metres beyond the asphalt edge.
/// Ported from `librecorsa/src/lib/sim/track-surfaces.ts::kerbProfileM`.
pub fn kerb_profile_m(outward_m: f64) -> f64 {
    const L: [f64; 5] = [-0.25, 0.05, 0.45, 0.95, 1.35];
    const Z: [f64; 5] = [0.0, 0.018, 0.032, 0.026, 0.0];
    if outward_m <= L[0] || outward_m >= L[4] {
        return 0.0;
    }
    let mut i = 0;
    while i < 3 && outward_m > L[i + 1] {
        i += 1;
    }
    let f = (outward_m - L[i]) / (L[i + 1] - L[i]);
    Z[i] + (Z[i + 1] - Z[i]) * f
}

/// A single uniformly spaced centerline station along the closed-loop circuit.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    /// Arc distance from the start/finish line (metres).
    pub s: f64,
    /// World-space centerline position `(x, y, z)`.
    pub position: DVec3,
    /// Unit forward direction in the ground plane `(x, z)`.
    pub tangent: DVec2,
    /// Road surface normal in 3D world space (incorporates longitudinal grade).
    pub normal: DVec3,
    /// Half of the drivable asphalt width (metres).
    pub half_width: f64,
    /// Signed centerline curvature (`1/m`, positive turning left).
    pub curvature: f64,
    /// Whether a red/white kerb strip runs along the left (`+lateral`) edge.
    pub kerb_left: bool,
    /// Whether a red/white kerb strip runs along the right (`-lateral`) edge.
    pub kerb_right: bool,
    /// Whether a gravel trap occupies the left outer run-off zone.
    pub gravel_left: bool,
    /// Whether a gravel trap occupies the right outer run-off zone.
    pub gravel_right: bool,
}

impl Station {
    /// Unit horizontal vector pointing to the driver's left (`+X` when heading `+Z`).
    pub fn left(&self) -> DVec2 {
        DVec2::new(self.tangent.y, -self.tangent.x)
    }

    /// World-space point offset `lateral` metres to the left of the centerline.
    pub fn point_at(&self, lateral: f64) -> DVec3 {
        let left = self.left() * lateral;
        DVec3::new(
            self.position.x + left.x,
            self.position.y,
            self.position.z + left.y,
        )
    }
}

/// Curvilinear coordinates relative to the track centerline.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TrackPosition {
    pub station: usize,
    /// Distance along the lap in `[0, track.length)`.
    pub s: f64,
    /// Signed offset from centerline (metres, positive = left).
    pub lateral: f64,
}

/// Result of raycasting/sampling the track surface beneath a wheel or chassis point.
#[derive(Clone, Copy, Debug)]
pub struct GroundSample {
    pub height: f64,
    pub normal: DVec3,
    pub surface: SurfaceKind,
    pub props: SurfaceProps,
    pub track_pos: TrackPosition,
    /// Half-width of the corridor to the safety barrier at this station.
    pub barrier_half_width: f64,
}

/// DRS activation zone along a circuit straight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrsZone {
    pub detection: f64,
    pub start: f64,
    pub end: f64,
}

impl DrsZone {
    pub fn contains(&self, track: &Track, s: f64) -> bool {
        (s - self.start).rem_euclid(track.length)
            <= (self.end - self.start).rem_euclid(track.length)
    }
}

/// Minimum-curvature racing line and vertical curvature profile.
#[derive(Clone, Debug)]
pub struct RacingLine {
    pub offsets: Vec<f64>,
    pub curvature: Vec<f64>,
    pub vertical_curvature: Vec<f64>,
}

/// Summary of car parameters needed to compute a physics-matched cornering speed profile.
#[derive(Clone, Copy, Debug)]
pub struct PerformanceEnvelope {
    pub mass: f64,
    pub grip: f64,
    pub lift_area: f64,
    pub drag_area: f64,
    pub power: f64,
    pub brake_fraction: f64,
    pub load_sensitivity: f64,
}

const AIR_DENSITY: f64 = 1.225;
const GRAVITY: f64 = 9.81;

impl RacingLine {
    /// Relaxes a closed minimum-curvature racing line inside the track edges.
    /// Ported from `formula-game/sim/src/track/racing_line.rs`.
    pub fn compute(stations: &[Station]) -> Self {
        const EDGE_MARGIN: f64 = 1.15;
        let count = stations.len();
        let centers: Vec<DVec2> = stations
            .iter()
            .map(|st| DVec2::new(st.position.x, st.position.z))
            .collect();
        let lefts: Vec<DVec2> = stations.iter().map(Station::left).collect();
        let limits: Vec<f64> = stations
            .iter()
            .map(|st| (st.half_width - EDGE_MARGIN).max(0.0))
            .collect();
        let mut offsets = vec![0.0; count];

        // Coarse-to-fine shortest-path relaxation.
        for (stride, iterations) in [(24, 240), (12, 240), (6, 240), (3, 200), (1, 150)] {
            for _ in 0..iterations {
                for index in 0..count {
                    let prev = (index + count - stride) % count;
                    let next = (index + stride) % count;
                    let a = centers[prev] + lefts[prev] * offsets[prev];
                    let b = centers[next] + lefts[next] * offsets[next];
                    let cur = centers[index] + lefts[index] * offsets[index];
                    let shift = ((a + b) * 0.5 - cur).dot(lefts[index]);
                    offsets[index] =
                        (offsets[index] + shift * 0.55).clamp(-limits[index], limits[index]);
                }
            }
        }

        // Reweighted curvature minimization to open up the tightest corners.
        for (stride, iterations) in [(16, 400), (8, 350), (4, 200), (2, 120)] {
            for _ in 0..iterations {
                smooth_curvature(&centers, &lefts, &limits, &mut offsets, stride);
            }
        }

        Self::from_offsets(stations, offsets)
    }

    pub fn lateral_at(&self, s: f64) -> f64 {
        let count = self.offsets.len();
        let station = (s / STATION_SPACING).rem_euclid(count as f64);
        let i = station.floor() as usize % count;
        let t = station.fract();
        self.offsets[i] * (1.0 - t) + self.offsets[(i + 1) % count] * t
    }

    pub fn curvature_at(&self, s: f64) -> f64 {
        let count = self.curvature.len();
        let station = (s / STATION_SPACING).rem_euclid(count as f64);
        let i = station.floor() as usize % count;
        let t = station.fract();
        self.curvature[i] * (1.0 - t) + self.curvature[(i + 1) % count] * t
    }

    fn from_offsets(stations: &[Station], offsets: Vec<f64>) -> Self {
        let count = stations.len();
        let points: Vec<DVec2> = stations
            .iter()
            .enumerate()
            .map(|(i, st)| DVec2::new(st.position.x, st.position.z) + st.left() * offsets[i])
            .collect();
        let raw: Vec<f64> = (0..count)
            .map(|i| {
                signed_curvature(
                    points[(i + count - 3) % count],
                    points[i],
                    points[(i + 3) % count],
                )
            })
            .collect();
        let curvature: Vec<f64> = (0..count)
            .map(|i| {
                (-2..=2_isize)
                    .map(|off| raw[(i as isize + off).rem_euclid(count as isize) as usize])
                    .sum::<f64>()
                    / 5.0
            })
            .collect();
        let heights: Vec<f64> = stations.iter().map(|st| st.position.y).collect();
        let vertical_curvature = compute_vertical_curvature(&heights);
        Self {
            offsets,
            curvature,
            vertical_curvature,
        }
    }

    /// Computes per-station target speed (m/s) via lateral limit + backward braking + forward accel passes.
    pub fn speed_profile(&self, car: &PerformanceEnvelope) -> Vec<f64> {
        let count = self.curvature.len();
        let downforce = 0.5 * AIR_DENSITY * car.lift_area;
        let drag = 0.5 * AIR_DENSITY * car.drag_area;
        let top_speed = (car.power / drag.max(1e-4)).cbrt();

        let normal = |v: f64, index: usize| -> f64 {
            (GRAVITY + downforce * v * v / car.mass + self.vertical_curvature[index] * v * v)
                .max(GRAVITY * 0.35)
        };
        let grip = |v: f64, index: usize| -> f64 {
            let extra_load = (normal(v, index) / GRAVITY - 1.0).max(0.0);
            car.grip * (1.0 - car.load_sensitivity * extra_load).clamp(0.65, 1.0)
        };

        let mut speed: Vec<f64> = (0..count)
            .map(|index| {
                let k = self.curvature[index].abs();
                let mut v = top_speed;
                for _ in 0..8 {
                    let mu = grip(v, index);
                    let denom =
                        car.mass * k - mu * (downforce + car.mass * self.vertical_curvature[index]);
                    v = if denom <= 1e-9 {
                        top_speed
                    } else {
                        (mu * car.mass * GRAVITY / denom).sqrt().min(top_speed)
                    };
                }
                v
            })
            .collect();

        let remaining = |v: f64, k: f64, index: usize| -> f64 {
            let total = grip(v, index) * normal(v, index);
            let lateral = (v * v * k.abs()).min(total);
            (total * total - lateral * lateral).max(0.0).sqrt()
        };

        // Two wrap-around passes ensure consistency across s = 0.
        for _ in 0..2 {
            // Backward braking pass
            for step in 0..count {
                let index = (count * 2 - 1 - step) % count;
                let next = (index + 1) % count;
                let v = speed[next];
                let decel = remaining(v, self.curvature[index], index) * car.brake_fraction
                    + drag * v * v / car.mass;
                speed[index] = speed[index].min((v * v + 2.0 * decel * STATION_SPACING).sqrt());
            }
            // Forward acceleration pass
            for index in 0..count {
                let next = (index + 1) % count;
                let v = speed[index].max(1.0);
                let traction = remaining(v, self.curvature[index], index) * 0.72;
                let accel = (car.power / (car.mass * v)).min(traction) - drag * v * v / car.mass;
                speed[next] =
                    speed[next].min((v * v + 2.0 * accel.max(0.0) * STATION_SPACING).sqrt());
            }
        }
        speed
    }
}

fn smooth_curvature(
    centers: &[DVec2],
    lefts: &[DVec2],
    limits: &[f64],
    offsets: &mut [f64],
    stride: usize,
) {
    const STEP: f64 = 0.28;
    let count = centers.len();
    let wrap = |i: isize| i.rem_euclid(count as isize) as usize;
    let span = (stride as f64 * STATION_SPACING).powi(2);
    let bend = |offsets: &[f64], i: usize| {
        let p_prev = centers[wrap(i as isize - stride as isize)]
            + lefts[wrap(i as isize - stride as isize)]
                * offsets[wrap(i as isize - stride as isize)];
        let p_cur = centers[i] + lefts[i] * offsets[i];
        let p_next = centers[wrap(i as isize + stride as isize)]
            + lefts[wrap(i as isize + stride as isize)]
                * offsets[wrap(i as isize + stride as isize)];
        let d2 = p_prev - p_cur * 2.0 + p_next;
        let weight = ((d2.length() / span + 0.002) / 0.01).powi(3);
        (d2, weight)
    };
    for index in 0..count {
        let (d_prev, w_prev) = bend(offsets, wrap(index as isize - stride as isize));
        let (d_here, w_here) = bend(offsets, index);
        let (d_next, w_next) = bend(offsets, wrap(index as isize + stride as isize));
        let gradient = d_prev * w_prev - d_here * (2.0 * w_here) + d_next * w_next;
        let shift = -gradient.dot(lefts[index]) / (w_prev + 4.0 * w_here + w_next).max(1e-9);
        offsets[index] = (offsets[index] + shift * STEP).clamp(-limits[index], limits[index]);
    }
}

fn signed_curvature(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    let ab = b - a;
    let bc = c - b;
    let ac = c - a;
    let denom = ab.length() * bc.length() * ac.length();
    if denom < 1e-9 {
        return 0.0;
    }
    -2.0 * ab.perp_dot(bc) / denom
}

fn compute_vertical_curvature(heights: &[f64]) -> Vec<f64> {
    const HALF_SPAN: usize = 5;
    let count = heights.len();
    let at = |i: isize| heights[i.rem_euclid(count as isize) as usize];
    let span = HALF_SPAN as f64 * STATION_SPACING;
    let raw: Vec<f64> = (0..count as isize)
        .map(|i| (at(i - HALF_SPAN as isize) - 2.0 * at(i) + at(i + HALF_SPAN as isize)) / (span * span))
        .collect();
    (0..count as isize)
        .map(|i| {
            (-(HALF_SPAN as isize)..=HALF_SPAN as isize)
                .map(|off| raw[(i + off).rem_euclid(count as isize) as usize])
                .sum::<f64>()
                / (2 * HALF_SPAN + 1) as f64
        })
        .collect()
}

/// Complete circuit geometry, surface classification, racing line, and DRS zones.
#[derive(Clone, Debug)]
pub struct Track {
    pub name: String,
    pub length: f64,
    pub stations: Vec<Station>,
    pub racing_line: RacingLine,
    pub drs_zones: Vec<DrsZone>,
    /// Start distances for sectors 1, 2, 3 (`[0.0, length/3, 2*length/3]`).
    pub sector_splits: [f64; SECTORS],
}

impl Track {
    /// Builds the default Grand Prix circuit ("Autodromo Corsa GP") from a closed-loop
    /// centripetal Catmull-Rom spline with elevation changes, fast sweepers, heavy braking
    /// hairpins, technical chicane, red/white kerbs, and outer gravel traps.
    pub fn default_gp() -> Self {
        // Control points in world (x, y, z) metres:
        // +Z = main straight forward, +X = left, -X = right, +Y = elevation.
        let control_points: Vec<DVec3> = vec![
            DVec3::new(0.0, 0.0, 0.0),         // P0: Start / Finish gantry
            DVec3::new(0.0, 0.0, 210.0),       // P1: Main straight mid
            DVec3::new(0.0, 0.4, 420.0),       // P2: Main straight braking zone
            DVec3::new(-55.0, 2.0, 488.0),     // P3: Turn 1 right-hand apex
            DVec3::new(-145.0, 4.5, 468.0),    // P4: Turn 2 exit uphill
            DVec3::new(-255.0, 8.2, 518.0),    // P5: Sweeping Esses left
            DVec3::new(-395.0, 12.0, 465.0),   // P6: Crest sweeper right
            DVec3::new(-505.0, 13.5, 355.0),   // P7: Hilltop fast left
            DVec3::new(-615.0, 11.5, 235.0),   // P8: Far hairpin entry
            DVec3::new(-628.0, 9.8, 115.0),    // P9: Far hairpin apex
            DVec3::new(-522.0, 8.5, 42.0),     // P10: Hairpin exit
            DVec3::new(-492.0, 6.8, -125.0),   // P11: Back straight entry
            DVec3::new(-486.0, 4.5, -330.0),   // P12: Back straight mid (DRS)
            DVec3::new(-482.0, 2.6, -535.0),   // P13: Back straight heavy braking
            DVec3::new(-418.0, 1.8, -608.0),   // P14: Chicane entry right
            DVec3::new(-320.0, 2.4, -568.0),   // P15: Chicane left switchback
            DVec3::new(-228.0, 3.2, -624.0),   // P16: Chicane exit right
            DVec3::new(-105.0, 2.6, -598.0),   // P17: Stadium sweep
            DVec3::new(-20.0, 1.2, -510.0),    // P18: Final sweeping corner
            DVec3::new(0.0, 0.3, -365.0),      // P19: Main straight join
            DVec3::new(0.0, 0.0, -185.0),      // P20: Grid straight
        ];

        Self::from_catmull_rom("Autodromo Corsa GP", &control_points, 7.2)
    }

    /// Constructs a closed-loop track by sampling a centripetal Catmull-Rom spline (`alpha = 0.5`),
    /// resampling to uniform `STATION_SPACING`, deriving kerbs/gravel traps, computing the
    /// minimum-curvature racing line, and auto-detecting DRS zones.
    pub fn from_catmull_rom(name: impl Into<String>, control_points: &[DVec3], half_width: f64) -> Self {
        assert!(control_points.len() >= 4, "need at least 4 control points");
        let dense = sample_closed_catmull_rom(control_points, 32);
        let mut stations = resample_closed_polyline(&dense, half_width);
        let count = stations.len();
        let length = count as f64 * STATION_SPACING;

        // Compute centerline signed curvature & smooth 3D grade normals.
        for i in 0..count {
            let p_prev = DVec2::new(
                stations[(i + count - 4) % count].position.x,
                stations[(i + count - 4) % count].position.z,
            );
            let p_cur = DVec2::new(stations[i].position.x, stations[i].position.z);
            let p_next = DVec2::new(
                stations[(i + 4) % count].position.x,
                stations[(i + 4) % count].position.z,
            );
            stations[i].curvature = signed_curvature(p_prev, p_cur, p_next);

            let prev3 = stations[(i + count - 2) % count].position;
            let next3 = stations[(i + 2) % count].position;
            let forward3 = (next3 - prev3).normalize_or(DVec3::Z);
            let left2 = stations[i].left();
            let left3 = DVec3::new(left2.x, 0.0, left2.y);
            // Cross(forward, left) points UP when forward=+Z, left=+X?
            // Wait: (+Z) x (+X) = +Y! Let's keep normal pointing strictly +Y.
            let mut n = forward3.cross(left3).normalize_or(DVec3::Y);
            if n.y < 0.0 {
                n = -n;
            }
            stations[i].normal = n;
        }

        // Smooth curvature slightly for clean kerb & gravel zone boundaries.
        let curvatures: Vec<f64> = stations.iter().map(|st| st.curvature).collect();
        for i in 0..count {
            let k = curvatures[i];
            let k_ahead = curvatures[(i + 10) % count];
            let k_behind = curvatures[(i + count - 10) % count];

            // Apex kerb on the inside of any moderate corner, plus exit kerb on the outside.
            let kerb_thresh = 0.0055;
            let exit_thresh = 0.0068;
            let inside_left = k > kerb_thresh;
            let inside_right = k < -kerb_thresh;
            let exit_left = k_behind < -exit_thresh;
            let exit_right = k_behind > exit_thresh;
            let entry_left = k_ahead < -0.008;
            let entry_right = k_ahead > 0.008;

            stations[i].kerb_left = inside_left || exit_left || entry_left;
            stations[i].kerb_right = inside_right || exit_right || entry_right;

            // Gravel traps on the outside of tighter corners & braking zones.
            let gravel_thresh = 0.0075;
            stations[i].gravel_left = k < -gravel_thresh || k_behind < -gravel_thresh;
            stations[i].gravel_right = k > gravel_thresh || k_behind > gravel_thresh;
        }

        // Keep the main start/finish grid clean of kerbs/gravel.
        for st in &mut stations {
            let near_grid = st.s > length - 120.0 || st.s < 80.0;
            if near_grid {
                st.kerb_left = false;
                st.kerb_right = false;
                st.gravel_left = false;
                st.gravel_right = false;
            }
        }

        let racing_line = RacingLine::compute(&stations);
        let drs_zones = detect_drs_zones(&stations, &racing_line, length);
        let sector_splits = [0.0, length / 3.0, 2.0 * length / 3.0];

        Self {
            name: name.into(),
            length,
            stations,
            racing_line,
            drs_zones,
            sector_splits,
        }
    }

    pub fn station(&self, index: usize) -> &Station {
        &self.stations[index % self.stations.len()]
    }

    pub fn station_at(&self, s: f64) -> usize {
        (s.rem_euclid(self.length) / STATION_SPACING) as usize % self.stations.len()
    }

    pub fn wrap(&self, s: f64) -> f64 {
        s.rem_euclid(self.length)
    }

    /// Shortest signed distance along the lap from `from` to `to`.
    pub fn delta(&self, from: f64, to: f64) -> f64 {
        let d = (to - from).rem_euclid(self.length);
        if d > self.length * 0.5 {
            d - self.length
        } else {
            d
        }
    }

    /// Interpolated centerline frame at lap distance `s`.
    pub fn frame_at(&self, s: f64) -> Station {
        let s = self.wrap(s);
        let count = self.stations.len();
        let idx = (s / STATION_SPACING) as usize % count;
        let next = (idx + 1) % count;
        let t = (s - idx as f64 * STATION_SPACING) / STATION_SPACING;
        let (a, b) = (&self.stations[idx], &self.stations[next]);
        Station {
            s,
            position: a.position.lerp(b.position, t),
            tangent: a.tangent.lerp(b.tangent, t).normalize_or(a.tangent),
            normal: a.normal.lerp(b.normal, t).normalize_or(DVec3::Y),
            half_width: a.half_width + (b.half_width - a.half_width) * t,
            curvature: a.curvature + (b.curvature - a.curvature) * t,
            kerb_left: a.kerb_left,
            kerb_right: a.kerb_right,
            gravel_left: a.gravel_left,
            gravel_right: a.gravel_right,
        }
    }

    /// Projects world `(x, z)` onto the centerline, searching locally around `hint` if provided.
    pub fn project(&self, position: DVec3, hint: Option<usize>) -> TrackPosition {
        let point = DVec2::new(position.x, position.z);
        let count = self.stations.len();
        let best = match hint {
            Some(h) => self.nearest_in_window(point, h, 45),
            None => (0..count)
                .min_by(|&a, &b| {
                    let da = DVec2::new(self.stations[a].position.x, self.stations[a].position.z)
                        .distance_squared(point);
                    let db = DVec2::new(self.stations[b].position.x, self.stations[b].position.z)
                        .distance_squared(point);
                    da.total_cmp(&db)
                })
                .expect("track has stations"),
        };

        let mut chosen: Option<(f64, f64)> = None;
        for index in [(best + count - 1) % count, best] {
            let (a, b) = (&self.stations[index], &self.stations[(index + 1) % count]);
            let start = DVec2::new(a.position.x, a.position.z);
            let edge = DVec2::new(b.position.x, b.position.z) - start;
            let turn = b.tangent - a.tangent;
            let offset = point - start;
            let (c0, c1, c2) = (
                offset.dot(a.tangent),
                offset.dot(turn) - edge.dot(a.tangent),
                -edge.dot(turn),
            );
            let roots = if c2.abs() < 1e-12 {
                if c1.abs() < 1e-12 {
                    [f64::NAN, f64::NAN]
                } else {
                    [-c0 / c1, f64::NAN]
                }
            } else {
                let disc = c1 * c1 - 4.0 * c2 * c0;
                if disc < 0.0 {
                    continue;
                }
                let root = disc.sqrt();
                [(-c1 + root) / (2.0 * c2), (-c1 - root) / (2.0 * c2)]
            };
            for t in roots {
                if !(-1e-6..=1.0 + 1e-6).contains(&t) {
                    continue;
                }
                let t = t.clamp(0.0, 1.0);
                let dist = (offset - edge * t).length_squared();
                if chosen.is_none_or(|(_, best_d)| dist < best_d) {
                    chosen = Some(((index as f64 + t) * STATION_SPACING, dist));
                }
            }
        }

        let s = chosen.map(|(s, _)| s).unwrap_or_else(|| {
            let st = &self.stations[best];
            let origin = DVec2::new(st.position.x, st.position.z);
            best as f64 * STATION_SPACING + (point - origin).dot(st.tangent)
        });
        let frame = self.frame_at(s);
        let lateral = (point - DVec2::new(frame.position.x, frame.position.z)).dot(frame.left());
        TrackPosition {
            station: self.station_at(frame.s),
            s: frame.s,
            lateral,
        }
    }

    fn nearest_in_window(&self, point: DVec2, hint: usize, window: usize) -> usize {
        let count = self.stations.len();
        (0..=window * 2)
            .map(|off| (hint + count + off - window) % count)
            .min_by(|&a, &b| {
                let da = DVec2::new(self.stations[a].position.x, self.stations[a].position.z)
                    .distance_squared(point);
                let db = DVec2::new(self.stations[b].position.x, self.stations[b].position.z)
                    .distance_squared(point);
                da.total_cmp(&db)
            })
            .expect("window is non-empty")
    }

    /// Samples exact road elevation, surface normal, surface kind, and surface physics
    /// properties at world `(x, z)`.
    pub fn sample_ground(&self, x: f64, z: f64, hint: Option<usize>) -> GroundSample {
        let track_pos = self.project(DVec3::new(x, 0.0, z), hint);
        let frame = self.frame_at(track_pos.s);
        let abs_lat = track_pos.lateral.abs();
        let is_left = track_pos.lateral >= 0.0;
        let has_kerb = if is_left {
            frame.kerb_left
        } else {
            frame.kerb_right
        };
        let has_gravel = if is_left {
            frame.gravel_left
        } else {
            frame.gravel_right
        };

        let outward = abs_lat - frame.half_width;
        let (surface, extra_height) = if outward <= 0.0 {
            // Subtle asphalt road crown (+1.5 cm at centre).
            let crown = 0.015 * (1.0 - (abs_lat / frame.half_width).powi(2));
            (SurfaceKind::Asphalt, crown)
        } else if has_kerb && outward <= KERB_WIDTH {
            (SurfaceKind::Kerb, kerb_profile_m(outward))
        } else if outward <= KERB_WIDTH + RUNOFF_WIDTH {
            (SurfaceKind::Runoff, -0.01 * (outward / (KERB_WIDTH + RUNOFF_WIDTH)))
        } else if has_gravel && outward <= BARRIER_MARGIN {
            (SurfaceKind::Gravel, -0.03)
        } else {
            (SurfaceKind::Grass, -0.025)
        };

        let props = surface.props();
        let ripple = if props.bump_height_m > 0.0 && props.bump_length_m > 0.0 {
            let phase = std::f64::consts::TAU * track_pos.s / props.bump_length_m;
            props.bump_height_m * phase.sin()
        } else {
            0.0
        };

        GroundSample {
            height: frame.position.y + extra_height + ripple,
            normal: frame.normal,
            surface,
            props,
            track_pos,
            barrier_half_width: frame.half_width + BARRIER_MARGIN,
        }
    }

    /// Returns staggered 2-by-2 starting grid `(world_pos, yaw)` for grid slot `index` (`0 = pole`).
    pub fn grid_slot(&self, index: usize) -> (DVec3, f64) {
        let s = self.wrap(-14.0 - index as f64 * 8.0);
        let frame = self.frame_at(s);
        let side = if index.is_multiple_of(2) { 1.0 } else { -1.0 };
        let lateral = side * (frame.half_width * 0.42).min(3.0);
        let mut pos = frame.point_at(lateral);
        let ground = self.sample_ground(pos.x, pos.z, Some(self.station_at(s)));
        pos.y = ground.height;
        let yaw = frame.tangent.x.atan2(frame.tangent.y);
        (pos, yaw)
    }

    /// Returns true if `s` lies inside any DRS activation zone.
    pub fn in_drs_zone(&self, s: f64) -> bool {
        self.drs_zones.iter().any(|z| z.contains(self, s))
    }
}

/// Evaluates a closed centripetal Catmull-Rom spline (`alpha = 0.5`) with `samples_per_segment` steps.
fn sample_closed_catmull_rom(pts: &[DVec3], samples_per_segment: usize) -> Vec<DVec3> {
    let n = pts.len();
    let mut out = Vec::with_capacity(n * samples_per_segment);
    for i in 0..n {
        let p0 = pts[(i + n - 1) % n];
        let p1 = pts[i];
        let p2 = pts[(i + 1) % n];
        let p3 = pts[(i + 2) % n];

        let t0 = 0.0_f64;
        let t1 = t0 + p1.distance(p0).max(1e-3).sqrt();
        let t2 = t1 + p2.distance(p1).max(1e-3).sqrt();
        let t3 = t2 + p3.distance(p2).max(1e-3).sqrt();

        for s in 0..samples_per_segment {
            let u = s as f64 / samples_per_segment as f64;
            let t = t1 + u * (t2 - t1);

            let a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0));
            let a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1));
            let a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));

            let b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0));
            let b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));

            let c = b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1));
            out.push(c);
        }
    }
    out
}

fn resample_closed_polyline(points: &[DVec3], half_width: f64) -> Vec<Station> {
    let count = points.len();
    let mut cumulative = Vec::with_capacity(count + 1);
    let mut total = 0.0;
    cumulative.push(0.0);
    for i in 0..count {
        let next = points[(i + 1) % count];
        total += DVec2::new(next.x - points[i].x, next.z - points[i].z).length();
        cumulative.push(total);
    }
    let station_count = (total / STATION_SPACING).round().max(16.0) as usize;
    let scale = total / (station_count as f64 * STATION_SPACING);
    let mut stations = Vec::with_capacity(station_count);
    let mut seg = 0;
    for st in 0..station_count {
        let target = st as f64 * STATION_SPACING * scale;
        while seg + 1 < count && cumulative[seg + 1] < target {
            seg += 1;
        }
        let span = (cumulative[seg + 1] - cumulative[seg]).max(1e-9);
        let t = ((target - cumulative[seg]) / span).clamp(0.0, 1.0);
        let a = points[seg];
        let b = points[(seg + 1) % count];
        stations.push(Station {
            s: st as f64 * STATION_SPACING,
            position: a.lerp(b, t),
            tangent: DVec2::Y,
            normal: DVec3::Y,
            half_width,
            curvature: 0.0,
            kerb_left: false,
            kerb_right: false,
            gravel_left: false,
            gravel_right: false,
        });
    }
    let n = stations.len();
    for i in 0..n {
        let ahead = stations[(i + 2) % n].position;
        let behind = stations[(i + n - 2) % n].position;
        stations[i].tangent = DVec2::new(ahead.x - behind.x, ahead.z - behind.z)
            .normalize_or(DVec2::Y);
    }
    stations
}

/// Auto-detects up to 2 DRS zones on the circuit's longest straights ending in braking corners.
/// Ported from `formula-game/sim/src/drs.rs`.
fn detect_drs_zones(stations: &[Station], racing_line: &RacingLine, length: f64) -> Vec<DrsZone> {
    const STRAIGHT_RATE: f64 = 0.0022;
    const WINDOW: f64 = 20.0;
    const MIN_STRAIGHT: f64 = 320.0;
    const ENTRY: f64 = 45.0;
    const EXIT: f64 = 85.0;
    const DETECTION: f64 = 120.0;
    const MAX_ZONES: usize = 2;

    let count = stations.len();
    let reach = (WINDOW / STATION_SPACING).ceil() as usize;
    if count < reach * 4 {
        return Vec::new();
    }
    let straight: Vec<bool> = (0..count)
        .map(|i| {
            let before = stations[(i + count - reach) % count].tangent;
            let after = stations[(i + reach) % count].tangent;
            let turn = before.angle_to(after).abs();
            turn / (2.0 * reach as f64 * STATION_SPACING) < STRAIGHT_RATE
        })
        .collect();
    let Some(first_bend) = straight.iter().position(|&s| !s) else {
        return Vec::new();
    };
    let mut runs = Vec::new();
    let mut run_start = None;
    for offset in 1..=count {
        let index = (first_bend + offset) % count;
        match (straight[index], run_start) {
            (true, None) => run_start = Some(offset),
            (false, Some(start)) => {
                runs.push((start, offset - start));
                run_start = None;
            }
            _ => {}
        }
    }

    let wrap = |s: f64| s.rem_euclid(length);
    let mut candidates: Vec<(f64, f64)> = runs
        .into_iter()
        .map(|(start, len)| {
            (
                wrap((first_bend + start) as f64 * STATION_SPACING),
                len as f64 * STATION_SPACING,
            )
        })
        .filter(|&(start, len)| {
            if len < MIN_STRAIGHT {
                return false;
            }
            // Confirm a braking corner follows the straight.
            let end_idx = (wrap(start + len) / STATION_SPACING) as usize % count;
            (0..80).any(|k| racing_line.curvature[(end_idx + k) % count].abs() >= 1.0 / 110.0)
        })
        .collect();

    candidates.sort_by(|a, b| b.1.total_cmp(&a.1));
    candidates.truncate(MAX_ZONES);
    let mut zones: Vec<DrsZone> = candidates
        .into_iter()
        .map(|(start, len)| DrsZone {
            detection: wrap(start + ENTRY - DETECTION),
            start: wrap(start + ENTRY),
            end: wrap(start + len - EXIT),
        })
        .collect();
    zones.sort_by(|a, b| a.start.total_cmp(&b.start));
    zones
}

/// Per-car sector, lap, and live lap-delta timing state.
#[derive(Clone, Debug)]
pub struct LapTiming {
    /// Cumulative race distance (`laps * length + lap_s`; negative while behind the start line on the grid).
    pub distance: f64,
    pub laps_completed: u32,
    pub lap_start_time: f64,
    pub current_lap_time: f64,
    pub last_lap: Option<f64>,
    pub best_lap: Option<f64>,
    pub current_sector: usize,
    pub sector_start_time: f64,
    pub sector_times: [Option<f64>; SECTORS],
    pub best_sectors: [Option<f64>; SECTORS],
    /// Live delta vs personal best lap at current distance `s` (seconds; negative = faster).
    pub live_delta: Option<f64>,
    pub finish_time: Option<f64>,
    /// Recorded elapsed lap time at each station during the current lap.
    current_trace: Vec<f64>,
    /// Recorded elapsed lap time at each station during the best completed lap.
    best_trace: Option<Vec<f64>>,
    last_trace_station: usize,
}

impl LapTiming {
    pub fn new(station_count: usize, initial_distance: f64) -> Self {
        Self {
            distance: initial_distance,
            laps_completed: 0,
            lap_start_time: 0.0,
            current_lap_time: 0.0,
            last_lap: None,
            best_lap: None,
            current_sector: 0,
            sector_start_time: 0.0,
            sector_times: [None; SECTORS],
            best_sectors: [None; SECTORS],
            live_delta: None,
            finish_time: None,
            current_trace: vec![f64::NAN; station_count],
            best_trace: None,
            last_trace_station: 0,
        }
    }

    pub fn reset_for_lights_out(&mut self, race_time: f64) {
        self.lap_start_time = race_time;
        self.sector_start_time = race_time;
        self.current_lap_time = 0.0;
        self.current_trace.fill(f64::NAN);
    }

    /// Updates distance, sector splits, lap completion, and continuous live lap delta.
    /// Returns `Some(completed_lap_time)` when a new lap is completed.
    pub fn update(
        &mut self,
        track: &Track,
        car_s: f64,
        race_time: f64,
        racing: bool,
        total_laps: u32,
    ) -> Option<f64> {
        let lap_s = self.distance.rem_euclid(track.length);
        let ds = track.delta(lap_s, car_s);
        if ds.abs() < 45.0 {
            self.distance += ds;
        }
        if !racing || self.finish_time.is_some() {
            return None;
        }

        self.current_lap_time = (race_time - self.lap_start_time).max(0.0);

        // Record elapsed time at stations passed on this lap for live delta calculations.
        if self.distance >= 0.0 {
            let st = track.station_at(car_s);
            if st < self.current_trace.len() {
                if self.current_trace[st].is_nan() {
                    self.current_trace[st] = self.current_lap_time;
                }
                // Fill any skipped station when moving > 2m in one update or across frames.
                let count = self.current_trace.len();
                let step_fwd = (st + count - self.last_trace_station) % count;
                if step_fwd > 1 && step_fwd < 15 {
                    let prev_t = self.current_trace[self.last_trace_station];
                    if prev_t.is_finite() {
                        for k in 1..step_fwd {
                            let idx = (self.last_trace_station + k) % count;
                            let frac = k as f64 / step_fwd as f64;
                            self.current_trace[idx] = prev_t + (self.current_lap_time - prev_t) * frac;
                        }
                    }
                }
                self.last_trace_station = st;
            }

            if let Some(best) = &self.best_trace {
                let ref_t = best[st];
                if ref_t.is_finite() {
                    self.live_delta = Some(self.current_lap_time - ref_t);
                }
            }
        }

        let laps = if self.distance < 0.0 {
            0
        } else {
            (self.distance / track.length) as u32
        };

        let sector_len = track.length / SECTORS as f64;
        let sector = ((self.distance.max(0.0) % track.length) / sector_len) as usize;
        let sector = sector.min(SECTORS - 1);

        if laps > self.laps_completed || sector != self.current_sector {
            let sector_time = (race_time - self.sector_start_time).max(0.0);
            let finished = self.current_sector;
            if self.distance > 0.0 && (laps > self.laps_completed || sector > finished) {
                self.sector_times[finished] = Some(sector_time);
                if self.best_sectors[finished].is_none_or(|b| sector_time < b) {
                    self.best_sectors[finished] = Some(sector_time);
                }
            }
            self.current_sector = sector;
            self.sector_start_time = race_time;
        }

        if laps > self.laps_completed {
            let lap_time = (race_time - self.lap_start_time).max(0.0);
            self.laps_completed = laps;
            self.lap_start_time = race_time;
            self.current_lap_time = 0.0;
            self.last_lap = Some(lap_time);
            if self.best_lap.is_none_or(|b| lap_time < b) {
                self.best_lap = Some(lap_time);
                self.best_trace = Some(self.current_trace.clone());
            }
            self.current_trace.fill(f64::NAN);
            self.sector_times = [None; SECTORS];
            if laps >= total_laps {
                self.finish_time = Some(race_time);
            }
            return Some(lap_time);
        }

        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_gp_track_is_valid_non_self_intersecting_with_drs_zones() {
        let track = Track::default_gp();
        assert!(track.length > 2500.0 && track.length < 5500.0, "len={}", track.length);
        assert!(
            !track.drs_zones.is_empty(),
            "GP circuit should detect at least one DRS zone"
        );

        // Ensure no non-adjacent track stations overlap each other.
        let n = track.stations.len();
        for i in (0..n).step_by(4) {
            let pi = DVec2::new(track.stations[i].position.x, track.stations[i].position.z);
            for j in ((i + 30)..n).step_by(4) {
                let wrap_dist = (j - i).min(n - (j - i));
                if wrap_dist < 35 {
                    continue;
                }
                let pj = DVec2::new(track.stations[j].position.x, track.stations[j].position.z);
                let dist = pi.distance(pj);
                assert!(
                    dist > 28.0,
                    "track stations {i} and {j} come too close ({dist:.1} m)"
                );
            }
        }
    }

    #[test]
    fn ground_sampling_reports_all_surface_zones_accurately() {
        let track = Track::default_gp();
        // Find a station that has both kerb and gravel on one side.
        let st = track
            .stations
            .iter()
            .find(|s| s.kerb_left && s.gravel_left)
            .expect("circuit has corners with kerb and gravel");
        let p_asphalt = st.point_at(0.0);
        let p_kerb = st.point_at(st.half_width + 0.5);
        let p_runoff = st.point_at(st.half_width + KERB_WIDTH + 0.8);
        let p_gravel = st.point_at(st.half_width + KERB_WIDTH + RUNOFF_WIDTH + 2.0);

        assert_eq!(track.sample_ground(p_asphalt.x, p_asphalt.z, None).surface, SurfaceKind::Asphalt);
        assert_eq!(track.sample_ground(p_kerb.x, p_kerb.z, None).surface, SurfaceKind::Kerb);
        assert_eq!(track.sample_ground(p_runoff.x, p_runoff.z, None).surface, SurfaceKind::Runoff);
        assert_eq!(track.sample_ground(p_gravel.x, p_gravel.z, None).surface, SurfaceKind::Gravel);

        // Straight has grass outside run-off.
        let straight = &track.stations[5];
        let p_grass = straight.point_at(straight.half_width + KERB_WIDTH + RUNOFF_WIDTH + 2.0);
        assert_eq!(track.sample_ground(p_grass.x, p_grass.z, None).surface, SurfaceKind::Grass);
    }
}
