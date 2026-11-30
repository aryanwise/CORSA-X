//! 500 Hz 6-DOF vehicle dynamics solver ported from `librecorsa`'s vehicle physics math
//! combined with `formula-game`'s slipstream/dirty-air and DRS mechanics.
//!
//! Coordinate frame (right-handed, Y-up):
//! - `+X` = car left
//! - `+Y` = up
//! - `+Z` = car forward
//!
//! Wheel indexing: `0 = FL`, `1 = FR`, `2 = RL`, `3 = RR`.

use crate::track::{
    surface_drag_n, GroundSample, PerformanceEnvelope, SurfaceKind, Track, TrackPosition,
};
use glam::{DQuat, DVec2, DVec3};
use std::f64::consts::{PI, TAU};

/// Fixed physics simulation rate (Hz).
pub const PHYSICS_HZ: f64 = 500.0;
/// Outer physics timestep (seconds, 2 ms).
pub const FIXED_DT: f64 = 1.0 / PHYSICS_HZ;
/// Internal rigid-body & suspension substeps per 500 Hz tick (4 × 2 kHz, matching `librecorsa`).
pub const SUBSTEPS: usize = 4;

const GRAVITY: f64 = 9.81;
const AIR_DENSITY: f64 = 1.225;
const RPM_TO_RADS: f64 = PI / 30.0;
const RADS_TO_RPM: f64 = 30.0 / PI;
const DEG_TO_RAD: f64 = PI / 180.0;

// ---------------------------------------------------------------------------
// LC26 Open-Wheel Chassis & Suspension Constants (ported from `lc26-data.ts`)
// ---------------------------------------------------------------------------

pub const TOTAL_MASS_KG: f64 = 798.0; // 768 kg dry + 30 kg race fuel
pub const UNSPRUNG_MASS_FRONT_KG: f64 = 13.0;
pub const UNSPRUNG_MASS_REAR_KG: f64 = 15.0;
pub const SPRUNG_MASS_KG: f64 =
    TOTAL_MASS_KG - 2.0 * UNSPRUNG_MASS_FRONT_KG - 2.0 * UNSPRUNG_MASS_REAR_KG;

pub const WHEELBASE_M: f64 = 3.40;
pub const FRONT_WEIGHT_FRACTION: f64 = 0.454;
pub const CG_TO_FRONT_M: f64 = WHEELBASE_M * (1.0 - FRONT_WEIGHT_FRACTION); // 1.8564 m
pub const CG_TO_REAR_M: f64 = WHEELBASE_M * FRONT_WEIGHT_FRACTION; // 1.5436 m
pub const TRACK_FRONT_M: f64 = 1.60;
pub const TRACK_REAR_M: f64 = 1.55;
pub const CG_HEIGHT_M: f64 = 0.31;

/// Principal moments of inertia in body frame (kg·m²): pitch (X), yaw (Y), roll (Z).
const INERTIA_BODY: DVec3 = DVec3::new(895.0, 920.0, 210.0);

/// Maximum front road-wheel steering angle (rad, ~20.5°).
pub const MAX_STEER_RAD: f64 = 0.36;

/// 8-speed sequential gearbox ratios + reverse + final drive (from `LC26_DRIVETRAIN`).
pub const GEAR_RATIOS: [f64; 8] = [
    2.9688, 2.3978, 2.0334, 1.7155, 1.4800, 1.2800, 1.1111, 0.9667,
];
pub const REVERSE_RATIO: f64 = -4.5;
pub const FINAL_DRIVE: f64 = 4.35;
pub const DRIVELINE_EFFICIENCY: f64 = 0.94;
pub const ENGINE_INERTIA: f64 = 0.06;

pub const IDLE_RPM: f64 = 4_000.0;
pub const AUTO_UPSHIFT_RPM: f64 = 12_150.0;
pub const AUTO_DOWNSHIFT_RPM: f64 = 8_100.0;
pub const LIMITER_RPM: f64 = 12_650.0;
pub const REDLINE_RPM: f64 = 13_200.0;

pub const DEFAULT_BRAKE_BIAS: f64 = 0.56;
pub const MAX_BRAKE_TORQUE_NM: f64 = 6_600.0;

/// Smooth DRS flap actuation time (seconds).
pub const DRS_TRANSITION_S: f64 = 0.20;

// ---------------------------------------------------------------------------
// LUT helper & LC26 Power Unit / Thermal Curves
// ---------------------------------------------------------------------------

fn eval_lut(pts: &[(f64, f64)], x: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    if x <= pts[0].0 {
        return pts[0].1;
    }
    let last = pts.len() - 1;
    if x >= pts[last].0 {
        return pts[last].1;
    }
    for i in 0..last {
        if x <= pts[i + 1].0 {
            let t = (x - pts[i].0) / (pts[i + 1].0 - pts[i].0).max(1e-9);
            return pts[i].1 + (pts[i + 1].1 - pts[i].1) * t;
        }
    }
    pts[last].1
}

/// LC26 naturally-aspirated ICE base torque curve (rpm -> Nm), multiplied by `(1 + boost)`.
const ICE_TORQUE_CURVE: &[(f64, f64)] = &[
    (0.0, 105.6),
    (2000.0, 105.6),
    (3740.0, 110.9),
    (4500.0, 115.3),
    (5300.0, 128.5),
    (6960.0, 132.0),
    (8500.0, 137.3),
    (11500.0, 140.8),
    (12500.0, 140.8),
    (13500.0, 136.0),
    (14500.0, 122.0),
    (15500.0, 52.0),
    (16000.0, 0.0),
];

/// Turbo boost target vs rpm (bar, ported from `LC26_ENGINE.boostCurve`).
const TURBO_BOOST_CURVE: &[(f64, f64)] = &[
    (0.0, 0.0),
    (4000.0, 0.2),
    (4500.0, 0.95),
    (5500.0, 1.60),
    (6000.0, 1.85),
    (7000.0, 2.20),
    (10500.0, 2.20),
    (12000.0, 2.00),
    (13000.0, 1.55),
    (16000.0, 1.00),
];

/// Closed-throttle engine braking torque (rpm -> Nm, negative = braking).
const COAST_TORQUE_CURVE: &[(f64, f64)] = &[(0.0, 0.0), (3000.0, -5.0), (15000.0, -48.0)];

/// MGU-K hybrid deploy torque curve (rpm -> Nm, capped by FIA 2026 power taper).
const ERS_TORQUE_CURVE: &[(f64, f64)] = &[
    (500.0, 620.0),
    (6000.0, 620.0),
    (7000.0, 540.0),
    (8500.0, 445.0),
    (10000.0, 390.0),
    (11500.0, 360.0),
    (12500.0, 345.0),
    (14000.0, 290.0),
    (15500.0, 220.0),
];

/// Soft slick thermal grip curve (°C -> grip multiplier, from `LC26_TYRES.soft`).
const THERMAL_GRIP_CURVE: &[(f64, f64)] = &[
    (0.0, 0.75),
    (20.0, 0.80),
    (40.0, 0.85),
    (60.0, 0.91),
    (85.0, 0.985),
    (95.0, 1.00),
    (115.0, 1.00),
    (135.0, 0.97),
    (165.0, 0.94),
    (210.0, 0.88),
    (280.0, 0.68),
];

/// Floor ground-effect multiplier vs floor ride height (metres).
const FLOOR_GH_CURVE: &[(f64, f64)] = &[
    (0.005, 0.65),
    (0.020, 0.92),
    (0.036, 1.03),
    (0.050, 1.00),
    (0.075, 0.90),
    (0.110, 0.76),
    (0.200, 0.55),
];

// ---------------------------------------------------------------------------
// Pacejka Magic Formula Tyre Spec & Fitting (ported from `ac-tyre.ts`)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct MagicFormulaShape {
    b: f64,
    c: f64,
    e: f64,
}

fn magic_formula(x: f64, m: MagicFormulaShape) -> f64 {
    let bx = m.b * x;
    (m.c * (bx - m.e * (bx - bx.atan())).atan()).sin()
}

/// Fits Pacejka `(B, C, E)` with slope `2.0` at zero slip, peak `1.0` at `x = 1.0`,
/// decaying to `falloff_level` at `x = 3.0` (exact port of `ac-tyre.ts::fitMagicFormula`).
fn fit_magic_formula(falloff_level: f64) -> MagicFormulaShape {
    const MF_SLOPE: f64 = 2.0;
    const MF_FALLOFF_AT: f64 = 3.0;
    let shape = |c: f64| -> MagicFormulaShape {
        let b = MF_SLOPE / c;
        let phi = (PI / (2.0 * c)).tan();
        let e = (b - phi) / (b - b.atan());
        MagicFormulaShape { b, c, e }
    };
    let mut lo = 1.3;
    let mut hi = 1.95;
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if magic_formula(MF_FALLOFF_AT, shape(mid)) > falloff_level {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    shape(0.5 * (lo + hi))
}

#[derive(Clone, Copy, Debug)]
struct TyreSpec {
    radius: f64,
    vertical_rate: f64,
    vertical_damp: f64,
    dy_ref: f64,
    dx_ref: f64,
    ls_exp_y: f64,
    ls_exp_x: f64,
    fz0: f64,
    tan_peak_angle: f64,
    peak_slip_ratio: f64,
    relaxation_len: f64,
    speed_sensitivity: f64,
    rolling_resistance: f64,
    angular_inertia: f64,
    mf: MagicFormulaShape,
}

impl TyreSpec {
    fn front() -> Self {
        Self {
            radius: 0.360,
            vertical_rate: 332_218.0,
            vertical_damp: 1_367.0,
            dy_ref: 1.8557,
            dx_ref: 1.9633,
            ls_exp_y: 0.8943,
            ls_exp_x: 0.9293,
            fz0: 3_930.0,
            tan_peak_angle: (6.713 * DEG_TO_RAD).tan(),
            peak_slip_ratio: 0.1005,
            relaxation_len: 0.14,
            speed_sensitivity: 0.002,
            rolling_resistance: 0.011,
            angular_inertia: 1.15,
            mf: fit_magic_formula(0.81),
        }
    }

    fn rear() -> Self {
        Self {
            radius: 0.358,
            vertical_rate: 364_491.0,
            vertical_damp: 1_500.0,
            dy_ref: 1.9311,
            dx_ref: 2.0420,
            ls_exp_y: 0.9125,
            ls_exp_x: 0.9445,
            fz0: 4_080.0,
            tan_peak_angle: (6.537 * DEG_TO_RAD).tan(),
            peak_slip_ratio: 0.1005,
            relaxation_len: 0.16,
            speed_sensitivity: 0.002,
            rolling_resistance: 0.011,
            angular_inertia: 1.45,
            mf: fit_magic_formula(0.81),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct AxleSuspensionSpec {
    spring_rate: f64,
    progressive_rate: f64,
    bump_stop_travel: f64,
    bump_stop_rate: f64,
    droop_travel: f64,
    bump_slow: f64,
    bump_fast: f64,
    rebound_slow: f64,
    rebound_fast: f64,
    bump_knee: f64,
    rebound_knee: f64,
    arb_rate: f64,
    heave_rate: f64,
    heave_damp: f64,
    unsprung_mass: f64,
    static_camber_rad: f64,
}

impl AxleSuspensionSpec {
    fn front() -> Self {
        Self {
            spring_rate: 200_000.0,
            progressive_rate: 25_000.0,
            bump_stop_travel: 0.038,
            bump_stop_rate: 260_000.0,
            droop_travel: 0.025,
            bump_slow: 2_600.0,
            bump_fast: 1_900.0,
            rebound_slow: 4_800.0,
            rebound_fast: 3_900.0,
            bump_knee: 0.05,
            rebound_knee: 0.12,
            arb_rate: 64_000.0,
            heave_rate: 55_000.0,
            heave_damp: 6_500.0,
            unsprung_mass: UNSPRUNG_MASS_FRONT_KG,
            static_camber_rad: -2.6 * DEG_TO_RAD,
        }
    }

    fn rear() -> Self {
        Self {
            spring_rate: 185_000.0,
            progressive_rate: 20_000.0,
            bump_stop_travel: 0.046,
            bump_stop_rate: 260_000.0,
            droop_travel: 0.032,
            bump_slow: 3_100.0,
            bump_fast: 2_300.0,
            rebound_slow: 5_600.0,
            rebound_fast: 4_600.0,
            bump_knee: 0.05,
            rebound_knee: 0.12,
            arb_rate: 22_000.0,
            heave_rate: 48_000.0,
            heave_damp: 7_200.0,
            unsprung_mass: UNSPRUNG_MASS_REAR_KG,
            static_camber_rad: -1.1 * DEG_TO_RAD,
        }
    }

    fn damper_force(&self, v: f64) -> f64 {
        if v >= 0.0 {
            self.bump_slow * v.min(self.bump_knee) + self.bump_fast * (v - self.bump_knee).max(0.0)
        } else {
            let av = -v;
            -(self.rebound_slow * av.min(self.rebound_knee)
                + self.rebound_fast * (av - self.rebound_knee).max(0.0))
        }
    }
}

// ---------------------------------------------------------------------------
// Public Input, Aero Wake, Pose & Wheel State Types
// ---------------------------------------------------------------------------

/// Driver commands consumed on each 500 Hz tick (shared by player and AI).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CarInput {
    /// Steering in `-1.0..=1.0`, positive = steer LEFT (`+X`).
    pub steer: f64,
    /// Accelerator pedal `0.0..=1.0`.
    pub throttle: f64,
    /// Brake pedal `0.0..=1.0`.
    pub brake: f64,
    /// One-shot upshift trigger.
    pub shift_up: bool,
    /// One-shot downshift trigger.
    pub shift_down: bool,
    /// One-shot DRS toggle button (`Space`).
    pub drs_toggle: bool,
    /// Explicit DRS target for AI (`Some(true)` to open in zone, `Some(false)` to close).
    pub drs_request: Option<bool>,
}

/// Car-to-car aerodynamic wake effects (slipstream drag reduction + dirty-air downforce loss).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AeroInfluence {
    pub drag_scale: f64,
    pub front_downforce_scale: f64,
    pub rear_downforce_scale: f64,
}

impl Default for AeroInfluence {
    fn default() -> Self {
        Self {
            drag_scale: 1.0,
            front_downforce_scale: 1.0,
            rear_downforce_scale: 1.0,
        }
    }
}

impl AeroInfluence {
    pub fn slipstream(&self) -> f64 {
        (1.0 - self.drag_scale).max(0.0)
    }
    pub fn dirty_air(&self) -> f64 {
        (1.0 - self.front_downforce_scale).max(0.0)
    }
}

/// Summary aerodynamic coefficients derived from `aero_wing_angle` (`0.0..=1.0`).
#[derive(Clone, Copy, Debug)]
pub struct AeroSetupSummary {
    pub cl_a_front: f64,
    pub cl_a_rear: f64,
    pub cd_a: f64,
    pub drs_cd_a: f64,
    pub estimated_top_speed_kmh: f64,
    pub downforce_250_kn: f64,
}

/// Computes live aerodynamic figures for a given `aero_wing_angle` (`0.0..=1.0`).
pub fn aero_setup_summary(wing_angle: f32) -> AeroSetupSummary {
    let w = (wing_angle as f64).clamp(0.0, 1.0);
    let floor_cl_a = 2.25;
    let front_wing_cl = 0.62 + 1.05 * w;
    let rear_wing_cl = 0.66 + 1.15 * w;
    let cl_a_front = floor_cl_a * 0.47 + front_wing_cl;
    let cl_a_rear = floor_cl_a * 0.53 + rear_wing_cl;
    let cd_body = 0.64;
    let cd_front = 0.11 + 0.15 * w;
    let cd_rear = 0.24 + 0.34 * w;
    let cd_a = cd_body + cd_front + cd_rear;
    let drs_cd_a = cd_body + cd_front + cd_rear * 0.36;

    // Steady-state power balance around 615 kW net at high speed.
    let v_top = (615_000.0 / (0.5 * AIR_DENSITY * cd_a)).cbrt();
    let v250 = 250.0 / 3.6;
    let df_250 = 0.5 * AIR_DENSITY * (cl_a_front + cl_a_rear) * v250 * v250 / 1000.0;

    AeroSetupSummary {
        cl_a_front,
        cl_a_rear,
        cd_a,
        drs_cd_a,
        estimated_top_speed_kmh: v_top * 3.6,
        downforce_250_kn: df_250,
    }
}

/// Per-wheel physical & telemetry state.
#[derive(Clone, Copy, Debug)]
pub struct WheelState {
    pub is_front: bool,
    pub is_left: bool,
    /// Hardpoint position in car body frame (m).
    pub hardpoint: DVec3,
    pub static_hub_dist: f64,
    pub spring_preload: f64,
    /// World vertical position and velocity of unsprung hub.
    pub hub_y: f64,
    pub hub_vy: f64,
    /// Suspension compression from static equilibrium (m, + = bump).
    pub compression: f64,
    pub compression_vel: f64,
    pub suspension_force: f64,
    /// Tyre radial deflection (m) & normal load (N).
    pub deflection: f64,
    pub fz: f64,
    pub fx: f64,
    pub fy: f64,
    /// Wheel spin speed (rad/s) and accumulated visual spin angle (rad).
    pub omega: f64,
    pub rotation_rad: f64,
    /// Steer angle of this road wheel (rad, + = left).
    pub steer_rad: f64,
    /// Relaxation-length carcass deflections (m).
    pub defl_x: f64,
    pub defl_y: f64,
    /// Current longitudinal slip ratio & lateral slip angle (rad).
    pub slip_ratio: f64,
    pub slip_angle_rad: f64,
    /// Combined normalized slip (`1.0` = grip peak).
    pub norm_slip: f64,
    /// 2-node thermal model (°C) and resulting thermal grip multiplier.
    pub surface_temp_c: f64,
    pub core_temp_c: f64,
    pub thermal_grip: f64,
    /// Latest slip dissipation power (W), averaged over substeps for thermal integration.
    pub slip_power_w: f64,
    /// Ground surface currently beneath this wheel.
    pub surface: SurfaceKind,
    pub surface_friction: f64,
    pub surface_roughness: f64,
    pub ground_height: f64,
    pub grounded: bool,
}

/// Interpolatable pose snapshot used by the Bevy renderer to decouple 500 Hz `FixedUpdate`
/// from high-FPS `Update` rendering.
#[derive(Clone, Copy, Debug)]
pub struct CarPose {
    pub position: DVec3,
    pub orientation: DQuat,
    pub wheel_steer: [f64; 4],
    pub wheel_rotation: [f64; 4],
    pub wheel_compression: [f64; 4],
    pub drs_flap: f64,
}

impl CarPose {
    pub fn lerp(&self, next: &Self, t: f64) -> Self {
        let t = t.clamp(0.0, 1.0);
        let angle_lerp = |a: f64, b: f64| -> f64 { a + ((b - a + PI).rem_euclid(TAU) - PI) * t };
        Self {
            position: self.position.lerp(next.position, t),
            orientation: self.orientation.slerp(next.orientation, t),
            wheel_steer: std::array::from_fn(|i| {
                self.wheel_steer[i] + (next.wheel_steer[i] - self.wheel_steer[i]) * t
            }),
            wheel_rotation: std::array::from_fn(|i| {
                angle_lerp(self.wheel_rotation[i], next.wheel_rotation[i])
            }),
            wheel_compression: std::array::from_fn(|i| {
                self.wheel_compression[i]
                    + (next.wheel_compression[i] - self.wheel_compression[i]) * t
            }),
            drs_flap: self.drs_flap + (next.drs_flap - self.drs_flap) * t,
        }
    }
}

/// Full 6-DOF vehicle physics state for one open-wheel car.
#[derive(Clone, Debug)]
pub struct CarPhysics {
    // 6-DOF rigid body state (world frame)
    pub position: DVec3,
    pub velocity: DVec3,
    pub orientation: DQuat,
    pub angular_velocity: DVec3,

    // Cached body-frame axes
    pub right_left_x: DVec3, // +X left
    pub up_y: DVec3,         // +Y up
    pub forward_z: DVec3,    // +Z forward

    // 4 wheels: [FL, FR, RL, RR]
    pub wheels: [WheelState; 4],

    // Setup parameters
    /// Wing angle setup (`0.0..=1.0`, live-editable from Team Garage).
    pub aero_wing_angle: f32,
    /// Front brake bias fraction (`0.48..=0.66`, default `0.56`).
    pub brake_bias: f64,
    /// Automatic vs manual sequential transmission (`M` key toggles for player).
    pub auto_gearbox: bool,
    /// Gentle electronic ABS / TC modulation for clean keyboard & AI driving.
    pub electronic_assists: bool,

    // Powertrain & gearbox
    /// Current gear: `-1 = R`, `0 = N`, `1..=8 = forward gears`.
    pub gear: i32,
    pub engine_omega: f64,
    pub turbo_boost: f64,
    pub clutch_engagement: f64,
    pub shift_timer: f64,
    pub since_upshift: f64,
    pub since_downshift: f64,

    // Aerodynamics & DRS
    pub drs_open: bool,
    pub drs_flap: f64,
    pub in_drs_zone: bool,
    pub aero_influence: AeroInfluence,
    pub downforce_n: f64,
    pub drag_n: f64,

    // Track projection & driver telemetry
    pub track_pos: TrackPosition,
    pub steer_input: f64,
    pub throttle_input: f64,
    pub brake_input: f64,
    pub lon_g: f64,
    pub lat_g: f64,

    // Internal specs
    front_tyre: TyreSpec,
    rear_tyre: TyreSpec,
    front_susp: AxleSuspensionSpec,
    rear_susp: AxleSuspensionSpec,
}

impl CarPhysics {
    /// Spawns a car at world `(pos, yaw)` and settles its suspension cleanly onto the track.
    pub fn new(
        track: &Track,
        ground_pos: DVec3,
        yaw: f64,
        aero_wing_angle: f32,
        auto_gearbox: bool,
    ) -> Self {
        let front_tyre = TyreSpec::front();
        let rear_tyre = TyreSpec::rear();
        let front_susp = AxleSuspensionSpec::front();
        let rear_susp = AxleSuspensionSpec::rear();

        let orientation = DQuat::from_rotation_y(yaw);
        let position = DVec3::new(ground_pos.x, ground_pos.y + CG_HEIGHT_M, ground_pos.z);

        let make_wheel = |idx: usize| -> WheelState {
            let is_front = idx < 2;
            let is_left = idx.is_multiple_of(2);
            let x = if is_left { 1.0 } else { -1.0 }
                * 0.5
                * if is_front { TRACK_FRONT_M } else { TRACK_REAR_M };
            let z = if is_front {
                CG_TO_FRONT_M
            } else {
                -CG_TO_REAR_M
            };
            let tyre = if is_front { &front_tyre } else { &rear_tyre };
            let susp = if is_front { &front_susp } else { &rear_susp };
            let static_fz = 0.5
                * TOTAL_MASS_KG
                * GRAVITY
                * if is_front {
                    FRONT_WEIGHT_FRACTION
                } else {
                    1.0 - FRONT_WEIGHT_FRACTION
                };
            let tyre_deflection = static_fz / tyre.vertical_rate;
            let hub_y = ground_pos.y + tyre.radius - tyre_deflection;
            let static_hub_dist = (ground_pos.y + CG_HEIGHT_M) - hub_y;
            let sprung_corner_load = (static_fz - susp.unsprung_mass * GRAVITY).max(0.0);
            let spring_preload = sprung_corner_load / susp.spring_rate;

            WheelState {
                is_front,
                is_left,
                hardpoint: DVec3::new(x, 0.0, z),
                static_hub_dist,
                spring_preload,
                hub_y,
                hub_vy: 0.0,
                compression: 0.0,
                compression_vel: 0.0,
                suspension_force: sprung_corner_load,
                deflection: tyre_deflection,
                fz: static_fz,
                fx: 0.0,
                fy: 0.0,
                omega: 0.0,
                rotation_rad: 0.0,
                steer_rad: 0.0,
                defl_x: 0.0,
                defl_y: 0.0,
                slip_ratio: 0.0,
                slip_angle_rad: 0.0,
                norm_slip: 0.0,
                surface_temp_c: 92.0, // Warm off tyre blankets
                core_temp_c: 90.0,
                thermal_grip: 1.0,
                slip_power_w: 0.0,
                surface: SurfaceKind::Asphalt,
                surface_friction: 1.0,
                surface_roughness: 0.0,
                ground_height: ground_pos.y,
                grounded: true,
            }
        };

        let mut car = Self {
            position,
            velocity: DVec3::ZERO,
            orientation,
            angular_velocity: DVec3::ZERO,
            right_left_x: DVec3::X,
            up_y: DVec3::Y,
            forward_z: DVec3::Z,
            wheels: [make_wheel(0), make_wheel(1), make_wheel(2), make_wheel(3)],
            aero_wing_angle: aero_wing_angle.clamp(0.0, 1.0),
            brake_bias: DEFAULT_BRAKE_BIAS,
            auto_gearbox,
            electronic_assists: true,
            gear: 1,
            engine_omega: IDLE_RPM * RPM_TO_RADS,
            turbo_boost: 0.0,
            clutch_engagement: 0.0,
            shift_timer: 0.0,
            since_upshift: 10.0,
            since_downshift: 10.0,
            drs_open: false,
            drs_flap: 0.0,
            in_drs_zone: false,
            aero_influence: AeroInfluence::default(),
            downforce_n: 0.0,
            drag_n: 0.0,
            track_pos: track.project(position, None),
            steer_input: 0.0,
            throttle_input: 0.0,
            brake_input: 0.0,
            lon_g: 0.0,
            lat_g: 0.0,
            front_tyre,
            rear_tyre,
            front_susp,
            rear_susp,
        };
        car.update_basis();
        car.settle_on_ground(track);
        car
    }

    /// Runs a short pinned vertical settle so all 4 corners begin in exact static equilibrium.
    fn settle_on_ground(&mut self, track: &Track) {
        let hold = CarInput {
            brake: 1.0,
            ..Default::default()
        };
        let target_x = self.position.x;
        let target_z = self.position.z;
        for _ in 0..80 {
            self.step(&hold, track, AeroInfluence::default(), FIXED_DT);
            self.position.x = target_x;
            self.position.z = target_z;
            self.velocity.x = 0.0;
            self.velocity.z = 0.0;
            self.angular_velocity.y = 0.0;
        }
        self.velocity = DVec3::ZERO;
        self.angular_velocity = DVec3::ZERO;
        for w in &mut self.wheels {
            w.omega = 0.0;
            w.defl_x = 0.0;
            w.defl_y = 0.0;
        }
        self.lon_g = 0.0;
        self.lat_g = 0.0;
    }

    pub fn update_basis(&mut self) {
        self.right_left_x = self.orientation * DVec3::X;
        self.up_y = self.orientation * DVec3::Y;
        self.forward_z = self.orientation * DVec3::Z;
    }

    pub fn pose(&self) -> CarPose {
        CarPose {
            position: self.position,
            orientation: self.orientation,
            wheel_steer: std::array::from_fn(|i| self.wheels[i].steer_rad),
            wheel_rotation: std::array::from_fn(|i| self.wheels[i].rotation_rad),
            wheel_compression: std::array::from_fn(|i| self.wheels[i].compression),
            drs_flap: self.drs_flap,
        }
    }

    pub fn speed_ms(&self) -> f64 {
        self.velocity.length()
    }

    pub fn speed_kmh(&self) -> f64 {
        self.speed_ms() * 3.6
    }

    pub fn forward_speed_ms(&self) -> f64 {
        self.velocity.dot(self.forward_z)
    }

    pub fn rpm(&self) -> f64 {
        self.engine_omega * RADS_TO_RPM
    }

    /// World-space heading yaw (rad, `atan2(forward.x, forward.z)`).
    pub fn yaw(&self) -> f64 {
        self.forward_z.x.atan2(self.forward_z.z)
    }

    pub fn forward_2d(&self) -> DVec2 {
        DVec2::new(self.forward_z.x, self.forward_z.z).normalize_or(DVec2::Y)
    }

    pub fn left_2d(&self) -> DVec2 {
        DVec2::new(self.forward_z.z, -self.forward_z.x).normalize_or(DVec2::X)
    }

    /// Speed-sensitive road-wheel steering authority limit (rad).
    /// Full lock in low-speed hairpins, progressively refined at 250–340 km/h.
    pub fn steer_limit(&self, speed_ms: f64) -> f64 {
        let t = ((speed_ms - 18.0) / 72.0).clamp(0.0, 1.0);
        let smooth = t * t * (3.0 - 2.0 * t);
        MAX_STEER_RAD * (1.0 - 0.72 * smooth)
    }

    /// Builds a `PerformanceEnvelope` matching this car's current `aero_wing_angle` for AI planning.
    pub fn performance_envelope(&self) -> PerformanceEnvelope {
        let aero = aero_setup_summary(self.aero_wing_angle);
        PerformanceEnvelope {
            mass: TOTAL_MASS_KG,
            grip: 1.72,
            lift_area: aero.cl_a_front + aero.cl_a_rear,
            drag_area: aero.cd_a,
            power: 600_000.0,
            brake_fraction: 0.90,
            load_sensitivity: 0.08,
        }
    }

    /// Returns the worst / most salient surface among the 4 tyres for HUD display.
    pub fn dominant_surface(&self) -> SurfaceKind {
        let priority = |s: SurfaceKind| -> u8 {
            match s {
                SurfaceKind::Gravel => 4,
                SurfaceKind::Grass => 3,
                SurfaceKind::Kerb => 2,
                SurfaceKind::Runoff => 1,
                SurfaceKind::Asphalt => 0,
            }
        };
        self.wheels
            .iter()
            .map(|w| w.surface)
            .max_by_key(|&s| priority(s))
            .unwrap_or(SurfaceKind::Asphalt)
    }

    /// Collision circles in horizontal XZ world coordinates `(center, radius)` for car/wall contacts.
    pub fn collision_circles(&self) -> [(DVec2, f64); 3] {
        let c = DVec2::new(self.position.x, self.position.z);
        let fwd = self.forward_2d();
        [
            (c + fwd * 1.55, 0.88),
            (c, 0.94),
            (c - fwd * 1.55, 0.90),
        ]
    }

    /// Advances the car by one 500 Hz physics tick (`dt = 0.002 s`), running `SUBSTEPS` (2 kHz)
    /// rigid-body/suspension/tyre substeps and updating thermal, turbo, gearbox, and DRS states.
    pub fn step(
        &mut self,
        input: &CarInput,
        track: &Track,
        aero_influence: AeroInfluence,
        dt: f64,
    ) {
        self.aero_influence = aero_influence;
        let throttle = input.throttle.clamp(0.0, 1.0);
        let brake = input.brake.clamp(0.0, 1.0);
        let steer = input.steer.clamp(-1.0, 1.0);
        self.throttle_input = throttle;
        self.brake_input = brake;
        self.steer_input = steer;

        self.update_basis();
        self.track_pos = track.project(self.position, Some(self.track_pos.station));
        self.in_drs_zone = track.in_drs_zone(self.track_pos.s);

        // --- DRS toggle & smooth flap actuation ---
        self.update_drs(input, throttle, brake, dt);

        // --- Sequential 8-speed gearbox (manual triggers + auto-shift) ---
        self.update_gearbox(input, throttle, brake, dt);

        // --- Sub-stepped 2 kHz rigid-body, suspension, tyre, aero, and drivetrain integration ---
        let prev_vel = self.velocity;
        let h = dt / SUBSTEPS as f64;
        let mut slip_power_accum = [0.0_f64; 4];

        for _ in 0..SUBSTEPS {
            self.substep(h, steer, throttle, brake, track, &mut slip_power_accum);
        }

        // Body-frame specific accelerations in G (excluding gravity) for HUD/camera.
        let acc = (self.velocity - prev_vel) / dt.max(1e-6);
        self.lon_g = acc.dot(self.forward_z) / GRAVITY;
        self.lat_g = acc.dot(self.right_left_x) / GRAVITY;

        // --- Turbo boost spool & decay (500 Hz outer step) ---
        let target_boost = eval_lut(TURBO_BOOST_CURVE, self.rpm()) * throttle;
        let tau = if target_boost > self.turbo_boost {
            0.24
        } else {
            0.16
        };
        self.turbo_boost += (target_boost - self.turbo_boost) * (dt / tau).min(1.0);

        // --- Tyre 2-node thermal update (500 Hz outer step) ---
        for (i, w) in self.wheels.iter_mut().enumerate() {
            w.slip_power_w = slip_power_accum[i] / SUBSTEPS as f64;
            update_wheel_thermal(w, self.velocity.length(), dt);
        }

        // Keep timers ticking.
        self.shift_timer = (self.shift_timer - dt).max(0.0);
        self.since_upshift += dt;
        self.since_downshift += dt;

        // Re-project final position onto track.
        self.track_pos = track.project(self.position, Some(self.track_pos.station));
    }

    fn update_drs(&mut self, input: &CarInput, throttle: f64, brake: f64, dt: f64) {
        if let Some(req) = input.drs_request {
            self.drs_open = req;
        } else if input.drs_toggle {
            self.drs_open = !self.drs_open;
        }
        // Automatically close DRS on braking or lifting off throttle (real F1 safety interlock).
        if brake > 0.06 || throttle < 0.20 || self.forward_speed_ms() < 15.0 {
            self.drs_open = false;
        }
        let rate = dt / DRS_TRANSITION_S;
        if self.drs_open {
            self.drs_flap = (self.drs_flap + rate).min(1.0);
        } else {
            self.drs_flap = (self.drs_flap - rate).max(0.0);
        }
    }

    fn total_gear_ratio(&self, gear: i32) -> f64 {
        if gear > 0 {
            let idx = (gear as usize - 1).min(GEAR_RATIOS.len() - 1);
            GEAR_RATIOS[idx] * FINAL_DRIVE
        } else if gear < 0 {
            REVERSE_RATIO * FINAL_DRIVE
        } else {
            0.0
        }
    }

    fn road_rpm_in_gear(&self, gear: i32) -> f64 {
        if gear < 1 {
            return 0.0;
        }
        let r = self.rear_tyre.radius;
        let v = self.forward_speed_ms().abs();
        (v / r) * self.total_gear_ratio(gear) * RADS_TO_RPM
    }

    fn request_shift(&mut self, target: i32) -> bool {
        let g = target.clamp(-1, GEAR_RATIOS.len() as i32);
        if g == self.gear {
            return false;
        }
        let speed = self.speed_ms();
        // Prevent shifting to Neutral or Reverse while moving fast forward.
        if g <= 0 && self.gear > 0 && speed > 2.5 {
            return false;
        }
        // Over-rev protection on downshifts.
        if g > 0 && g < self.gear && self.road_rpm_in_gear(g) > REDLINE_RPM {
            return false;
        }
        let is_up = g > self.gear;
        let is_down = g > 0 && g < self.gear;

        // Match engine omega seamlessly on upshift or ECU blip on downshift.
        if self.gear > 0 && g > 0 {
            let old_ratio = self.total_gear_ratio(self.gear);
            let new_ratio = self.total_gear_ratio(g);
            if is_up {
                self.engine_omega = (self.engine_omega * (new_ratio / old_ratio))
                    .max(IDLE_RPM * RPM_TO_RADS);
            } else if is_down {
                let target_rpm = self.road_rpm_in_gear(g).clamp(IDLE_RPM, LIMITER_RPM);
                self.engine_omega = self.engine_omega.max(target_rpm * RPM_TO_RADS);
            }
        }

        self.gear = g;
        self.shift_timer = if is_down { 0.022 } else { 0.015 };
        if is_up {
            self.since_upshift = 0.0;
        }
        if is_down {
            self.since_downshift = 0.0;
        }
        true
    }

    fn update_gearbox(&mut self, input: &CarInput, throttle: f64, brake: f64, _dt: f64) {
        if self.shift_timer <= 0.0 {
            if input.shift_up {
                self.request_shift(self.gear + 1);
            } else if input.shift_down {
                self.request_shift(self.gear - 1);
            }
        }

        if !self.auto_gearbox || self.shift_timer > 0.0 {
            return;
        }

        let fwd_speed = self.forward_speed_ms();
        // Auto switch between 1st and Reverse near standstill.
        if self.gear == 0 && throttle > 0.05 {
            self.request_shift(1);
            return;
        }
        if self.gear == 1 && brake > 0.4 && throttle < 0.05 && fwd_speed < 0.3 {
            // Keep in 1st while holding brake on grid; reverse only via manual downshift.
            return;
        }
        if self.gear < 0 && throttle > 0.1 && fwd_speed > -0.5 {
            self.request_shift(1);
            return;
        }
        if self.gear < 1 {
            return;
        }

        let road_rpm = self.road_rpm_in_gear(self.gear);
        let eff_rpm = self.rpm().min(road_rpm * 1.25);
        let rear_grounded = self.wheels[2].fz > 10.0 || self.wheels[3].fz > 10.0;

        // Upshift near redline when accelerating.
        if self.gear < GEAR_RATIOS.len() as i32
            && eff_rpm >= AUTO_UPSHIFT_RPM
            && brake < 0.2
            && rear_grounded
            && self.clutch_engagement > 0.85
        {
            self.request_shift(self.gear + 1);
            return;
        }

        // Downshift under braking or low RPM without over-revving the lower gear.
        if self.gear > 1 {
            let lower_rpm = self.road_rpm_in_gear(self.gear - 1);
            let braking_down =
                brake > 0.20 && self.since_downshift > 0.18 && lower_rpm < AUTO_UPSHIFT_RPM - 900.0;
            let lugging_down = road_rpm < AUTO_DOWNSHIFT_RPM * 0.82
                && self.since_upshift > 0.45
                && lower_rpm < AUTO_UPSHIFT_RPM - 1200.0;
            let coast_down = throttle < 0.15
                && road_rpm < AUTO_DOWNSHIFT_RPM
                && self.since_upshift > 0.8
                && lower_rpm < AUTO_UPSHIFT_RPM - 1400.0;

            if braking_down || lugging_down || coast_down {
                self.request_shift(self.gear - 1);
            }
        }
    }

    fn substep(
        &mut self,
        h: f64,
        steer: f64,
        throttle: f64,
        brake: f64,
        track: &Track,
        slip_power_accum: &mut [f64; 4],
    ) {
        self.update_basis();
        let mut total_force = DVec3::ZERO;
        let mut total_torque = DVec3::ZERO;

        let mut add_force_at = |f: DVec3, world_pt: DVec3| {
            total_force += f;
            total_torque += (world_pt - self.position).cross(f);
        };

        let up_y = self.up_y.y.max(0.35);
        let speed = self.speed_ms();
        let cmd_steer_rad = steer * self.steer_limit(speed);

        // ---- 1. Raycast ground contact & corner compression ----
        let mut hardpoint_world = [DVec3::ZERO; 4];
        let mut hardpoint_vel = [DVec3::ZERO; 4];
        let mut grounds = [GroundSample {
            height: 0.0,
            normal: DVec3::Y,
            surface: SurfaceKind::Asphalt,
            props: SurfaceKind::Asphalt.props(),
            track_pos: TrackPosition::default(),
            barrier_half_width: 20.0,
        }; 4];

        let hint = Some(self.track_pos.station);
        for i in 0..4 {
            let hp_w = self.position + self.orientation * self.wheels[i].hardpoint;
            let hp_v = self.velocity + self.angular_velocity.cross(hp_w - self.position);
            hardpoint_world[i] = hp_w;
            hardpoint_vel[i] = hp_v;

            let g = track.sample_ground(hp_w.x, hp_w.z, hint);
            grounds[i] = g;

            let w = &mut self.wheels[i];
            w.ground_height = g.height;
            w.surface = g.surface;
            w.surface_friction = g.props.friction;
            w.surface_roughness = g.props.roughness;

            w.compression = w.static_hub_dist - (hp_w.y - w.hub_y) / up_y;
            w.compression_vel = (w.hub_vy - hp_v.y) / up_y;
        }

        // ---- 2. Suspension springs, 2-stage dampers, bump/droop stops, ARBs, heave ----
        for ai in 0..2 {
            let susp = if ai == 0 {
                self.front_susp
            } else {
                self.rear_susp
            };
            let li = ai * 2;
            let ri = ai * 2 + 1;

            for idx in [li, ri] {
                let w = &mut self.wheels[idx];
                let defl = (w.spring_preload + w.compression).max(0.0);
                let mut f = (susp.spring_rate + susp.progressive_rate * defl) * defl;

                // Bump stop rubber
                let into_bump = w.compression - susp.bump_stop_travel;
                if into_bump > 0.0 {
                    f += susp.bump_stop_rate * into_bump
                        + 3_500.0 * w.compression_vel.max(0.0);
                }

                // Droop stop limiter
                let past_droop = -susp.droop_travel - w.compression;
                if past_droop > 0.0 {
                    f -= 350_000.0 * past_droop + 2_200.0 * (-w.compression_vel).max(0.0);
                }

                f += susp.damper_force(w.compression_vel);
                w.suspension_force = f;
            }

            // Anti-Roll Bar (ARB) linking left & right corners
            let arb = susp.arb_rate * (self.wheels[li].compression - self.wheels[ri].compression);
            self.wheels[li].suspension_force += arb;
            self.wheels[ri].suspension_force -= arb;

            // Heave (3rd) spring & damper controlling pitch/squat & floor ride height
            let heave_c = 0.5 * (self.wheels[li].compression + self.wheels[ri].compression);
            let heave_v = 0.5 * (self.wheels[li].compression_vel + self.wheels[ri].compression_vel);
            let heave_f = susp.heave_rate * heave_c.max(0.0) + susp.heave_damp * heave_v;
            self.wheels[li].suspension_force += 0.5 * heave_f;
            self.wheels[ri].suspension_force += 0.5 * heave_f;
        }

        // ---- 3. Tyre vertical loads, Pacejka combined-slip forces, & hub vertical dynamics ----
        let mut tyre_torque = [0.0_f64; 4];

        for i in 0..4 {
            let is_front = i < 2;
            let is_left = i % 2 == 0;
            let tyre = if is_front {
                self.front_tyre
            } else {
                self.rear_tyre
            };
            let susp = if is_front {
                self.front_susp
            } else {
                self.rear_susp
            };
            let g = grounds[i];
            let hp_w = hardpoint_world[i];
            let hp_v = hardpoint_vel[i];

            // Ackermann front steering geometry (+ = steer left)
            let steer_rad = if is_front {
                if cmd_steer_rad.abs() > 1e-5 {
                    let turn_left = cmd_steer_rad > 0.0;
                    let is_inner = (turn_left && is_left) || (!turn_left && !is_left);
                    cmd_steer_rad * if is_inner { 1.04 } else { 0.96 }
                } else {
                    0.0
                }
            } else {
                0.0
            };

            let w = &mut self.wheels[i];
            w.steer_rad = steer_rad;

            // Tyre radial contact spring-damper against ground plane
            let delta = tyre.radius - (w.hub_y - g.height) * g.normal.y;
            let v_rel_n = hp_v.x * g.normal.x + w.hub_vy * g.normal.y + hp_v.z * g.normal.z;
            let fz = if delta > 0.0 {
                (tyre.vertical_rate * delta - tyre.vertical_damp * v_rel_n).max(0.0)
            } else {
                0.0
            };
            w.grounded = delta > 0.0;
            w.deflection = delta.clamp(0.0, 0.08);
            w.fz = fz;

            let rolling_radius = (tyre.radius - w.deflection / 3.0).max(0.22);

            // Wheel contact-patch local frame on ground plane
            let mut fw = self.forward_z * steer_rad.cos() + self.right_left_x * steer_rad.sin();
            fw = (fw - g.normal * fw.dot(g.normal)).normalize_or(self.forward_z);
            let lw = g.normal.cross(fw).normalize_or(self.right_left_x);

            let contact_pt = DVec3::new(hp_w.x, g.height, hp_w.z);
            let cp_vel = self.velocity + self.angular_velocity.cross(contact_pt - self.position);
            let vx = cp_vel.dot(fw);
            let vy = cp_vel.dot(lw);
            let abs_vx = vx.abs();

            let rim_speed = w.omega * rolling_radius;
            let slip_vel_x = rim_speed - vx;

            // Relaxation-length carcass deflection states (exact exponential integration)
            let sigma_y = tyre.relaxation_len;
            let sigma_x = tyre.relaxation_len * 0.72;
            if fz > 1.0 {
                let decay_x = abs_vx / sigma_x;
                let decay_y = abs_vx / sigma_y;
                if decay_x > 1e-4 {
                    let ss_x = slip_vel_x / decay_x;
                    let ss_y = vy / decay_y;
                    let ex = (-decay_x * h).exp();
                    let ey = (-decay_y * h).exp();
                    w.defl_x = ss_x + (w.defl_x - ss_x) * ex;
                    w.defl_y = ss_y + (w.defl_y - ss_y) * ey;
                } else {
                    w.defl_x += slip_vel_x * h;
                    w.defl_y += vy * h;
                }
            } else {
                w.defl_x *= 0.85;
                w.defl_y *= 0.85;
            }

            let mut fx = 0.0;
            let mut fy = 0.0;
            let mut slip_power = 0.0;

            if fz > 1.0 {
                let mut sk = w.defl_x / sigma_x / tyre.peak_slip_ratio;
                let mut sa = w.defl_y / sigma_y / tyre.tan_peak_angle;
                let mut s = sk.hypot(sa);
                const MAX_NORM_SLIP: f64 = 4.5;
                if s > MAX_NORM_SLIP {
                    let k = MAX_NORM_SLIP / s;
                    w.defl_x *= k;
                    w.defl_y *= k;
                    sk *= k;
                    sa *= k;
                    s = MAX_NORM_SLIP;
                }

                // Degressive load sensitivity (Pacejka / librecorsa `LS_EXP`)
                let load_ratio = (fz / tyre.fz0).clamp(0.18, 3.8);
                let mut mu_y = tyre.dy_ref * load_ratio.powf(tyre.ls_exp_y - 1.0);
                let mut mu_x = tyre.dx_ref * load_ratio.powf(tyre.ls_exp_x - 1.0);
                if sk < 0.0 {
                    mu_x *= 1.05; // +5% braking friction (LC26 BRAKE_DX_MOD)
                }

                // Sliding speed sensitivity
                let slide_speed = slip_vel_x.hypot(vy) * (s - 0.6).clamp(0.0, 1.0);
                let speed_sens = 1.0 / (1.0 + tyre.speed_sensitivity * slide_speed);

                // Camber lean relative to ground
                let body_lean = self.up_y.dot(lw).clamp(-1.0, 1.0).asin();
                let camber_left =
                    if is_left { 1.0 } else { -1.0 } * susp.static_camber_rad + body_lean;
                let dir_y = if s > 1e-6 { -sa / s } else { 0.0 };
                let camber_lat =
                    (1.0 + 1.2 * camber_left * dir_y.signum() * (dir_y.abs() * 4.0).min(1.0)
                        - 11.0 * camber_left * camber_left)
                        .clamp(0.80, 1.08);

                let common_grip = w.thermal_grip * g.props.friction * speed_sens;
                mu_y *= common_grip * camber_lat;
                mu_x *= common_grip;

                // Elliptical combined-slip Pacejka Magic Formula (k_comb = 0.94)
                const K_COMB: f64 = 0.94;
                let sx_comb = sk.hypot(K_COMB * sa);
                let sy_comb = sa.hypot(K_COMB * sk);
                if s > 1e-7 {
                    if sx_comb > 1e-7 {
                        fx = fz * mu_x * magic_formula(sx_comb, tyre.mf) * (sk / sx_comb);
                    }
                    if sy_comb > 1e-7 {
                        fy = -fz * mu_y * magic_formula(sy_comb, tyre.mf) * (sa / sy_comb);
                    }
                }

                // Low-speed carcass damping below 3 m/s (eliminates standstill oscillation)
                const LOW_SPEED: f64 = 3.0;
                if abs_vx < LOW_SPEED {
                    let blend = 1.0 - abs_vx / LOW_SPEED;
                    let c = fz * 2.2 * blend;
                    fx = (fx + c * slip_vel_x).clamp(-fz * mu_x, fz * mu_x);
                    fy = (fy - c * vy).clamp(-fz * mu_y, fz * mu_y);
                }

                // Rolling resistance on asphalt
                if abs_vx > 0.2 {
                    fx -= tyre.rolling_resistance * fz * vx.signum();
                }

                w.slip_ratio = w.defl_x / sigma_x;
                w.slip_angle_rad = (w.defl_y / sigma_y).atan();
                w.norm_slip = s;
                slip_power = (fx * slip_vel_x).abs() + (fy * vy).abs();
            } else {
                w.slip_ratio = 0.0;
                w.slip_angle_rad = 0.0;
                w.norm_slip = 0.0;
            }

            w.fx = fx;
            w.fy = fy;
            slip_power_accum[i] += slip_power;
            tyre_torque[i] = -fx * rolling_radius;

            // Loose-surface plough drag (grass & gravel traps slow the car dramatically!)
            let patch_speed = vx.hypot(vy);
            let plough = surface_drag_n(g.props.rolling_resistance, fz, patch_speed);
            let (drag_x, drag_y) = if plough > 0.0 && patch_speed > 1e-4 {
                (-plough * vx / patch_speed, -plough * vy / patch_speed)
            } else {
                (0.0, 0.0)
            };

            // Apply horizontal tyre force at a roll-center-adjusted height so high-G corners
            // generate realistic roll without flipping the car.
            let force_pt = DVec3::new(hp_w.x, self.position.y - 0.14, hp_w.z);
            let mut horiz_force = fw * (fx + drag_x) + lw * (fy + drag_y);
            // Road grade horizontal projection of normal force
            horiz_force.x += fz * g.normal.x;
            horiz_force.z += fz * g.normal.z;
            add_force_at(horiz_force, force_pt);

            // Unsprung hub vertical integration
            let susp_f = w.suspension_force;
            let hub_acc = (fz * g.normal.y - susp_f * up_y) / susp.unsprung_mass - GRAVITY;
            w.hub_vy += hub_acc * h;
            w.hub_y += w.hub_vy * h;

            // Clamp hub so it never tunnels far below road or above hardpoint
            let min_hub_y = g.height + tyre.radius - 0.08;
            let max_hub_y = hp_w.y - 0.05;
            if w.hub_y < min_hub_y {
                w.hub_y = min_hub_y;
                if w.hub_vy < 0.0 {
                    w.hub_vy = 0.0;
                }
            } else if w.hub_y > max_hub_y {
                w.hub_y = max_hub_y;
                if w.hub_vy > 0.0 {
                    w.hub_vy = 0.0;
                }
            }

            // Equal & opposite vertical suspension force applied to chassis at hardpoint
            add_force_at(DVec3::new(0.0, susp_f * up_y, 0.0), hp_w);
        }

        // ---- 4. Speed-squared Aerodynamics (downforce, drag, wing angle, DRS, slipstream) ----
        let v_fwd = self.velocity.dot(self.forward_z);
        let v_air = self.velocity.length();
        let q = 0.5 * AIR_DENSITY * v_fwd.max(0.0) * v_fwd.max(0.0);

        let w_angle = self.aero_wing_angle as f64;
        let floor_height =
            ((self.position.y - CG_HEIGHT_M + 0.048) - 0.25 * (grounds[0].height + grounds[1].height + grounds[2].height + grounds[3].height))
                .clamp(0.005, 0.20);
        let gh_mult = eval_lut(FLOOR_GH_CURVE, floor_height);

        let floor_cl_a = 2.25 * gh_mult;
        let front_wing_cl_a = 0.62 + 1.05 * w_angle;
        let rear_wing_cl_a = (0.66 + 1.15 * w_angle) * (1.0 - 0.56 * self.drs_flap);

        let front_df = q
            * (floor_cl_a * 0.47 + front_wing_cl_a)
            * self.aero_influence.front_downforce_scale;
        let rear_df = q
            * (floor_cl_a * 0.53 + rear_wing_cl_a)
            * self.aero_influence.rear_downforce_scale;

        let cd_body = 0.64;
        let cd_front = 0.11 + 0.15 * w_angle;
        let cd_rear = (0.24 + 0.34 * w_angle) * (1.0 - 0.64 * self.drs_flap);
        let drag_mag = 0.5
            * AIR_DENSITY
            * v_air
            * v_air
            * (cd_body + cd_front + cd_rear)
            * self.aero_influence.drag_scale;

        self.downforce_n = front_df + rear_df;
        self.drag_n = drag_mag;

        let front_cp = self.position + self.forward_z * CG_TO_FRONT_M;
        let rear_cp = self.position - self.forward_z * CG_TO_REAR_M;
        add_force_at(-self.up_y * front_df, front_cp);
        add_force_at(-self.up_y * rear_df, rear_cp);

        if v_air > 0.2 {
            let drag_vec = -self.velocity.normalize() * drag_mag;
            let drag_cp = self.position + self.up_y * 0.18;
            add_force_at(drag_vec, drag_cp);
        }

        // ---- 5. Drivetrain, 8-speed gearbox, LSD, & Brake Bias ----
        self.solve_drivetrain(h, throttle, brake, &tyre_torque);

        // ---- 6. 6-DOF Rigid-body Integration ----
        // Gravity on sprung body
        total_force.y -= SPRUNG_MASS_KG * GRAVITY;

        // Horizontal motion uses total mass (hubs ride horizontally with body); vertical uses sprung mass.
        self.velocity.x += (total_force.x / TOTAL_MASS_KG) * h;
        self.velocity.z += (total_force.z / TOTAL_MASS_KG) * h;
        self.velocity.y += (total_force.y / SPRUNG_MASS_KG) * h;
        self.position += self.velocity * h;

        // Angular velocity update in body frame: ω̇ = I⁻¹(τ − ω × (Iω))
        let q_inv = self.orientation.conjugate();
        let mut w_body = q_inv * self.angular_velocity;
        let tau_body = q_inv * total_torque;
        let iw = INERTIA_BODY * w_body;
        let gyro = w_body.cross(iw);
        // Subtle aerodynamic yaw & roll damping keeps high-speed steering razor-clean.
        let aero_ang_damp = DVec3::new(
            -w_body.x * 35.0,
            -w_body.y * (18.0 + 0.65 * v_air),
            -w_body.z * 28.0,
        );
        w_body += ((tau_body - gyro + aero_ang_damp) / INERTIA_BODY) * h;
        self.angular_velocity = self.orientation * w_body;

        // Quaternion derivative integration: dq/dt = 0.5 * (0, ω) * q
        let half_h = 0.5 * h;
        let omega_q = DQuat::from_xyzw(
            self.angular_velocity.x * half_h,
            self.angular_velocity.y * half_h,
            self.angular_velocity.z * half_h,
            0.0,
        );
        let dq = omega_q * self.orientation;
        self.orientation = DQuat::from_xyzw(
            self.orientation.x + dq.x,
            self.orientation.y + dq.y,
            self.orientation.z + dq.z,
            self.orientation.w + dq.w,
        )
        .normalize();

        // Advance visual wheel spin angles
        for w in &mut self.wheels {
            w.rotation_rad = (w.rotation_rad + w.omega * h).rem_euclid(TAU);
        }
    }

    fn solve_drivetrain(&mut self, h: f64, throttle: f64, brake: f64, tyre_torque: &[f64; 4]) {
        let rpm = self.rpm();
        let ratio = self.total_gear_ratio(self.gear);

        // Gentle electronic traction control in low gears when enabled (helps binary keyboard driving)
        let tc_scale = if self.electronic_assists && throttle > 0.1 {
            let max_rear_slip = self.wheels[2]
                .slip_ratio
                .max(self.wheels[3].slip_ratio)
                .max(0.0);
            if max_rear_slip > 0.11 {
                (1.0 - (max_rear_slip - 0.11) * 5.0).clamp(0.28, 1.0)
            } else {
                1.0
            }
        } else {
            1.0
        };
        let eff_throttle = throttle * tc_scale;

        // ICE + Turbo torque
        let ice_base = eval_lut(ICE_TORQUE_CURVE, rpm) * (1.0 + self.turbo_boost);
        let coast = eval_lut(COAST_TORQUE_CURVE, rpm);
        let mut engine_torque = coast + (ice_base - coast) * eff_throttle;

        // MGU-K hybrid deploy (320 kW up to 300 km/h, gently tapering toward Vmax)
        let speed_kmh = self.speed_kmh();
        let ers_power_cap_w = if speed_kmh <= 300.0 {
            320_000.0
        } else {
            (320_000.0 - (speed_kmh - 300.0) * 2_400.0).max(160_000.0)
        };
        let gear_clip = match self.gear {
            1 => 0.45,
            2 => 0.72,
            3 => 0.92,
            4..=8 => 1.0,
            _ => 0.25,
        };
        if eff_throttle > 0.05 && self.gear != 0 {
            let ers_curve_nm = eval_lut(ERS_TORQUE_CURVE, rpm);
            let ers_cap_nm = ers_power_cap_w / self.engine_omega.max(120.0);
            let ers_nm = ers_curve_nm.min(ers_cap_nm) * gear_clip * eff_throttle;
            engine_torque += ers_nm;
        }

        // Soft rev limiter
        if rpm > LIMITER_RPM - 150.0 && engine_torque > 0.0 {
            let cut = (1.0 - (rpm - (LIMITER_RPM - 150.0)) / 300.0).clamp(0.0, 1.0);
            engine_torque *= cut;
        }
        // Cut torque briefly during shift
        if self.shift_timer > 0.0 && engine_torque > 0.0 {
            engine_torque *= 0.15;
        }

        // Auto-clutch engagement
        let rear_omega = 0.5 * (self.wheels[2].omega + self.wheels[3].omega);
        let clutch = if self.gear == 0 || self.shift_timer > 0.0 {
            0.0
        } else if self.gear == 1 || self.gear < 0 {
            if eff_throttle < 0.03 && rear_omega.abs() < 6.0 {
                0.0
            } else {
                let by_rpm = ((rpm - IDLE_RPM) / 1_400.0).clamp(0.0, 1.0);
                let by_speed = (self.speed_ms() / 6.0).clamp(0.0, 1.0);
                by_rpm.max(by_speed)
            }
        } else {
            1.0
        };
        self.clutch_engagement = clutch;

        // Free-step engine and wheels from external torques first
        let i_f = self.front_tyre.angular_inertia;
        let i_r = self.rear_tyre.angular_inertia;
        self.wheels[0].omega += (tyre_torque[0] / i_f) * h;
        self.wheels[1].omega += (tyre_torque[1] / i_f) * h;
        self.wheels[2].omega += (tyre_torque[2] / i_r) * h;
        self.wheels[3].omega += (tyre_torque[3] / i_r) * h;

        // Anti-stall idle controller when clutch is open or revs dip
        let idle_omega = IDLE_RPM * RPM_TO_RADS;
        if self.engine_omega < idle_omega {
            engine_torque += (idle_omega - self.engine_omega) * 2.5;
        }
        self.engine_omega += (engine_torque / ENGINE_INERTIA) * h;

        // Coupled clutch velocity constraint between engine & driven rear axle
        let mut transmitted_drive_nm = 0.0;
        if clutch > 1e-4 && ratio.abs() > 1e-4 {
            let max_clutch_nm = 1_600.0 * clutch;
            let axle_omega = 0.5 * (self.wheels[2].omega + self.wheels[3].omega);
            let rel = self.engine_omega - axle_omega * ratio;
            // Effective combined inverse inertia for constraint `w_e - r * 0.5 * (w_rl + w_rr) = 0`
            let inv_i_axle = 0.5 / i_r;
            let inv_mass = (1.0 / ENGINE_INERTIA) + ratio * ratio * inv_i_axle;
            let max_impulse = max_clutch_nm * h;
            let j = (rel / inv_mass).clamp(-max_impulse, max_impulse);

            self.engine_omega -= j / ENGINE_INERTIA;
            let wheel_dw = (j * ratio * DRIVELINE_EFFICIENCY) * inv_i_axle;
            self.wheels[2].omega += wheel_dw;
            self.wheels[3].omega += wheel_dw;
            transmitted_drive_nm = (j / h).abs() * ratio.abs();
        }

        // Limited-slip differential (LSD) on rear axle
        let diff_omega = self.wheels[2].omega - self.wheels[3].omega;
        if diff_omega.abs() > 1e-5 {
            let lock_factor = if eff_throttle > 0.1 { 0.22 } else { 0.12 };
            let lock_nm = 55.0 + lock_factor * transmitted_drive_nm;
            let max_j = lock_nm * h;
            let j_lsd = (diff_omega / (2.0 / i_r)).clamp(-max_j, max_j);
            self.wheels[2].omega -= j_lsd / i_r;
            self.wheels[3].omega += j_lsd / i_r;
        }

        // Hydraulic brakes with dynamic brake migration & brake bias (velocity-clamped so wheels stop cleanly!)
        if brake > 1e-4 {
            // LC26 brake migration shifts slightly more forward under peak pedal pressure
            let eff_front_bias = (self.brake_bias + 0.04 * brake).clamp(0.42, 0.72);
            let front_share = eff_front_bias;
            let rear_share = 1.0 - eff_front_bias;

            for i in 0..4 {
                let is_front = i < 2;
                let share = if is_front { front_share } else { rear_share };
                let inertia = if is_front { i_f } else { i_r };

                // Gentle electronic ABS prevents dead-locking all 4 tyres on binary keyboard braking
                let abs_scale = if self.electronic_assists && self.speed_ms() > 5.0 {
                    let lock_slip = -self.wheels[i].slip_ratio;
                    if lock_slip > 0.105 {
                        (1.0 - (lock_slip - 0.105) * 8.0).clamp(0.20, 1.0)
                    } else {
                        1.0
                    }
                } else {
                    1.0
                };

                let brake_nm = MAX_BRAKE_TORQUE_NM * share * brake * abs_scale;
                let max_dw = (brake_nm / inertia) * h;
                let omega = self.wheels[i].omega;
                if omega.abs() <= max_dw {
                    self.wheels[i].omega = 0.0;
                } else {
                    self.wheels[i].omega -= omega.signum() * max_dw;
                }
            }
        }

        self.engine_omega = self
            .engine_omega
            .clamp(IDLE_RPM * 0.85 * RPM_TO_RADS, (REDLINE_RPM + 400.0) * RPM_TO_RADS);
    }

    /// Adjusts front brake bias by `delta` (`+0.01` = +1% front).
    pub fn adjust_brake_bias(&mut self, delta: f64) {
        self.brake_bias = (self.brake_bias + delta).clamp(0.48, 0.66);
    }

    /// Teleports the car cleanly onto the track at `(ground_pos, yaw)` keeping tyres warm.
    pub fn reset_to_pose(&mut self, track: &Track, ground_pos: DVec3, yaw: f64) {
        let wing = self.aero_wing_angle;
        let auto_gb = self.auto_gearbox;
        let bias = self.brake_bias;
        let temps: [(f64, f64); 4] =
            std::array::from_fn(|i| (self.wheels[i].surface_temp_c, self.wheels[i].core_temp_c));
        *self = Self::new(track, ground_pos, yaw, wing, auto_gb);
        self.brake_bias = bias;
        for (i, (ts, tc)) in temps.into_iter().enumerate() {
            self.wheels[i].surface_temp_c = ts;
            self.wheels[i].core_temp_c = tc;
        }
    }
}

/// 2-node thermal model (tread surface + carcass core) ported from `librecorsa/ac-tyre.ts`.
fn update_wheel_thermal(w: &mut WheelState, speed_ms: f64, dt: f64) {
    const AMBIENT_C: f64 = 24.0;
    const TRACK_C: f64 = 34.0;
    const C_SURF: f64 = 2_600.0;
    const C_CORE: f64 = 19_000.0;
    const G_SURF_CORE: f64 = 95.0;

    let v = speed_ms.abs();
    let slip_heat = 0.45 * w.slip_power_w;
    let rolling_heat = 0.0105 * w.fz * v;
    let air_cool = (4.5 + 0.88 * v) * (w.surface_temp_c - AMBIENT_C);
    let road_cool = if w.fz > 10.0 {
        12.0 * (w.surface_temp_c - TRACK_C)
    } else {
        0.0
    };
    let cond = G_SURF_CORE * (w.surface_temp_c - w.core_temp_c);
    let core_cool = (3.5 + 0.25 * v) * (w.core_temp_c - AMBIENT_C);

    let q_surf = slip_heat - air_cool - road_cool - cond;
    let q_core = rolling_heat + cond - core_cool;

    w.surface_temp_c = (w.surface_temp_c + (q_surf / C_SURF) * dt).clamp(AMBIENT_C, 220.0);
    w.core_temp_c = (w.core_temp_c + (q_core / C_CORE) * dt).clamp(AMBIENT_C, 175.0);

    let grip_temp = 0.6 * w.surface_temp_c + 0.4 * w.core_temp_c;
    w.thermal_grip = eval_lut(THERMAL_GRIP_CURVE, grip_temp);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_accelerates_smoothly_through_8_gears_and_drs_boosts_top_speed() {
        // Long straight section with collinear control points so x === 0 along z = 0..2400 m.
        let pts = vec![
            DVec3::new(0.0, 0.0, -800.0),
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 1200.0),
            DVec3::new(0.0, 0.0, 2400.0),
            DVec3::new(0.0, 0.0, 3400.0),
            DVec3::new(-500.0, 0.0, 3400.0),
            DVec3::new(-500.0, 0.0, -800.0),
        ];
        let track = Track::from_catmull_rom("Straight Test", &pts, 12.0);
        let pos = DVec3::new(0.0, 0.0, 50.0);
        let yaw = 0.0;

        let mut car_closed = CarPhysics::new(&track, pos, yaw, 0.5, true);
        let mut car_drs = CarPhysics::new(&track, pos, yaw, 0.5, true);

        let full_gas = CarInput {
            throttle: 1.0,
            ..Default::default()
        };
        let full_gas_drs = CarInput {
            throttle: 1.0,
            drs_request: Some(true),
            ..Default::default()
        };

        // Run for 16 seconds on the straight (8000 ticks at 500 Hz)
        for _ in 0..8000 {
            car_closed.step(&full_gas, &track, AeroInfluence::default(), FIXED_DT);
            car_drs.step(&full_gas_drs, &track, AeroInfluence::default(), FIXED_DT);
        }

        eprintln!(
            "Straight Vmax: closed={:.1} km/h (gear {}), drs={:.1} km/h (gear {})",
            car_closed.speed_kmh(),
            car_closed.gear,
            car_drs.speed_kmh(),
            car_drs.gear
        );

        assert!(
            car_closed.speed_kmh() > 300.0,
            "expected > 300 km/h, got {:.1}",
            car_closed.speed_kmh()
        );
        assert!(
            car_closed.gear >= 7,
            "expected upshifts through gears, got gear {}",
            car_closed.gear
        );
        assert!(
            car_drs.speed_kmh() > car_closed.speed_kmh() + 10.0,
            "DRS should measurably raise speed: drs={:.1} vs closed={:.1}",
            car_drs.speed_kmh(),
            car_closed.speed_kmh()
        );
    }

    #[test]
    fn aero_wing_angle_trades_top_speed_for_downforce() {
        let low = aero_setup_summary(0.0);
        let high = aero_setup_summary(1.0);
        assert!(low.estimated_top_speed_kmh > high.estimated_top_speed_kmh + 25.0);
        assert!(high.downforce_250_kn > low.downforce_250_kn + 5.0);
    }

    #[test]
    fn gravel_plough_drag_decelerates_car_much_faster_than_asphalt() {
        let fz = 3000.0;
        let gravel_drag = surface_drag_n(SurfaceKind::Gravel.props().rolling_resistance, fz, 35.0);
        let asphalt_drag =
            surface_drag_n(SurfaceKind::Asphalt.props().rolling_resistance, fz, 35.0);
        assert!(gravel_drag > 1_000.0);
        assert_eq!(asphalt_drag, 0.0);
    }
}
