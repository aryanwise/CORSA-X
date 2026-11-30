//! Curvature look-ahead racing-line AI driver controller running through the exact same
//! 500 Hz `physics.rs` pipeline as the human player.

use crate::physics::{CarInput, CarPhysics, WHEELBASE_M};
use crate::track::Track;
use glam::DVec2;

const CAR_LENGTH: f64 = 5.3;
const CAR_WIDTH: f64 = 2.0;
const LANE_CHANGE_RATE: f64 = 2.6;

/// AI personality & pace profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriverProfile {
    /// Fraction of maximum cornering grip used (`0.88..=0.99`).
    pub pace: f64,
    /// Willingness to pull out and overtake (`0.0..=1.0`).
    pub aggression: f64,
}

impl Default for DriverProfile {
    fn default() -> Self {
        Self {
            pace: 0.94,
            aggression: 0.65,
        }
    }
}

/// Snapshot of a nearby competitor car for AI racecraft & collision avoidance.
#[derive(Clone, Copy, Debug)]
pub struct RivalSnapshot {
    /// Signed track distance from us to rival (positive = rival ahead).
    pub gap: f64,
    /// Rival lateral offset from centerline (m, + = left).
    pub lateral: f64,
    /// Rival speed (m/s).
    pub speed: f64,
}

/// Curvature look-ahead pure-pursuit AI driver.
#[derive(Clone, Debug)]
pub struct AiDriver {
    pub profile: DriverProfile,
    speed_profile: Vec<f64>,
    planned_wing_angle: f32,
    line_offset: f64,
    launch_lane: Option<f64>,
    launch_start_s: f64,
    stuck_timer: f64,
    pass_side: f64,
    held_up_timer: f64,
}

impl AiDriver {
    pub fn new(profile: DriverProfile, car: &CarPhysics, track: &Track) -> Self {
        let speed_profile = build_speed_profile(profile, car, track);
        Self {
            profile,
            speed_profile,
            planned_wing_angle: car.aero_wing_angle,
            line_offset: 0.0,
            launch_lane: Some(car.track_pos.lateral),
            launch_start_s: car.track_pos.s,
            stuck_timer: 0.0,
            pass_side: 1.0,
            held_up_timer: 0.0,
        }
    }

    /// Recomputes the target speed profile if the car's `aero_wing_angle` was tuned in the Garage.
    pub fn refresh_setup(&mut self, car: &CarPhysics, track: &Track) {
        if (self.planned_wing_angle - car.aero_wing_angle).abs() > 1e-4 {
            self.speed_profile = build_speed_profile(self.profile, car, track);
            self.planned_wing_angle = car.aero_wing_angle;
        }
    }

    pub fn stuck_time(&self) -> f64 {
        self.stuck_timer
    }

    pub fn hold_on_grid(&mut self, car: &CarPhysics) {
        self.stuck_timer = 0.0;
        self.launch_lane = Some(car.track_pos.lateral);
        self.launch_start_s = car.track_pos.s;
    }

    pub fn reset_after_recovery(&mut self) {
        self.stuck_timer = 0.0;
        self.line_offset = 0.0;
        self.launch_lane = None;
        self.held_up_timer = 0.0;
    }

    /// Produces a standard `CarInput` for one 500 Hz physics tick.
    pub fn compute_input(
        &mut self,
        car: &CarPhysics,
        track: &Track,
        rivals: &[RivalSnapshot],
        dt: f64,
    ) -> CarInput {
        self.refresh_setup(car, track);

        let s = car.track_pos.s;
        let speed = car.speed_ms();
        let my_lat = car.track_pos.lateral;

        // Track stuck detection
        self.stuck_timer = if speed < 1.5 {
            self.stuck_timer + dt
        } else {
            0.0
        };

        // Release standing-start launch lane once clear past the start straight (~260 m).
        if self.launch_lane.is_some() {
            let travelled = (s - self.launch_start_s).rem_euclid(track.length);
            if travelled > 260.0 && travelled < track.length * 0.5 {
                self.launch_lane = None;
            }
        }

        // Dynamic pure-pursuit lookahead distance
        let lookahead = (6.5 + speed * 0.38).clamp(9.0, 42.0);
        let ahead_frame = track.frame_at(s + lookahead);
        let limit = (ahead_frame.half_width - 1.35).max(0.5);
        let line_lateral = track.racing_line.lateral_at(s + lookahead);

        let mut desired_lateral = self.launch_lane.unwrap_or(line_lateral);

        // Evaluate closest rival ahead in our lane for overtaking / slipstream pull-out
        let closest_ahead = rivals
            .iter()
            .filter(|r| r.gap > 0.0 && r.gap < 40.0 && (r.lateral - my_lat).abs() < CAR_WIDTH + 0.8)
            .min_by(|a, b| a.gap.total_cmp(&b.gap));

        if let Some(target) = closest_ahead {
            let closing = speed - target.speed;
            if target.gap < 28.0 && (closing > -1.0 || self.held_up_timer > 0.6) {
                self.held_up_timer += dt;
            } else {
                self.held_up_timer = (self.held_up_timer - dt).max(0.0);
            }

            // Pick the wider open side to pull out and pass
            if target.gap < 22.0 && (closing > 0.5 || self.held_up_timer > 0.8 - 0.4 * self.profile.aggression) {
                let left_room = limit - target.lateral;
                let right_room = limit + target.lateral;
                self.pass_side = if left_room >= right_room { 1.0 } else { -1.0 };
                desired_lateral = (target.lateral + self.pass_side * (CAR_WIDTH + 1.35))
                    .clamp(-limit, limit);
            }
        } else {
            self.held_up_timer = (self.held_up_timer - dt * 0.5).max(0.0);
        }

        // Side-by-side lane protection: always leave room for overlapping cars
        let mut lane_min = -limit;
        let mut lane_max = limit;
        let mut too_close = false;
        let mut traffic_speed_cap = f64::INFINITY;

        for rival in rivals {
            let lat_sep = rival.lateral - my_lat;
            let overlapping = rival.gap.abs() < CAR_LENGTH + 1.2;
            if overlapping && lat_sep.abs() >= CAR_WIDTH * 0.45 {
                let needed = CAR_WIDTH + 1.15;
                if lat_sep > 0.0 {
                    lane_max = lane_max.min(rival.lateral - needed);
                } else {
                    lane_min = lane_min.max(rival.lateral + needed);
                }
                if lat_sep.abs() < needed - 0.25 {
                    too_close = true;
                }
            }

            // Longitudinal braking margin for cars directly in our lane
            let in_lane = (rival.lateral - my_lat).abs() < CAR_WIDTH + 0.65
                || (rival.lateral - desired_lateral).abs() < CAR_WIDTH + 0.55;
            if in_lane && rival.gap > 0.0 && rival.gap < 65.0 {
                let room = (rival.gap - CAR_LENGTH - 2.2).max(0.0);
                let decel = (11.0 + speed * 0.22).min(26.0);
                let closing = (speed - rival.speed).max(0.0);
                let safe_v = (rival.speed * rival.speed + 2.0 * decel * room)
                    .sqrt()
                    - closing * 0.45;
                traffic_speed_cap = traffic_speed_cap.min(safe_v.max(0.0));
            }
        }

        // Smooth tactical offset relative to racing line
        let raw_offset = desired_lateral.clamp(-limit, limit) - line_lateral;
        let delta_off = (raw_offset - self.line_offset) * (dt * 3.5).min(1.0);
        self.line_offset += delta_off.clamp(-LANE_CHANGE_RATE * dt, LANE_CHANGE_RATE * dt);

        let lateral_target = if lane_min <= lane_max {
            (line_lateral + self.line_offset).clamp(lane_min, lane_max)
        } else {
            my_lat.clamp(-limit, limit)
        };

        // Pure-pursuit target point & steering angle
        let pursuit_dist = if too_close {
            lookahead * 0.65
        } else {
            lookahead
        };
        let target_pt = track.frame_at(s + pursuit_dist).point_at(lateral_target);
        let to_target = DVec2::new(target_pt.x - car.position.x, target_pt.z - car.position.z);
        let local_left = to_target.dot(car.left_2d());
        let dist = to_target.length().max(1.5);
        let path_curvature = 2.0 * local_left / (dist * dist);

        let yaw_rate = car.angular_velocity.y;
        let yaw_error = (yaw_rate - speed * path_curvature).clamp(-1.5, 1.5);
        let wheel_angle = (WHEELBASE_M * path_curvature).atan() - yaw_error * 0.045;
        let steer_limit = car.steer_limit(speed).max(0.04);
        let steer = (wheel_angle / steer_limit).clamp(-1.0, 1.0);

        // Curvature look-ahead speed planning
        let anticipation = speed * 0.14 + 3.0;
        let mut target_speed = self.speed_profile[track.station_at(s + anticipation)];
        // Also peek slightly further so high-speed braking begins early enough
        let far_speed = self.speed_profile[track.station_at(s + anticipation + 8.0)];
        target_speed = target_speed.min(far_speed * 1.04);

        // Respect dirty-air downforce loss in fast corners
        if car.aero_influence.dirty_air() > 0.02 {
            target_speed *= (1.0 - car.aero_influence.dirty_air() * 0.35).sqrt();
        }

        // Lift gently if drifting wide toward edge
        let edge_over = my_lat.abs() - (ahead_frame.half_width - 0.8);
        if edge_over > 0.0 {
            target_speed *= (1.0 - (edge_over * 0.08).min(0.30)).max(0.65);
        }

        // Respect traffic ahead
        target_speed = target_speed.min(traffic_speed_cap);

        // Longitudinal pedal controller
        let speed_err = target_speed - speed;
        let (mut throttle, brake) = if speed_err >= 0.0 {
            ((speed_err / 2.2).clamp(0.0, 1.0), 0.0)
        } else {
            let over = -speed_err;
            if over < 0.8 {
                // Gentle lift before touching brakes
                ((1.0 - over / 0.8) * 0.25, 0.0)
            } else {
                (0.0, ((over - 0.4) / 5.5).clamp(0.0, 1.0))
            }
        };

        // Progressive corner-exit traction modulation
        let rear_slip = car.wheels[2]
            .norm_slip
            .max(car.wheels[3].norm_slip);
        if rear_slip > 0.85 {
            let cut = ((rear_slip - 0.85) * 0.65).clamp(0.0, 0.55);
            throttle *= 1.0 - cut;
        }
        if speed < 38.0 {
            throttle *= 1.0 - steer.abs() * 0.22;
        }

        // Open DRS on straights inside DRS zones when steering nearly straight
        let want_drs = car.in_drs_zone && throttle > 0.85 && brake < 0.02 && steer.abs() < 0.12;

        CarInput {
            steer,
            throttle,
            brake,
            shift_up: false,
            shift_down: false,
            drs_toggle: false,
            drs_request: Some(want_drs),
        }
    }
}

fn build_speed_profile(profile: DriverProfile, car: &CarPhysics, track: &Track) -> Vec<f64> {
    let mut env = car.performance_envelope();
    // Scale cornering grip slightly by driver pace (conservatively under peak so AI never washes off)
    env.grip *= profile.pace.clamp(0.84, 0.99) * 0.92;
    env.brake_fraction *= 0.88;
    track.racing_line.speed_profile(&env)
}
