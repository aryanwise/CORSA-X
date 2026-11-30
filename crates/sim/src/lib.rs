//! Pure deterministic 500 Hz open-wheel racing simulation crate (`crates/sim`).
//! Zero rendering dependencies: all vehicle physics, spline track geometry,
//! surface friction, aerodynamics, AI racecraft, and team serialization live here.

pub mod ai;
pub mod physics;
pub mod team;
pub mod track;

pub use ai::{AiDriver, DriverProfile, RivalSnapshot};
pub use physics::{
    aero_setup_summary, AeroInfluence, AeroSetupSummary, CarInput, CarPhysics, CarPose,
    WheelState, FIXED_DT, PHYSICS_HZ,
};
pub use team::{default_rivals, rgb_u8_to_f32, Driver, RivalSpec, TeamConfig};
pub use track::{
    DrsZone, GroundSample, LapTiming, PerformanceEnvelope, RacingLine, Station, SurfaceKind,
    SurfaceProps, Track, TrackPosition, SECTORS, STATION_SPACING,
};

use glam::{DVec2, DVec3};
use std::sync::Arc;

/// Index of the player's car (`Car #1`) in `RaceWorld::entrants`.
pub const PLAYER_ENTRANT: usize = 0;
/// Index of the AI teammate's car (`Car #2`) in `RaceWorld::entrants`.
pub const TEAMMATE_ENTRANT: usize = 1;

/// Race session phase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RacePhase {
    /// Five red F1 start lights illuminating sequentially; cars held on grid brakes.
    Countdown { lights: u8, timer: f64, hold: f64 },
    /// Green flag racing.
    Racing,
    /// Race distance reached by leader.
    Finished,
}

/// Identifies whether an entrant is controlled by the player or an AI driver.
#[derive(Clone, Debug)]
pub enum Controller {
    Player,
    Ai(Box<AiDriver>),
}

/// Visual & identity metadata for an entrant on the grid.
#[derive(Clone, Debug)]
pub struct EntrantMeta {
    pub team_name: String,
    pub driver_name: String,
    pub number: u8,
    pub primary_color: [u8; 3],
    pub secondary_color: [u8; 3],
    pub accent_color: [u8; 3],
    pub helmet_color: [u8; 3],
    /// `Some(0)` for Car #1 (player), `Some(1)` for Car #2 (AI teammate), `None` for rivals.
    pub player_team_slot: Option<usize>,
}

/// One car competing in the race.
#[derive(Clone, Debug)]
pub struct Entrant {
    pub meta: EntrantMeta,
    pub car: CarPhysics,
    pub controller: Controller,
    pub timing: LapTiming,
    /// Seconds remaining during which recovered cars pass cleanly through traffic.
    pub ghost_timer: f64,
    /// Last on-track position and yaw for quick recovery.
    pub safe_pose: (DVec3, f64),
}

/// Complete deterministic race world stepped at 500 Hz.
#[derive(Clone)]
pub struct RaceWorld {
    pub track: Arc<Track>,
    pub team: TeamConfig,
    pub rivals: Vec<RivalSpec>,
    pub entrants: Vec<Entrant>,
    pub phase: RacePhase,
    pub race_time: f64,
    pub tick: u64,
    pub total_laps: u32,
    /// Entrant indices sorted from P1 to last.
    pub standings: Vec<usize>,
    /// Seconds elapsed since lights out (used by HUD "LIGHTS OUT!" flash).
    pub lights_out_banner: f64,
}

impl RaceWorld {
    /// Creates a new race grid with both team cars (Player #1 + AI Teammate #2)
    /// and the configured AI rivals (`default_rivals()` supplies 5 distinct rival cars).
    pub fn new(track: Arc<Track>, mut team: TeamConfig, rivals: Vec<RivalSpec>, total_laps: u32) -> Self {
        team.sanitize();
        let mut entrants = Vec::with_capacity(2 + rivals.len());

        // Grid order:
        // - Car #1 (Player) starts on grid slot 1 (front row, right side) so Car #2 (Teammate)
        //   sits directly ahead-left on pole (slot 0) — immediately showcasing both team cars
        //   together at launch and in the live Garage preview!
        let (p_pos, p_yaw) = track.grid_slot(1);
        let player_car = CarPhysics::new(&track, p_pos, p_yaw, team.aero_wing_angle, true);
        let player_dist = track.delta(0.0, player_car.track_pos.s).min(0.0);
        entrants.push(Entrant {
            meta: EntrantMeta {
                team_name: team.team_name.clone(),
                driver_name: team.drivers[0].name.clone(),
                number: team.drivers[0].number,
                primary_color: team.primary_color,
                secondary_color: team.secondary_color,
                accent_color: team.accent_color,
                helmet_color: team.drivers[0].helmet_color,
                player_team_slot: Some(0),
            },
            car: player_car,
            controller: Controller::Player,
            timing: LapTiming::new(track.stations.len(), player_dist),
            ghost_timer: 0.0,
            safe_pose: (p_pos, p_yaw),
        });

        // Car #2: AI Teammate on grid slot 0 (front-left) sharing identical team livery & aero setup.
        let (tm_pos, tm_yaw) = track.grid_slot(0);
        let tm_car = CarPhysics::new(&track, tm_pos, tm_yaw, team.aero_wing_angle, true);
        let tm_dist = track.delta(0.0, tm_car.track_pos.s).min(0.0);
        let tm_ai = AiDriver::new(
            DriverProfile {
                pace: 0.955,
                aggression: 0.70,
            },
            &tm_car,
            &track,
        );
        entrants.push(Entrant {
            meta: EntrantMeta {
                team_name: team.team_name.clone(),
                driver_name: team.drivers[1].name.clone(),
                number: team.drivers[1].number,
                primary_color: team.primary_color,
                secondary_color: team.secondary_color,
                accent_color: team.accent_color,
                helmet_color: team.drivers[1].helmet_color,
                player_team_slot: Some(1),
            },
            car: tm_car,
            controller: Controller::Ai(Box::new(tm_ai)),
            timing: LapTiming::new(track.stations.len(), tm_dist),
            ghost_timer: 0.0,
            safe_pose: (tm_pos, tm_yaw),
        });

        // Rival AI cars (slots 2..)
        for (i, rival) in rivals.iter().enumerate() {
            let (r_pos, r_yaw) = track.grid_slot(2 + i);
            let r_car = CarPhysics::new(&track, r_pos, r_yaw, rival.aero_wing_angle, true);
            let r_dist = track.delta(0.0, r_car.track_pos.s).min(0.0);
            let r_ai = AiDriver::new(
                DriverProfile {
                    pace: rival.ai_pace,
                    aggression: rival.ai_aggression,
                },
                &r_car,
                &track,
            );
            entrants.push(Entrant {
                meta: EntrantMeta {
                    team_name: rival.team_name.clone(),
                    driver_name: rival.driver.name.clone(),
                    number: rival.driver.number,
                    primary_color: rival.primary_color,
                    secondary_color: rival.secondary_color,
                    accent_color: rival.accent_color,
                    helmet_color: rival.driver.helmet_color,
                    player_team_slot: None,
                },
                car: r_car,
                controller: Controller::Ai(Box::new(r_ai)),
                timing: LapTiming::new(track.stations.len(), r_dist),
                ghost_timer: 0.0,
                safe_pose: (r_pos, r_yaw),
            });
        }

        let mut world = Self {
            track,
            team,
            rivals,
            entrants,
            phase: RacePhase::Countdown {
                lights: 0,
                timer: 0.0,
                hold: 0.65,
            },
            race_time: 0.0,
            tick: 0,
            total_laps: total_laps.max(1),
            standings: Vec::new(),
            lights_out_banner: 0.0,
        };
        world.update_standings();
        world
    }

    /// Resets the entire field back onto the starting grid while preserving the live team config.
    pub fn restart(&mut self) {
        let fresh = Self::new(
            self.track.clone(),
            self.team.clone(),
            self.rivals.clone(),
            self.total_laps,
        );
        *self = fresh;
    }

    /// Immediately applies updated team config (colors, driver names/numbers, and `aero_wing_angle`)
    /// to BOTH Car #1 (player) and Car #2 (AI teammate).
    pub fn apply_team_config(&mut self, mut new_team: TeamConfig) {
        new_team.sanitize();
        self.team = new_team.clone();

        for (slot, entrant_idx) in [(0, PLAYER_ENTRANT), (1, TEAMMATE_ENTRANT)] {
            if let Some(entrant) = self.entrants.get_mut(entrant_idx) {
                entrant.meta.team_name = new_team.team_name.clone();
                entrant.meta.primary_color = new_team.primary_color;
                entrant.meta.secondary_color = new_team.secondary_color;
                entrant.meta.accent_color = new_team.accent_color;
                entrant.meta.driver_name = new_team.drivers[slot].name.clone();
                entrant.meta.number = new_team.drivers[slot].number;
                entrant.meta.helmet_color = new_team.drivers[slot].helmet_color;
                entrant.car.aero_wing_angle = new_team.aero_wing_angle;
                if let Controller::Ai(ai) = &mut entrant.controller {
                    ai.refresh_setup(&entrant.car, &self.track);
                }
            }
        }
    }

    pub fn player(&self) -> &Entrant {
        &self.entrants[PLAYER_ENTRANT]
    }

    pub fn player_mut(&mut self) -> &mut Entrant {
        &mut self.entrants[PLAYER_ENTRANT]
    }

    pub fn position_of(&self, entrant: usize) -> usize {
        self.standings
            .iter()
            .position(|&idx| idx == entrant)
            .unwrap_or(0)
            + 1
    }

    /// Advances the entire race world by exactly one 500 Hz fixed physics tick (`FIXED_DT`).
    pub fn step_fixed(&mut self, player_input: CarInput) {
        let dt = FIXED_DT;
        self.tick += 1;

        let held_on_grid = self.advance_phase(dt);
        if !held_on_grid {
            self.race_time += dt;
            self.lights_out_banner = (self.lights_out_banner - dt).max(0.0);
        }

        // 1. Compute car-to-car slipstream & dirty-air wake influences
        let influences = compute_aero_influences(&self.entrants, self.track.length);

        // 2. Build rival perception snapshots for AI drivers
        let rival_lists: Vec<Vec<RivalSnapshot>> = (0..self.entrants.len())
            .map(|i| self.rivals_for(i))
            .collect();

        // 3. Step EVERY car (Player + AI Teammate + AI Rivals) through the exact same `CarPhysics::step`
        for (i, entrant) in self.entrants.iter_mut().enumerate() {
            let mut input = match &mut entrant.controller {
                Controller::Player => player_input,
                Controller::Ai(ai) => {
                    if held_on_grid {
                        ai.hold_on_grid(&entrant.car);
                        CarInput {
                            throttle: 0.45, // Rev engine lightly on the grid
                            brake: 1.0,
                            ..Default::default()
                        }
                    } else {
                        ai.compute_input(&entrant.car, &self.track, &rival_lists[i], dt)
                    }
                }
            };

            if held_on_grid {
                input.brake = 1.0;
            }

            entrant.car.step(&input, &self.track, influences[i], dt);
            entrant.ghost_timer = (entrant.ghost_timer - dt).max(0.0);
        }

        // 4. Resolve track boundary barriers & car-to-car contacts
        self.resolve_barrier_contacts();
        self.resolve_car_contacts();

        // 5. Track safe poses & recover stuck AI cars
        self.update_safe_poses_and_ai_recovery();

        // 6. Update sector/lap/delta timing and race standings
        let racing = matches!(self.phase, RacePhase::Racing);
        let mut any_finished = false;
        for entrant in &mut self.entrants {
            entrant.timing.update(
                &self.track,
                entrant.car.track_pos.s,
                self.race_time,
                racing,
                self.total_laps,
            );
            if entrant.timing.finish_time.is_some() {
                any_finished = true;
            }
        }
        if any_finished && self.entrants[PLAYER_ENTRANT].timing.finish_time.is_some() {
            self.phase = RacePhase::Finished;
        }
        self.update_standings();
    }

    fn advance_phase(&mut self, dt: f64) -> bool {
        match &mut self.phase {
            RacePhase::Countdown {
                lights,
                timer,
                hold,
            } => {
                *timer += dt;
                if *lights < 5 && *timer >= 0.55 {
                    *timer = 0.0;
                    *lights += 1;
                } else if *lights == 5 && *timer >= *hold {
                    self.phase = RacePhase::Racing;
                    self.race_time = 0.0;
                    self.lights_out_banner = 1.8;
                    for entrant in &mut self.entrants {
                        entrant.timing.reset_for_lights_out(0.0);
                    }
                    return false;
                }
                true
            }
            _ => false,
        }
    }

    fn rivals_for(&self, index: usize) -> Vec<RivalSnapshot> {
        let me = &self.entrants[index];
        self.entrants
            .iter()
            .enumerate()
            .filter(|(other, _)| *other != index)
            .filter_map(|(_, other)| {
                let gap = self
                    .track
                    .delta(me.car.track_pos.s, other.car.track_pos.s);
                (gap.abs() < 90.0).then_some(RivalSnapshot {
                    gap,
                    lateral: other.car.track_pos.lateral,
                    speed: other.car.speed_ms(),
                })
            })
            .collect()
    }

    fn resolve_barrier_contacts(&mut self) {
        const RESTITUTION: f64 = 0.25;
        const FRICTION: f64 = 0.35;

        for entrant in &mut self.entrants {
            let car = &mut entrant.car;
            let frame = self.track.frame_at(car.track_pos.s);
            let max_lat = frame.half_width + track::BARRIER_MARGIN - 1.05;
            let lat = car.track_pos.lateral;
            if lat.abs() <= max_lat {
                continue;
            }

            // Inward normal pointing back toward centerline
            let sign = -lat.signum();
            let left = frame.left();
            let normal = DVec3::new(left.x * sign, 0.0, left.y * sign);
            let push = lat.abs() - max_lat;
            car.position += normal * push;

            let vn = car.velocity.dot(normal);
            if vn < 0.0 {
                let rebound = (-vn * RESTITUTION).min(4.0);
                car.velocity += normal * (rebound - vn);
                // Dampen tangential slide slightly along wall
                let tangent = car.velocity - normal * car.velocity.dot(normal);
                car.velocity -= tangent * (FRICTION * 0.08);
                car.angular_velocity.y *= 0.7;
            }
        }
    }

    fn resolve_car_contacts(&mut self) {
        const RESTITUTION: f64 = 0.28;
        let count = self.entrants.len();
        for a_idx in 0..count {
            for b_idx in (a_idx + 1)..count {
                let (left, right) = self.entrants.split_at_mut(b_idx);
                if left[a_idx].ghost_timer > 0.0 || right[0].ghost_timer > 0.0 {
                    continue;
                }
                let a = &mut left[a_idx].car;
                let b = &mut right[0].car;
                let sep = DVec2::new(a.position.x - b.position.x, a.position.z - b.position.z);
                if sep.length_squared() > 36.0 {
                    continue;
                }

                let circles_a = a.collision_circles();
                let circles_b = b.collision_circles();
                for (ca, ra) in circles_a {
                    for (cb, rb) in circles_b {
                        let d = ca - cb;
                        let dist = d.length();
                        let reach = ra + rb;
                        if dist >= reach || dist < 1e-5 {
                            continue;
                        }
                        let n2 = d / dist;
                        let push = (reach - dist) * 0.5;
                        let n3 = DVec3::new(n2.x, 0.0, n2.y);
                        a.position += n3 * push;
                        b.position -= n3 * push;

                        let rel_v = a.velocity - b.velocity;
                        let vn = rel_v.dot(n3);
                        if vn < 0.0 {
                            let j = -(1.0 + RESTITUTION) * vn * 0.5;
                            a.velocity += n3 * j;
                            b.velocity -= n3 * j;
                        }
                    }
                }
            }
        }
    }

    fn update_safe_poses_and_ai_recovery(&mut self) {
        let racing = matches!(self.phase, RacePhase::Racing);
        for i in 0..self.entrants.len() {
            let entrant = &mut self.entrants[i];
            let frame = self.track.frame_at(entrant.car.track_pos.s);
            let on_asphalt = entrant.car.track_pos.lateral.abs() < frame.half_width - 0.5
                && entrant.car.speed_ms() > 6.0;
            let facing_fwd = entrant.car.forward_2d().dot(frame.tangent) > 0.4;
            if on_asphalt && facing_fwd {
                let mut pos = frame.point_at(entrant.car.track_pos.lateral.clamp(-4.0, 4.0));
                pos.y = self
                    .track
                    .sample_ground(pos.x, pos.z, Some(entrant.car.track_pos.station))
                    .height;
                let yaw = frame.tangent.x.atan2(frame.tangent.y);
                entrant.safe_pose = (pos, yaw);
            }

            if !racing {
                continue;
            }
            let wrong_way = entrant.car.forward_2d().dot(frame.tangent) < -0.35
                && entrant.car.speed_ms() > 3.0;
            if let Controller::Ai(ai) = &mut entrant.controller
                && (ai.stuck_time() > 3.0 || wrong_way)
            {
                ai.reset_after_recovery();
                let s = entrant.car.track_pos.s;
                let f = self.track.frame_at(s);
                let mut p = f.point_at(0.0);
                p.y = self.track.sample_ground(p.x, p.z, None).height;
                let yaw = f.tangent.x.atan2(f.tangent.y);
                entrant.car.reset_to_pose(&self.track, p, yaw);
                entrant.ghost_timer = 2.5;
            }
        }
    }

    /// Recovers the player car cleanly back onto the track at its current progress `s`.
    pub fn recover_player(&mut self) {
        let s = self.entrants[PLAYER_ENTRANT].car.track_pos.s;
        let frame = self.track.frame_at(s);
        let mut pos = frame.point_at(0.0);
        pos.y = self.track.sample_ground(pos.x, pos.z, None).height;
        let yaw = frame.tangent.x.atan2(frame.tangent.y);
        self.entrants[PLAYER_ENTRANT]
            .car
            .reset_to_pose(&self.track, pos, yaw);
        self.entrants[PLAYER_ENTRANT].ghost_timer = 2.5;
    }

    fn update_standings(&mut self) {
        let mut order: Vec<usize> = (0..self.entrants.len()).collect();
        order.sort_by(|&a, &b| {
            match (
                self.entrants[a].timing.finish_time,
                self.entrants[b].timing.finish_time,
            ) {
                (Some(ta), Some(tb)) => ta.total_cmp(&tb),
                (Some(_), None) => std::cmp::Ordering::Less,
                (None, Some(_)) => std::cmp::Ordering::Greater,
                (None, None) => self.entrants[b]
                    .timing
                    .distance
                    .total_cmp(&self.entrants[a].timing.distance),
            }
        });
        self.standings = order;
    }
}

/// Computes car-to-car slipstream (drag reduction) and dirty air (front downforce loss).
/// Ported from `formula-game/sim/src/aero.rs`.
fn compute_aero_influences(entrants: &[Entrant], track_length: f64) -> Vec<AeroInfluence> {
    const SLIPSTREAM_RANGE: f64 = 130.0;
    const DIRTY_AIR_RANGE: f64 = 38.0;
    const MAX_SLIPSTREAM: f64 = 0.28;
    const MAX_DIRTY_AIR: f64 = 0.22;

    entrants
        .iter()
        .enumerate()
        .map(|(i, follower)| {
            let mut best = AeroInfluence::default();
            for (j, leader) in entrants.iter().enumerate() {
                if i == j || leader.car.forward_speed_ms() < 12.0 {
                    continue;
                }
                let behind = (leader.car.track_pos.s - follower.car.track_pos.s)
                    .rem_euclid(track_length);
                if !(3.0..=SLIPSTREAM_RANGE).contains(&behind) {
                    continue;
                }
                let lat = (follower.car.track_pos.lateral - leader.car.track_pos.lateral).abs();
                let half_width = 1.45 + behind * 0.028;
                let in_wake = (1.0 - (lat / half_width).powi(2)).max(0.0);
                if in_wake <= 0.0 {
                    continue;
                }
                let tow = MAX_SLIPSTREAM * (1.0 - behind / SLIPSTREAM_RANGE) * in_wake;
                let spd_t = ((follower.car.speed_ms() - 22.0) / 33.0).clamp(0.0, 1.0);
                let speed_factor = spd_t * spd_t * (3.0 - 2.0 * spd_t);
                let dirty = if behind < DIRTY_AIR_RANGE {
                    MAX_DIRTY_AIR
                        * (1.0 - behind / DIRTY_AIR_RANGE).powi(2)
                        * in_wake
                        * speed_factor
                } else {
                    0.0
                };
                best.drag_scale = best.drag_scale.min(1.0 - tow);
                best.front_downforce_scale = best.front_downforce_scale.min(1.0 - dirty);
                best.rear_downforce_scale = best.rear_downforce_scale.min(1.0 - dirty * 0.5);
            }
            best
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_field_races_cleanly_at_500hz_and_ai_completes_laps() {
        let track = Arc::new(Track::default_gp());
        let team = TeamConfig::default();
        let mut world = RaceWorld::new(track.clone(), team, default_rivals(), 3);
        assert_eq!(world.entrants.len(), 7);

        // Skip straight to green flag for fast simulation verification.
        world.phase = RacePhase::Racing;

        // Drive player gently with a simple AI test pilot so all 7 cars run 75 seconds at 500 Hz.
        let mut test_pilot = AiDriver::new(
            DriverProfile {
                pace: 0.94,
                aggression: 0.65,
            },
            &world.entrants[PLAYER_ENTRANT].car,
            &track,
        );

        for _ in 0..(500 * 75) {
            let rivals = world.rivals_for(PLAYER_ENTRANT);
            let input = test_pilot.compute_input(
                &world.entrants[PLAYER_ENTRANT].car,
                &track,
                &rivals,
                FIXED_DT,
            );
            world.step_fixed(input);
        }

        // Every single car must remain completely finite and complete at least 1 full lap cleanly!
        for (idx, entrant) in world.entrants.iter().enumerate() {
            assert!(
                entrant.car.position.is_finite() && entrant.car.velocity.is_finite(),
                "car {idx} blew up"
            );
            assert!(
                entrant.timing.laps_completed >= 1,
                "car {idx} ({}) did not complete a lap in 75s (dist={:.0}/{:.0}m)",
                entrant.meta.driver_name,
                entrant.timing.distance,
                track.length
            );
            assert!(
                entrant.timing.best_lap.is_some(),
                "car {idx} missing best lap"
            );
        }
    }

    #[test]
    fn live_team_config_update_modifies_both_team_cars() {
        let track = Arc::new(Track::default_gp());
        let mut world = RaceWorld::new(track, TeamConfig::default(), default_rivals(), 3);

        let mut updated = world.team.clone();
        updated.team_name = "Corsa Neon".to_string();
        updated.primary_color = [10, 240, 180];
        updated.aero_wing_angle = 0.85;
        updated.drivers[0].name = "K. Vega".to_string();
        updated.drivers[1].name = "S. Park".to_string();
        world.apply_team_config(updated);

        assert_eq!(world.entrants[PLAYER_ENTRANT].meta.team_name, "Corsa Neon");
        assert_eq!(world.entrants[TEAMMATE_ENTRANT].meta.team_name, "Corsa Neon");
        assert_eq!(world.entrants[PLAYER_ENTRANT].meta.primary_color, [10, 240, 180]);
        assert_eq!(world.entrants[TEAMMATE_ENTRANT].meta.primary_color, [10, 240, 180]);
        assert!((world.entrants[PLAYER_ENTRANT].car.aero_wing_angle - 0.85).abs() < 1e-6);
        assert!((world.entrants[TEAMMATE_ENTRANT].car.aero_wing_angle - 0.85).abs() < 1e-6);
        assert_eq!(world.entrants[PLAYER_ENTRANT].meta.driver_name, "K. Vega");
        assert_eq!(world.entrants[TEAMMATE_ENTRANT].meta.driver_name, "S. Park");
    }
}
