//! CORSA-X native desktop open-wheel racing client built on Bevy 0.20 + pure 500 Hz `sim`.

mod car_mesh;
mod track_mesh;
mod ui;

use bevy::{
    camera::Exposure,
    core_pipeline::tonemapping::Tonemapping,
    input::mouse::AccumulatedMouseMotion,
    light::{CascadeShadowConfigBuilder, DirectionalLightShadowMap},
    prelude::*,
};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass};
use car_mesh::{
    CarVisual, DrsFlapVisual, FrontFlapVisual, SteeringWheelVisual, WheelSpinVisual,
    WheelSteerVisual, spawn_cars,
};
use glam::{DQuat, DVec3};
use sim::{
    CarInput, CarPose, FIXED_DT, PHYSICS_HZ, PLAYER_ENTRANT, RacePhase, RaceWorld, TeamConfig,
    Track, default_rivals,
};
use std::{
    f64::consts::{PI, TAU},
    path::PathBuf,
    sync::Arc,
};
use track_mesh::{StartLightMaterials, spawn_track};

/// Top-level application state toggled via `Tab`.
#[derive(States, Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum AppState {
    #[default]
    Race,
    Garage,
}

/// Active driving camera view toggled via `C`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraMode {
    Chase,
    TCam,
}

/// Player keyboard input accumulator bridging variable render frames to 500 Hz `FixedUpdate`.
#[derive(Default)]
pub struct PlayerControls {
    pub steer: f64,
    pub throttle: f64,
    pub brake: f64,
    pub shift_up: bool,
    pub shift_down: bool,
    pub drs_toggle: bool,
}

impl PlayerControls {
    fn update(&mut self, keys: &ButtonInput<KeyCode>, speed_ms: f64, dt: f64) {
        let left = keys.pressed(KeyCode::KeyA) || keys.pressed(KeyCode::ArrowLeft);
        let right = keys.pressed(KeyCode::KeyD) || keys.pressed(KeyCode::ArrowRight);
        let target_steer = (left as i32 - right as i32) as f64;

        // Speed-sensitive digital steering ramp (smooth corrections at 300 km/h, snappy in hairpins).
        let calm = 1.0 - 0.55 * ((speed_ms - 22.0) / 58.0).clamp(0.0, 1.0);
        let rate = if target_steer == 0.0 || target_steer.signum() != self.steer.signum() {
            7.5 * (0.55 + 0.45 * calm)
        } else {
            3.6 * calm
        };
        let step = rate * dt;
        self.steer += (target_steer - self.steer).clamp(-step, step);

        let gas = keys.pressed(KeyCode::KeyW) || keys.pressed(KeyCode::ArrowUp);
        let brk = keys.pressed(KeyCode::KeyS) || keys.pressed(KeyCode::ArrowDown);
        self.throttle = if gas {
            (self.throttle + dt * 9.0).min(1.0)
        } else {
            (self.throttle - dt * 14.0).max(0.0)
        };
        self.brake = if brk {
            (self.brake + dt * 8.5).min(1.0)
        } else {
            0.0
        };

        self.shift_up |=
            keys.just_pressed(KeyCode::ShiftLeft) || keys.just_pressed(KeyCode::ShiftRight);
        self.shift_down |=
            keys.just_pressed(KeyCode::ControlLeft) || keys.just_pressed(KeyCode::ControlRight);
        self.drs_toggle |= keys.just_pressed(KeyCode::Space);
    }

    fn take_tick_input(&mut self) -> CarInput {
        let input = CarInput {
            steer: self.steer,
            throttle: self.throttle,
            brake: self.brake,
            shift_up: self.shift_up,
            shift_down: self.shift_down,
            drs_toggle: self.drs_toggle,
            drs_request: None,
        };
        self.shift_up = false;
        self.shift_down = false;
        self.drs_toggle = false;
        input
    }
}

/// Smooth camera state shared across Chase Cam, T-Cam, and Garage Orbit Cam.
pub struct CameraRig {
    pub position: DVec3,
    pub target: DVec3,
    pub yaw: f64,
    pub fov_deg: f32,
    pub speed_norm: f64,
    pub initialized: bool,
    pub garage_orbit_yaw: f32,
    pub garage_orbit_pitch: f32,
}

impl Default for CameraRig {
    fn default() -> Self {
        Self {
            position: DVec3::ZERO,
            target: DVec3::ZERO,
            yaw: 0.0,
            fov_deg: 56.0,
            speed_norm: 0.0,
            initialized: false,
            garage_orbit_yaw: 0.58,
            garage_orbit_pitch: 0.24,
        }
    }
}

/// Central Bevy resource wrapping the pure deterministic `sim::RaceWorld` plus render interpolation.
#[derive(Resource)]
pub struct GameSession {
    pub world: RaceWorld,
    pub team_json_path: PathBuf,
    pub previous_poses: Vec<CarPose>,
    pub controls: PlayerControls,
    pub camera_mode: CameraMode,
    pub camera_rig: CameraRig,
    pub save_toast: Option<(String, f32)>,
    pub restart_requested: bool,
}

impl GameSession {
    pub fn snapshot_poses(&mut self) {
        self.previous_poses.clear();
        self.previous_poses
            .extend(self.world.entrants.iter().map(|e| e.car.pose()));
    }

    pub fn interpolated_pose(&self, entrant: usize, alpha: f64) -> CarPose {
        let current = self.world.entrants[entrant].car.pose();
        match self.previous_poses.get(entrant) {
            Some(prev) if prev.position.distance(current.position) < 4.0 => {
                prev.lerp(&current, alpha)
            }
            _ => current,
        }
    }
}

#[derive(Component)]
struct MainCamera;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CORSA-X // Open-Wheel GP (500 Hz)".to_string(),
                resolution: (1440, 860).into(),
                resizable: true,
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .init_state::<AppState>()
        .insert_resource(ClearColor(Color::srgb(0.45, 0.68, 0.92)))
        .insert_resource(GlobalAmbientLight {
            color: Color::srgb(0.92, 0.95, 1.0),
            brightness: 420.0,
            ..default()
        })
        .insert_resource(DirectionalLightShadowMap { size: 4096 })
        // Strict 500 Hz fixed-timestep simulation completely decoupled from variable-FPS rendering.
        .insert_resource(Time::<Fixed>::from_hz(PHYSICS_HZ))
        .add_systems(Startup, setup_scene)
        .add_systems(PreUpdate, handle_input.after(bevy::input::InputSystems))
        .add_systems(
            FixedUpdate,
            step_simulation.run_if(in_state(AppState::Race)),
        )
        .add_systems(
            Update,
            (
                handle_restart,
                sync_car_transforms,
                sync_start_lights,
                update_camera,
            )
                .chain(),
        )
        .add_systems(EguiPrimaryContextPass, ui::draw_ui)
        .run();
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    // Load `team.json` from workspace/current directory (auto-generating default on first launch).
    let team_json_path = PathBuf::from("team.json");
    let team = TeamConfig::load_or_create(&team_json_path);

    let track = Arc::new(Track::default_gp());
    let world = RaceWorld::new(track.clone(), team, default_rivals(), 5);

    // Spawn procedural 3D circuit, kerbs, run-off, grass/gravel traps, barriers, and start gantry.
    let start_lights = spawn_track(
        &mut commands,
        &mut meshes,
        &mut materials,
        &mut images,
        &track,
    );
    commands.insert_resource(start_lights);

    // Spawn procedural open-wheel F1 cars (Player Car #1, AI Teammate Car #2, + 5 distinct AI rivals).
    let team_mats = spawn_cars(&mut commands, &mut meshes, &mut materials, &world);
    commands.insert_resource(team_mats);

    // Directional afternoon sun with crisp cascaded shadows.
    commands.spawn((
        Name::new("sun-light"),
        DirectionalLight {
            illuminance: 48_000.0,
            color: Color::srgb(1.0, 0.97, 0.92),
            shadow_maps_enabled: true,
            shadow_depth_bias: 0.02,
            shadow_normal_bias: 0.6,
            ..default()
        },
        Transform::IDENTITY.looking_to(Vec3::new(-0.42, -0.78, -0.46).normalize(), Vec3::Y),
        CascadeShadowConfigBuilder {
            first_cascade_far_bound: 28.0,
            maximum_distance: 180.0,
            ..default()
        }
        .build(),
    ));

    // Primary 3D camera with ACES Filmic tonemapping and subtle atmospheric distance fog.
    commands.spawn((
        Name::new("main-camera"),
        MainCamera,
        Camera3d::default(),
        Transform::default(),
        Projection::Perspective(PerspectiveProjection {
            fov: 56.0_f32.to_radians(),
            near: 0.08,
            far: 2400.0,
            ..default()
        }),
        Exposure { ev100: 12.5 },
        Tonemapping::AcesFitted,
        DistanceFog {
            color: Color::srgba(0.68, 0.80, 0.93, 1.0),
            falloff: FogFalloff::Linear {
                start: 420.0,
                end: 1750.0,
            },
            ..default()
        },
    ));

    let previous_poses = world.entrants.iter().map(|e| e.car.pose()).collect();
    commands.insert_resource(GameSession {
        world,
        team_json_path,
        previous_poses,
        controls: PlayerControls::default(),
        camera_mode: CameraMode::Chase,
        camera_rig: CameraRig::default(),
        save_toast: None,
        restart_requested: false,
    });
}

#[allow(clippy::too_many_arguments)]
fn handle_input(
    keys: Res<ButtonInput<KeyCode>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    time: Res<Time>,
    app_state: Res<State<AppState>>,
    mut next_state: ResMut<NextState<AppState>>,
    mut session: ResMut<GameSession>,
    mut egui_contexts: EguiContexts,
) {
    let egui_wants_kb = egui_contexts
        .ctx_mut()
        .is_ok_and(|ctx| ctx.egui_wants_keyboard_input());
    let egui_wants_ptr = egui_contexts
        .ctx_mut()
        .is_ok_and(|ctx| ctx.egui_wants_pointer_input());

    // `Tab` toggles between Race and live Team Garage overlay (unless editing a text input).
    if keys.just_pressed(KeyCode::Tab) && !egui_wants_kb {
        match app_state.get() {
            AppState::Race => {
                session.snapshot_poses();
                next_state.set(AppState::Garage);
            }
            AppState::Garage => {
                session.camera_rig.initialized = false;
                next_state.set(AppState::Race);
            }
        }
        return;
    }

    if *app_state.get() == AppState::Garage {
        if keys.just_pressed(KeyCode::Escape) && !egui_wants_kb {
            session.camera_rig.initialized = false;
            next_state.set(AppState::Race);
        }
        // Drag mouse on the 3D viewport to orbit around the player's car in the Garage.
        if mouse_buttons.pressed(MouseButton::Left) && !egui_wants_ptr {
            let delta = mouse_motion.delta;
            session.camera_rig.garage_orbit_yaw -= delta.x * 0.008;
            session.camera_rig.garage_orbit_pitch =
                (session.camera_rig.garage_orbit_pitch + delta.y * 0.006).clamp(0.06, 0.85);
        }
        session.controls = PlayerControls::default();
        return;
    }

    // --- Race Mode Controls ---
    if keys.just_pressed(KeyCode::KeyC) {
        session.camera_mode = match session.camera_mode {
            CameraMode::Chase => CameraMode::TCam,
            CameraMode::TCam => CameraMode::Chase,
        };
        session.camera_rig.initialized = false;
    }

    if keys.just_pressed(KeyCode::KeyM) {
        let car = &mut session.world.player_mut().car;
        car.auto_gearbox = !car.auto_gearbox;
    }

    if keys.just_pressed(KeyCode::BracketLeft) {
        session.world.player_mut().car.adjust_brake_bias(-0.01);
    }
    if keys.just_pressed(KeyCode::BracketRight) {
        session.world.player_mut().car.adjust_brake_bias(0.01);
    }

    if keys.just_pressed(KeyCode::KeyR) {
        session.world.recover_player();
        session.snapshot_poses();
        session.camera_rig.initialized = false;
    }

    let speed_ms = session.world.player().car.speed_ms();
    session
        .controls
        .update(&keys, speed_ms, time.delta_secs() as f64);
}

fn handle_restart(mut session: ResMut<GameSession>) {
    if session.restart_requested {
        session.restart_requested = false;
        session.world.restart();
        session.snapshot_poses();
        session.controls = PlayerControls::default();
        session.camera_rig.initialized = false;
    }
}

/// Runs strictly in `FixedUpdate` at 500 Hz (`FIXED_DT = 0.002 s`).
fn step_simulation(mut session: ResMut<GameSession>) {
    let _ = FIXED_DT;
    session.snapshot_poses();
    let input = session.controls.take_tick_input();
    session.world.step_fixed(input);
}

/// Smoothly interpolates all 3D car & wheel transforms between the previous and current
/// 500 Hz physics snapshots using Bevy's `Time::<Fixed>::overstep_fraction_f64()`.
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
fn sync_car_transforms(
    session: Res<GameSession>,
    app_state: Res<State<AppState>>,
    fixed: Res<Time<Fixed>>,
    mut cars: Query<
        (&CarVisual, &mut Transform),
        (
            Without<WheelSteerVisual>,
            Without<WheelSpinVisual>,
            Without<DrsFlapVisual>,
            Without<FrontFlapVisual>,
            Without<SteeringWheelVisual>,
        ),
    >,
    mut wheel_steers: Query<
        (&WheelSteerVisual, &mut Transform),
        (
            Without<CarVisual>,
            Without<WheelSpinVisual>,
            Without<DrsFlapVisual>,
            Without<FrontFlapVisual>,
            Without<SteeringWheelVisual>,
        ),
    >,
    mut wheel_spins: Query<
        (&WheelSpinVisual, &mut Transform),
        (
            Without<CarVisual>,
            Without<WheelSteerVisual>,
            Without<DrsFlapVisual>,
            Without<FrontFlapVisual>,
            Without<SteeringWheelVisual>,
        ),
    >,
    mut drs_flaps: Query<
        (&DrsFlapVisual, &mut Transform),
        (
            Without<CarVisual>,
            Without<WheelSteerVisual>,
            Without<WheelSpinVisual>,
            Without<FrontFlapVisual>,
            Without<SteeringWheelVisual>,
        ),
    >,
    mut front_flaps: Query<
        (&FrontFlapVisual, &mut Transform),
        (
            Without<CarVisual>,
            Without<WheelSteerVisual>,
            Without<WheelSpinVisual>,
            Without<DrsFlapVisual>,
            Without<SteeringWheelVisual>,
        ),
    >,
    mut steering_wheels: Query<
        (&SteeringWheelVisual, &mut Transform),
        (
            Without<CarVisual>,
            Without<WheelSteerVisual>,
            Without<WheelSpinVisual>,
            Without<DrsFlapVisual>,
            Without<FrontFlapVisual>,
        ),
    >,
) {
    let alpha = if *app_state.get() == AppState::Race {
        fixed.overstep_fraction_f64()
    } else {
        1.0
    };

    let poses: Vec<CarPose> = (0..session.world.entrants.len())
        .map(|i| session.interpolated_pose(i, alpha))
        .collect();

    for (car_vis, mut tf) in &mut cars {
        let p = &poses[car_vis.0];
        tf.translation = p.position.as_vec3();
        tf.rotation = p.orientation.as_quat();
    }

    for (ws, mut tf) in &mut wheel_steers {
        let p = &poses[ws.entrant];
        let comp = p.wheel_compression[ws.wheel_index].clamp(-0.045, 0.055) as f32;
        tf.translation = ws.base_local_pos + Vec3::Y * comp;
        tf.rotation = Quat::from_rotation_y(p.wheel_steer[ws.wheel_index] as f32);
    }

    for (spin, mut tf) in &mut wheel_spins {
        let p = &poses[spin.entrant];
        tf.rotation = Quat::from_rotation_x(p.wheel_rotation[spin.wheel_index] as f32);
    }

    for (drs, mut tf) in &mut drs_flaps {
        let wing = session.world.entrants[drs.entrant].car.aero_wing_angle;
        let flap_open = poses[drs.entrant].drs_flap as f32;
        // Closed pitch scales with aero_wing_angle (-12° low drag -> -34° max downforce);
        // opening DRS flattens the upper flap nearly horizontal!
        let closed_pitch = -(0.20 + 0.40 * wing);
        let open_pitch = 0.03;
        let pitch = closed_pitch + (open_pitch - closed_pitch) * flap_open;
        tf.rotation = Quat::from_rotation_x(pitch);
    }

    for (ff, mut tf) in &mut front_flaps {
        let wing = session.world.entrants[ff.entrant].car.aero_wing_angle;
        // Front aero flap visibly angles steeper as aero_wing_angle rises.
        let pitch = -(0.12 + 0.32 * wing);
        tf.rotation = Quat::from_rotation_x(pitch);
    }

    for (sw, mut tf) in &mut steering_wheels {
        let steer_rad = poses[sw.entrant].wheel_steer[0] as f32;
        tf.rotation = sw.base_rotation * Quat::from_rotation_z(-steer_rad * 5.0);
    }
}

/// Syncs the 5 overhead 3D start lights on the start/finish gantry to the race countdown phase.
fn sync_start_lights(
    session: Res<GameSession>,
    start_lights: Res<StartLightMaterials>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let lit = match session.world.phase {
        RacePhase::Countdown { lights, .. } => lights as usize,
        _ => 0,
    };
    for (i, handle) in start_lights.pods.iter().enumerate() {
        if let Some(mut mat) = materials.get_mut(handle) {
            if i < lit {
                mat.base_color = Color::srgb(1.0, 0.08, 0.08);
                mat.emissive = LinearRgba::new(10.0, 0.4, 0.2, 1.0);
            } else {
                mat.base_color = Color::srgb(0.16, 0.04, 0.04);
                mat.emissive = LinearRgba::BLACK;
            }
        }
    }
}

fn update_camera(
    mut session: ResMut<GameSession>,
    app_state: Res<State<AppState>>,
    time: Res<Time>,
    fixed: Res<Time<Fixed>>,
    mut cam_q: Query<(&mut Transform, &mut Projection), With<MainCamera>>,
) {
    let Ok((mut tf, mut proj)) = cam_q.single_mut() else {
        return;
    };

    let dt = time.delta_secs().min(0.05) as f64;
    let alpha = if *app_state.get() == AppState::Race {
        fixed.overstep_fraction_f64()
    } else {
        1.0
    };
    let pose = session.interpolated_pose(PLAYER_ENTRANT, alpha);

    // --- Garage 3D Live Showcase Orbit Camera ---
    if *app_state.get() == AppState::Garage {
        let car_yaw = yaw_of_quat(pose.orientation) as f32;
        let orbit_yaw = car_yaw + session.camera_rig.garage_orbit_yaw;
        let pitch = session.camera_rig.garage_orbit_pitch;
        let dist = 6.1_f32;
        let offset = Vec3::new(
            orbit_yaw.sin() * pitch.cos() * dist,
            pitch.sin() * dist + 0.55,
            orbit_yaw.cos() * pitch.cos() * dist,
        );
        // Shift framing slightly left so the car sits cleanly to the right of the left-docked Garage panel.
        let focus = pose.position.as_vec3() + Vec3::Y * 0.28;
        let eye = focus + offset;
        let right = (focus - eye).cross(Vec3::Y).normalize_or(Vec3::X);
        let framed_target = focus - right * 1.15;

        *tf = Transform::from_translation(eye).looking_at(framed_target, Vec3::Y);
        if let Projection::Perspective(lens) = proj.as_mut() {
            lens.fov = 46.0_f32.to_radians();
        }
        return;
    }

    // --- Race Cameras: Chase Cam & T-Cam ---
    let (car_vel, speed, max_rough) = {
        let car = &session.world.entrants[PLAYER_ENTRANT].car;
        let max_rough = car
            .wheels
            .iter()
            .map(|w| w.surface_roughness)
            .fold(0.0_f64, f64::max);
        (car.velocity, car.speed_ms(), max_rough)
    };
    let car_yaw = yaw_of_quat(pose.orientation);
    let vib = ((session.world.race_time * 28.0).sin()
        + (session.world.race_time * 51.0).sin() * 0.35)
        * max_rough
        * (speed / 45.0).min(1.0)
        * 0.028;

    match session.camera_mode {
        CameraMode::Chase => {
            let rig = &mut session.camera_rig;
            let wrap = |a: f64| (a + PI).rem_euclid(TAU) - PI;
            let speed_norm = (speed / 92.0).clamp(0.0, 1.0);
            rig.speed_norm += (speed_norm - rig.speed_norm) * (1.0 - (-dt * 3.5).exp());

            // Lean slightly toward velocity heading on slides so car yaw reads against the track.
            let vel_yaw = if speed > 8.0 {
                car_vel.x.atan2(car_vel.z)
            } else {
                car_yaw
            };
            let lean = 0.45 * ((speed - 10.0) / 22.0).clamp(0.0, 1.0);
            let aim_yaw = car_yaw + wrap(vel_yaw - car_yaw).clamp(-0.55, 0.55) * lean;

            let cut = !rig.initialized || rig.position.distance(pose.position) > 25.0;
            if cut {
                rig.yaw = car_yaw;
            } else {
                rig.yaw += wrap(aim_yaw - rig.yaw) * (1.0 - (-dt * 7.5).exp());
            }

            let fwd = DVec3::new(rig.yaw.sin(), 0.0, rig.yaw.cos());
            let dist = 6.1 + rig.speed_norm * 0.75;
            let desired_eye = pose.position - fwd * dist + DVec3::Y * 1.95;
            let desired_target = pose.position + fwd * 8.0 + DVec3::Y * 0.65;

            if cut {
                rig.position = desired_eye;
                rig.target = desired_target;
                rig.initialized = true;
            } else {
                // Predictive translation advance before exponential smoothing (eliminates frame lag).
                let advance = car_vel * dt;
                rig.position += advance;
                rig.target += advance;
                let follow = 1.0 - (-dt * 14.0).exp();
                rig.position += (desired_eye - rig.position) * follow;
                rig.target += (desired_target - rig.target) * follow;
            }

            let eye = rig.position + DVec3::Y * vib;
            *tf = Transform::from_translation(eye.as_vec3())
                .looking_at(rig.target.as_vec3(), Vec3::Y);

            if let Projection::Perspective(lens) = proj.as_mut() {
                let target_fov = 55.0 + rig.speed_norm as f32 * 11.0;
                if cut {
                    rig.fov_deg = target_fov;
                } else {
                    rig.fov_deg += (target_fov - rig.fov_deg) * (1.0 - (-(dt as f32) * 5.0).exp());
                }
                lens.fov = rig.fov_deg.to_radians();
            }
        }
        CameraMode::TCam => {
            // Roll-hoop onboard F1 T-Cam looking down over the Halo, cockpit, and front wheels.
            let eye = pose.position
                + pose.orientation * DVec3::new(0.0, 0.84, -0.34)
                + DVec3::Y * (vib * 0.45);
            // Stabilize horizon softly (dampen 65% of chassis pitch/roll so bumps feel crisp, not dizzy).
            let (yaw, pitch, roll) = pose.orientation.to_euler(glam::EulerRot::YXZ);
            let stab_q = DQuat::from_euler(glam::EulerRot::YXZ, yaw, pitch * 0.35, roll * 0.35);
            let look_dir = stab_q * DVec3::new(0.0, -0.145, 1.0).normalize();
            let target = eye + look_dir * 30.0;

            *tf = Transform::from_translation(eye.as_vec3()).looking_at(target.as_vec3(), Vec3::Y);
            if let Projection::Perspective(lens) = proj.as_mut() {
                lens.fov = 62.0_f32.to_radians();
            }
            session.camera_rig.initialized = true;
        }
    }
}

fn yaw_of_quat(q: DQuat) -> f64 {
    let fwd = q * DVec3::Z;
    fwd.x.atan2(fwd.z)
}
