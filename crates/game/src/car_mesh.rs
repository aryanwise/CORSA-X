//! Procedural open-wheel F1 chassis builder bound to live `StandardMaterial` slots
//! for the player team's primary, secondary, accent, and helmet colors.

use bevy::{
    asset::RenderAssetUsages,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
};
use sim::{
    physics::{CG_HEIGHT_M, CG_TO_FRONT_M, CG_TO_REAR_M, TRACK_FRONT_M, TRACK_REAR_M},
    rgb_u8_to_f32, RaceWorld, TeamConfig,
};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// Live material handles shared by BOTH player-team cars (Car #1 Player and Car #2 AI Teammate).
/// Mutating these assets in the Garage overlay immediately updates both cars on track.
#[derive(Resource, Clone)]
pub struct TeamMaterials {
    pub primary: Handle<StandardMaterial>,
    pub secondary: Handle<StandardMaterial>,
    pub accent: Handle<StandardMaterial>,
    pub helmets: [Handle<StandardMaterial>; 2],
}

impl TeamMaterials {
    pub fn apply_team_config(&self, team: &TeamConfig, materials: &mut Assets<StandardMaterial>) {
        if let Some(mut m) = materials.get_mut(&self.primary) {
            m.base_color = rgb_color(team.primary_color);
        }
        if let Some(mut m) = materials.get_mut(&self.secondary) {
            m.base_color = rgb_color(team.secondary_color);
        }
        if let Some(mut m) = materials.get_mut(&self.accent) {
            m.base_color = rgb_color(team.accent_color);
        }
        for i in 0..2 {
            if let Some(mut m) = materials.get_mut(&self.helmets[i]) {
                m.base_color = rgb_color(team.drivers[i].helmet_color);
            }
        }
    }
}

/// Root visual entity for entrant `0..entrants.len()`.
#[derive(Component)]
pub struct CarVisual(pub usize);

/// Steering knuckle entity for a wheel (handles vertical suspension travel and front steering).
#[derive(Component)]
pub struct WheelSteerVisual {
    pub entrant: usize,
    pub wheel_index: usize,
    pub base_local_pos: Vec3,
}

/// Spinning wheel + rim + spokes entity (child of `WheelSteerVisual`).
#[derive(Component)]
pub struct WheelSpinVisual {
    pub entrant: usize,
    pub wheel_index: usize,
}

/// Hinged rear-wing DRS upper flap that opens smoothly with DRS and pitches with `aero_wing_angle`.
#[derive(Component)]
pub struct DrsFlapVisual {
    pub entrant: usize,
}

/// Front-wing upper flap that visibly pitches with `aero_wing_angle`.
#[derive(Component)]
pub struct FrontFlapVisual {
    pub entrant: usize,
}

/// Cockpit steering wheel that rotates with steering input.
#[derive(Component)]
pub struct SteeringWheelVisual {
    pub entrant: usize,
    pub base_rotation: Quat,
}

pub fn rgb_color(rgb: [u8; 3]) -> Color {
    let [r, g, b] = rgb_u8_to_f32(rgb);
    Color::srgb(r, g, b)
}

fn paint_material(rgb: [u8; 3]) -> StandardMaterial {
    StandardMaterial {
        base_color: rgb_color(rgb),
        metallic: 0.22,
        perceptual_roughness: 0.26,
        reflectance: 0.55,
        clearcoat: 0.45,
        clearcoat_perceptual_roughness: 0.14,
        ..default()
    }
}

fn satin_material(rgb: [u8; 3]) -> StandardMaterial {
    StandardMaterial {
        base_color: rgb_color(rgb),
        metallic: 0.08,
        perceptual_roughness: 0.52,
        reflectance: 0.35,
        ..default()
    }
}

fn helmet_material(rgb: [u8; 3]) -> StandardMaterial {
    StandardMaterial {
        base_color: rgb_color(rgb),
        metallic: 0.35,
        perceptual_roughness: 0.16,
        clearcoat: 0.75,
        clearcoat_perceptual_roughness: 0.08,
        ..default()
    }
}

struct SharedCarMeshes {
    monocoque: Handle<Mesh>,
    engine_cover: Handle<Mesh>,
    sidepod_left: Handle<Mesh>,
    sidepod_right: Handle<Mesh>,
    halo_arch: Handle<Mesh>,
    floor: Handle<Mesh>,
    front_mainplane: Handle<Mesh>,
    front_flap: Handle<Mesh>,
    front_endplate: Handle<Mesh>,
    rear_mainplane: Handle<Mesh>,
    rear_drs_flap: Handle<Mesh>,
    rear_beam: Handle<Mesh>,
    rear_endplate: Handle<Mesh>,
    shark_fin: Handle<Mesh>,
    front_tyre: Handle<Mesh>,
    rear_tyre: Handle<Mesh>,
    rim_barrel: Handle<Mesh>,
    sidewall_ring: Handle<Mesh>,
    spoke_bar: Handle<Mesh>,
    brake_disc: Handle<Mesh>,
    helmet: Handle<Mesh>,
    visor: Handle<Mesh>,
    wishbone: Handle<Mesh>,
    tcam_pod: Handle<Mesh>,
    steering_wheel: Handle<Mesh>,
}

/// Spawns procedural 3D F1 open-wheel chassis meshes for all entrants in `world`
/// and registers live `TeamMaterials` for instant Garage livery editing.
pub fn spawn_cars(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    world: &RaceWorld,
) -> TeamMaterials {
    // Live shared material handles for the player's team (Car #1 + Car #2).
    let team_mats = TeamMaterials {
        primary: materials.add(paint_material(world.team.primary_color)),
        secondary: materials.add(satin_material(world.team.secondary_color)),
        accent: materials.add(paint_material(world.team.accent_color)),
        helmets: [
            materials.add(helmet_material(world.team.drivers[0].helmet_color)),
            materials.add(helmet_material(world.team.drivers[1].helmet_color)),
        ],
    };

    // Shared structural & rubber materials.
    let carbon_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.08, 0.085, 0.095),
        metallic: 0.15,
        perceptual_roughness: 0.52,
        reflectance: 0.35,
        ..default()
    });
    let rubber_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.06, 0.06, 0.065),
        metallic: 0.0,
        perceptual_roughness: 0.84,
        reflectance: 0.25,
        ..default()
    });
    let rim_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.55, 0.58, 0.62),
        metallic: 0.85,
        perceptual_roughness: 0.28,
        ..default()
    });
    let brake_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.28, 0.26, 0.24),
        metallic: 0.72,
        perceptual_roughness: 0.42,
        ..default()
    });
    let visor_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.03, 0.04, 0.07),
        metallic: 0.90,
        perceptual_roughness: 0.08,
        clearcoat: 1.0,
        ..default()
    });
    let rain_light_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.08, 0.08),
        emissive: LinearRgba::new(4.5, 0.25, 0.15, 1.0),
        ..default()
    });

    let shared = build_shared_car_meshes(meshes);

    for (entrant_idx, entrant) in world.entrants.iter().enumerate() {
        let (primary_mat, secondary_mat, accent_mat, helmet_mat) =
            if let Some(slot) = entrant.meta.player_team_slot {
                (
                    team_mats.primary.clone(),
                    team_mats.secondary.clone(),
                    team_mats.accent.clone(),
                    team_mats.helmets[slot.min(1)].clone(),
                )
            } else {
                (
                    materials.add(paint_material(entrant.meta.primary_color)),
                    materials.add(satin_material(entrant.meta.secondary_color)),
                    materials.add(paint_material(entrant.meta.accent_color)),
                    materials.add(helmet_material(entrant.meta.helmet_color)),
                )
            };

        let pose = entrant.car.pose();
        let root_transform = Transform {
            translation: pose.position.as_vec3(),
            rotation: pose.orientation.as_quat(),
            scale: Vec3::ONE,
        };

        commands
            .spawn((
                Name::new(format!("car-{entrant_idx}-{}", entrant.meta.driver_name)),
                CarVisual(entrant_idx),
                root_transform,
                Visibility::default(),
            ))
            .with_children(|car| {
                // 1. Sculpted monocoque nose cone & survival cell
                car.spawn((
                    Mesh3d(shared.monocoque.clone()),
                    MeshMaterial3d(primary_mat.clone()),
                    Transform::IDENTITY,
                ));

                // Nose livery accent stripe along upper nose ridge
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.11, 0.025, 1.75))),
                    MeshMaterial3d(accent_mat.clone()),
                    Transform::from_xyz(0.0, 0.145, 1.48)
                        .with_rotation(Quat::from_rotation_x(0.165)),
                ));

                // 2. Engine cover & airbox cowling
                car.spawn((
                    Mesh3d(shared.engine_cover.clone()),
                    MeshMaterial3d(primary_mat.clone()),
                    Transform::IDENTITY,
                ));

                // Airbox dark intake opening
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.22, 0.18, 0.14))),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::from_xyz(0.0, 0.55, -0.35),
                ));

                // Dorsal shark fin (accent color)
                car.spawn((
                    Mesh3d(shared.shark_fin.clone()),
                    MeshMaterial3d(accent_mat.clone()),
                    Transform::IDENTITY,
                ));

                // Roll-hoop T-Cam pod (mounted atop airbox)
                car.spawn((
                    Mesh3d(shared.tcam_pod.clone()),
                    MeshMaterial3d(accent_mat.clone()),
                    Transform::from_xyz(0.0, 0.72, -0.36),
                ));
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.04, 0.10, 0.08))),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::from_xyz(0.0, 0.66, -0.36),
                ));

                // 3. Sculpted undercut sidepods (left & right)
                car.spawn((
                    Mesh3d(shared.sidepod_left.clone()),
                    MeshMaterial3d(primary_mat.clone()),
                    Transform::IDENTITY,
                ));
                car.spawn((
                    Mesh3d(shared.sidepod_right.clone()),
                    MeshMaterial3d(primary_mat.clone()),
                    Transform::IDENTITY,
                ));

                // Sidepod dark radiator inlets + secondary lower sills
                for side in [-1.0_f32, 1.0_f32] {
                    car.spawn((
                        Mesh3d(meshes.add(Cuboid::new(0.28, 0.18, 0.08))),
                        MeshMaterial3d(carbon_mat.clone()),
                        Transform::from_xyz(side * 0.44, 0.07, 0.46),
                    ));
                    car.spawn((
                        Mesh3d(meshes.add(Cuboid::new(0.05, 0.06, 1.55))),
                        MeshMaterial3d(secondary_mat.clone()),
                        Transform::from_xyz(side * 0.66, -0.15, -0.45),
                    ));
                    car.spawn((
                        Mesh3d(meshes.add(Cuboid::new(0.03, 0.045, 1.38))),
                        MeshMaterial3d(accent_mat.clone()),
                        Transform::from_xyz(side * 0.64, 0.11, -0.42)
                            .with_rotation(Quat::from_rotation_y(-side * 0.09)),
                    ));
                }

                // 4. Venturi floor, rear diffuser, and rear LED rain light
                car.spawn((
                    Mesh3d(shared.floor.clone()),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::IDENTITY,
                ));
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.07, 0.11, 0.06))),
                    MeshMaterial3d(rain_light_mat.clone()),
                    Transform::from_xyz(0.0, -0.06, -2.02),
                ));

                // 5. Halo cockpit protection arch + central front pillar
                car.spawn((
                    Mesh3d(shared.halo_arch.clone()),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::IDENTITY,
                ));
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.042, 0.25, 0.065))),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::from_xyz(0.0, 0.36, 0.63)
                        .with_rotation(Quat::from_rotation_x(0.45)),
                ));

                // 6. Cockpit tub, driver shoulders, custom-colored helmet, visor, & steering wheel
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.42, 0.18, 0.72))),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::from_xyz(0.0, 0.08, 0.06),
                ));
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.36, 0.16, 0.24))),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::from_xyz(0.0, 0.20, -0.10),
                ));
                // Driver Helmet (live material slot)
                car.spawn((
                    Mesh3d(shared.helmet.clone()),
                    MeshMaterial3d(helmet_mat.clone()),
                    Transform::from_xyz(0.0, 0.37, -0.06),
                ));
                car.spawn((
                    Mesh3d(shared.visor.clone()),
                    MeshMaterial3d(visor_mat.clone()),
                    Transform::from_xyz(0.0, 0.375, 0.045),
                ));
                // Steering wheel
                let sw_base_rot = Quat::from_rotation_x(-0.32);
                car.spawn((
                    SteeringWheelVisual {
                        entrant: entrant_idx,
                        base_rotation: sw_base_rot,
                    },
                    Mesh3d(shared.steering_wheel.clone()),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::from_xyz(0.0, 0.27, 0.44).with_rotation(sw_base_rot),
                ));

                // 7. Multi-element Front Wing
                car.spawn((
                    Mesh3d(shared.front_mainplane.clone()),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::from_xyz(0.0, -0.21, 2.46),
                ));
                // Upper front aero flap (pitches live with aero_wing_angle)
                car.spawn((
                    FrontFlapVisual {
                        entrant: entrant_idx,
                    },
                    Mesh3d(shared.front_flap.clone()),
                    MeshMaterial3d(primary_mat.clone()),
                    Transform::from_xyz(0.0, -0.145, 2.28),
                ));
                // Front wing endplates (accent)
                for side in [-1.0_f32, 1.0_f32] {
                    car.spawn((
                        Mesh3d(shared.front_endplate.clone()),
                        MeshMaterial3d(accent_mat.clone()),
                        Transform::from_xyz(side * 0.94, -0.13, 2.38),
                    ));
                    // Nose-to-wing mounting pylons
                    car.spawn((
                        Mesh3d(meshes.add(Cuboid::new(0.025, 0.14, 0.22))),
                        MeshMaterial3d(carbon_mat.clone()),
                        Transform::from_xyz(side * 0.08, -0.16, 2.38),
                    ));
                }

                // 8. Multi-element Rear Wing + Pivoting DRS Upper Flap
                // Central swan-neck pylon
                car.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.04, 0.56, 0.26))),
                    MeshMaterial3d(carbon_mat.clone()),
                    Transform::from_xyz(0.0, 0.30, -1.86)
                        .with_rotation(Quat::from_rotation_x(-0.18)),
                ));
                // Lower beam wing
                car.spawn((
                    Mesh3d(shared.rear_beam.clone()),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::from_xyz(0.0, 0.08, -1.94)
                        .with_rotation(Quat::from_rotation_x(-0.22)),
                ));
                // Mainplane
                car.spawn((
                    Mesh3d(shared.rear_mainplane.clone()),
                    MeshMaterial3d(secondary_mat.clone()),
                    Transform::from_xyz(0.0, 0.53, -1.93)
                        .with_rotation(Quat::from_rotation_x(-0.14)),
                ));
                // Pivoting DRS Upper Flap (accent color so opening is unmistakable!)
                car.spawn((
                    DrsFlapVisual {
                        entrant: entrant_idx,
                    },
                    Mesh3d(shared.rear_drs_flap.clone()),
                    MeshMaterial3d(accent_mat.clone()),
                    Transform::from_xyz(0.0, 0.635, -2.01),
                ));
                // Rear wing sculpted endplates
                for side in [-1.0_f32, 1.0_f32] {
                    car.spawn((
                        Mesh3d(shared.rear_endplate.clone()),
                        MeshMaterial3d(primary_mat.clone()),
                        Transform::from_xyz(side * 0.52, 0.44, -1.94),
                    ));
                }

                // 9. Double-Wishbone Carbon Suspension Links
                for &(z_axle, half_track) in &[
                    (CG_TO_FRONT_M as f32, TRACK_FRONT_M as f32 * 0.5),
                    (-(CG_TO_REAR_M as f32), TRACK_REAR_M as f32 * 0.5),
                ] {
                    for side in [-1.0_f32, 1.0_f32] {
                        for &y_arm in &[0.12_f32, -0.05_f32] {
                            for &z_off in &[-0.14_f32, 0.14_f32] {
                                car.spawn((
                                    Mesh3d(shared.wishbone.clone()),
                                    MeshMaterial3d(carbon_mat.clone()),
                                    Transform::from_xyz(side * half_track * 0.52, y_arm, z_axle + z_off * 0.5)
                                        .with_rotation(Quat::from_rotation_y(-side * z_off * 1.1)),
                                ));
                            }
                        }
                    }
                }

                // 10. Four Independent Wheel Assemblies (Steer + Suspension + Spin)
                let wheel_positions = [
                    Vec3::new((TRACK_FRONT_M * 0.5) as f32, 0.352 - CG_HEIGHT_M as f32, CG_TO_FRONT_M as f32),
                    Vec3::new(-(TRACK_FRONT_M * 0.5) as f32, 0.352 - CG_HEIGHT_M as f32, CG_TO_FRONT_M as f32),
                    Vec3::new((TRACK_REAR_M * 0.5) as f32, 0.350 - CG_HEIGHT_M as f32, -(CG_TO_REAR_M as f32)),
                    Vec3::new(-(TRACK_REAR_M * 0.5) as f32, 0.350 - CG_HEIGHT_M as f32, -(CG_TO_REAR_M as f32)),
                ];

                for (w_idx, base_pos) in wheel_positions.into_iter().enumerate() {
                    let is_front = w_idx < 2;
                    let is_left = w_idx % 2 == 0;
                    let tyre_mesh = if is_front {
                        shared.front_tyre.clone()
                    } else {
                        shared.rear_tyre.clone()
                    };
                    let half_w = if is_front { 0.152_f32 } else { 0.202_f32 };
                    let outer_sign = if is_left { 1.0_f32 } else { -1.0_f32 };

                    car.spawn((
                        WheelSteerVisual {
                            entrant: entrant_idx,
                            wheel_index: w_idx,
                            base_local_pos: base_pos,
                        },
                        Transform::from_translation(base_pos),
                        Visibility::default(),
                    ))
                    .with_children(|knuckle| {
                        // Brake rotor stays on the upright
                        knuckle.spawn((
                            Mesh3d(shared.brake_disc.clone()),
                            MeshMaterial3d(brake_mat.clone()),
                            Transform::from_xyz(-outer_sign * (half_w * 0.65), 0.0, 0.0)
                                .with_rotation(Quat::from_rotation_z(FRAC_PI_2)),
                        ));

                        // Spinning tyre, rim, sidewall accent ring, and spokes
                        knuckle
                            .spawn((
                                WheelSpinVisual {
                                    entrant: entrant_idx,
                                    wheel_index: w_idx,
                                },
                                Transform::IDENTITY,
                                Visibility::default(),
                            ))
                            .with_children(|spin| {
                                // Main rubber tyre barrel (axis along +X)
                                spin.spawn((
                                    Mesh3d(tyre_mesh),
                                    MeshMaterial3d(rubber_mat.clone()),
                                    Transform::from_rotation(Quat::from_rotation_z(FRAC_PI_2)),
                                ));
                                // Metallic inner wheel rim
                                spin.spawn((
                                    Mesh3d(shared.rim_barrel.clone()),
                                    MeshMaterial3d(rim_mat.clone()),
                                    Transform::from_xyz(outer_sign * (half_w * 0.25), 0.0, 0.0)
                                        .with_rotation(Quat::from_rotation_z(FRAC_PI_2)),
                                ));
                                // Pirelli-style outer sidewall accent ring
                                spin.spawn((
                                    Mesh3d(shared.sidewall_ring.clone()),
                                    MeshMaterial3d(accent_mat.clone()),
                                    Transform::from_xyz(outer_sign * (half_w + 0.002), 0.0, 0.0),
                                ));
                                // 3 visible cross-spokes so wheel rotation reads clearly at every speed
                                for k in 0..3 {
                                    let angle = k as f32 * (PI / 3.0);
                                    spin.spawn((
                                        Mesh3d(shared.spoke_bar.clone()),
                                        MeshMaterial3d(rim_mat.clone()),
                                        Transform::from_xyz(outer_sign * (half_w - 0.015), 0.0, 0.0)
                                            .with_rotation(Quat::from_rotation_x(angle)),
                                    ));
                                }
                            });
                    });
                }
            });
    }

    team_mats
}

fn build_shared_car_meshes(meshes: &mut Assets<Mesh>) -> SharedCarMeshes {
    // 1. Lofted Monocoque Nose & Survival Cell (from behind cockpit z=-0.65 to nose tip z=+2.60)
    let monocoque_sections: Vec<(f32, Vec<[f32; 2]>)> = vec![
        (-0.65, rounded_rect_profile(0.29, -0.22, 0.34)),
        (0.15, rounded_rect_profile(0.31, -0.22, 0.27)),
        (0.85, rounded_rect_profile(0.24, -0.20, 0.25)),
        (1.55, rounded_rect_profile(0.16, -0.18, 0.14)),
        (2.15, rounded_rect_profile(0.11, -0.17, 0.01)),
        (2.60, rounded_rect_profile(0.06, -0.17, -0.08)),
    ];
    let monocoque = meshes.add(build_lofted_mesh(&monocoque_sections, true));

    // 2. Sculpted Engine Cover & Airbox (z = -1.96 to z = -0.32)
    let engine_sections: Vec<(f32, Vec<[f32; 2]>)> = vec![
        (-1.96, rounded_rect_profile(0.10, -0.18, 0.16)),
        (-1.50, rounded_rect_profile(0.22, -0.20, 0.32)),
        (-0.95, rounded_rect_profile(0.28, -0.21, 0.50)),
        (-0.32, rounded_rect_profile(0.24, -0.21, 0.62)),
    ];
    let engine_cover = meshes.add(build_lofted_mesh(&engine_sections, true));

    // 3. Sculpted Sidepods (Left +X and mirrored Right -X)
    let make_sidepod = |side: f32| -> Mesh {
        let profile = |x_in: f32, x_out: f32, y_bot: f32, y_top: f32| -> Vec<[f32; 2]> {
            let x0 = side * x_in;
            let x1 = side * x_out;
            let xm = side * (x_in + (x_out - x_in) * 0.78);
            let pts = vec![
                [x0, y_bot],
                [x1 * 0.92, y_bot],
                [x1, y_bot + (y_top - y_bot) * 0.35],
                [x1, y_bot + (y_top - y_bot) * 0.78],
                [xm, y_top],
                [x0, y_top],
            ];
            if side < 0.0 {
                pts.into_iter().rev().collect()
            } else {
                pts
            }
        };
        let sections = vec![
            (-1.68, profile(0.12, 0.28, -0.21, 0.05)),
            (-1.15, profile(0.18, 0.56, -0.21, 0.16)),
            (-0.45, profile(0.22, 0.69, -0.19, 0.24)),
            (0.25, profile(0.24, 0.68, -0.16, 0.22)),
            (0.48, profile(0.24, 0.58, -0.12, 0.18)),
        ];
        build_lofted_mesh(&sections, true)
    };
    let sidepod_left = meshes.add(make_sidepod(1.0));
    let sidepod_right = meshes.add(make_sidepod(-1.0));

    // 4. Curved Halo Arch sweeping around cockpit
    let halo_arch = meshes.add(build_halo_arch_mesh());

    // 5. Dorsal Shark Fin (thin tapered blade)
    let shark_fin = meshes.add(build_shark_fin_mesh());

    // 6. Venturi Floor & Diffuser slab
    let floor = meshes.add(build_floor_mesh());

    // 7. Sidewall circular ring mesh (lies in YZ plane at local X = 0)
    let sidewall_ring = meshes.add(build_sidewall_ring_mesh(0.255, 0.295, 28));

    SharedCarMeshes {
        monocoque,
        engine_cover,
        sidepod_left,
        sidepod_right,
        halo_arch,
        floor,
        front_mainplane: meshes.add(Cuboid::new(1.88, 0.032, 0.28)),
        front_flap: meshes.add(Cuboid::new(1.82, 0.025, 0.22)),
        front_endplate: meshes.add(Cuboid::new(0.035, 0.22, 0.48)),
        rear_mainplane: meshes.add(Cuboid::new(1.02, 0.035, 0.26)),
        rear_drs_flap: meshes.add(Cuboid::new(1.00, 0.028, 0.19)),
        rear_beam: meshes.add(Cuboid::new(0.96, 0.03, 0.18)),
        rear_endplate: meshes.add(Cuboid::new(0.032, 0.58, 0.44)),
        shark_fin,
        front_tyre: meshes.add(Cylinder::new(0.358, 0.305)),
        rear_tyre: meshes.add(Cylinder::new(0.356, 0.405)),
        rim_barrel: meshes.add(Cylinder::new(0.225, 0.26)),
        sidewall_ring,
        spoke_bar: meshes.add(Cuboid::new(0.022, 0.42, 0.032)),
        brake_disc: meshes.add(Cylinder::new(0.18, 0.035)),
        helmet: meshes.add(Sphere::new(0.145)),
        visor: meshes.add(Cuboid::new(0.22, 0.085, 0.12)),
        wishbone: meshes.add(Cuboid::new(0.68, 0.024, 0.042)),
        tcam_pod: meshes.add(Cuboid::new(0.28, 0.042, 0.085)),
        steering_wheel: meshes.add(Cuboid::new(0.27, 0.145, 0.035)),
    }
}

/// 8-point rounded cross-section in the `(X, Y)` plane for smooth lofted bodywork.
fn rounded_rect_profile(half_w: f32, y_bot: f32, y_top: f32) -> Vec<[f32; 2]> {
    let h = y_top - y_bot;
    let y_mid_lo = y_bot + h * 0.24;
    let y_mid_hi = y_bot + h * 0.78;
    let w_top = half_w * 0.68;
    let w_bot = half_w * 0.86;
    vec![
        [-w_bot, y_bot],
        [w_bot, y_bot],
        [half_w, y_mid_lo],
        [half_w * 0.94, y_mid_hi],
        [w_top, y_top],
        [-w_top, y_top],
        [-half_w * 0.94, y_mid_hi],
        [-half_w, y_mid_lo],
    ]
}

/// Builds a closed lofted triangle-list mesh from ordered `(z, xy_ring)` cross-sections.
fn build_lofted_mesh(sections: &[(f32, Vec<[f32; 2]>)], cap_ends: bool) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let ring_len = sections[0].1.len();

    let push_tri = |pos: &mut Vec<[f32; 3]>,
                    nrm: &mut Vec<[f32; 3]>,
                    uv: &mut Vec<[f32; 2]>,
                    idx: &mut Vec<u32>,
                    a: Vec3,
                    b: Vec3,
                    c: Vec3| {
        let n = (b - a).cross(c - a).normalize_or(Vec3::Y);
        let base = pos.len() as u32;
        pos.extend_from_slice(&[a.to_array(), b.to_array(), c.to_array()]);
        nrm.extend_from_slice(&[n.to_array(), n.to_array(), n.to_array()]);
        uv.extend_from_slice(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]);
        idx.extend_from_slice(&[base, base + 1, base + 2]);
    };

    for s in 0..(sections.len() - 1) {
        let (z0, ref r0) = sections[s];
        let (z1, ref r1) = sections[s + 1];
        for i in 0..ring_len {
            let j = (i + 1) % ring_len;
            let p00 = Vec3::new(r0[i][0], r0[i][1], z0);
            let p01 = Vec3::new(r0[j][0], r0[j][1], z0);
            let p10 = Vec3::new(r1[i][0], r1[i][1], z1);
            let p11 = Vec3::new(r1[j][0], r1[j][1], z1);
            push_tri(&mut positions, &mut normals, &mut uvs, &mut indices, p00, p01, p11);
            push_tri(&mut positions, &mut normals, &mut uvs, &mut indices, p00, p11, p10);
        }
    }

    if cap_ends {
        // Rear cap (normal -Z)
        let (z0, ref r0) = sections[0];
        let c0 = r0
            .iter()
            .fold(Vec2::ZERO, |acc, p| acc + Vec2::from_array(*p))
            / ring_len as f32;
        let center0 = Vec3::new(c0.x, c0.y, z0);
        for i in 0..ring_len {
            let j = (i + 1) % ring_len;
            let a = Vec3::new(r0[i][0], r0[i][1], z0);
            let b = Vec3::new(r0[j][0], r0[j][1], z0);
            push_tri(&mut positions, &mut normals, &mut uvs, &mut indices, center0, b, a);
        }
        // Front cap (normal +Z)
        let (zn, ref rn) = sections[sections.len() - 1];
        let cn = rn
            .iter()
            .fold(Vec2::ZERO, |acc, p| acc + Vec2::from_array(*p))
            / ring_len as f32;
        let center_n = Vec3::new(cn.x, cn.y, zn);
        for i in 0..ring_len {
            let j = (i + 1) % ring_len;
            let a = Vec3::new(rn[i][0], rn[i][1], zn);
            let b = Vec3::new(rn[j][0], rn[j][1], zn);
            push_tri(&mut positions, &mut normals, &mut uvs, &mut indices, center_n, a, b);
        }
    }

    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
}

/// Tubular curved Halo safety ring sweeping around the driver cockpit.
fn build_halo_arch_mesh() -> Mesh {
    let path_steps = 16;
    let tube_sides = 8;
    let tube_r = 0.028_f32;
    let mut spine = Vec::with_capacity(path_steps + 1);
    for i in 0..=path_steps {
        let t = i as f32 / path_steps as f32;
        let theta = -0.15 + t * (PI + 0.30);
        let x = 0.30 * theta.cos();
        let z = -0.18 + 0.80 * theta.sin();
        let y = 0.34 + 0.135 * theta.sin().max(0.0);
        spine.push(Vec3::new(x, y, z));
    }

    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut uvs = Vec::new();
    let mut indices = Vec::new();

    for i in 0..spine.len() {
        let prev = spine[i.saturating_sub(1)];
        let next = spine[(i + 1).min(spine.len() - 1)];
        let tangent = (next - prev).normalize_or(Vec3::Z);
        let side = tangent.cross(Vec3::Y).normalize_or(Vec3::X);
        let up = side.cross(tangent).normalize_or(Vec3::Y);
        for k in 0..tube_sides {
            let a = k as f32 / tube_sides as f32 * TAU;
            let n = side * a.cos() + up * a.sin();
            let p = spine[i] + n * tube_r;
            positions.push(p.to_array());
            normals.push(n.to_array());
            uvs.push([i as f32 / path_steps as f32, k as f32 / tube_sides as f32]);
        }
    }

    for i in 0..(spine.len() - 1) {
        let base0 = (i * tube_sides) as u32;
        let base1 = ((i + 1) * tube_sides) as u32;
        for k in 0..tube_sides as u32 {
            let kn = (k + 1) % tube_sides as u32;
            indices.extend_from_slice(&[
                base0 + k,
                base1 + k,
                base1 + kn,
                base0 + k,
                base1 + kn,
                base0 + kn,
            ]);
        }
    }

    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
}

fn build_shark_fin_mesh() -> Mesh {
    let sections = vec![
        (-1.82, rounded_rect_profile(0.014, 0.14, 0.44)),
        (-1.25, rounded_rect_profile(0.018, 0.25, 0.56)),
        (-0.55, rounded_rect_profile(0.022, 0.38, 0.62)),
    ];
    build_lofted_mesh(&sections, true)
}

fn build_floor_mesh() -> Mesh {
    let sections = vec![
        (-1.85, rounded_rect_profile(0.62, -0.255, -0.215)),
        (-1.20, rounded_rect_profile(0.76, -0.265, -0.220)),
        (0.45, rounded_rect_profile(0.78, -0.265, -0.220)),
        (0.95, rounded_rect_profile(0.32, -0.255, -0.215)),
    ];
    build_lofted_mesh(&sections, true)
}

/// Thin circular annulus in the YZ plane for Pirelli-style coloured tyre sidewall stripes.
fn build_sidewall_ring_mesh(r_inner: f32, r_outer: f32, segments: usize) -> Mesh {
    let mut positions = Vec::with_capacity(segments * 4);
    let mut normals = Vec::with_capacity(segments * 4);
    let mut uvs = Vec::with_capacity(segments * 4);
    let mut indices = Vec::with_capacity(segments * 12);

    // Emit both +X and -X faces so one mesh works cleanly on both left and right wheels.
    for side in [1.0_f32, -1.0_f32] {
        let base = positions.len() as u32;
        for i in 0..segments {
            let a = i as f32 / segments as f32 * TAU;
            let (s, c) = a.sin_cos();
            positions.push([side * 0.001, c * r_inner, s * r_inner]);
            positions.push([side * 0.001, c * r_outer, s * r_outer]);
            normals.push([side, 0.0, 0.0]);
            normals.push([side, 0.0, 0.0]);
            uvs.push([0.0, 0.0]);
            uvs.push([1.0, 0.0]);
        }
        for i in 0..segments as u32 {
            let j = (i + 1) % segments as u32;
            let i0 = base + i * 2;
            let i1 = base + i * 2 + 1;
            let j0 = base + j * 2;
            let j1 = base + j * 2 + 1;
            if side > 0.0 {
                indices.extend_from_slice(&[i0, i1, j1, i0, j1, j0]);
            } else {
                indices.extend_from_slice(&[i0, j1, i1, i0, j0, j1]);
            }
        }
    }

    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
}
