//! Procedural 3D track ribbon, red/white kerbs, run-off, grass/gravel traps, safety barriers,
//! starting grid markings, and animated 5-light start/finish gantry generated from `sim::track`.

use bevy::{
    asset::RenderAssetUsages,
    image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor},
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
};
use sim::{
    track::{kerb_profile_m, BARRIER_MARGIN, KERB_WIDTH, RUNOFF_WIDTH},
    Track,
};

/// Live emissive materials for the 5 overhead F1 start-light pods on the start/finish gantry.
#[derive(Resource)]
pub struct StartLightMaterials {
    pub pods: [Handle<StandardMaterial>; 5],
}

/// Generates and spawns the complete 3D circuit geometry from `track`.
pub fn spawn_track(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    images: &mut Assets<Image>,
    track: &Track,
) -> StartLightMaterials {
    let asphalt_tex = create_asphalt_grain_texture(images);

    // 1. Main asphalt ribbon (vertex-colored racing line + white edge borders + grain texture)
    let asphalt_mesh = build_asphalt_mesh(track);
    commands.spawn((
        Name::new("track-asphalt"),
        Mesh3d(meshes.add(asphalt_mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            base_color_texture: Some(asphalt_tex),
            perceptual_roughness: 0.78,
            metallic: 0.0,
            reflectance: 0.38,
            ..default()
        })),
        Transform::IDENTITY,
    ));

    // 2. Raised alternating red & white kerbs
    let kerb_mesh = build_kerbs_mesh(track);
    commands.spawn((
        Name::new("track-kerbs"),
        Mesh3d(meshes.add(kerb_mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            perceptual_roughness: 0.52,
            metallic: 0.0,
            reflectance: 0.45,
            ..default()
        })),
        Transform::IDENTITY,
    ));

    // 3. Run-off, gravel traps, and grass verge skirt matching physics surfaces 1:1
    let shoulders_mesh = build_shoulders_mesh(track);
    commands.spawn((
        Name::new("track-shoulders"),
        Mesh3d(meshes.add(shoulders_mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            perceptual_roughness: 0.94,
            metallic: 0.0,
            reflectance: 0.22,
            ..default()
        })),
        Transform::IDENTITY,
    ));

    // 4. Outer track safety barriers (left & right walls)
    let barrier_mesh = build_barriers_mesh(track);
    commands.spawn((
        Name::new("track-barriers"),
        Mesh3d(meshes.add(barrier_mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            perceptual_roughness: 0.62,
            metallic: 0.08,
            ..default()
        })),
        Transform::IDENTITY,
    ));

    // 5. Broad surrounding landscape base plane below the circuit
    commands.spawn((
        Name::new("landscape-plane"),
        Mesh3d(meshes.add(Plane3d::default().mesh().size(3600.0, 3600.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.11, 0.26, 0.11),
            perceptual_roughness: 0.98,
            metallic: 0.0,
            reflectance: 0.15,
            ..default()
        })),
        Transform::from_xyz(-300.0, -2.5, -50.0),
    ));

    // 6. Checkered start/finish line + starting grid boxes + overhead gantry & 5 start lights
    spawn_start_finish_and_landmarks(commands, meshes, materials, track)
}

/// Builds a 128×128 seamless procedural asphalt grain texture so speed reads crisply on the road.
fn create_asphalt_grain_texture(images: &mut Assets<Image>) -> Handle<Image> {
    let size = 128_u32;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);
    for y in 0..size {
        for x in 0..size {
            let mut h = x
                .wrapping_mul(0x9E37_79B1)
                ^ y.wrapping_mul(0x85EB_CA77).rotate_left(13);
            h = (h ^ (h >> 16)).wrapping_mul(0x7FEB_352D);
            h = (h ^ (h >> 15)).wrapping_mul(0x846C_A68B);
            let n = ((h ^ (h >> 16)) & 255) as f32 / 255.0;
            // Subtle high-frequency aggregate modulation around bright neutral grey
            // (multiplied by asphalt vertex colors).
            let v = (212.0 + (n - 0.5) * 44.0).clamp(170.0, 255.0) as u8;
            pixels.extend_from_slice(&[v, v, v, 255]);
        }
    }
    let mut image = Image::new(
        Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        pixels,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::default(),
    );
    let mut sampler = ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        ..ImageSamplerDescriptor::linear()
    };
    sampler.set_anisotropic_filter(8);
    image.sampler = ImageSampler::Descriptor(sampler);
    images.add(image)
}

fn build_asphalt_mesh(track: &Track) -> Mesh {
    let n = track.stations.len();
    // Cross-section lateral fractions across [-half_width, +half_width]
    // White track-limit borders sit on the outermost 0.24 m bands.
    let cols = 9_usize;
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity((n + 1) * cols);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity((n + 1) * cols);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity((n + 1) * cols);
    let mut colors: Vec<[f32; 4]> = Vec::with_capacity((n + 1) * cols);
    let mut indices: Vec<u32> = Vec::with_capacity(n * (cols - 1) * 6);

    for step in 0..=n {
        let i = step % n;
        let st = &track.stations[i];
        let hw = st.half_width;
        let line_off = track.racing_line.offsets[i];
        let s_uv = step as f32 * 0.42;

        let lats = [
            -hw,
            -hw + 0.24,
            -hw + 0.28,
            -hw * 0.5,
            0.0,
            hw * 0.5,
            hw - 0.28,
            hw - 0.24,
            hw,
        ];

        for (c_idx, &lat) in lats.iter().enumerate() {
            let mut p = st.point_at(lat);
            // Match exact physics crown (+1.5 cm at centre)
            let crown = 0.015 * (1.0 - (lat / hw).powi(2));
            p.y += crown;

            let is_border = c_idx == 0 || c_idx == 1 || c_idx == 7 || c_idx == 8;
            let color = if is_border {
                // Crisp painted white track-limit line
                [0.86, 0.87, 0.88, 1.0]
            } else {
                // Dark tarmac with subtle darker rubbered racing line
                let dist_to_line = (lat - line_off).abs();
                let rubber = (1.0 - (dist_to_line / 2.2).min(1.0)) as f32;
                let base = 0.145 - 0.042 * rubber;
                [base, base * 1.01, base * 1.05, 1.0]
            };

            positions.push(p.as_vec3().to_array());
            normals.push(st.normal.as_vec3().to_array());
            uvs.push([(lat / hw) as f32 * 2.5, s_uv]);
            colors.push(color);
        }
    }

    for step in 0..n {
        let row0 = (step * cols) as u32;
        let row1 = ((step + 1) * cols) as u32;
        for c in 0..(cols - 1) as u32 {
            // Winding: (p00, p10, p11) and (p00, p11, p01) => +Y normal
            let p00 = row0 + c;
            let p01 = row0 + c + 1;
            let p10 = row1 + c;
            let p11 = row1 + c + 1;
            indices.extend_from_slice(&[p00, p10, p11, p00, p11, p01]);
        }
    }

    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    .with_inserted_indices(Indices::U32(indices))
}

fn build_kerbs_mesh(track: &Track) -> Mesh {
    let n = track.stations.len();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut colors: Vec<[f32; 4]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let red = [0.76, 0.06, 0.07, 1.0];
    let white = [0.90, 0.90, 0.90, 1.0];

    // Cross-section offsets outward from asphalt edge (m)
    let profile_out = [0.0_f64, 0.45, 0.95, KERB_WIDTH];

    for i in 0..n {
        let next = (i + 1) % n;
        let a = &track.stations[i];
        let b = &track.stations[next];
        let col = if i % 2 == 0 { red } else { white };

        for &(enabled, side) in &[(a.kerb_left, 1.0_f64), (a.kerb_right, -1.0_f64)] {
            if !enabled {
                continue;
            }
            for k in 0..(profile_out.len() - 1) {
                let o0 = profile_out[k];
                let o1 = profile_out[k + 1];
                let h0 = kerb_profile_m(o0) + 0.004;
                let h1 = kerb_profile_m(o1) + 0.004;

                let (l0, l1) = if side > 0.0 {
                    (a.half_width + o0, a.half_width + o1)
                } else {
                    (-(a.half_width + o1), -(a.half_width + o0))
                };
                let (hl0, hl1) = if side > 0.0 { (h0, h1) } else { (h1, h0) };

                let mut p00 = a.point_at(l0);
                p00.y += hl0;
                let mut p01 = a.point_at(l1);
                p01.y += hl1;
                let mut p10 = b.point_at(l0);
                p10.y += hl0;
                let mut p11 = b.point_at(l1);
                p11.y += hl1;

                let v00 = p00.as_vec3();
                let v01 = p01.as_vec3();
                let v10 = p10.as_vec3();
                let v11 = p11.as_vec3();
                let nrm = (v10 - v00).cross(v11 - v00).normalize_or(Vec3::Y).to_array();

                let base = positions.len() as u32;
                positions.extend_from_slice(&[
                    v00.to_array(),
                    v01.to_array(),
                    v10.to_array(),
                    v11.to_array(),
                ]);
                normals.extend_from_slice(&[nrm, nrm, nrm, nrm]);
                uvs.extend_from_slice(&[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]);
                colors.extend_from_slice(&[col, col, col, col]);
                indices.extend_from_slice(&[base, base + 2, base + 3, base, base + 3, base + 1]);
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
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    .with_inserted_indices(Indices::U32(indices))
}

fn build_shoulders_mesh(track: &Track) -> Mesh {
    let n = track.stations.len();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut colors: Vec<[f32; 4]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let runoff_col = [0.20, 0.21, 0.23, 1.0];
    let grass_col_a = [0.10, 0.27, 0.09, 1.0];
    let grass_col_b = [0.12, 0.30, 0.11, 1.0];
    let gravel_col = [0.56, 0.48, 0.35, 1.0];

    let runoff_outer = KERB_WIDTH + RUNOFF_WIDTH;

    let mut push_quad = |p00: Vec3, p01: Vec3, p10: Vec3, p11: Vec3, col: [f32; 4]| {
        let nrm = (p10 - p00).cross(p11 - p00).normalize_or(Vec3::Y).to_array();
        let base = positions.len() as u32;
        positions.extend_from_slice(&[
            p00.to_array(),
            p01.to_array(),
            p10.to_array(),
            p11.to_array(),
        ]);
        normals.extend_from_slice(&[nrm, nrm, nrm, nrm]);
        uvs.extend_from_slice(&[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]);
        colors.extend_from_slice(&[col, col, col, col]);
        indices.extend_from_slice(&[base, base + 2, base + 3, base, base + 3, base + 1]);
    };

    for i in 0..n {
        let next = (i + 1) % n;
        let a = &track.stations[i];
        let b = &track.stations[next];
        let grass_col = if (i / 3) % 2 == 0 {
            grass_col_a
        } else {
            grass_col_b
        };

        for &(side, has_gravel) in &[(1.0_f64, a.gravel_left), (-1.0_f64, a.gravel_right)] {
            // Strip 1: Run-off tarmac from asphalt edge out to `runoff_outer`
            let (r0, r1) = if side > 0.0 {
                (a.half_width - 0.05, a.half_width + runoff_outer)
            } else {
                (-(a.half_width + runoff_outer), -(a.half_width - 0.05))
            };
            let mut a0 = a.point_at(r0);
            let mut a1 = a.point_at(r1);
            let mut b0 = b.point_at(r0);
            let mut b1 = b.point_at(r1);
            a0.y -= 0.008;
            a1.y -= 0.015;
            b0.y -= 0.008;
            b1.y -= 0.015;
            push_quad(a0.as_vec3(), a1.as_vec3(), b0.as_vec3(), b1.as_vec3(), runoff_col);

            // Strip 2: Gravel trap or Grass verge out to barrier wall
            let (g0, g1) = if side > 0.0 {
                (a.half_width + runoff_outer, a.half_width + BARRIER_MARGIN + 0.5)
            } else {
                (-(a.half_width + BARRIER_MARGIN + 0.5), -(a.half_width + runoff_outer))
            };
            let mut ga0 = a.point_at(g0);
            let mut ga1 = a.point_at(g1);
            let mut gb0 = b.point_at(g0);
            let mut gb1 = b.point_at(g1);
            ga0.y -= 0.02;
            ga1.y -= 0.025;
            gb0.y -= 0.02;
            gb1.y -= 0.025;
            let col = if has_gravel { gravel_col } else { grass_col };
            push_quad(ga0.as_vec3(), ga1.as_vec3(), gb0.as_vec3(), gb1.as_vec3(), col);

            // Strip 3: Outer grass embankment sloping smoothly down to landscape plane
            let (e0, e1) = if side > 0.0 {
                (a.half_width + BARRIER_MARGIN + 0.5, a.half_width + BARRIER_MARGIN + 18.0)
            } else {
                (-(a.half_width + BARRIER_MARGIN + 18.0), -(a.half_width + BARRIER_MARGIN + 0.5))
            };
            let mut ea0 = a.point_at(e0);
            let mut ea1 = a.point_at(e1);
            let mut eb0 = b.point_at(e0);
            let mut eb1 = b.point_at(e1);
            if side > 0.0 {
                ea0.y -= 0.025;
                eb0.y -= 0.025;
                ea1.y = -2.5;
                eb1.y = -2.5;
            } else {
                ea1.y -= 0.025;
                eb1.y -= 0.025;
                ea0.y = -2.5;
                eb0.y = -2.5;
            }
            push_quad(ea0.as_vec3(), ea1.as_vec3(), eb0.as_vec3(), eb1.as_vec3(), grass_col);
        }
    }

    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    .with_inserted_indices(Indices::U32(indices))
}

fn build_barriers_mesh(track: &Track) -> Mesh {
    let n = track.stations.len();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut colors: Vec<[f32; 4]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let wall_h = 1.05_f64;
    let wall_t = 0.40_f64;

    let mut push_quad = |p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, col: [f32; 4]| {
        let nrm = (p1 - p0).cross(p2 - p0).normalize_or(Vec3::Y).to_array();
        let base = positions.len() as u32;
        positions.extend_from_slice(&[p0.to_array(), p1.to_array(), p2.to_array(), p3.to_array()]);
        normals.extend_from_slice(&[nrm, nrm, nrm, nrm]);
        uvs.extend_from_slice(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]);
        colors.extend_from_slice(&[col, col, col, col]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };

    for i in 0..n {
        let next = (i + 1) % n;
        let a = &track.stations[i];
        let b = &track.stations[next];
        let is_corner = a.curvature.abs() > 0.006;

        let col = if is_corner {
            if (i / 2) % 2 == 0 {
                [0.78, 0.10, 0.12, 1.0]
            } else {
                [0.90, 0.90, 0.92, 1.0]
            }
        } else {
            [0.64, 0.66, 0.69, 1.0]
        };

        for side in [1.0_f64, -1.0_f64] {
            let lat_in = side * (a.half_width + BARRIER_MARGIN);
            let lat_out = side * (a.half_width + BARRIER_MARGIN + wall_t);

            let a_in_bot = a.point_at(lat_in).as_vec3();
            let a_in_top = (a.point_at(lat_in) + glam::DVec3::Y * wall_h).as_vec3();
            let b_in_bot = b.point_at(lat_in).as_vec3();
            let b_in_top = (b.point_at(lat_in) + glam::DVec3::Y * wall_h).as_vec3();

            let a_out_top = (a.point_at(lat_out) + glam::DVec3::Y * wall_h).as_vec3();
            let b_out_top = (b.point_at(lat_out) + glam::DVec3::Y * wall_h).as_vec3();

            // Inner track-facing vertical wall
            if side > 0.0 {
                push_quad(a_in_bot, b_in_bot, b_in_top, a_in_top, col);
                push_quad(a_in_top, b_in_top, b_out_top, a_out_top, col);
            } else {
                push_quad(b_in_bot, a_in_bot, a_in_top, b_in_top, col);
                push_quad(b_in_top, a_in_top, a_out_top, b_out_top, col);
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
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    .with_inserted_indices(Indices::U32(indices))
}

fn spawn_start_finish_and_landmarks(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    track: &Track,
) -> StartLightMaterials {
    let start_frame = track.frame_at(0.0);
    let yaw = start_frame.tangent.x.atan2(start_frame.tangent.y) as f32;
    let start_rot = Quat::from_rotation_y(yaw);
    let start_pos = start_frame.position.as_vec3();
    let hw = start_frame.half_width as f32;

    let white_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.92, 0.93, 0.94),
        perceptual_roughness: 0.65,
        ..default()
    });
    let black_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.07, 0.07, 0.08),
        perceptual_roughness: 0.72,
        ..default()
    });
    let steel_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.18, 0.20, 0.24),
        metallic: 0.75,
        perceptual_roughness: 0.35,
        ..default()
    });
    let accent_red_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.84, 0.12, 0.16),
        perceptual_roughness: 0.40,
        ..default()
    });

    // Checkered start/finish line across the track at s = 0
    let squares_x = 12;
    let sq_w = (hw * 2.0) / squares_x as f32;
    let sq_l = 0.75_f32;
    let sq_mesh = meshes.add(Cuboid::new(sq_w, 0.012, sq_l));
    for row in 0..2 {
        for col in 0..squares_x {
            let local_x = -hw + sq_w * (col as f32 + 0.5);
            let local_z = (row as f32 - 0.5) * sq_l;
            let mat = if (row + col) % 2 == 0 {
                white_mat.clone()
            } else {
                black_mat.clone()
            };
            commands.spawn((
                Mesh3d(sq_mesh.clone()),
                MeshMaterial3d(mat),
                Transform::from_translation(
                    start_pos + start_rot * Vec3::new(local_x, 0.022, local_z),
                )
                .with_rotation(start_rot),
            ));
        }
    }

    // Starting grid U-shaped white boxes behind s = 0
    let line_front_mesh = meshes.add(Cuboid::new(2.3, 0.01, 0.16));
    let line_side_mesh = meshes.add(Cuboid::new(0.14, 0.01, 1.4));
    for slot in 0..7 {
        let (gpos, gyaw) = track.grid_slot(slot);
        let rot = Quat::from_rotation_y(gyaw as f32);
        let p = gpos.as_vec3();
        commands.spawn((
            Mesh3d(line_front_mesh.clone()),
            MeshMaterial3d(white_mat.clone()),
            Transform::from_translation(p + rot * Vec3::new(0.0, 0.02, 2.55)).with_rotation(rot),
        ));
        for side in [-1.0_f32, 1.0_f32] {
            commands.spawn((
                Mesh3d(line_side_mesh.clone()),
                MeshMaterial3d(white_mat.clone()),
                Transform::from_translation(p + rot * Vec3::new(side * 1.08, 0.02, 1.92))
                    .with_rotation(rot),
            ));
        }
    }

    // Overhead Start/Finish Gantry Bridge + 5 F1 Start Light Pods
    let gantry_span = hw * 2.0 + 5.6;
    let gantry_h = 6.2_f32;
    commands
        .spawn((
            Name::new("start-finish-gantry"),
            Transform::from_translation(start_pos).with_rotation(start_rot),
            Visibility::default(),
        ))
        .with_children(|g| {
            // Left & right steel support towers
            for side in [-1.0_f32, 1.0_f32] {
                g.spawn((
                    Mesh3d(meshes.add(Cuboid::new(0.65, gantry_h, 0.85))),
                    MeshMaterial3d(steel_mat.clone()),
                    Transform::from_xyz(side * (hw + 2.6), gantry_h * 0.5, 0.0),
                ));
            }
            // Overhead main truss beam
            g.spawn((
                Mesh3d(meshes.add(Cuboid::new(gantry_span, 1.15, 0.95))),
                MeshMaterial3d(steel_mat.clone()),
                Transform::from_xyz(0.0, gantry_h - 0.3, 0.0),
            ));
            // Motorsport red top stripe along bridge
            g.spawn((
                Mesh3d(meshes.add(Cuboid::new(gantry_span - 0.4, 0.24, 1.02))),
                MeshMaterial3d(accent_red_mat.clone()),
                Transform::from_xyz(0.0, gantry_h + 0.35, 0.0),
            ));
            // Light housing bar hanging below the gantry
            g.spawn((
                Mesh3d(meshes.add(Cuboid::new(5.8, 0.65, 0.35))),
                MeshMaterial3d(black_mat.clone()),
                Transform::from_xyz(0.0, gantry_h - 1.25, -0.35),
            ));
        });

    let pod_mesh = meshes.add(Sphere::new(0.20));
    let pods: [Handle<StandardMaterial>; 5] = std::array::from_fn(|i| {
        let mat = materials.add(StandardMaterial {
            base_color: Color::srgb(0.18, 0.04, 0.04),
            emissive: LinearRgba::BLACK,
            ..default()
        });
        let x = -2.0 + i as f32 * 1.0;
        commands.spawn((
            Mesh3d(pod_mesh.clone()),
            MeshMaterial3d(mat.clone()),
            Transform::from_translation(
                start_pos + start_rot * Vec3::new(x, gantry_h - 1.25, -0.55),
            ),
        ));
        mat
    });

    // Main-straight grandstand structures on the left (+X) & pit building on right (-X)
    let stand_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.28, 0.30, 0.34),
        perceptual_roughness: 0.70,
        ..default()
    });
    let roof_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.82, 0.84, 0.87),
        perceptual_roughness: 0.50,
        ..default()
    });
    for i in 0..4 {
        let z = -120.0 + i as f32 * 65.0;
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(11.0, 7.0, 52.0))),
            MeshMaterial3d(stand_mat.clone()),
            Transform::from_translation(start_pos + start_rot * Vec3::new(hw + 22.0, 3.5, z))
                .with_rotation(start_rot),
        ));
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(13.5, 0.55, 54.0))),
            MeshMaterial3d(roof_mat.clone()),
            Transform::from_translation(start_pos + start_rot * Vec3::new(hw + 21.0, 7.6, z))
                .with_rotation(start_rot),
        ));
    }
    // Pit garage complex on the right (-X) of main straight
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(10.0, 5.2, 160.0))),
        MeshMaterial3d(stand_mat.clone()),
        Transform::from_translation(start_pos + start_rot * Vec3::new(-(hw + 21.0), 2.6, -20.0))
            .with_rotation(start_rot),
    ));

    // Distance marker boards along DRS / heavy braking approaches
    let board_mesh = meshes.add(Cuboid::new(0.14, 0.95, 1.35));
    let board_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.82, 0.14),
        perceptual_roughness: 0.45,
        ..default()
    });
    for zone in &track.drs_zones {
        for &offset in &[50.0, 100.0, 150.0] {
            let s = track.wrap(zone.end + 150.0 - offset);
            let f = track.frame_at(s);
            let p = f.point_at(f.half_width + 3.2).as_vec3();
            let rot = Quat::from_rotation_y(f.tangent.x.atan2(f.tangent.y) as f32);
            commands.spawn((
                Mesh3d(board_mesh.clone()),
                MeshMaterial3d(board_mat.clone()),
                Transform::from_translation(p + Vec3::Y * 0.75).with_rotation(rot),
            ));
        }
    }

    StartLightMaterials { pods }
}
