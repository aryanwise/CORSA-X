//! Minimalist racing HUD (km/h speed, RPM shift lights, gear, sector/lap delta timer,
//! 4-wheel tyre surface/thermal indicator) and live Team Garage overlay (`Tab`).

use crate::{car_mesh::TeamMaterials, AppState, CameraMode, GameSession};
use bevy::prelude::*;
use bevy_egui::{
    egui::{self, Align2, Color32, CornerRadius, FontId, Margin, Pos2, Rect, RichText, Stroke, Vec2 as EguiVec2},
    EguiContexts,
};
use sim::{
    aero_setup_summary, RacePhase, SurfaceKind, TeamConfig, PLAYER_ENTRANT, SECTORS,
};

const BG_PANEL: Color32 = Color32::from_rgba_premultiplied(11, 13, 18, 215);
const BG_GARAGE: Color32 = Color32::from_rgba_premultiplied(12, 14, 20, 236);
const BORDER: Color32 = Color32::from_rgb(46, 52, 66);
const TEXT_DIM: Color32 = Color32::from_rgb(150, 158, 174);
const GREEN: Color32 = Color32::from_rgb(48, 224, 112);
const RED: Color32 = Color32::from_rgb(235, 48, 56);
const AMBER: Color32 = Color32::from_rgb(248, 184, 42);
const BLUE: Color32 = Color32::from_rgb(56, 154, 255);
const PURPLE: Color32 = Color32::from_rgb(188, 96, 255);

/// Main egui pass drawing either the minimalist Racing HUD or the live Team Garage overlay.
pub fn draw_ui(
    mut contexts: EguiContexts,
    app_state: Res<State<AppState>>,
    mut next_state: ResMut<NextState<AppState>>,
    mut session: ResMut<GameSession>,
    team_mats: Res<TeamMaterials>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    time: Res<Time>,
) -> Result {
    if let Some((_, ttl)) = &mut session.save_toast {
        *ttl -= time.delta_secs();
        if *ttl <= 0.0 {
            session.save_toast = None;
        }
    }

    let ctx = contexts.ctx_mut()?;
    match app_state.get() {
        AppState::Race => draw_racing_hud(ctx, &mut session),
        AppState::Garage => {
            draw_garage_overlay(ctx, &mut session, &team_mats, &mut materials, &mut next_state);
        }
    }
    Ok(())
}

fn draw_racing_hud(ctx: &egui::Context, session: &mut GameSession) {
    let world = &session.world;
    let player = world.player();
    let car = &player.car;
    let timing = &player.timing;
    let pos = world.position_of(PLAYER_ENTRANT);
    let total_cars = world.entrants.len();

    // 1. Top-Left: Compact Position, Lap, Sector/Delta Timing & Leaderboard
    egui::Area::new(egui::Id::new("hud-timing"))
        .anchor(Align2::LEFT_TOP, [16.0, 14.0])
        .interactable(false)
        .show(ctx, |ui| {
            hud_frame().show(ui, |ui| {
                ui.set_min_width(248.0);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("P{pos}"))
                            .font(FontId::proportional(26.0))
                            .strong()
                            .color(Color32::WHITE),
                    );
                    ui.label(
                        RichText::new(format!("/ {total_cars}"))
                            .font(FontId::proportional(14.0))
                            .color(TEXT_DIM),
                    );
                    ui.add_space(12.0);
                    let display_lap = (timing.laps_completed + 1).min(world.total_laps);
                    ui.label(
                        RichText::new(format!("LAP {display_lap}/{}", world.total_laps))
                            .font(FontId::proportional(16.0))
                            .strong()
                            .color(Color32::from_rgb(225, 230, 240)),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format_lap_time(timing.current_lap_time))
                                .font(FontId::monospace(16.0))
                                .strong()
                                .color(Color32::WHITE),
                        );
                    });
                });

                // Best lap & continuous live lap delta
                ui.horizontal(|ui| {
                    let best_str = timing
                        .best_lap
                        .map(format_lap_time)
                        .unwrap_or_else(|| "-:--.---".to_string());
                    ui.label(
                        RichText::new(format!("BEST {best_str}"))
                            .font(FontId::monospace(12.0))
                            .color(TEXT_DIM),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if let Some(delta) = timing.live_delta {
                            let (col, sign) = if delta <= 0.0 {
                                (GREEN, "")
                            } else {
                                (RED, "+")
                            };
                            ui.label(
                                RichText::new(format!("Δ {sign}{delta:.3}s"))
                                    .font(FontId::monospace(13.5))
                                    .strong()
                                    .color(col),
                            );
                        } else {
                            ui.label(
                                RichText::new("Δ --.---")
                                    .font(FontId::monospace(12.0))
                                    .color(TEXT_DIM),
                            );
                        }
                    });
                });

                // Sector times row (S1, S2, S3)
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    for s in 0..SECTORS {
                        let active = timing.current_sector == s;
                        let val = timing.sector_times[s]
                            .map(|t| format!("{t:.2}"))
                            .unwrap_or_else(|| "--.--".to_string());
                        let is_best = timing.sector_times[s].is_some()
                            && timing.best_sectors[s].is_some_and(|b| {
                                (timing.sector_times[s].unwrap() - b).abs() < 1e-4
                            });
                        let col = if is_best {
                            PURPLE
                        } else if active {
                            AMBER
                        } else {
                            Color32::from_rgb(195, 202, 214)
                        };
                        ui.label(
                            RichText::new(format!("S{}: {val}", s + 1))
                                .font(FontId::monospace(11.5))
                                .color(col),
                        );
                        if s < 2 {
                            ui.add_space(6.0);
                        }
                    }
                });

                ui.add_space(4.0);
                ui.separator();
                ui.add_space(2.0);

                // Compact grid leaderboard
                for (rank, &idx) in world.standings.iter().enumerate() {
                    let e = &world.entrants[idx];
                    let is_player = idx == PLAYER_ENTRANT;
                    ui.horizontal(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(EguiVec2::new(4.0, 13.0), egui::Sense::hover());
                        let [r, g, b] = e.meta.primary_color;
                        ui.painter()
                            .rect_filled(rect, 1.0, Color32::from_rgb(r, g, b));

                        let name_col = if is_player {
                            AMBER
                        } else if e.meta.player_team_slot.is_some() {
                            Color32::from_rgb(190, 225, 255)
                        } else {
                            Color32::from_rgb(205, 212, 224)
                        };
                        ui.label(
                            RichText::new(format!(
                                "P{}  #{:<2} {}",
                                rank + 1,
                                e.meta.number,
                                e.meta.driver_name
                            ))
                            .font(FontId::monospace(11.5))
                            .strong()
                            .color(name_col),
                        );
                    });
                }
            });
        });

    // 2. Top-Center: Start Countdown Lights / Lights Out / Finish Banner
    match world.phase {
        RacePhase::Countdown { lights, .. } => {
            egui::Area::new(egui::Id::new("hud-start-lights"))
                .anchor(Align2::CENTER_TOP, [0.0, 24.0])
                .interactable(false)
                .show(ctx, |ui| {
                    hud_frame().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 12.0;
                            for i in 1..=5_u8 {
                                let (rect, _) = ui.allocate_exact_size(
                                    EguiVec2::new(26.0, 26.0),
                                    egui::Sense::hover(),
                                );
                                let lit = i <= lights;
                                let col = if lit {
                                    RED
                                } else {
                                    Color32::from_rgb(42, 22, 24)
                                };
                                ui.painter().circle_filled(rect.center(), 12.0, col);
                                ui.painter().circle_stroke(
                                    rect.center(),
                                    12.0,
                                    Stroke::new(1.5, BORDER),
                                );
                            }
                        });
                    });
                });
        }
        RacePhase::Racing if world.lights_out_banner > 0.0 => {
            egui::Area::new(egui::Id::new("hud-lights-out"))
                .anchor(Align2::CENTER_TOP, [0.0, 26.0])
                .interactable(false)
                .show(ctx, |ui| {
                    hud_frame().show(ui, |ui| {
                        ui.label(
                            RichText::new("LIGHTS OUT — GO!")
                                .font(FontId::proportional(20.0))
                                .strong()
                                .color(GREEN),
                        );
                    });
                });
        }
        RacePhase::Finished => {
            egui::Area::new(egui::Id::new("hud-finished"))
                .anchor(Align2::CENTER_TOP, [0.0, 28.0])
                .show(ctx, |ui| {
                    hud_frame().show(ui, |ui| {
                        ui.vertical_centered(|ui| {
                            ui.label(
                                RichText::new(format!("CHECKERED FLAG  •  FINISHED P{pos}"))
                                    .font(FontId::proportional(20.0))
                                    .strong()
                                    .color(AMBER),
                            );
                            if let Some(best) = timing.best_lap {
                                ui.label(
                                    RichText::new(format!("Best Lap: {}", format_lap_time(best)))
                                        .font(FontId::monospace(14.0))
                                        .color(Color32::WHITE),
                                );
                            }
                            if ui.button("Race Again").clicked() {
                                session.restart_requested = true;
                            }
                        });
                    });
                });
        }
        _ => {}
    }

    // 3. Top-Right: Team Badge, Aero Setup & Camera Indicator
    egui::Area::new(egui::Id::new("hud-top-right"))
        .anchor(Align2::RIGHT_TOP, [-16.0, 14.0])
        .interactable(false)
        .show(ctx, |ui| {
            hud_frame().show(ui, |ui| {
                ui.horizontal(|ui| {
                    let [r, g, b] = world.team.primary_color;
                    let (rect, _) =
                        ui.allocate_exact_size(EguiVec2::new(8.0, 16.0), egui::Sense::hover());
                    ui.painter()
                        .rect_filled(rect, 2.0, Color32::from_rgb(r, g, b));
                    ui.label(
                        RichText::new(&world.team.team_name)
                            .font(FontId::proportional(14.0))
                            .strong()
                            .color(Color32::WHITE),
                    );
                });
                let cam_label = match session.camera_mode {
                    CameraMode::Chase => "CHASE CAM",
                    CameraMode::TCam => "T-CAM",
                };
                ui.label(
                    RichText::new(format!(
                        "{cam_label}  •  WING {:.0}%  •  TAB: GARAGE",
                        world.team.aero_wing_angle * 100.0
                    ))
                    .font(FontId::monospace(11.0))
                    .color(TEXT_DIM),
                );
            });
        });

    // 4. Bottom-Left: 4-Wheel Tyre Surface & Thermal Indicator
    egui::Area::new(egui::Id::new("hud-tyres"))
        .anchor(Align2::LEFT_BOTTOM, [16.0, -16.0])
        .interactable(false)
        .show(ctx, |ui| {
            hud_frame().show(ui, |ui| {
                let dom = car.dominant_surface();
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("SURFACE")
                            .font(FontId::monospace(11.0))
                            .color(TEXT_DIM),
                    );
                    ui.label(
                        RichText::new(dom.label())
                            .font(FontId::monospace(12.5))
                            .strong()
                            .color(surface_color(dom)),
                    );
                });
                ui.add_space(4.0);
                let labels = ["FL", "FR", "RL", "RR"];
                egui::Grid::new("tyre-grid").spacing([8.0, 6.0]).show(ui, |ui| {
                    for row in 0..2 {
                        for col in 0..2 {
                            let idx = row * 2 + col;
                            let w = &car.wheels[idx];
                            let temp = w.surface_temp_c;
                            let temp_col = tyre_temp_color(temp);
                            let surf_col = surface_color(w.surface);

                            egui::Frame::new()
                                .fill(Color32::from_rgb(18, 22, 30))
                                .stroke(Stroke::new(1.5, surf_col))
                                .corner_radius(CornerRadius::same(4))
                                .inner_margin(Margin::symmetric(8, 4))
                                .show(ui, |ui| {
                                    ui.set_min_width(72.0);
                                    ui.vertical(|ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                RichText::new(labels[idx])
                                                    .font(FontId::monospace(11.0))
                                                    .strong()
                                                    .color(TEXT_DIM),
                                            );
                                            ui.label(
                                                RichText::new(format!("{temp:.0}°C"))
                                                    .font(FontId::monospace(11.5))
                                                    .strong()
                                                    .color(temp_col),
                                            );
                                        });
                                        ui.label(
                                            RichText::new(w.surface.label())
                                                .font(FontId::monospace(9.5))
                                                .color(surf_col),
                                        );
                                    });
                                });
                        }
                        ui.end_row();
                    }
                });
            });
        });

    // 5. Bottom-Right: Minimalist F1 Telemetry Cluster (RPM Shift Lights, Gear, km/h, Pedals, DRS)
    egui::Area::new(egui::Id::new("hud-telemetry"))
        .anchor(Align2::RIGHT_BOTTOM, [-16.0, -16.0])
        .interactable(false)
        .show(ctx, |ui| {
            hud_frame().show(ui, |ui| {
                ui.set_min_width(270.0);

                // 15-LED F1 RPM Shift Light Strip
                let rpm = car.rpm() as f32;
                let (led_rect, _) =
                    ui.allocate_exact_size(EguiVec2::new(264.0, 14.0), egui::Sense::hover());
                let painter = ui.painter();
                let leds = 15;
                let step = led_rect.width() / leds as f32;
                let rpm_norm = ((rpm - 7_200.0) / (12_250.0 - 7_200.0)).clamp(0.0, 1.0);
                let lit_count = (rpm_norm * leds as f32).round() as usize;
                let flash_shift = rpm > 12_150.0 && ((world.race_time * 14.0) as u64).is_multiple_of(2);

                for i in 0..leds {
                    let center = Pos2::new(
                        led_rect.left() + step * (i as f32 + 0.5),
                        led_rect.center().y,
                    );
                    let on = i < lit_count || flash_shift;
                    let col = if !on {
                        Color32::from_rgb(32, 36, 46)
                    } else if i < 5 {
                        GREEN
                    } else if i < 10 {
                        RED
                    } else {
                        BLUE
                    };
                    painter.circle_filled(center, 4.8, col);
                }

                ui.add_space(6.0);

                // Main Gear + Speed (km/h) + Pedals Row
                ui.horizontal(|ui| {
                    // Gear box
                    let gear_str = match car.gear {
                        -1 => "R".to_string(),
                        0 => "N".to_string(),
                        g => g.to_string(),
                    };
                    egui::Frame::new()
                        .fill(Color32::from_rgb(20, 24, 34))
                        .stroke(Stroke::new(1.5, BORDER))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(14, 4))
                        .show(ui, |ui| {
                            ui.vertical_centered(|ui| {
                                ui.label(
                                    RichText::new(gear_str)
                                        .font(FontId::monospace(36.0))
                                        .strong()
                                        .color(AMBER),
                                );
                                ui.label(
                                    RichText::new(if car.auto_gearbox { "AUTO" } else { "MAN" })
                                        .font(FontId::monospace(10.0))
                                        .color(TEXT_DIM),
                                );
                            });
                        });

                    ui.add_space(10.0);

                    // Speed km/h + RPM number
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("{:03.0}", car.speed_kmh().max(0.0)))
                                    .font(FontId::monospace(38.0))
                                    .strong()
                                    .color(Color32::WHITE),
                            );
                            ui.label(
                                RichText::new("KM/H")
                                    .font(FontId::monospace(11.5))
                                    .color(TEXT_DIM),
                            );
                        });
                        ui.label(
                            RichText::new(format!(
                                "{:5.0} RPM  •  BB {:.0}%",
                                rpm,
                                car.brake_bias * 100.0
                            ))
                            .font(FontId::monospace(11.5))
                            .color(TEXT_DIM),
                        );
                    });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // Vertical throttle (green) & brake (red) pedal bars
                        draw_vertical_bar(ui, car.throttle_input as f32, GREEN);
                        ui.add_space(4.0);
                        draw_vertical_bar(ui, car.brake_input as f32, RED);
                    });
                });

                ui.add_space(6.0);

                // DRS status pill + Slipstream / Downforce readout
                ui.horizontal(|ui| {
                    let (drs_text, drs_bg, drs_fg) = if car.drs_open {
                        ("DRS OPEN", Color32::from_rgb(20, 115, 58), Color32::WHITE)
                    } else if car.in_drs_zone {
                        ("DRS ZONE [SPACE]", Color32::from_rgb(138, 96, 16), Color32::WHITE)
                    } else {
                        ("DRS READY [SPACE]", Color32::from_rgb(26, 30, 40), TEXT_DIM)
                    };
                    egui::Frame::new()
                        .fill(drs_bg)
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 3))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(drs_text)
                                    .font(FontId::monospace(11.0))
                                    .strong()
                                    .color(drs_fg),
                            );
                        });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let tow = car.aero_influence.slipstream() * 100.0;
                        let info = if tow > 3.0 {
                            format!("TOW -{tow:.0}% DRAG")
                        } else {
                            format!("DF {:.1} kN", car.downforce_n / 1000.0)
                        };
                        ui.label(
                            RichText::new(info)
                                .font(FontId::monospace(11.0))
                                .color(if tow > 3.0 { BLUE } else { TEXT_DIM }),
                        );
                    });
                });
            });
        });

    // 6. Subtle bottom-center controls legend
    egui::Area::new(egui::Id::new("hud-controls-hint"))
        .anchor(Align2::CENTER_BOTTOM, [0.0, -10.0])
        .interactable(false)
        .show(ctx, |ui| {
            ui.label(
                RichText::new(
                    "WASD/Arrows: Drive  •  Shift/Ctrl: Shift  •  Space: DRS  •  M: Auto/Manual  •  C: Cam  •  [/]: Brake Bias  •  R: Reset  •  Tab: Garage",
                )
                .font(FontId::monospace(10.5))
                .color(Color32::from_rgba_premultiplied(210, 218, 232, 180)),
            );
        });
}

fn draw_garage_overlay(
    ctx: &egui::Context,
    session: &mut GameSession,
    team_mats: &TeamMaterials,
    materials: &mut Assets<StandardMaterial>,
    next_state: &mut NextState<AppState>,
) {
    let mut team = session.world.team.clone();
    let mut changed = false;

    // Top-right viewport hint while inspecting the live 3D car preview
    egui::Area::new(egui::Id::new("garage-viewport-hint"))
        .anchor(Align2::RIGHT_TOP, [-18.0, 16.0])
        .interactable(false)
        .show(ctx, |ui| {
            hud_frame().show(ui, |ui| {
                ui.label(
                    RichText::new("TEAM GARAGE  •  LIVE 3D PREVIEW")
                        .font(FontId::proportional(14.0))
                        .strong()
                        .color(AMBER),
                );
                ui.label(
                    RichText::new("Drag right viewport to orbit  •  Press Tab to race")
                        .font(FontId::monospace(11.0))
                        .color(TEXT_DIM),
                );
            });
        });

    // Left-anchored floating Garage Editor Panel
    let panel_h = (ctx.content_rect().height() - 28.0).max(400.0);
    egui::Area::new(egui::Id::new("team-garage-panel"))
        .fixed_pos(Pos2::new(14.0, 14.0))
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(BG_GARAGE)
                .stroke(Stroke::new(1.0, BORDER))
                .corner_radius(CornerRadius::same(10))
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    ui.set_width(366.0);
                    ui.set_height(panel_h);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("TEAM GARAGE")
                        .font(FontId::proportional(22.0))
                        .strong()
                        .color(Color32::WHITE),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .button(RichText::new("RACE [TAB]").strong().color(GREEN))
                        .clicked()
                    {
                        next_state.set(AppState::Race);
                    }
                });
            });
            ui.label(
                RichText::new("All changes update Car #1 & Car #2 live and save to team.json")
                    .font(FontId::proportional(11.5))
                    .color(TEXT_DIM),
            );
            ui.add_space(8.0);
            ui.separator();

            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(6.0);

                // --- Team Identity ---
                section_heading(ui, "TEAM IDENTITY");
                ui.horizontal(|ui| {
                    ui.label("Team Name:");
                    if ui.text_edit_singleline(&mut team.team_name).changed() {
                        changed = true;
                    }
                });

                ui.add_space(10.0);

                // --- RGB Livery Colors ---
                section_heading(ui, "LIVERY COLORS (LIVE RGB)");
                changed |= rgb_editor(ui, "Primary Bodywork", &mut team.primary_color);
                changed |= rgb_editor(ui, "Secondary / Trim", &mut team.secondary_color);
                changed |= rgb_editor(ui, "Accent / Wings", &mut team.accent_color);

                ui.add_space(10.0);

                // --- Aerodynamics Wing Setup ---
                section_heading(ui, "AERODYNAMICS SETUP");
                ui.horizontal(|ui| {
                    ui.label("Wing Angle:");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let trim_label = if team.aero_wing_angle < 0.33 {
                            "LOW DRAG"
                        } else if team.aero_wing_angle > 0.67 {
                            "HIGH DOWNFORCE"
                        } else {
                            "BALANCED"
                        };
                        ui.label(
                            RichText::new(format!(
                                "{:.0}% ({trim_label})",
                                team.aero_wing_angle * 100.0
                            ))
                            .font(FontId::monospace(12.0))
                            .strong()
                            .color(AMBER),
                        );
                    });
                });
                if ui
                    .add(
                        egui::Slider::new(&mut team.aero_wing_angle, 0.0..=1.0)
                            .show_value(false)
                            .text("Top Speed ↔ Grip"),
                    )
                    .changed()
                {
                    changed = true;
                }
                let aero = aero_setup_summary(team.aero_wing_angle);
                egui::Frame::new()
                    .fill(Color32::from_rgb(18, 22, 32))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "Top Speed ~{:.0} km/h",
                                    aero.estimated_top_speed_kmh
                                ))
                                .font(FontId::monospace(11.5))
                                .color(BLUE),
                            );
                            ui.separator();
                            ui.label(
                                RichText::new(format!(
                                    "DF @ 250: {:.1} kN",
                                    aero.downforce_250_kn
                                ))
                                .font(FontId::monospace(11.5))
                                .color(GREEN),
                            );
                        });
                        ui.label(
                            RichText::new(format!(
                                "Drag CdA: {:.2}  (DRS: {:.2})   •   ClA: {:.2}",
                                aero.cd_a,
                                aero.drs_cd_a,
                                aero.cl_a_front + aero.cl_a_rear
                            ))
                            .font(FontId::monospace(10.5))
                            .color(TEXT_DIM),
                        );
                    });

                ui.add_space(10.0);

                // --- Driver Lineup ---
                section_heading(ui, "DRIVER LINEUP");
                let roles = ["Car #1 (Player)", "Car #2 (AI Teammate)"];
                for (i, role_label) in roles.iter().enumerate() {
                    egui::Frame::new()
                        .fill(Color32::from_rgb(17, 20, 28))
                        .stroke(Stroke::new(1.0, BORDER))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::same(10))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(*role_label)
                                    .font(FontId::proportional(12.5))
                                    .strong()
                                    .color(if i == 0 { AMBER } else { BLUE }),
                            );
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                ui.label("Name:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut team.drivers[i].name)
                                            .desired_width(150.0),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                                ui.label("#");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut team.drivers[i].number)
                                            .range(1..=99),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                            });
                            ui.add_space(4.0);
                            changed |= rgb_editor(
                                ui,
                                "Helmet Color",
                                &mut team.drivers[i].helmet_color,
                            );
                        });
                    ui.add_space(6.0);
                }

                ui.add_space(8.0);
                ui.separator();
                ui.add_space(6.0);

                // Action buttons
                ui.horizontal(|ui| {
                    if ui.button("Save team.json").clicked() {
                        changed = true;
                    }
                    if ui.button("Reset Defaults").clicked() {
                        team = TeamConfig::default();
                        changed = true;
                    }
                    if ui.button("Restart Grid").clicked() {
                        session.restart_requested = true;
                    }
                });

                if let Some((msg, _)) = &session.save_toast {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(msg)
                            .font(FontId::monospace(11.0))
                            .color(GREEN),
                    );
                }
            });
                });
        });

    if changed {
        team.sanitize();
        session.world.apply_team_config(team.clone());
        team_mats.apply_team_config(&team, materials);
        match team.save(&session.team_json_path) {
            Ok(()) => {
                session.save_toast = Some(("Saved to team.json".to_string(), 2.5));
            }
            Err(err) => {
                session.save_toast = Some((format!("Save error: {err}"), 4.0));
            }
        }
    }
}

fn rgb_editor(ui: &mut egui::Ui, label: &str, rgb: &mut [u8; 3]) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).font(FontId::proportional(12.5)));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.color_edit_button_srgb(rgb).changed() {
                changed = true;
            }
            ui.label(
                RichText::new(format!("#{:02X}{:02X}{:02X}", rgb[0], rgb[1], rgb[2]))
                    .font(FontId::monospace(11.0))
                    .color(TEXT_DIM),
            );
        });
    });
    ui.horizontal(|ui| {
        for (ch, ch_lbl, ch_col) in [(0, "R", RED), (1, "G", GREEN), (2, "B", BLUE)] {
            ui.label(RichText::new(ch_lbl).font(FontId::monospace(10.5)).color(ch_col));
            if ui
                .add(
                    egui::DragValue::new(&mut rgb[ch])
                        .range(0..=255)
                        .speed(1.5),
                )
                .changed()
            {
                changed = true;
            }
        }
    });
    ui.add_space(2.0);
    changed
}

fn section_heading(ui: &mut egui::Ui, text: &str) {
    ui.label(
        RichText::new(text)
            .font(FontId::monospace(11.0))
            .strong()
            .color(TEXT_DIM),
    );
    ui.add_space(4.0);
}

fn hud_frame() -> egui::Frame {
    egui::Frame::new()
        .fill(BG_PANEL)
        .stroke(Stroke::new(1.0, BORDER))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(12, 9))
}

fn draw_vertical_bar(ui: &mut egui::Ui, value: f32, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(EguiVec2::new(10.0, 48.0), egui::Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, 2.0, Color32::from_rgb(24, 28, 36));
    let h = rect.height() * value.clamp(0.0, 1.0);
    if h > 0.5 {
        let fill = Rect::from_min_max(Pos2::new(rect.left(), rect.bottom() - h), rect.right_bottom());
        p.rect_filled(fill, 2.0, color);
    }
    p.rect_stroke(rect, 2.0, Stroke::new(1.0, BORDER), egui::StrokeKind::Inside);
}

fn surface_color(surface: SurfaceKind) -> Color32 {
    match surface {
        SurfaceKind::Asphalt => Color32::from_rgb(180, 190, 205),
        SurfaceKind::Kerb => RED,
        SurfaceKind::Runoff => AMBER,
        SurfaceKind::Grass => GREEN,
        SurfaceKind::Gravel => Color32::from_rgb(225, 185, 110),
    }
}

fn tyre_temp_color(temp_c: f64) -> Color32 {
    if temp_c < 75.0 {
        BLUE
    } else if temp_c <= 118.0 {
        GREEN
    } else if temp_c <= 138.0 {
        AMBER
    } else {
        RED
    }
}

fn format_lap_time(seconds: f64) -> String {
    let total_ms = (seconds.max(0.0) * 1000.0).round() as u64;
    let mins = total_ms / 60_000;
    let secs = (total_ms % 60_000) / 1_000;
    let ms = total_ms % 1_000;
    format!("{mins}:{secs:02}.{ms:03}")
}
