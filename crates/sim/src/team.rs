//! Serde-backed team configuration (`team.json`) and configurable AI rival liveries.

use serde::{Deserialize, Serialize};
use std::path::Path;

/// Driver profile for one of the team's two cars.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Driver {
    pub name: String,
    pub number: u8,
    /// RGB color `[0..=255; 3]` for the driver's helmet.
    pub helmet_color: [u8; 3],
}

/// Persistent team configuration stored in `team.json`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TeamConfig {
    pub team_name: String,
    /// Primary bodywork RGB `[0..=255; 3]`.
    pub primary_color: [u8; 3],
    /// Secondary bodywork / sidepod accent RGB `[0..=255; 3]`.
    pub secondary_color: [u8; 3],
    /// Wing endplate / stripe / halo highlight RGB `[0..=255; 3]`.
    pub accent_color: [u8; 3],
    /// Aerodynamic wing angle in `0.0..=1.0`:
    /// `0.0` = low-drag / highest top speed, `1.0` = maximum downforce / cornering grip.
    pub aero_wing_angle: f32,
    /// Driver #1 (player) and Driver #2 (AI teammate).
    pub drivers: [Driver; 2],
}

impl Default for TeamConfig {
    fn default() -> Self {
        Self {
            team_name: "Scuderia Corsa-X".to_string(),
            primary_color: [216, 26, 36],
            secondary_color: [22, 24, 30],
            accent_color: [244, 198, 56],
            aero_wing_angle: 0.50,
            drivers: [
                Driver {
                    name: "A. Rossi".to_string(),
                    number: 11,
                    helmet_color: [244, 246, 250],
                },
                Driver {
                    name: "L. Vance".to_string(),
                    number: 27,
                    helmet_color: [34, 182, 240],
                },
            ],
        }
    }
}

impl TeamConfig {
    /// Clamps numeric fields and ensures names/numbers stay valid after deserialization or edits.
    pub fn sanitize(&mut self) {
        if self.team_name.trim().is_empty() {
            self.team_name = "Scuderia Corsa-X".to_string();
        }
        if !self.aero_wing_angle.is_finite() {
            self.aero_wing_angle = 0.50;
        }
        self.aero_wing_angle = self.aero_wing_angle.clamp(0.0, 1.0);
        for (i, driver) in self.drivers.iter_mut().enumerate() {
            if driver.name.trim().is_empty() {
                driver.name = format!("Driver {}", i + 1);
            }
            if driver.number == 0 {
                driver.number = if i == 0 { 11 } else { 27 };
            }
        }
    }

    /// Loads `team.json` from `path`, or auto-generates and saves a default config on first launch.
    pub fn load_or_create(path: impl AsRef<Path>) -> Self {
        let path = path.as_ref();
        match std::fs::read_to_string(path) {
            Ok(contents) => match serde_json::from_str::<TeamConfig>(&contents) {
                Ok(mut cfg) => {
                    cfg.sanitize();
                    cfg
                }
                Err(_) => {
                    let cfg = Self::default();
                    let _ = cfg.save(path);
                    cfg
                }
            },
            Err(_) => {
                let cfg = Self::default();
                let _ = cfg.save(path);
                cfg
            }
        }
    }

    /// Atomically writes pretty-printed JSON to `path`.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), String> {
        let path = path.as_ref();
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
        }
        let mut clean = self.clone();
        clean.sanitize();
        let json = serde_json::to_string_pretty(&clean)
            .map_err(|e| format!("failed to serialize team config: {e}"))?;
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, &json)
            .map_err(|e| format!("failed to write {}: {e}", tmp.display()))?;
        std::fs::rename(&tmp, path)
            .map_err(|e| format!("failed to replace {}: {e}", path.display()))?;
        Ok(())
    }
}

/// Converts an `[u8; 3]` sRGB triplet to normalized `[f32; 3]` sRGB.
pub fn rgb_u8_to_f32(rgb: [u8; 3]) -> [f32; 3] {
    [
        rgb[0] as f32 / 255.0,
        rgb[1] as f32 / 255.0,
        rgb[2] as f32 / 255.0,
    ]
}

/// Configurable AI rival entry on the starting grid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RivalSpec {
    pub team_name: String,
    pub primary_color: [u8; 3],
    pub secondary_color: [u8; 3],
    pub accent_color: [u8; 3],
    pub aero_wing_angle: f32,
    pub driver: Driver,
    /// Relative cornering pace (`0.88..=1.0`).
    pub ai_pace: f64,
    /// Attack/defend willingness (`0.2..=1.0`).
    pub ai_aggression: f64,
}

/// Returns 5 distinct AI rival cars with contrasting liveries and realistic skill spread.
pub fn default_rivals() -> Vec<RivalSpec> {
    vec![
        RivalSpec {
            team_name: "Apex Silver GP".to_string(),
            primary_color: [188, 196, 206],
            secondary_color: [20, 24, 28],
            accent_color: [0, 210, 190],
            aero_wing_angle: 0.52,
            driver: Driver {
                name: "M. Kessler".to_string(),
                number: 44,
                helmet_color: [0, 215, 195],
            },
            ai_pace: 0.96,
            ai_aggression: 0.72,
        },
        RivalSpec {
            team_name: "Papaya Works".to_string(),
            primary_color: [248, 124, 18],
            secondary_color: [24, 26, 32],
            accent_color: [42, 168, 255],
            aero_wing_angle: 0.55,
            driver: Driver {
                name: "C. Norris".to_string(),
                number: 4,
                helmet_color: [215, 255, 20],
            },
            ai_pace: 0.95,
            ai_aggression: 0.68,
        },
        RivalSpec {
            team_name: "Cobalt Bull Racing".to_string(),
            primary_color: [22, 36, 98],
            secondary_color: [16, 20, 42],
            accent_color: [232, 30, 52],
            aero_wing_angle: 0.44,
            driver: Driver {
                name: "E. Brandt".to_string(),
                number: 1,
                helmet_color: [250, 210, 35],
            },
            ai_pace: 0.97,
            ai_aggression: 0.85,
        },
        RivalSpec {
            team_name: "Emerald Heritage".to_string(),
            primary_color: [0, 96, 74],
            secondary_color: [14, 34, 30],
            accent_color: [198, 232, 52],
            aero_wing_angle: 0.58,
            driver: Driver {
                name: "R. Takeda".to_string(),
                number: 14,
                helmet_color: [20, 130, 235],
            },
            ai_pace: 0.93,
            ai_aggression: 0.62,
        },
        RivalSpec {
            team_name: "Azure Alpine".to_string(),
            primary_color: [28, 118, 224],
            secondary_color: [24, 24, 30],
            accent_color: [242, 102, 178],
            aero_wing_angle: 0.48,
            driver: Driver {
                name: "L. Moreau".to_string(),
                number: 10,
                helmet_color: [245, 95, 175],
            },
            ai_pace: 0.92,
            ai_aggression: 0.58,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn team_config_round_trip_and_auto_generate() {
        let path = std::env::temp_dir().join(format!(
            "corsa-x-team-test-{}.json",
            std::process::id()
        ));
        let _ = std::fs::remove_file(&path);

        let created = TeamConfig::load_or_create(&path);
        assert!(path.exists());
        assert_eq!(created, TeamConfig::default());

        let mut modified = created.clone();
        modified.team_name = "Test Motorsport".to_string();
        modified.primary_color = [10, 200, 140];
        modified.aero_wing_angle = 1.4; // out of range -> should clamp
        modified.save(&path).unwrap();

        let reloaded = TeamConfig::load_or_create(&path);
        assert_eq!(reloaded.team_name, "Test Motorsport");
        assert_eq!(reloaded.primary_color, [10, 200, 140]);
        assert!((reloaded.aero_wing_angle - 1.0).abs() < 1e-6);

        let _ = std::fs::remove_file(&path);
    }
}
