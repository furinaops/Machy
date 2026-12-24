//! `loadout.toml` parsing and slot-to-module resolution.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use crate::model::{Slot, Tier};

#[derive(Clone, Debug, Default)]
pub struct SlotConfig {
    pub path: Option<String>,
    pub build_cmd: Option<String>,
    /// Explicit `"stock"` opt-in (the only way to use stock on Hard/Custom).
    pub explicit_stock: bool,
}

#[derive(Clone, Debug)]
pub struct Config {
    pub mission_tier: Tier,
    pub mission_seed: u64,
    pub loadout: BTreeMap<Slot, SlotConfig>,
    pub config_path: PathBuf,
    pub config_dir: PathBuf,
}

#[derive(Clone, Debug)]
pub enum ResolvedModule {
    Stock,
    External {
        path: PathBuf,
        display_path: String,
        build_cmd: Option<String>,
    },
}

#[derive(Clone, Debug)]
pub struct ResolvedSlot {
    pub slot: Slot,
    pub module: ResolvedModule,
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    #[serde(default)]
    mission: RawMission,
    #[serde(default)]
    loadout: BTreeMap<String, RawEntry>,
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct RawMission {
    tier: Option<String>,
    seed: Option<u64>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum RawEntry {
    Path(String),
    Table {
        path: String,
        #[serde(default)]
        build_cmd: Option<String>,
    },
}

impl Default for Config {
    fn default() -> Self {
        Self {
            mission_tier: Tier::Easy,
            mission_seed: 8492,
            loadout: BTreeMap::new(),
            config_path: PathBuf::from("loadout.toml"),
            config_dir: std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
        }
    }
}

impl Config {
    /// Load a config file. If `explicit` is false and the default file does
    /// not exist, return the built-in Easy/stock configuration.
    pub fn load(path: Option<&Path>, explicit: bool) -> Result<Self, String> {
        let cwd = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        let chosen = match path {
            Some(p) => p.to_path_buf(),
            None => cwd.join("loadout.toml"),
        };
        if !chosen.exists() {
            if explicit || path.is_some() {
                return Err(format!("config file not found: {}", chosen.display()));
            }
            return Ok(Config {
                config_dir: cwd,
                ..Config::default()
            });
        }
        let canonical = std::fs::canonicalize(&chosen).unwrap_or(chosen.clone());
        let text = std::fs::read_to_string(&canonical)
            .map_err(|e| format!("failed to read {}: {e}", canonical.display()))?;
        let base_dir = canonical
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| cwd.clone());
        let mut cfg = Config::from_toml_str(&text, &base_dir)?;
        cfg.config_path = canonical;
        Ok(cfg)
    }

    pub fn from_toml_str(text: &str, base_dir: &Path) -> Result<Self, String> {
        let raw: RawConfig =
            toml::from_str(text).map_err(|e| format!("loadout.toml parse error: {e}"))?;
        let tier = match raw.mission.tier.as_deref() {
            Some(value) => Tier::parse(value).ok_or_else(|| {
                format!(
                    "unknown mission tier '{value}' (expected EASY, INTERMEDIATE, HARD, CUSTOM)"
                )
            })?,
            None => Tier::Easy,
        };
        let seed = raw.mission.seed.unwrap_or(8492);
        let mut loadout = BTreeMap::new();
        for (name, entry) in raw.loadout {
            let slot =
                Slot::from_name(&name).ok_or_else(|| format!("unknown loadout slot '{name}'"))?;
            let parsed = match entry {
                RawEntry::Path(value) => parse_path_entry(&value, None),
                RawEntry::Table { path, build_cmd } => parse_path_entry(&path, build_cmd),
            };
            loadout.insert(slot, parsed);
        }
        Ok(Config {
            mission_tier: tier,
            mission_seed: seed,
            loadout,
            config_path: base_dir.join("loadout.toml"),
            config_dir: base_dir.to_path_buf(),
        })
    }

    /// Resolve the modules needed for `tier`. `force_stock` is used by tests
    /// and `--stock` headless runs.
    pub fn resolve_tier(
        &self,
        tier: Tier,
        force_stock: bool,
        resolve_path: impl Fn(&str, &Path) -> Result<PathBuf, String>,
    ) -> Result<Vec<ResolvedSlot>, String> {
        let mut resolved = Vec::new();
        for &slot in tier.slots() {
            let entry = self.loadout.get(&slot).cloned().unwrap_or_default();
            let module = if force_stock || entry.explicit_stock {
                ResolvedModule::Stock
            } else if let Some(raw_path) = entry.path.as_deref() {
                let path = match resolve_path(raw_path, &self.config_dir) {
                    Ok(path) => path,
                    Err(err) => {
                        // Compiled modules may not exist until their build hook
                        // runs during preflight.
                        let candidate =
                            crate::bus::runner::expand_module_path(raw_path, &self.config_dir)?;
                        let implicit_hook = PathBuf::from(format!("{}.build", candidate.display()));
                        if entry.build_cmd.is_some() || implicit_hook.exists() {
                            candidate
                        } else {
                            return Err(format!("slot '{}': {err}", slot.name()));
                        }
                    }
                };
                ResolvedModule::External {
                    display_path: raw_path.to_string(),
                    path,
                    build_cmd: entry.build_cmd,
                }
            } else if tier.allows_stock_fallback() {
                ResolvedModule::Stock
            } else {
                return Err(format!(
                    "slot '{}' has no module configured ({} requires an explicit path or \"stock\")",
                    slot.name(),
                    tier.as_str()
                ));
            };
            resolved.push(ResolvedSlot { slot, module });
        }
        Ok(resolved)
    }
}

fn parse_path_entry(path: &str, build_cmd: Option<String>) -> SlotConfig {
    let trimmed = path.trim();
    if trimmed.is_empty() {
        SlotConfig {
            path: None,
            build_cmd: build_cmd.filter(|c| !c.trim().is_empty()),
            explicit_stock: false,
        }
    } else if trimmed.eq_ignore_ascii_case("stock") {
        SlotConfig {
            path: None,
            build_cmd: None,
            explicit_stock: true,
        }
    } else {
        SlotConfig {
            path: Some(trimmed.to_string()),
            build_cmd: build_cmd.filter(|c| !c.trim().is_empty()),
            explicit_stock: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_spec_example_style_config() {
        let text = r#"
[mission]
tier = "INTERMEDIATE"
seed = 1234

[loadout]
clock = "~/modules/clock/timer.py"
nav = { path = "nav/filter.py", build_cmd = "make" }
"#;
        let cfg = Config::from_toml_str(text, Path::new("/tmp/project")).unwrap();
        assert_eq!(cfg.mission_tier, Tier::Intermediate);
        assert_eq!(cfg.mission_seed, 1234);
        assert_eq!(
            cfg.loadout[&Slot::Clock].path.as_deref(),
            Some("~/modules/clock/timer.py")
        );
        let nav = &cfg.loadout[&Slot::Nav];
        assert_eq!(nav.path.as_deref(), Some("nav/filter.py"));
        assert_eq!(nav.build_cmd.as_deref(), Some("make"));
    }

    #[test]
    fn empty_and_stock_entries_are_distinguished() {
        let text = r#"
[loadout]
nav = ""
guidance = "stock"
"#;
        let cfg = Config::from_toml_str(text, Path::new(".")).unwrap();
        assert!(cfg.loadout[&Slot::Nav].path.is_none());
        assert!(!cfg.loadout[&Slot::Nav].explicit_stock);
        assert!(cfg.loadout[&Slot::Guidance].explicit_stock);
    }

    #[test]
    fn unknown_slot_and_bad_tier_are_errors() {
        assert!(Config::from_toml_str("[loadout]\nnot_a_slot = \"x\"\n", Path::new(".")).is_err());
        assert!(
            Config::from_toml_str("[mission]\ntier = \"NIGHTMARE\"\n", Path::new(".")).is_err()
        );
    }

    #[test]
    fn stock_fallback_rules_depend_on_tier() {
        let cfg = Config::default();
        let passed = |p: &str, _: &Path| Ok(PathBuf::from(p));
        let easy = cfg.resolve_tier(Tier::Easy, false, passed).unwrap();
        assert_eq!(easy.len(), 3);
        assert!(easy
            .iter()
            .all(|s| matches!(s.module, ResolvedModule::Stock)));
        let mid = cfg.resolve_tier(Tier::Intermediate, false, passed).unwrap();
        assert_eq!(mid.len(), 5);
        let hard = cfg.resolve_tier(Tier::Hard, false, passed);
        assert!(hard.is_err(), "Hard should require configured modules");
        let hard_stock = cfg.resolve_tier(Tier::Hard, true, passed).unwrap();
        assert_eq!(hard_stock.len(), 8);
        let custom = cfg.resolve_tier(Tier::Custom, true, passed).unwrap();
        assert_eq!(custom.len(), 9);
        assert_eq!(Tier::Custom.capacity(), 11);
    }

    #[test]
    fn missing_generated_module_is_allowed_with_build_hook() {
        let dir =
            std::env::temp_dir().join(format!("missile-sim-config-test-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let text = r#"
[loadout]
guidance = { path = "generated/guidance_bin", build_cmd = "make" }
"#;
        let cfg = Config::from_toml_str(text, &dir).unwrap();
        let resolve = |raw: &str, base: &Path| {
            let candidate = base.join(raw);
            if candidate.exists() {
                Ok(candidate)
            } else {
                Err("missing".to_string())
            }
        };
        let resolved = cfg.resolve_tier(Tier::Easy, false, resolve).unwrap();
        match &resolved[1].module {
            ResolvedModule::External {
                path, build_cmd, ..
            } => {
                assert_eq!(path, &dir.join("generated/guidance_bin"));
                assert_eq!(build_cmd.as_deref(), Some("make"));
            }
            _ => panic!("expected generated external guidance"),
        }
        let implicit = dir.join("generated2");
        std::fs::create_dir_all(&implicit).unwrap();
        let hook = implicit.join("guidance_bin.build");
        std::fs::write(&hook, "#!/bin/sh\nexit 0\n").unwrap();
        let text2 = r#"
[loadout]
guidance = "generated2/guidance_bin"
"#;
        let cfg2 = Config::from_toml_str(text2, &dir).unwrap();
        let resolved2 = cfg2.resolve_tier(Tier::Easy, false, resolve).unwrap();
        assert!(matches!(
            resolved2[1].module,
            ResolvedModule::External { .. }
        ));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn external_paths_are_resolved_against_config_dir() {
        let text = r#"
[loadout]
nav = "modules/nav.py"
"#;
        let cfg = Config::from_toml_str(text, Path::new("/tmp/missile")).unwrap();
        let resolved = cfg
            .resolve_tier(Tier::Easy, false, |raw, base| {
                assert_eq!(raw, "modules/nav.py");
                assert_eq!(base, Path::new("/tmp/missile"));
                Ok(base.join(raw))
            })
            .unwrap();
        match &resolved[0].module {
            ResolvedModule::External { path, .. } => {
                assert_eq!(path, &PathBuf::from("/tmp/missile/modules/nav.py"))
            }
            _ => panic!("expected external nav"),
        }
    }
}
