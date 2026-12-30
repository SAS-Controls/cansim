//! Local CanSim settings. The optional GPU-server key stays on this machine.

use serde::{Deserialize, Serialize};
use std::fs;
use std::path::PathBuf;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AppSettings {
    #[serde(default)]
    pub gpu_server_url: String,
    #[serde(default)]
    pub gpu_server_key: String,
    #[serde(default)]
    pub recent: Vec<RecentRun>,
    #[serde(default = "default_host")]
    pub host_gun: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RecentRun {
    pub name: String,
    pub path: String,
    pub note: String,
}

fn default_host() -> String {
    "Pistol".into()
}

impl Default for AppSettings {
    fn default() -> Self {
        Self {
            gpu_server_url: String::new(),
            gpu_server_key: String::new(),
            recent: Vec::new(),
            host_gun: default_host(),
        }
    }
}

impl AppSettings {
    pub fn load() -> Self {
        let path = settings_path();
        fs::read_to_string(&path)
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default()
    }

    pub fn save(&self) {
        let path = settings_path();
        if let Some(dir) = path.parent() {
            let _ = fs::create_dir_all(dir);
        }
        if let Ok(text) = serde_json::to_string_pretty(self) {
            let _ = fs::write(path, text);
        }
    }

    pub fn remember(&mut self, name: &str, path: &str, note: &str) {
        self.recent.retain(|r| r.path != path);
        self.recent.insert(
            0,
            RecentRun {
                name: name.to_string(),
                path: path.to_string(),
                note: note.to_string(),
            },
        );
        self.recent.truncate(8);
        self.save();
    }
}

pub fn settings_path() -> PathBuf {
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            return dir.join("cansim-settings.json");
        }
    }
    PathBuf::from("cansim-settings.json")
}
