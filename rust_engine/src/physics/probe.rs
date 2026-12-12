//! Opt-in, bounded QA observation and explicitly requested single-variable experiments.
use serde_json::{json, Map, Value};
use glam::Mat4;

use super::mmd_rigid_body::MmdRigidBodyData;

pub(super) const MAX_SNAPSHOTS: usize = 32;

pub(super) struct ProbeConfig {
    pub enabled: bool,
    pub watched_bodies: Vec<i32>,
    pub contacts: bool,
    pub skip_mode2_alignment: bool,
    pub ignore_follow_collision_for: Vec<i32>,
    pub fps_override: f32,
    pub split_impulse_override: Option<bool>,
}

impl ProbeConfig {
    pub fn parse(text: &str, body_count: usize) -> Result<Self, String> {
        if text.len() > 65536 { return Err("probe config exceeds 64 KiB".into()); }
        let value: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
        let object = value.as_object().ok_or("probe config must be an object")?;
        for key in object.keys() {
            if !["enabled", "watchedBodies", "contacts", "skipMode2Alignment", "ignoreFollowCollisionFor", "fpsOverride", "splitImpulseOverride"].contains(&key.as_str()) {
                return Err(format!("unknown probe config field: {key}"));
            }
        }
        fn flag(object: &Map<String, Value>, key: &str) -> Result<bool, String> {
            match object.get(key) { None => Ok(false), Some(value) => value.as_bool().ok_or(format!("{key} must be boolean")) }
        }
        fn bodies(object: &Map<String, Value>, key: &str, count: usize) -> Result<Vec<i32>, String> {
            let Some(value) = object.get(key) else { return Ok(Vec::new()); };
            let array = value.as_array().ok_or(format!("{key} must be an index array"))?;
            if array.len() > 32 { return Err(format!("{key} exceeds 32 bodies")); }
            let mut indices = Vec::with_capacity(array.len());
            for value in array {
                let index = value.as_u64().ok_or(format!("{key} contains a nonnegative-integer error"))?;
                if index >= count as u64 { return Err(format!("{key} index out of range")); }
                if !indices.contains(&(index as i32)) { indices.push(index as i32); }
            }
            Ok(indices)
        }
        let fps = match object.get("fpsOverride") { None => 0.0,
            Some(value) => value.as_f64().ok_or("fpsOverride must be numeric")? };
        if !fps.is_finite() || (fps != 0.0 && !(10.0..=1000.0).contains(&fps)) {
            return Err("fpsOverride must be 0 or 10..1000".into());
        }
        let split_impulse_override = match object.get("splitImpulseOverride") {
            None | Some(Value::Null) => None,
            Some(value) => Some(value.as_bool().ok_or("splitImpulseOverride must be boolean or null")?),
        };
        let config = Self { enabled: flag(object, "enabled")?, watched_bodies: bodies(object, "watchedBodies", body_count)?,
            contacts: flag(object, "contacts")?, skip_mode2_alignment: flag(object, "skipMode2Alignment")?,
            ignore_follow_collision_for: bodies(object, "ignoreFollowCollisionFor", body_count)?, fps_override: fps as f32,
            split_impulse_override };
        if !config.enabled && (config.skip_mode2_alignment || !config.ignore_follow_collision_for.is_empty() || config.fps_override != 0.0 || config.split_impulse_override.is_some()) {
            return Err("behavior experiments require enabled:true".into());
        }
        Ok(config)
    }

    pub fn json(&self) -> Value {
        json!({"enabled": self.enabled, "watchedBodies": self.watched_bodies, "contacts": self.contacts,
            "skipMode2Alignment": self.skip_mode2_alignment, "ignoreFollowCollisionFor": self.ignore_follow_collision_for,
            "fpsOverride": self.fps_override, "splitImpulseOverride": self.split_impulse_override})
    }
}

pub(super) struct ProbeState {
    pub config: ProbeConfig,
    pub base_fps: f32,
    pub base_split_impulse: bool,
    pub sequence: u64,
    pub snapshots: Vec<Value>,
    pub dropped_snapshots: u32,
    pub references: Vec<Value>,
    pub dropped_references: u32,
    /// Read-only fresh-config metadata gate. Reset intentionally preserves it.
    pub has_begun_update: bool,
    pub has_actual_step: bool,
    pub reset_epoch: u64,
}

impl ProbeState {
    pub fn new(config: ProbeConfig, base_fps: f32, base_split_impulse: bool) -> Self {
        Self { config, base_fps, base_split_impulse, sequence: 0, snapshots: Vec::with_capacity(MAX_SNAPSHOTS), dropped_snapshots: 0,
            references: Vec::with_capacity(MAX_SNAPSHOTS), dropped_references: 0,
            has_begun_update:false,has_actual_step:false,reset_epoch:0 }
    }
    pub fn begin(&mut self) {
        self.has_begun_update=true;
        self.sequence = self.sequence.wrapping_add(1);
        self.snapshots.clear(); self.dropped_snapshots = 0;
        self.references.clear(); self.dropped_references = 0;
    }
    pub fn body_snapshot(&mut self, index: usize, body: &MmdRigidBodyData, phase: &str) {
        if !self.config.watched_bodies.contains(&(index as i32)) { return; }
        let Some(native) = &body.bullet_body else { return; };
        self.body_snapshot_transform(index, body, phase, native.get_transform(), "solved");
    }

    pub fn body_snapshot_transform(&mut self, index: usize, body: &MmdRigidBodyData,
        phase: &str, transform: Mat4, source: &str) {
        if !self.config.watched_bodies.contains(&(index as i32)) { return; }
        if self.snapshots.len() == MAX_SNAPSHOTS { self.dropped_snapshots += 1; return; }
        let Some(native) = &body.bullet_body else { return; };
        self.snapshots.push(json!({"body": index, "bone": body.bone_index, "phase": phase,
            "physicsMode": format!("{:?}", body.physics_mode),
            "transform": transform.to_cols_array(), "transformSource": source,
            "linearVelocity": native.get_linear_velocity().to_array(),
            "angularVelocity": native.get_angular_velocity().to_array(),
            "velocitySource": "solved state; not a derivative of the display pose",
            "alignmentSkipped": true,
            "legacySkipAlignmentRequested": body.probe_skip_alignment}));
    }
}
