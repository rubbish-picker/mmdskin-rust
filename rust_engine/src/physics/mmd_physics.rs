//! MMD 物理世界管理器
//!
//! 移植自 babylon-mmd，使用 Bullet3 引擎。
//! 实现 commitBodyStates / syncBodies / stepSimulation / syncBones 全套流程。

use std::collections::HashSet;
use std::cell::RefCell;

use glam::{Mat3, Mat4, Vec3};

use mmd::pmx::joint::Joint as PmxJoint;
use mmd::pmx::rigid_body::RigidBody as PmxRigidBody;

use super::bullet_ffi::{self, BulletWorld};
use super::config::get_config;
use super::mmd_joint::MmdJointData;
use super::mmd_rigid_body::{MmdRigidBodyData, PhysicsMode};
use super::probe::{ProbeConfig, ProbeState};

/// MMD 物理世界管理器（Bullet3 引擎）
///
/// 移植自 babylon-mmd，管理 Bullet3 世界、刚体、关节。
/// 物理在模型局部空间运行（Minecraft 仅绕 Y 轴旋转，重力方向不变）。
/// 流程：build_physics → 每帧 [sync_bodies → stepSimulation → sync_bones]
pub struct MMDPhysics {
    /// MMD 关节数据列表（Drop 顺序：约束先于刚体先于世界）
    pub(super) joints: Vec<MmdJointData>,
    /// MMD 刚体数据列表
    pub rigid_bodies: Vec<MmdRigidBodyData>,
    /// Bullet3 物理世界
    pub(super) world: BulletWorld,
    pub(super) fixed_topology: super::fixed_components::FixedTopology,
    pub(super) omitted_source_joints: Vec<serde_json::Value>,
    /// 物理 FPS
    fps: f32,
    /// 最大子步数
    max_substep_count: i32,

    // --- 预分配缓冲区（避免每帧堆分配） ---
    /// 动态刚体关联的骨骼索引集合（构建时计算一次）
    dynamic_bone_indices: HashSet<usize>,
    /// 动态骨骼变换结果缓冲区（复用内存）
    dynamic_bone_buf: Vec<(usize, Mat4)>,
    body_for_bone: Vec<Option<usize>>,
    /// Current physics-input animation pose, never overwritten by displayed physics.
    animation_references: Vec<Mat4>,
    /// Per body: nearest physical ancestor body and its animation bone index.
    mode2_ancestors: Vec<Option<(usize, usize)>>,

    /// 上一帧模型世界位置（用于计算移动速度实现惯性）
    prev_model_position: Option<Vec3>,
    prev_model_velocity: Vec3,
    /// None leaves the post-step callback and bounded observation buffers unallocated.
    probe: Option<RefCell<ProbeState>>,
}

impl MMDPhysics {
    pub fn set_frame_rate(&mut self, fps: f32) {
        self.fps = fps;
    }

    pub fn configure_probe(&mut self, json: &str) -> Result<(), String> {
        let config = ProbeConfig::parse(json, self.rigid_bodies.len())?;
        let base_fps = self.probe.as_ref().map(|state| state.borrow().base_fps).unwrap_or(self.fps);
        let base_split_impulse = self.probe.as_ref().map(|state| state.borrow().base_split_impulse)
            .unwrap_or_else(|| self.world.split_impulse());
        if !self.world.configure_probe(config.enabled, config.contacts, &config.watched_bodies) {
            return Err("Bullet probe configuration failed".into());
        }
        for body in &mut self.rigid_bodies {
            body.probe_skip_alignment = config.enabled && config.skip_mode2_alignment;
        }
        self.world.probe_ignore_follow(if config.enabled { &config.ignore_follow_collision_for } else { &[] });
        self.fps = if config.enabled && config.fps_override > 0.0 { config.fps_override } else { base_fps };
        self.world.set_split_impulse(if config.enabled { config.split_impulse_override.unwrap_or(base_split_impulse) } else { base_split_impulse });
        self.probe = if config.enabled { Some(RefCell::new(ProbeState::new(config, base_fps, base_split_impulse))) } else { None };
        Ok(())
    }

    pub fn probe_frame_json(&self) -> String {
        use serde_json::json;
        let Some(state) = &self.probe else {
            return json!({"enabled": false, "hasPhysics": true, "splitImpulseEffective": self.world.split_impulse(), "lastUpdate": null}).to_string();
        };
        let state = state.borrow();
        let last = if state.sequence == 0 { serde_json::Value::Null } else if let Some(frame) = self.world.probe_frame() {
            let count = frame.contact_count.clamp(0, 64) as usize;
            let contacts: Vec<_> = frame.contacts[..count].iter().map(|contact| json!({
                "substep": contact.substep, "bodyA": contact.body_a, "bodyB": contact.body_b,
                "distance": contact.distance, "positionWorldOnA": contact.position_a,
                "positionWorldOnB": contact.position_b, "normalWorldOnB": contact.normal_b,
                "appliedImpulse": contact.impulse })).collect();
            json!({"sequence": state.sequence, "requestedDelta": frame.requested_delta,
                "fixedDt": frame.fixed_dt, "effectiveFPS": self.fps, "maxSubsteps": frame.max_substeps,
                "bulletRequestedSteps": frame.requested_steps, "actualSteps": frame.actual_steps,
                "lastActualSubstepDt": frame.last_substep_dt, "contactCount": count,
                "droppedContacts": frame.dropped_contacts, "contacts": contacts,
                "mode2Snapshots": state.snapshots, "droppedMode2Snapshots": state.dropped_snapshots})
        } else { serde_json::Value::Null };
        let mode2_constraints: Vec<_> = self.rigid_bodies.iter().filter(|rb|
            rb.physics_mode == PhysicsMode::PhysicsWithBone && state.config.watched_bodies.contains(&(rb.probe_index as i32)))
            .filter_map(|rb| {
                let native = rb.bullet_body.as_ref()?;
                let solver = self.world.mode2_solver_state(native)?;
                let actual_anchor = rb.compute_bone_matrix(native.get_transform()).w_axis.truncate();
                Some(json!({"body": rb.probe_index,
                    "ancestorBody": self.mode2_ancestors.get(rb.probe_index).copied().flatten().map(|(body,_)|body),
                    "anchor": solver.point_b, "anchorVelocity": solver.target_velocity,
                    "radius": (native.get_transform().w_axis.truncate()-actual_anchor).to_array(),
                    "actualSolvedBoneAnchor": actual_anchor.to_array(),
                    "positionErrorMmd": (actual_anchor - Vec3::from_array(solver.point_b)).length(),
                    "pointA": solver.point_a, "pointB": solver.point_b,
                    "targetStart": solver.target_start, "targetEnd": solver.target_end,
                    "targetVelocity": solver.target_velocity, "velocityError": solver.velocity_error,
                    "constraintAppliedImpulse": solver.solver_impulse, "fixedDt": solver.fixed_dt,
                    "constraintImpulseVector": solver.impulse_vector,
                    "parentKind": solver.parent_kind, "solverSteps": solver.solver_steps,
                    "momentumBefore": null, "momentumAfter": null,
                    "relativeEnergyBefore": null, "relativeEnergyAfter": null,
                    "positionCorrectionMmd": null,
                    "velocityResidualMmdPerSecond": Vec3::from_array(solver.velocity_error).length(),
                    "velocityLimitScale": solver.velocity_limit_scale,
                    "projectionCount": 0}))
            }).collect();
        let mut result=json!({"enabled": true, "hasPhysics": true, "config": state.config.json(),
            "splitImpulseBase": state.base_split_impulse,
            "splitImpulseEffective": self.world.split_impulse(),
            "angularLimitPolicy": "v6: authored zero-width angular limits stay bilateral at zero error",
            "mode2AlignmentPolicy": "read-only display; solver-internal point anchor; no outer pose or mass-metric velocity projection",
            "mode2AncestorPolicy": "nearest physical bone; same-bone last dynamic body preferred, otherwise first FollowBone body",
            "legacySkipMode2AlignmentPolicy": "compatibility no-op; never disables the substep anchor constraint",
            "mode2Constraints": mode2_constraints,
            "mode2References": state.references, "droppedMode2References": state.dropped_references,
            "mode2ReferenceSemantics": "sampled=raw interpolated physical-ancestor bone * animation-relative pose at display time; current=parent-first animated bone before this body override",
            "mode2ConstraintSemantics": "last actual solver step; pointA/B are post-integration, target velocity uses Start error plus prescribed secant or dynamic-parent local derivative; old projection E/L fields not applicable",
            "mode2JointLinearRelease": {"jointIndices": self.joints.iter().filter(|joint|joint.mode2_linear_released).map(|joint|joint.source_index).collect::<Vec<_>>(),
                "policy": "nearest rigid-body bone ancestor-to-mode2 edges only; cross-level struts and sibling links retained; redundant linear axes/springs disabled; same frames/angular constraints/collision exclusion"},
            "mode2VelocityLimitPolicy": "only on safety-limit exceedance: angular/tangent cap preserves existing point velocity residual; no pose correction",
            "fixedStepOwner": "wrapper single accumulator; per-substep kinematic targets",
            "displayPolicy": "previous/current solved interpolation; no simulation feedback",
            "coordinateSystem": "Bullet left-handed MMD; matrices column-major; normalWorldOnB points B->A; distance<0 penetrates",
            "contactCapacityPerUpdate": 64, "mode2SnapshotCapacityPerUpdate": 32, "lastUpdate": last,
            "mode1FixedComponentInventoryFingerprint":self.fixed_topology.fingerprint,
            "mode1FixedComponents":self.fixed_component_summaries(),
            "mode1FixedComponentMeasurement":{"phase":"same current native solved state",
                "probeSequence":state.sequence,"actualStepsThisUpdate":if state.sequence==0 {None}else{self.world.probe_frame().map(|f|f.actual_steps)},
                "hasActualStepSinceConfigOrReset":state.has_actual_step,"resetEpoch":state.reset_epoch,
                "sourceJointSemantics":"original source bodies and original native local frames; zero-lock geodesic relative angle",
                "zeroStepSemantics":"existing solved state; no new solve implied"}});
        if !state.has_begun_update {
            result.as_object_mut().unwrap().insert("mode1FixedComponentInventory".into(),self.fixed_topology.inventory.clone());
        }
        result.to_string()
    }

    fn compute_mode2(&self, rb: &MmdRigidBodyData, matrix: Mat4, animated: Mat4) -> Mat4 {
        if let Some(probe) = &self.probe {
            probe.borrow_mut().body_snapshot(rb.probe_index, rb, "before-mode2-alignment");
        }
        let position = animated.w_axis.truncate();
        let mut result = rb.compute_bone_matrix_rotation_only(matrix, position);
        if let Some(body) = &rb.bullet_body {
            if let Some(sampled_relative) = self.world.mode2_display_animation_pose(body) {
                let sampled = self.mode2_ancestors.get(rb.probe_index).copied().flatten()
                    .and_then(|(index,_)| {
                        let ancestor = &self.rigid_bodies[index];
                        Some(self.world.display_transform(ancestor.bullet_body.as_ref()?) * ancestor.body_offset_matrix_inverse)
                    }).unwrap_or(Mat4::IDENTITY) * sampled_relative;
                let (_, current_rotation, _) = animated.to_scale_rotation_translation();
                let (_, sampled_rotation, _) = sampled.to_scale_rotation_translation();
                let (_, physical_rotation, _) = result.to_scale_rotation_translation();
                let rotation = (current_rotation * sampled_rotation.conjugate()
                    * physical_rotation).normalize();
                result = Mat4::from_rotation_translation(rotation, position);
                if let Some(probe) = &self.probe {
                    let mut state = probe.borrow_mut();
                    if state.config.watched_bodies.contains(&(rb.probe_index as i32)) {
                        if state.references.len() < super::probe::MAX_SNAPSHOTS {
                            state.references.push(serde_json::json!({"body": rb.probe_index,
                                "sampledReference": sampled.to_cols_array(), "currentReference": animated.to_cols_array(),
                                "sampledRelativeAnimation": sampled_relative.to_cols_array(),
                                "currentRelativeAnimation": self.mode2_animation_pose(rb).to_cols_array()}));
                        } else { state.dropped_references += 1; }
                    }
                }
            }
        }
        if let Some(probe) = &self.probe {
            probe.borrow_mut().body_snapshot(rb.probe_index, rb, "after-mode2-alignment");
        }
        self.record_display(rb, matrix, rb.compute_body_matrix(result));
        result
    }

    fn record_display(&self, rb: &MmdRigidBodyData, interpolated: Mat4, displayed: Mat4) {
        if let Some(probe) = &self.probe {
            let mut state = probe.borrow_mut();
            state.body_snapshot_transform(rb.probe_index, rb, "interpolated-solved",
                interpolated, "previous/current solved interpolation at display time");
            state.body_snapshot_transform(rb.probe_index, rb, "display", displayed,
                "final render bone converted back with the PMX body offset");
        }
    }

    fn compute_mode1(&self, rb: &MmdRigidBodyData, matrix: Mat4) -> Mat4 {
        self.record_display(rb, matrix, matrix);
        rb.compute_bone_matrix(matrix)
    }

    /// 创建新的物理世界（C++ OOM 时返回 None）
    pub fn new() -> Option<Self> {
        let config = get_config();
        let world = BulletWorld::new(0.0, config.gravity_y, 0.0)?;

        if config.debug_log {
            log::info!(
                "[Bullet3] 物理世界创建: FPS={}, 重力Y={}",
                config.physics_fps,
                config.gravity_y
            );
        }

        Some(Self {
            joints: Vec::new(),
            rigid_bodies: Vec::new(),
            world,
            fixed_topology: Default::default(),
            omitted_source_joints: Vec::new(),
            fps: config.physics_fps,
            max_substep_count: config.max_substep_count,
            dynamic_bone_indices: HashSet::new(),
            dynamic_bone_buf: Vec::new(),
            body_for_bone: Vec::new(),
            animation_references: Vec::new(),
            mode2_ancestors: Vec::new(),
            prev_model_position: None,
            prev_model_velocity: Vec3::ZERO,
            probe: None,
        })
    }

    /// 构建物理系统（移植自 babylon-mmd buildPhysics）
    ///
    /// 一次性创建所有刚体和关节，并添加到 Bullet3 世界。
    /// 先将对象存入 Vec（所有权转移），再添加到世界，保证 panic 安全。
    pub fn build_physics(
        &mut self,
        pmx_rigid_bodies: &[PmxRigidBody],
        pmx_joints: &[PmxJoint],
        bone_transforms: &[Mat4],
    ) {
        let config = get_config();

        // 预分配容量
        self.omitted_source_joints.clear();
        self.rigid_bodies.reserve(pmx_rigid_bodies.len());

        // 第一步：创建所有刚体并存入 Vec（还未加入世界）
        for (pmx_index, pmx_rb) in pmx_rigid_bodies.iter().enumerate() {
            let bone_transform =
                if pmx_rb.bone_index >= 0 && (pmx_rb.bone_index as usize) < bone_transforms.len() {
                    Some(bone_transforms[pmx_rb.bone_index as usize])
                } else {
                    None
                };

            let mut rb_data = MmdRigidBodyData::from_pmx(pmx_rb, bone_transform);
            rb_data.probe_index = pmx_index;
            let shape = MmdRigidBodyData::create_shape(pmx_rb);
            let body = shape
                .as_ref()
                .and_then(|s| rb_data.create_rigid_body(pmx_rb, s));
            if let Some(native) = &body {
                native.set_probe_identity(pmx_index as i32, rb_data.physics_mode == PhysicsMode::FollowBone);
            }

            if shape.is_none() || body.is_none() {
                log::warn!("[Bullet3] 刚体 '{}' 创建失败，跳过", rb_data.name);
            }

            // 先转移所有权到 rb_data，再 push 到 Vec
            rb_data.bullet_body = body;
            rb_data.bullet_shape = shape;
            self.rigid_bodies.push(rb_data);
        }

        // 第二步：统一将已存储的刚体添加到世界
        // 此时所有权已在 self.rigid_bodies 中，panic 时 Drop 链会正确清理
        for rb_data in &self.rigid_bodies {
            if let Some(ref body) = rb_data.bullet_body {
                let group = 1i32 << (rb_data.group.min(15) as i32);
                let mask = rb_data.group_mask as i32;
                self.world.add_rigid_body(body, group, mask);
            }
        }

        // 第三步：创建关节并存入 Vec
        if config.joints_enabled {
            self.joints.reserve(pmx_joints.len());

            for (source_index, pmx_joint) in pmx_joints.iter().enumerate() {
                let rb_a_idx = pmx_joint.rigid_body_a_index as usize;
                let rb_b_idx = pmx_joint.rigid_body_b_index as usize;

                if rb_a_idx >= self.rigid_bodies.len()
                    || rb_b_idx >= self.rigid_bodies.len()
                    || rb_a_idx == rb_b_idx
                {
                    self.omitted_source_joints.push(MmdJointData::uninstantiated_source(pmx_joint,source_index,
                        if rb_a_idx==rb_b_idx {"legacy_self_joint_not_instantiated"}else{"legacy_invalid_body_index_not_instantiated"}));
                    continue;
                }

                let (rb_a_body, rb_b_body, rb_a_init, rb_b_init) = {
                    let rb_a = &self.rigid_bodies[rb_a_idx];
                    let rb_b = &self.rigid_bodies[rb_b_idx];
                    match (&rb_a.bullet_body, &rb_b.bullet_body) {
                        (Some(a), Some(b)) => {
                            (a, b, rb_a.initial_transform, rb_b.initial_transform)
                        }
                        _ => {
                            self.omitted_source_joints.push(MmdJointData::uninstantiated_source(pmx_joint,source_index,"legacy_missing_native_body_not_instantiated"));
                            continue;
                        },
                    }
                };

                let joint_data =
                    MmdJointData::from_pmx(pmx_joint, source_index, rb_a_body, rb_b_body, rb_a_init, rb_b_init);

                // 先存入 Vec，再添加到世界
                self.joints.push(joint_data);
            }

            // 统一添加约束到世界
            for joint_data in &self.joints {
                if let Some(ref constraint) = joint_data.constraint {
                    self.world.add_constraint(constraint, true);
                }
            }
        } else {
            self.omitted_source_joints=pmx_joints.iter().enumerate().map(|(i,j)|
                MmdJointData::uninstantiated_source(j,i,"joints_disabled_not_instantiated")).collect();
        }

        // 第四步：预计算动态骨骼索引集合（一次性，避免每帧重算）
        self.dynamic_bone_indices = self
            .rigid_bodies
            .iter()
            .filter(|rb| rb.physics_mode != PhysicsMode::FollowBone && rb.bone_index >= 0)
            .map(|rb| rb.bone_index as usize)
            .collect();

        // 预分配动态骨骼缓冲区
        self.dynamic_bone_buf
            .reserve(self.dynamic_bone_indices.len());
        self.body_for_bone = vec![None; bone_transforms.len()];
        self.animation_references = vec![Mat4::IDENTITY; self.rigid_bodies.len()];
        self.mode2_ancestors = vec![None; self.rigid_bodies.len()];
        for (index, body) in self.rigid_bodies.iter().enumerate() {
            if body.physics_mode != PhysicsMode::FollowBone && body.bone_index >= 0 {
                if let Some(slot) = self.body_for_bone.get_mut(body.bone_index as usize) {
                    *slot = Some(index);
                }
            }
        }

        self.world.set_kinematic_filter(config.kinematic_filter);

        let kinematic_count = self
            .rigid_bodies
            .iter()
            .filter(|rb| rb.physics_mode == PhysicsMode::FollowBone)
            .count();
        let dynamic_count = self
            .rigid_bodies
            .iter()
            .filter(|rb| rb.physics_mode == PhysicsMode::Physics)
            .count();
        let dynamic_bone_count = self
            .rigid_bodies
            .iter()
            .filter(|rb| rb.physics_mode == PhysicsMode::PhysicsWithBone)
            .count();

        log::info!(
            "Bullet3 物理构建完成: {} 刚体 ({}跟骨 + {}物理 + {}物理跟骨), {} 关节",
            self.rigid_bodies.len(),
            kinematic_count,
            dynamic_count,
            dynamic_bone_count,
            self.joints.len()
        );
    }

    /// Configure the exact parent-first dependency used by PMX mode2 bone anchors.
    /// Call once after build_physics and before initialize, with original bone parents.
    pub fn configure_bone_parents(&mut self, parents: &[i32]) -> bool {
        self.body_for_bone.resize(parents.len(), None);
        self.body_for_bone.fill(None);
        for (index, rb) in self.rigid_bodies.iter().enumerate() {
            if rb.physics_mode != PhysicsMode::FollowBone && rb.bone_index >= 0 && rb.bullet_body.is_some() {
                if let Some(slot) = self.body_for_bone.get_mut(rb.bone_index as usize) { *slot = Some(index); }
            }
        }
        self.mode2_ancestors.resize(self.rigid_bodies.len(), None);
        let mut physical_at_bone = vec![None; parents.len()];
        for (index, rb) in self.rigid_bodies.iter().enumerate() {
            if rb.bone_index >= 0 && rb.bullet_body.is_some() {
                if let Some(slot) = physical_at_bone.get_mut(rb.bone_index as usize) {
                    if slot.is_none() { *slot = Some(index); }
                }
            }
        }
        for (bone, dynamic) in self.body_for_bone.iter().enumerate() {
            if dynamic.is_some() { physical_at_bone[bone] = *dynamic; }
        }
        for (index, rb) in self.rigid_bodies.iter().enumerate() {
            if rb.physics_mode != PhysicsMode::PhysicsWithBone { continue; }
            let Some(body) = &rb.bullet_body else { continue; };
            if rb.bone_index < 0 || rb.bone_index as usize >= parents.len() {
                log::error!("Mode2 body {} has no valid animation bone", index); return false;
            }
            let mut ancestor = parents[rb.bone_index as usize];
            let mut visited = HashSet::new();
            let mut found = None;
            while ancestor >= 0 {
                let bone = ancestor as usize;
                if bone >= parents.len() || !visited.insert(bone) {
                    log::error!("Invalid/cyclic mode2 bone hierarchy at body {}", index); return false;
                }
                if let Some(parent_body) = physical_at_bone[bone] { found = Some((parent_body, bone)); break; }
                ancestor = parents[bone];
            }
            self.mode2_ancestors[index] = found;
            let parent = found.map(|(i, _)| &self.rigid_bodies[i]);
            if !self.world.configure_mode2(body, parent.and_then(|rb| rb.bullet_body.as_ref()),
                rb.body_offset_matrix_inverse, parent.map(|rb| rb.body_offset_matrix_inverse).unwrap_or(Mat4::IDENTITY)) {
                log::error!("Mode2 anchor configuration failed for body {}", index); return false;
            }
        }
        let mut bone_has_body = vec![false; parents.len()];
        for body in &self.rigid_bodies {
            if body.bone_index >= 0 {
                if let Some(has_body) = bone_has_body.get_mut(body.bone_index as usize) { *has_body = true; }
            }
        }
        for joint in &mut self.joints {
            let (a, b) = (joint.rigid_body_a_index, joint.rigid_body_b_index);
            if a < 0 || b < 0 { continue; }
            let (Some(rb_a), Some(rb_b)) = (self.rigid_bodies.get(a as usize), self.rigid_bodies.get(b as usize)) else { continue; };
            let repeats_anchor = |child: &MmdRigidBodyData, other: &MmdRigidBodyData| {
                if child.physics_mode != PhysicsMode::PhysicsWithBone || child.bone_index < 0 || other.bone_index < 0 { return false; }
                let mut parent = parents.get(child.bone_index as usize).copied().unwrap_or(-1);
                let mut depth = 0;
                while parent >= 0 && depth < parents.len() {
                    if parent == other.bone_index { return true; }
                    // A nearer rigid-body bone makes the higher link a possible
                    // strut/closure, rather than the immediate repeated bone pin.
                    if bone_has_body.get(parent as usize).copied().unwrap_or(false) { return false; }
                    parent = parents.get(parent as usize).copied().unwrap_or(-1);
                    depth += 1;
                }
                false
            };
            if repeats_anchor(rb_a, rb_b) || repeats_anchor(rb_b, rb_a) {
                joint.release_redundant_mode2_linear();
            }
        }
        self.configure_fixed_components();
        true
    }

    fn mode2_animation_pose(&self, rb: &MmdRigidBodyData) -> Mat4 {
        let current = self.animation_references[rb.probe_index];
        self.mode2_ancestors.get(rb.probe_index).copied().flatten()
            .map(|(parent,_)| self.animation_references[parent].inverse() * current).unwrap_or(current)
    }

    /// 同步运动学刚体位置（babylon-mmd syncBodies）
    ///
    /// 在每帧物理步进前调用。将 FollowBone 模式的刚体位置
    /// 同步为骨骼变换推导的物理空间（左手）变换。
    pub fn sync_bodies(&mut self, bone_transforms: &[Mat4]) {
        for rb in &self.rigid_bodies {
            if rb.bone_index >= 0 && (rb.bone_index as usize) < bone_transforms.len() {
                self.animation_references[rb.probe_index] = super::inv_z(bone_transforms[rb.bone_index as usize]);
            }
        }
        for rb_data in &self.rigid_bodies {
            let bone_idx = rb_data.bone_index;
            if bone_idx < 0 || (bone_idx as usize) >= bone_transforms.len() {
                continue;
            }
            if let Some(ref body) = rb_data.bullet_body {
                // 骨骼(右手) → inv_z → 左手，再计算刚体位置
                let bone_left = super::inv_z(bone_transforms[bone_idx as usize]);
                if rb_data.physics_mode == PhysicsMode::FollowBone {
                    self.world.set_kinematic_target(body, rb_data.compute_body_matrix(bone_left));
                } else if rb_data.physics_mode == PhysicsMode::PhysicsWithBone {
                    self.animation_references[rb_data.probe_index] = bone_left;
                    self.world.set_animation_reference(body, bone_left);
                    self.world.set_mode2_animation_pose(body, self.mode2_animation_pose(rb_data));
                }
            }
        }
    }

    /// 同步运动学刚体并传递模型移动速度（实现惯性）
    ///
    /// 原理：物理在模型局部空间运行，角色世界移动对物理不可见。
    /// 第一步：同步 FollowBone 刚体到骨骼位置。
    /// 第二步：由速度变化计算惯性加速度。匀速移动不应每帧继续加速衣物。
    pub fn sync_bodies_with_model_velocity(
        &mut self,
        bone_transforms: &[Mat4],
        delta_time: f32,
        model_transform: Mat4,
    ) {
        let config = get_config();
        let dt = delta_time.max(0.001);
        let curr_pos = model_transform.w_axis.truncate();

        // 计算模型世界速度
        let model_velocity = if let Some(prev_pos) = self.prev_model_position {
            (curr_pos - prev_pos) / dt
        } else {
            Vec3::ZERO
        };
        self.prev_model_position = Some(curr_pos);
        let velocity_delta = model_velocity - self.prev_model_velocity;
        self.prev_model_velocity = model_velocity;

        // 第一步：同步运动学刚体位置
        self.sync_bodies(bone_transforms);

        // 第二步：给动态刚体施加惯性力
        if config.inertia_strength > 0.0 && velocity_delta.length_squared() > 1e-8 {
            // Limit discontinuous velocity changes before converting to local acceleration.
            let speed_sq = velocity_delta.length_squared();
            let max_speed = 20.0_f32;
            let world_vel = if speed_sq > max_speed * max_speed {
                velocity_delta * (max_speed / speed_sq.sqrt())
            } else {
                velocity_delta
            };

            // 世界速度 → 模型局部空间（R^T * v_world）
            let rot_inv = Mat3::from_mat4(model_transform).transpose();
            let local_vel = rot_inv * world_vel;

            // 模型局部空间惯性（Z-flip 坐标系中 Z 方向需取反）
            let inertia_vel = Vec3::new(
                -local_vel.x * config.inertia_strength,
                -local_vel.y * config.inertia_strength,
                local_vel.z * config.inertia_strength,
            );

            // Apply the frame's velocity change once. A force would be discarded by
            // Bullet on render frames with no fixed substep, making inertia FPS dependent.
            for rb_data in &self.rigid_bodies {
                if rb_data.physics_mode == PhysicsMode::FollowBone {
                    continue;
                }
                if let Some(ref body) = rb_data.bullet_body {
                    let mass = body.get_mass();
                    if mass > 0.0 {
                        let velocity = body.get_linear_velocity() + inertia_vel;
                        body.set_linear_velocity(velocity.x, velocity.y, velocity.z);
                    }
                }
            }
        }
    }

    /// 步进物理模拟（Bullet3 stepSimulation）+ 速度钳制
    ///
    /// Bullet3 没有内置全局速度限制，需在每步后手动截断超速刚体，
    /// 防止卡顿帧或极端力导致的物理爆炸。
    pub fn step_simulation(&self, delta_time: f32) {
        let fixed_dt = 1.0 / self.fps;
        let config = get_config();
        self.world.set_mode2_velocity_limits(config.max_linear_velocity, config.max_angular_velocity);
        if let Some(probe) = &self.probe {
            probe.borrow_mut().begin();
            self.world.begin_probe(delta_time, fixed_dt, self.max_substep_count);
        }
        self.world
            .step(delta_time, self.max_substep_count, fixed_dt);

        // 速度钳制
        let max_lin = config.max_linear_velocity;
        let max_ang = config.max_angular_velocity;
        let max_lin_sq = max_lin * max_lin;
        let max_ang_sq = max_ang * max_ang;

        for rb_data in &self.rigid_bodies {
            if rb_data.physics_mode != PhysicsMode::Physics {
                continue;
            }
            if let Some(ref body) = rb_data.bullet_body {
                let lin_vel = body.get_linear_velocity();
                let lin_sq = lin_vel.length_squared();
                if lin_sq > max_lin_sq {
                    let clamped = lin_vel * (max_lin / lin_sq.sqrt());
                    body.set_linear_velocity(clamped.x, clamped.y, clamped.z);
                }

                let ang_vel = body.get_angular_velocity();
                let ang_sq = ang_vel.length_squared();
                if ang_sq > max_ang_sq {
                    let clamped = ang_vel * (max_ang / ang_sq.sqrt());
                    body.set_angular_velocity(clamped.x, clamped.y, clamped.z);
                }
            }
        }
        if let Some(probe) = &self.probe {
            let mut state = probe.borrow_mut();
            state.has_actual_step |= self.world.probe_frame().map(|f|f.actual_steps>0).unwrap_or(false);
            for rb in &self.rigid_bodies {
                state.body_snapshot(rb.probe_index, rb, "solved");
            }
        }
    }

    /// 将动态刚体变换同步回骨骼（babylon-mmd syncBones）
    ///
    /// 从 Bullet3 读取左手空间变换，通过 inv_z 转回右手空间写入骨骼。
    pub fn sync_bones(&self, bone_transforms: &mut [Mat4]) {
        for rb_data in &self.rigid_bodies {
            if rb_data.physics_mode == PhysicsMode::FollowBone {
                continue;
            }
            let bone_idx = rb_data.bone_index;
            if bone_idx < 0 || (bone_idx as usize) >= bone_transforms.len() {
                continue;
            }
            if let Some(ref body) = rb_data.bullet_body {
                let rb_matrix = self.world.display_transform(body);
                let new_bone_left = match rb_data.physics_mode {
                    PhysicsMode::Physics => self.compute_mode1(rb_data, rb_matrix),
                    PhysicsMode::PhysicsWithBone => {
                        // 骨骼位置(右手) → inv_z → 左手
                        let bone_right = bone_transforms[bone_idx as usize];
                        self.compute_mode2(rb_data, rb_matrix, super::inv_z(bone_right))
                    }
                    PhysicsMode::FollowBone => unreachable!(),
                };
                // 左手 → inv_z → 右手
                bone_transforms[bone_idx as usize] = super::inv_z(new_bone_left);
            }
        }
    }

    /// 初始化物理（commitBodyStates 的初始版本）
    ///
    /// 在骨骼初始姿态确定后调用，将所有刚体设置到正确的初始位置（左手空间）。
    pub fn initialize(&mut self, bone_transforms: &[Mat4]) {
        self.prev_model_position = None;
        self.prev_model_velocity = Vec3::ZERO;
        for rb_data in &self.rigid_bodies {
            let bone_idx = rb_data.bone_index;
            if let Some(ref body) = rb_data.bullet_body {
                let body_matrix = if bone_idx >= 0 && (bone_idx as usize) < bone_transforms.len() {
                    let bone_left = super::inv_z(bone_transforms[bone_idx as usize]);
                    self.animation_references[rb_data.probe_index] = bone_left;
                    rb_data.compute_body_matrix(bone_left)
                } else { rb_data.initial_transform };
                body.reset_transform(body_matrix);
            }
        }
        self.world.reset_timeline();
        self.seed_animation_references();
        if let Some(probe) = &self.probe {
            let mut state = probe.borrow_mut();
            state.sequence = 0;
            state.snapshots.clear();
            state.dropped_snapshots = 0;
            state.references.clear(); state.dropped_references = 0;
            state.has_actual_step=false; state.reset_epoch=state.reset_epoch.wrapping_add(1);
        }
    }

    /// 重置物理系统
    pub fn reset(&mut self) {
        self.prev_model_position = None;
        self.prev_model_velocity = Vec3::ZERO;
        for rb_data in &self.rigid_bodies {
            if let Some(ref body) = rb_data.bullet_body {
                body.reset_transform(rb_data.initial_transform);
                self.animation_references[rb_data.probe_index] =
                    rb_data.compute_bone_matrix(rb_data.initial_transform);
            }
        }
        self.world.reset_timeline();
        self.seed_animation_references();
        if let Some(probe)=&self.probe {
            let mut state=probe.borrow_mut();state.sequence=0;
            state.snapshots.clear();state.references.clear();
            state.dropped_snapshots=0;state.dropped_references=0;
            state.has_actual_step=false;state.reset_epoch=state.reset_epoch.wrapping_add(1);
        }
    }

    fn seed_animation_references(&self) {
        for rb in &self.rigid_bodies {
            if rb.physics_mode == PhysicsMode::PhysicsWithBone {
                if let Some(body) = &rb.bullet_body {
                    self.world.set_animation_reference(body, self.animation_references[rb.probe_index]);
                    self.world.set_mode2_animation_pose(body, self.mode2_animation_pose(rb));
                }
            }
        }
    }

    /// 设置重力
    pub fn set_gravity(&self, x: f32, y: f32, z: f32) {
        self.world.set_gravity(x, y, z);
    }

    pub fn rigid_body_count(&self) -> usize {
        self.rigid_bodies.len()
    }
    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    /// 获取动态刚体关联的骨骼变换（复用内部缓冲区，零堆分配）
    ///
    /// 从 Bullet3 读取左手空间变换，通过 inv_z 转回右手空间返回。
    pub fn get_dynamic_bone_transforms(
        &mut self,
        current_bone_transforms: &[Mat4],
    ) -> &[(usize, Mat4)] {
        self.dynamic_bone_buf.clear();
        for rb_data in &self.rigid_bodies {
            if rb_data.physics_mode == PhysicsMode::FollowBone {
                continue;
            }
            let bone_idx = rb_data.bone_index;
            if bone_idx < 0 || (bone_idx as usize) >= current_bone_transforms.len() {
                continue;
            }
            if let Some(ref body) = rb_data.bullet_body {
                let rb_matrix = self.world.display_transform(body);
                let new_bone_left = match rb_data.physics_mode {
                    PhysicsMode::Physics => self.compute_mode1(rb_data, rb_matrix),
                    PhysicsMode::PhysicsWithBone => {
                        let bone_right = current_bone_transforms[bone_idx as usize];
                        self.compute_mode2(rb_data, rb_matrix, super::inv_z(bone_right))
                    }
                    PhysicsMode::FollowBone => unreachable!(),
                };
                self.dynamic_bone_buf
                    .push((bone_idx as usize, super::inv_z(new_bone_left)));
            }
        }
        &self.dynamic_bone_buf
    }

    /// 获取动态骨骼索引集合的引用（构建时已预计算，零分配）
    pub fn get_dynamic_bone_indices(&self) -> &HashSet<usize> {
        &self.dynamic_bone_indices
    }

    pub fn sync_bone_hierarchy(&self, bones: &mut crate::skeleton::BoneSet) {
        bones.apply_physics_transforms(|index, animated| {
            let body_index = self.body_for_bone.get(index).copied().flatten()?;
            let rb = &self.rigid_bodies[body_index];
            let body = rb.bullet_body.as_ref()?;
            let physical = match rb.physics_mode {
                PhysicsMode::Physics => self.compute_mode1(rb, self.world.display_transform(body)),
                PhysicsMode::PhysicsWithBone => self.compute_mode2(rb,
                    self.world.display_transform(body), super::inv_z(animated)),
                PhysicsMode::FollowBone => return None,
            };
            Some(super::inv_z(physical))
        });
    }

    /// 获取 C++ 侧存活对象计数（调试用）
    pub fn alloc_stats() -> bullet_ffi::BulletAllocStats {
        bullet_ffi::get_alloc_stats()
    }
}

impl Drop for MMDPhysics {
    fn drop(&mut self) {
        // Helpers own references to PMX bodies; remove them and their ghosts first.
        self.world.clear_mode2_helpers();
        // Bullet3 要求：必须在 destroy 对象前先从世界中移除。
        // Rust 默认按声明顺序 drop 字段（joints → rigid_bodies → world），
        // 如果不先移除，bw_world_destroy 会访问已释放的指针导致崩溃。
        for joint in &self.joints {
            if let Some(ref constraint) = joint.constraint {
                self.world.remove_constraint(constraint);
            }
        }
        for rb in &self.rigid_bodies {
            if let Some(ref body) = rb.bullet_body {
                self.world.remove_rigid_body(body);
            }
        }
        // 之后 Rust 自动 drop 各字段（约束/刚体/世界），此时世界已为空，安全释放

        // 泄漏检测日志（仅在当前实例释放后检查全局计数）
        let stats = bullet_ffi::get_alloc_stats();
        if !stats.is_clean() {
            log::warn!(
                "[Bullet3] C++ 侧仍有存活对象: worlds={}, shapes={}, bodies={}, constraints={}, motionStates={}",
                stats.worlds, stats.shapes, stats.rigid_bodies,
                stats.constraints, stats.motion_states
            );
        }
    }
}

#[cfg(test)]
mod split_impulse_probe_tests {
    use super::*;

    #[test]
    fn split_impulse_probe_override_is_per_model_reversible_and_reports_native_state() {
        let other_model = MMDPhysics::new().unwrap();
        assert!(other_model.world.split_impulse());
        for base in [true, false] {
            let mut physics = MMDPhysics::new().unwrap();
            physics.world.set_split_impulse(base);
            physics.configure_probe(r#"{"enabled":true}"#).unwrap();
            assert_eq!(physics.world.split_impulse(), base);
            for override_value in [false, true, false] {
                physics.configure_probe(&format!(r#"{{"enabled":true,"splitImpulseOverride":{override_value}}}"#)).unwrap();
                assert_eq!(physics.world.split_impulse(), override_value);
                let metadata: serde_json::Value = serde_json::from_str(&physics.probe_frame_json()).unwrap();
                assert_eq!(metadata["splitImpulseBase"], base);
                assert_eq!(metadata["splitImpulseEffective"], override_value);
                assert_eq!(metadata["config"]["splitImpulseOverride"], override_value);
                assert!(other_model.world.split_impulse(), "Probe override must remain per model");
            }
            // Reconfiguring to None restores the original base, not the last override.
            physics.configure_probe(r#"{"enabled":true,"splitImpulseOverride":null}"#).unwrap();
            assert_eq!(physics.world.split_impulse(), base);
            physics.configure_probe(r#"{"enabled":true,"splitImpulseOverride":false}"#).unwrap();
            assert!(!physics.world.split_impulse());
            for invalid in [r#"{"enabled":true,"splitImpulseOverride":0}"#,
                r#"{"enabled":false,"splitImpulseOverride":true}"#,
                r#"{"enabled":false,"splitImpulseOverride":false}"#] {
                assert!(physics.configure_probe(invalid).is_err());
                assert!(!physics.world.split_impulse(), "Invalid JSON must not partially apply configuration");
            }
            physics.configure_probe(r#"{"enabled":false}"#).unwrap();
            assert_eq!(physics.world.split_impulse(), base);
            let metadata: serde_json::Value = serde_json::from_str(&physics.probe_frame_json()).unwrap();
            assert_eq!(metadata["enabled"], false);
            assert_eq!(metadata["splitImpulseEffective"], base);
            physics.configure_probe(r#"{"enabled":true}"#).unwrap();
            assert_eq!(physics.world.split_impulse(), base);
        }
    }
}

#[cfg(test)]
mod current_pose_reset_tests {
    use super::*;
    use super::super::bullet_ffi::{BulletRigidBody, BulletShape, RigidBodyInfo};

    #[test]
    fn current_pose_reset_clears_residual_and_motion_history_for_both_body_modes() {
        let mut physics = MMDPhysics::new().unwrap();
        physics.world.set_gravity(0.0, 0.0, 0.0);
        let offset = Mat4::from_translation(Vec3::Y);
        for (index, mode) in [PhysicsMode::FollowBone, PhysicsMode::PhysicsWithBone].into_iter().enumerate() {
            let shape = BulletShape::sphere(0.1).unwrap();
            let body = BulletRigidBody::new(&RigidBodyInfo {
                mass: 1.0, linear_damping: 0.0, angular_damping: 0.0,
                friction: 0.0, restitution: 0.0, additional_damping: false,
                is_kinematic: mode == PhysicsMode::FollowBone,
                disable_deactivation: true, no_contact_response: true,
                initial_transform: offset,
            }, &shape).unwrap();
            body.set_probe_identity(index as i32, mode == PhysicsMode::FollowBone);
            physics.world.add_rigid_body(&body, 1, 0);
            physics.rigid_bodies.push(MmdRigidBodyData {
                name: format!("reset-test-{index}"), bone_index: 0,
                physics_mode: mode, group: 0, group_mask: 0,
                body_offset_matrix: offset, body_offset_matrix_inverse: offset.inverse(),
                initial_transform: offset, bullet_body: Some(body), bullet_shape: Some(shape),
                mass: 1.0, probe_skip_alignment: false, probe_index: index,
            });
        }
        physics.animation_references.resize(2, Mat4::IDENTITY);
        assert!(physics.world.configure_probe(true, false, &[0, 1]));
        let h = 1.0 / 60.0;
        physics.world.begin_probe(h * 0.5, h, 5);
        physics.world.step(h * 0.5, 5, h);
        for rb in &physics.rigid_bodies {
            let body = rb.bullet_body.as_ref().unwrap();
            body.set_linear_velocity(20.0, -10.0, 3.0);
            body.set_angular_velocity(1.0, 2.0, 3.0);
        }

        // The new pose is deliberately far from rest. Z is flipped at the
        // animation-to-physics boundary; the body offset adds one unit in Y.
        let current = Mat4::from_translation(Vec3::new(2.0, 3.0, 4.0));
        physics.initialize(&[current]);
        let expected = Vec3::new(2.0, 4.0, -4.0);
        for rb in &physics.rigid_bodies {
            let body = rb.bullet_body.as_ref().unwrap();
            assert!((body.get_transform().w_axis.truncate() - expected).length() < 1e-5);
            assert!((physics.world.display_transform(body).w_axis.truncate() - expected).length() < 1e-5);
            assert!(body.get_linear_velocity().length() < 1e-5);
            assert!(body.get_angular_velocity().length() < 1e-5);
        }

        physics.sync_bodies(&[current]);
        physics.world.begin_probe(h * 0.5, h, 5);
        physics.world.step(h * 0.5, 5, h);
        assert_eq!(physics.world.probe_frame().unwrap().actual_steps, 0);
        physics.sync_bodies(&[current]);
        physics.world.begin_probe(h * 0.5, h, 5);
        physics.world.step(h * 0.5, 5, h);
        assert_eq!(physics.world.probe_frame().unwrap().actual_steps, 1);
        for rb in &physics.rigid_bodies {
            let body = rb.bullet_body.as_ref().unwrap();
            assert!((body.get_transform().w_axis.truncate() - expected).length() < 1e-5);
            assert!(body.get_linear_velocity().length() < 1e-5);
        }
    }
}

#[cfg(test)]
mod selective_mode2_joint_tests {
    use super::*;
    use super::super::bullet_ffi::{BulletRigidBody, BulletShape, RigidBodyInfo};
    use mmd::pmx::joint::JointType;

    fn add_body(physics: &mut MMDPhysics, bone: i32, mode: PhysicsMode, initial: Mat4, offset: Mat4) {
        let index = physics.rigid_bodies.len();
        let shape = BulletShape::r#box(0.2, 0.3, 0.1).unwrap();
        let body = BulletRigidBody::new(&RigidBodyInfo {
            mass: 1.0, linear_damping: 0.0, angular_damping: 0.0, friction: 0.0, restitution: 0.0,
            additional_damping: false, is_kinematic: mode == PhysicsMode::FollowBone,
            disable_deactivation: true, no_contact_response: true, initial_transform: initial,
        }, &shape).unwrap();
        physics.world.add_rigid_body(&body, 1, 0);
        physics.rigid_bodies.push(MmdRigidBodyData {
            name: format!("joint-policy-test-{index}"), bone_index: bone, physics_mode: mode,
            group: 0, group_mask: 0, body_offset_matrix: offset, body_offset_matrix_inverse: offset.inverse(),
            initial_transform: initial, bullet_body: Some(body), bullet_shape: Some(shape), mass: 1.0,
            probe_skip_alignment: false, probe_index: index,
        });
        physics.animation_references.push(Mat4::IDENTITY);
    }

    fn add_joint(physics: &mut MMDPhysics, source: usize, a: i32, b: i32, springs: bool) {
        let pmx = PmxJoint {
            local_name: format!("joint-{source}"), universal_name: String::new(), type_: JointType::Spring6DOF,
            rigid_body_a_index: a, rigid_body_b_index: b, position: [0.0, -0.5, 0.0], rotation: [0.1, 0.2, -0.1],
            position_min: [0.0; 3], position_max: [0.0; 3], rotation_min: [-0.8, 0.0, -0.8], rotation_max: [0.8, 0.0, 0.8],
            position_spring: if springs { [11.0, 22.0, 33.0] } else { [0.0; 3] },
            rotation_spring: if springs { [4.0, 5.0, 6.0] } else { [0.0; 3] },
        };
        let rb_a = &physics.rigid_bodies[a as usize]; let rb_b = &physics.rigid_bodies[b as usize];
        let joint = MmdJointData::from_pmx(&pmx, source, rb_a.bullet_body.as_ref().unwrap(), rb_b.bullet_body.as_ref().unwrap(),
            rb_a.initial_transform, rb_b.initial_transform);
        physics.world.add_constraint(joint.constraint.as_ref().unwrap(), true);
        physics.joints.push(joint);
    }

    #[test]
    fn releases_only_ancestor_to_mode2_linear_parts_and_preserves_native_angular_frames() {
        let mut physics = MMDPhysics::new().unwrap();
        for (bone, mode) in [PhysicsMode::FollowBone, PhysicsMode::PhysicsWithBone,
            PhysicsMode::Physics, PhysicsMode::PhysicsWithBone].into_iter().enumerate() {
            add_body(&mut physics, bone as i32, mode, Mat4::from_translation(Vec3::Y*bone as f32), Mat4::IDENTITY);
        }
        add_joint(&mut physics, 207, 0, 1, true); // ancestor -> mode2
        add_joint(&mut physics, 208, 1, 2, true); // mode2 -> mode1 child: must remain linked
        add_joint(&mut physics, 209, 1, 3, true); // two mode2 siblings: must remain linked
        let before: Vec<_> = physics.joints.iter().map(|j|j.constraint.as_ref().unwrap().configuration().unwrap()).collect();
        assert!(physics.configure_bone_parents(&[-1, 0, 1, 0]));
        assert_eq!(physics.joints.iter().map(|j|j.mode2_linear_released).collect::<Vec<_>>(), vec![true, false, false]);
        assert_eq!(physics.joints[0].source_index, 207);
        for (index, joint) in physics.joints.iter().enumerate() {
            let after = joint.constraint.as_ref().unwrap().configuration().unwrap();
            assert_eq!(after.frame_a, before[index].frame_a); assert_eq!(after.frame_b, before[index].frame_b);
            assert_eq!(&after.lower[3..], &before[index].lower[3..]); assert_eq!(&after.upper[3..], &before[index].upper[3..]);
            assert_eq!(&after.spring_enabled[3..], &before[index].spring_enabled[3..]);
            assert_eq!(&after.stiffness[3..], &before[index].stiffness[3..]);
            if index == 0 {
                assert_eq!(&after.lower[..3], &[1.0; 3]); assert_eq!(&after.upper[..3], &[-1.0; 3]);
                assert_eq!(&after.spring_enabled[..3], &[false; 3]);
                assert_eq!(joint.original_linear_spring, Vec3::new(11.0, 22.0, 33.0));
            } else { assert_eq!(after, before[index]); }
        }
    }

    #[test]
    fn cross_level_ancestor_struts_are_preserved_across_dynamic_and_follow_body_bones() {
        let mut physics = MMDPhysics::new().unwrap();
        for (bone, mode) in [PhysicsMode::FollowBone, PhysicsMode::PhysicsWithBone,
            PhysicsMode::Physics, PhysicsMode::PhysicsWithBone, PhysicsMode::PhysicsWithBone,
            PhysicsMode::FollowBone, PhysicsMode::PhysicsWithBone].into_iter().enumerate() {
            add_body(&mut physics, bone as i32, mode, Mat4::from_translation(Vec3::Y*bone as f32), Mat4::IDENTITY);
        }
        add_joint(&mut physics, 210, 0, 4, true); // crosses dynamic body1 at bone1
        add_joint(&mut physics, 211, 0, 6, true); // crosses FollowBone body5 at bone5
        add_joint(&mut physics, 212, 1, 4, true); // actual nearest dynamic ancestor
        add_joint(&mut physics, 213, 5, 6, true); // actual nearest FollowBone ancestor
        let before: Vec<_> = physics.joints.iter().map(|j|j.constraint.as_ref().unwrap().configuration().unwrap()).collect();
        assert!(physics.configure_bone_parents(&[-1, 0, 1, 0, 1, 0, 5]));
        assert_eq!(physics.joints.iter().map(|j|j.mode2_linear_released).collect::<Vec<_>>(), vec![false, false, true, true]);
        for index in 0..2 {
            assert_eq!(physics.joints[index].constraint.as_ref().unwrap().configuration().unwrap(), before[index]);
        }
    }

    #[test]
    fn released_linear_joint_does_not_pull_a_valid_mode2_pose_back_to_its_old_pivot() {
        let mut physics = MMDPhysics::new().unwrap(); physics.world.set_gravity(0.0, 0.0, 0.0);
        add_body(&mut physics, 0, PhysicsMode::FollowBone, Mat4::IDENTITY, Mat4::IDENTITY);
        let offset = Mat4::from_translation(-Vec3::Y);
        add_body(&mut physics, 1, PhysicsMode::PhysicsWithBone, offset, offset);
        add_joint(&mut physics, 207, 0, 1, false);
        assert!(physics.configure_bone_parents(&[-1, 0]));
        let joint_rotation = glam::Quat::from_euler(glam::EulerRot::ZYX, -0.1, 0.2, 0.1);
        let desired_left_bone = Mat4::from_quat(joint_rotation * glam::Quat::from_rotation_x(0.1) * joint_rotation.conjugate());
        // Runtime bone input is RHS; the authored joint frame is Bullet/LHS.
        let current = super::super::inv_z(desired_left_bone);
        physics.initialize(&[Mat4::IDENTITY, current]);
        let before = physics.rigid_bodies[1].bullet_body.as_ref().unwrap().get_transform();
        let native_config = physics.joints[0].constraint.as_ref().unwrap().configuration().unwrap();
        let parent_pose = physics.rigid_bodies[0].bullet_body.as_ref().unwrap().get_transform();
        let relative_joint = (parent_pose*native_config.frame_a).inverse()*(before*native_config.frame_b);
        let initial_euler_y = relative_joint.x_axis.z.clamp(-1.0, 1.0).asin();
        assert!(initial_euler_y.abs() < 1e-5, "Invalid test pose violates joint Y=0: {initial_euler_y}");
        println!("initial native joint Y={initial_euler_y}; lower={:?}; upper={:?}; springs={:?}",
            native_config.lower, native_config.upper, native_config.spring_enabled);
        for step in 0..12 {
            physics.sync_bodies(&[Mat4::IDENTITY, current]);
            physics.world.step(1.0/60.0, 5, 1.0/60.0);
            let body = physics.rigid_bodies[1].bullet_body.as_ref().unwrap();
            println!("step={step} omega={:?} body={:?}", body.get_angular_velocity(), body.get_transform());
        }
        let body = physics.rigid_bodies[1].bullet_body.as_ref().unwrap();
        let after = body.get_transform();
        // The angle is inside the original angular bounds. Freed linear axes
        // must not create ERP torque to force the noncoincident pivot home.
        assert!((after*offset.inverse()).w_axis.truncate().length() < 1e-5);
        let (_, old_rotation, _) = before.to_scale_rotation_translation();
        let (_, new_rotation, _) = after.to_scale_rotation_translation();
        assert!(old_rotation.angle_between(new_rotation).abs() < 0.005);
        assert!(body.get_angular_velocity().length() < 0.01);
    }
}
