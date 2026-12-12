//! Bullet3 FFI 安全封装
//!
//! 将 C Wrapper (bw_api.h) 的原始指针封装为 Rust 安全类型，
//! 所有类型实现 Drop 自动释放资源。

use glam::Mat4;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ProbeContact {
    pub substep: i32,
    pub body_a: i32,
    pub body_b: i32,
    pub distance: f32,
    pub position_a: [f32; 3],
    pub position_b: [f32; 3],
    pub normal_b: [f32; 3],
    pub impulse: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Mode2State {
    pub anchor: [f32; 3],
    pub anchor_velocity: [f32; 3],
    pub radius: [f32; 3],
    pub momentum_before: [f32; 3],
    pub momentum_after: [f32; 3],
    pub relative_energy_before: f32,
    pub relative_energy_after: f32,
    pub position_correction: f32,
    pub velocity_residual: f32,
    pub velocity_limit_scale: f32,
    pub projection_count: i32,
}

const _: () = assert!(std::mem::size_of::<Mode2State>() == 84);

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Mode2SolverState {
    pub point_a: [f32; 3],
    pub point_b: [f32; 3],
    pub target_start: [f32; 3],
    pub target_end: [f32; 3],
    pub target_velocity: [f32; 3],
    pub velocity_error: [f32; 3],
    pub impulse_vector: [f32; 3],
    pub solver_impulse: f32,
    pub fixed_dt: f32,
    pub velocity_limit_scale: f32,
    pub solver_steps: i32,
    pub parent_kind: i32,
}
const _: () = assert!(std::mem::size_of::<Mode2SolverState>() == 104);

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ProbeFrame {
    pub requested_delta: f32,
    pub fixed_dt: f32,
    pub last_substep_dt: f32,
    pub max_substeps: i32,
    pub requested_steps: i32,
    pub actual_steps: i32,
    pub contact_count: i32,
    pub dropped_contacts: i32,
    pub contacts: [ProbeContact; 64],
}

const _: () = assert!(std::mem::size_of::<ProbeContact>() == 56);
const _: () = assert!(std::mem::size_of::<ProbeFrame>() == 3616);

impl Default for ProbeFrame {
    fn default() -> Self {
        Self { requested_delta: 0.0, fixed_dt: 0.0, last_substep_dt: 0.0,
            max_substeps: 0, requested_steps: 0, actual_steps: 0, contact_count: 0,
            dropped_contacts: 0, contacts: [ProbeContact::default(); 64] }
    }
}

// ===== C FFI 声明 =====
#[allow(non_camel_case_types, dead_code)]
mod ffi {
    use super::{ProbeFrame, Mode2State, Mode2SolverState};
    use std::os::raw::{c_float, c_int};

    #[repr(C)]
    pub struct BW_World {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct BW_Shape {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct BW_RigidBody {
        _private: [u8; 0],
    }
    #[repr(C)]
    pub struct BW_Constraint {
        _private: [u8; 0],
    }

    /// C++ 分配计数器
    #[repr(C)]
    #[derive(Debug, Clone, Copy, Default)]
    pub struct BW_AllocStats {
        pub worlds: c_int,
        pub shapes: c_int,
        pub rigid_bodies: c_int,
        pub constraints: c_int,
        pub motion_states: c_int,
    }

    #[repr(C)]
    pub struct BW_RigidBodyInfo {
        pub mass: c_float,
        pub linear_damping: c_float,
        pub angular_damping: c_float,
        pub friction: c_float,
        pub restitution: c_float,
        pub additional_damping: bool,
        pub is_kinematic: bool,
        pub disable_deactivation: bool,
        pub no_contact_response: bool,
        pub shape: *mut BW_Shape,
        pub initial_transform: [c_float; 16],
    }

    extern "C" {
        // 分配统计
        pub fn bw_get_alloc_stats() -> BW_AllocStats;

        // 物理世界
        pub fn bw_world_create(gx: c_float, gy: c_float, gz: c_float) -> *mut BW_World;
        pub fn bw_world_destroy(world: *mut BW_World);
        pub fn bw_world_step(
            world: *mut BW_World,
            dt: c_float,
            max_substeps: c_int,
            fixed_dt: c_float,
        );
        pub fn bw_world_set_gravity(world: *mut BW_World, x: c_float, y: c_float, z: c_float);
        pub fn bw_world_set_kinematic_target(world: *mut BW_World, rb: *mut BW_RigidBody, matrix: *const c_float);
        pub fn bw_world_set_animation_reference(world: *mut BW_World, rb: *mut BW_RigidBody, matrix: *const c_float);
        pub fn bw_world_get_display_transform(world: *mut BW_World, rb: *mut BW_RigidBody, matrix: *mut c_float);
        pub fn bw_world_get_display_reference(world: *mut BW_World, rb: *mut BW_RigidBody, matrix: *mut c_float) -> bool;
        pub fn bw_world_reset_timeline(world: *mut BW_World);
        pub fn bw_world_configure_mode2(world: *mut BW_World, rb: *mut BW_RigidBody,
            ancestor: *mut BW_RigidBody, body_offset_inverse: *const c_float,
            ancestor_offset_inverse: *const c_float) -> bool;
        pub fn bw_world_set_mode2_animation_pose(world: *mut BW_World, rb: *mut BW_RigidBody, relative_pose: *const c_float);
        pub fn bw_world_get_mode2_display_animation_pose(world: *mut BW_World, rb: *mut BW_RigidBody, relative_pose: *mut c_float) -> bool;
        pub fn bw_world_get_mode2_state(world: *mut BW_World, rb: *mut BW_RigidBody, state: *mut Mode2State) -> bool;
        pub fn bw_world_set_mode2_velocity_limits(world: *mut BW_World, relative_linear: c_float, angular: c_float);
        pub fn bw_world_clear_mode2_helpers(world: *mut BW_World);
        pub fn bw_world_get_mode2_solver_state(world: *mut BW_World, body: *mut BW_RigidBody, state: *mut Mode2SolverState) -> bool;
        pub fn bw_world_add_rigid_body(
            world: *mut BW_World,
            rb: *mut BW_RigidBody,
            group: c_int,
            mask: c_int,
        );
        pub fn bw_world_remove_rigid_body(world: *mut BW_World, rb: *mut BW_RigidBody);
        pub fn bw_world_add_constraint(
            world: *mut BW_World,
            c: *mut BW_Constraint,
            disable_collision: bool,
        );
        pub fn bw_world_remove_constraint(world: *mut BW_World, c: *mut BW_Constraint);
        pub fn bw_world_set_kinematic_filter(world: *mut BW_World, enabled: bool);
        pub fn bw_world_probe_configure(world: *mut BW_World, enabled: bool, contacts: bool,
            watched: *const c_int, count: c_int) -> bool;
        pub fn bw_world_probe_begin(world: *mut BW_World, delta: c_float, fixed_dt: c_float, max_substeps: c_int);
        pub fn bw_world_probe_get_frame(world: *mut BW_World, frame: *mut ProbeFrame) -> bool;
        pub fn bw_world_probe_ignore_follow(world: *mut BW_World, indices: *const c_int, count: c_int);
        pub fn bw_world_get_split_impulse(world: *mut BW_World) -> bool;
        pub fn bw_world_set_split_impulse(world: *mut BW_World, enabled: bool);
        pub fn bw_world_reserve_rebound_guards(world: *mut BW_World, extra: c_int) -> bool;
        pub fn bw_world_replace_fixed_constraint(world: *mut BW_World, original: *mut BW_Constraint, prepared: *mut BW_Constraint) -> bool;
        pub fn bw_6dof_spring_clone_rebound(source: *mut BW_Constraint, a: *mut BW_RigidBody, b: *mut BW_RigidBody, frame_a: *const c_float, frame_b: *const c_float) -> *mut BW_Constraint;
        pub fn bw_6dof_spring_get_parameters(c: *mut BW_Constraint, values: *mut c_float, flags: *mut c_int, frame_offset: *mut bool, linear_ref_a: *mut bool) -> bool;
        pub fn bw_rigid_body_get_filter(body: *mut BW_RigidBody, group: *mut c_int, mask: *mut c_int) -> bool;
        pub fn bw_rigid_body_collision_ignored(a: *mut BW_RigidBody, b: *mut BW_RigidBody) -> bool;
        pub fn bw_rigid_body_set_probe_identity(rb: *mut BW_RigidBody, index: c_int, follows_bone: bool);

        // 碰撞形状
        pub fn bw_shape_sphere(radius: c_float) -> *mut BW_Shape;
        pub fn bw_shape_box(hx: c_float, hy: c_float, hz: c_float) -> *mut BW_Shape;
        pub fn bw_shape_capsule(radius: c_float, height: c_float) -> *mut BW_Shape;
        pub fn bw_shape_destroy(shape: *mut BW_Shape);

        // 刚体
        pub fn bw_rigid_body_create(info: *const BW_RigidBodyInfo) -> *mut BW_RigidBody;
        pub fn bw_rigid_body_destroy(rb: *mut BW_RigidBody);
        pub fn bw_rigid_body_get_transform(rb: *mut BW_RigidBody, matrix4x4: *mut c_float);
        pub fn bw_rigid_body_set_transform(rb: *mut BW_RigidBody, matrix4x4: *const c_float);
        pub fn bw_rigid_body_reset_transform(rb: *mut BW_RigidBody, matrix4x4: *const c_float);
        pub fn bw_rigid_body_get_position(
            rb: *mut BW_RigidBody,
            x: *mut c_float,
            y: *mut c_float,
            z: *mut c_float,
        );
        pub fn bw_rigid_body_get_rotation(
            rb: *mut BW_RigidBody,
            x: *mut c_float,
            y: *mut c_float,
            z: *mut c_float,
            w: *mut c_float,
        );
        pub fn bw_rigid_body_set_linear_velocity(
            rb: *mut BW_RigidBody,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_rigid_body_set_angular_velocity(
            rb: *mut BW_RigidBody,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_rigid_body_get_linear_velocity(
            rb: *mut BW_RigidBody,
            x: *mut c_float,
            y: *mut c_float,
            z: *mut c_float,
        );
        pub fn bw_rigid_body_get_angular_velocity(
            rb: *mut BW_RigidBody,
            x: *mut c_float,
            y: *mut c_float,
            z: *mut c_float,
        );
        pub fn bw_rigid_body_set_damping(rb: *mut BW_RigidBody, linear: c_float, angular: c_float);
        pub fn bw_rigid_body_set_friction(rb: *mut BW_RigidBody, friction: c_float);
        pub fn bw_rigid_body_set_restitution(rb: *mut BW_RigidBody, restitution: c_float);
        pub fn bw_rigid_body_set_activation_state(rb: *mut BW_RigidBody, state: c_int);
        pub fn bw_rigid_body_force_activation_state(rb: *mut BW_RigidBody, state: c_int);
        pub fn bw_rigid_body_set_kinematic(rb: *mut BW_RigidBody, kinematic: bool);
        pub fn bw_rigid_body_get_mass(rb: *mut BW_RigidBody) -> c_float;
        pub fn bw_rigid_body_clear_forces(rb: *mut BW_RigidBody);
        pub fn bw_rigid_body_apply_central_force(
            rb: *mut BW_RigidBody,
            x: c_float,
            y: c_float,
            z: c_float,
        );

        // 6DOF 弹簧约束
        pub fn bw_6dof_spring_create(
            a: *mut BW_RigidBody,
            b: *mut BW_RigidBody,
            frame_a: *const c_float,
            frame_b: *const c_float,
            use_linear_ref_a: bool,
        ) -> *mut BW_Constraint;
        pub fn bw_constraint_destroy(c: *mut BW_Constraint);
        pub fn bw_6dof_spring_set_linear_lower_limit(
            c: *mut BW_Constraint,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_6dof_spring_set_linear_upper_limit(
            c: *mut BW_Constraint,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_6dof_spring_set_angular_lower_limit(
            c: *mut BW_Constraint,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_6dof_spring_set_angular_upper_limit(
            c: *mut BW_Constraint,
            x: c_float,
            y: c_float,
            z: c_float,
        );
        pub fn bw_6dof_spring_enable_spring(c: *mut BW_Constraint, index: c_int, on: bool);
        pub fn bw_6dof_spring_set_stiffness(
            c: *mut BW_Constraint,
            index: c_int,
            stiffness: c_float,
        );
        pub fn bw_6dof_spring_set_damping(c: *mut BW_Constraint, index: c_int, damping: c_float);
        pub fn bw_6dof_spring_set_equilibrium_point(c: *mut BW_Constraint);
        pub fn bw_6dof_spring_set_param(
            c: *mut BW_Constraint,
            param: c_int,
            value: c_float,
            axis: c_int,
        );
        pub fn bw_6dof_spring_use_frame_offset(c: *mut BW_Constraint, on: bool);
        pub fn bw_6dof_spring_get_configuration(c: *mut BW_Constraint, lower6: *mut c_float, upper6: *mut c_float,
            enabled6: *mut bool, stiffness6: *mut c_float, frame_a16: *mut c_float, frame_b16: *mut c_float) -> bool;
    }
}

// Bullet3 约束参数常量
pub const BT_CONSTRAINT_STOP_ERP: i32 = 2;
#[allow(dead_code)]
pub const BT_CONSTRAINT_STOP_CFM: i32 = 3;

// 激活状态常量
#[allow(dead_code)]
pub const DISABLE_DEACTIVATION: i32 = 4;

// ===== 安全封装类型 =====

/// Bullet3 物理世界
pub struct BulletWorld {
    ptr: *mut ffi::BW_World,
}

// 单线程使用，但需要跨线程传递所有权
unsafe impl Send for BulletWorld {}

impl BulletWorld {
    /// 创建物理世界（C++ OOM 时返回 None）
    pub fn new(gravity_x: f32, gravity_y: f32, gravity_z: f32) -> Option<Self> {
        let ptr = unsafe { ffi::bw_world_create(gravity_x, gravity_y, gravity_z) };
        if ptr.is_null() {
            log::error!("[Bullet3] bw_world_create 失败：C++ 内存分配失败");
            return None;
        }
        Some(Self { ptr })
    }

    pub fn step(&self, dt: f32, max_substeps: i32, fixed_dt: f32) {
        unsafe { ffi::bw_world_step(self.ptr, dt, max_substeps, fixed_dt) }
    }

    pub fn set_gravity(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_world_set_gravity(self.ptr, x, y, z) }
    }

    pub fn set_kinematic_target(&self, rb: &BulletRigidBody, target: Mat4) {
        unsafe { ffi::bw_world_set_kinematic_target(self.ptr, rb.ptr, target.to_cols_array().as_ptr()) }
    }

    pub fn set_animation_reference(&self, rb: &BulletRigidBody, reference: Mat4) {
        unsafe { ffi::bw_world_set_animation_reference(self.ptr, rb.ptr, reference.to_cols_array().as_ptr()) }
    }

    /// Presentation-only pose. This must never be passed back to a simulation setter.
    pub fn display_transform(&self, rb: &BulletRigidBody) -> Mat4 {
        let mut matrix = [0.0; 16];
        unsafe { ffi::bw_world_get_display_transform(self.ptr, rb.ptr, matrix.as_mut_ptr()) }
        Mat4::from_cols_array(&matrix)
    }

    pub fn display_reference(&self, rb: &BulletRigidBody) -> Option<Mat4> {
        let mut matrix = [0.0; 16];
        if unsafe { ffi::bw_world_get_display_reference(self.ptr, rb.ptr, matrix.as_mut_ptr()) } {
            Some(Mat4::from_cols_array(&matrix))
        } else { None }
    }

    pub fn reset_timeline(&self) {
        unsafe { ffi::bw_world_reset_timeline(self.ptr) }
    }

    pub fn configure_mode2(&self, body: &BulletRigidBody, ancestor: Option<&BulletRigidBody>,
        body_offset_inverse: Mat4, ancestor_offset_inverse: Mat4) -> bool {
        unsafe { ffi::bw_world_configure_mode2(self.ptr, body.ptr,
            ancestor.map(|body| body.ptr).unwrap_or(std::ptr::null_mut()),
            body_offset_inverse.to_cols_array().as_ptr(), ancestor_offset_inverse.to_cols_array().as_ptr()) }
    }

    pub fn set_mode2_animation_pose(&self, body: &BulletRigidBody, relative_pose: Mat4) {
        unsafe { ffi::bw_world_set_mode2_animation_pose(self.ptr, body.ptr, relative_pose.to_cols_array().as_ptr()) }
    }

    pub fn mode2_display_animation_pose(&self, body: &BulletRigidBody) -> Option<Mat4> {
        let mut pose = [0.0; 16];
        if unsafe { ffi::bw_world_get_mode2_display_animation_pose(self.ptr, body.ptr, pose.as_mut_ptr()) } {
            Some(Mat4::from_cols_array(&pose))
        } else { None }
    }

    pub fn mode2_state(&self, body: &BulletRigidBody) -> Option<Mode2State> {
        let mut state = Mode2State::default();
        if unsafe { ffi::bw_world_get_mode2_state(self.ptr, body.ptr, &mut state) } { Some(state) } else { None }
    }

    pub fn set_mode2_velocity_limits(&self, relative_linear: f32, angular: f32) {
        unsafe { ffi::bw_world_set_mode2_velocity_limits(self.ptr, relative_linear, angular) }
    }

    pub fn clear_mode2_helpers(&self) { unsafe { ffi::bw_world_clear_mode2_helpers(self.ptr) } }

    pub fn mode2_solver_state(&self, body: &BulletRigidBody) -> Option<Mode2SolverState> {
        let mut state=Mode2SolverState::default();
        if unsafe { ffi::bw_world_get_mode2_solver_state(self.ptr, body.ptr, &mut state) } { Some(state) } else { None }
    }

    /// 添加刚体到世界（不获取所有权，刚体生命周期由调用方管理）
    pub fn add_rigid_body(&self, rb: &BulletRigidBody, group: i32, mask: i32) {
        unsafe { ffi::bw_world_add_rigid_body(self.ptr, rb.ptr, group, mask) }
    }

    pub fn remove_rigid_body(&self, rb: &BulletRigidBody) {
        unsafe { ffi::bw_world_remove_rigid_body(self.ptr, rb.ptr) }
    }

    pub fn add_constraint(&self, constraint: &BulletConstraint, disable_collision: bool) {
        unsafe { ffi::bw_world_add_constraint(self.ptr, constraint.ptr, disable_collision) }
    }

    pub fn remove_constraint(&self, constraint: &BulletConstraint) {
        unsafe { ffi::bw_world_remove_constraint(self.ptr, constraint.ptr) }
    }

    pub fn set_kinematic_filter(&self, enabled: bool) {
        unsafe { ffi::bw_world_set_kinematic_filter(self.ptr, enabled) }
    }

    pub fn configure_probe(&self, enabled: bool, contacts: bool, watched: &[i32]) -> bool {
        unsafe { ffi::bw_world_probe_configure(self.ptr, enabled, contacts, watched.as_ptr(), watched.len() as i32) }
    }

    pub fn begin_probe(&self, delta: f32, fixed_dt: f32, max_substeps: i32) {
        unsafe { ffi::bw_world_probe_begin(self.ptr, delta, fixed_dt, max_substeps) }
    }

    pub fn probe_frame(&self) -> Option<ProbeFrame> {
        let mut frame = ProbeFrame::default();
        if unsafe { ffi::bw_world_probe_get_frame(self.ptr, &mut frame) } { Some(frame) } else { None }
    }

    pub fn probe_ignore_follow(&self, indices: &[i32]) {
        unsafe { ffi::bw_world_probe_ignore_follow(self.ptr, indices.as_ptr(), indices.len() as i32) }
    }

    pub fn split_impulse(&self) -> bool {
        unsafe { ffi::bw_world_get_split_impulse(self.ptr) }
    }

    pub fn set_split_impulse(&self, enabled: bool) {
        unsafe { ffi::bw_world_set_split_impulse(self.ptr, enabled) }
    }

    pub fn reserve_rebound_guards(&self, extra: usize) -> bool {
        unsafe { ffi::bw_world_reserve_rebound_guards(self.ptr, extra as i32) }
    }

    /// Prepared is already owned by Rust but unregistered; original ownership
    /// remains with Rust until this swap succeeds. The world owns neither.
    pub fn replace_fixed_constraint(&self, original: &BulletConstraint, prepared: &BulletConstraint) -> bool {
        unsafe { ffi::bw_world_replace_fixed_constraint(self.ptr, original.ptr, prepared.ptr) }
    }
}

impl Drop for BulletWorld {
    fn drop(&mut self) {
        unsafe { ffi::bw_world_destroy(self.ptr) }
    }
}

/// Bullet3 碰撞形状
pub struct BulletShape {
    ptr: *mut ffi::BW_Shape,
}

unsafe impl Send for BulletShape {}

impl BulletShape {
    pub fn sphere(radius: f32) -> Option<Self> {
        let ptr = unsafe { ffi::bw_shape_sphere(radius) };
        if ptr.is_null() {
            return None;
        }
        Some(Self { ptr })
    }

    pub fn r#box(hx: f32, hy: f32, hz: f32) -> Option<Self> {
        let ptr = unsafe { ffi::bw_shape_box(hx, hy, hz) };
        if ptr.is_null() {
            return None;
        }
        Some(Self { ptr })
    }

    pub fn capsule(radius: f32, height: f32) -> Option<Self> {
        let ptr = unsafe { ffi::bw_shape_capsule(radius, height) };
        if ptr.is_null() {
            return None;
        }
        Some(Self { ptr })
    }

    /// 获取原始指针（用于构建刚体）
    pub fn as_ptr(&self) -> *mut ffi::BW_Shape {
        self.ptr
    }
}

impl Drop for BulletShape {
    fn drop(&mut self) {
        unsafe { ffi::bw_shape_destroy(self.ptr) }
    }
}

/// 刚体构建参数
pub struct RigidBodyInfo {
    pub mass: f32,
    pub linear_damping: f32,
    pub angular_damping: f32,
    pub friction: f32,
    pub restitution: f32,
    pub additional_damping: bool,
    pub is_kinematic: bool,
    pub disable_deactivation: bool,
    pub no_contact_response: bool,
    pub initial_transform: Mat4,
}

/// Bullet3 刚体
pub struct BulletRigidBody {
    ptr: *mut ffi::BW_RigidBody,
}

unsafe impl Send for BulletRigidBody {}

impl BulletRigidBody {
    pub fn collision_filter(&self) -> Option<(u16, u16)> {
        let mut group=0; let mut mask=0;
        if unsafe { ffi::bw_rigid_body_get_filter(self.ptr,&mut group,&mut mask) } {
            Some((group as u16,mask as u16))
        } else { None }
    }

    pub fn collision_ignored_with(&self, other: &Self) -> bool {
        unsafe { ffi::bw_rigid_body_collision_ignored(self.ptr,other.ptr) }
    }
    pub fn set_probe_identity(&self, index: i32, follows_bone: bool) {
        unsafe { ffi::bw_rigid_body_set_probe_identity(self.ptr, index, follows_bone) }
    }
    /// 创建刚体（shape 不被获取所有权，调用方需保证 shape 生命周期覆盖刚体）
    pub fn new(info: &RigidBodyInfo, shape: &BulletShape) -> Option<Self> {
        let transform = mat4_to_col_major(info.initial_transform);
        let ffi_info = ffi::BW_RigidBodyInfo {
            mass: info.mass,
            linear_damping: info.linear_damping,
            angular_damping: info.angular_damping,
            friction: info.friction,
            restitution: info.restitution,
            additional_damping: info.additional_damping,
            is_kinematic: info.is_kinematic,
            disable_deactivation: info.disable_deactivation,
            no_contact_response: info.no_contact_response,
            shape: shape.as_ptr(),
            initial_transform: transform,
        };
        let ptr = unsafe { ffi::bw_rigid_body_create(&ffi_info) };
        if ptr.is_null() {
            log::error!("[Bullet3] bw_rigid_body_create 失败：C++ 内存分配失败");
            return None;
        }
        Some(Self { ptr })
    }

    /// 获取世界变换（4x4 列主序矩阵）
    pub fn get_transform(&self) -> Mat4 {
        let mut m = [0.0f32; 16];
        unsafe { ffi::bw_rigid_body_get_transform(self.ptr, m.as_mut_ptr()) }
        col_major_to_mat4(m)
    }

    /// 设置世界变换
    pub fn set_transform(&self, transform: Mat4) {
        let m = mat4_to_col_major(transform);
        unsafe { ffi::bw_rigid_body_set_transform(self.ptr, m.as_ptr()) }
    }

    pub fn reset_transform(&self, transform: Mat4) {
        unsafe { ffi::bw_rigid_body_reset_transform(self.ptr, transform.to_cols_array().as_ptr()) }
    }

    /// 获取位置
    pub fn get_position(&self) -> glam::Vec3 {
        let (mut x, mut y, mut z) = (0.0f32, 0.0f32, 0.0f32);
        unsafe { ffi::bw_rigid_body_get_position(self.ptr, &mut x, &mut y, &mut z) }
        glam::Vec3::new(x, y, z)
    }

    /// 获取旋转四元数
    pub fn get_rotation(&self) -> glam::Quat {
        let (mut x, mut y, mut z, mut w) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        unsafe { ffi::bw_rigid_body_get_rotation(self.ptr, &mut x, &mut y, &mut z, &mut w) }
        glam::Quat::from_xyzw(x, y, z, w)
    }

    pub fn set_linear_velocity(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_rigid_body_set_linear_velocity(self.ptr, x, y, z) }
    }

    pub fn set_angular_velocity(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_rigid_body_set_angular_velocity(self.ptr, x, y, z) }
    }

    pub fn get_linear_velocity(&self) -> glam::Vec3 {
        let (mut x, mut y, mut z) = (0.0f32, 0.0f32, 0.0f32);
        unsafe { ffi::bw_rigid_body_get_linear_velocity(self.ptr, &mut x, &mut y, &mut z) }
        glam::Vec3::new(x, y, z)
    }

    pub fn get_angular_velocity(&self) -> glam::Vec3 {
        let (mut x, mut y, mut z) = (0.0f32, 0.0f32, 0.0f32);
        unsafe { ffi::bw_rigid_body_get_angular_velocity(self.ptr, &mut x, &mut y, &mut z) }
        glam::Vec3::new(x, y, z)
    }

    pub fn set_damping(&self, linear: f32, angular: f32) {
        unsafe { ffi::bw_rigid_body_set_damping(self.ptr, linear, angular) }
    }

    pub fn set_kinematic(&self, kinematic: bool) {
        unsafe { ffi::bw_rigid_body_set_kinematic(self.ptr, kinematic) }
    }

    pub fn get_mass(&self) -> f32 {
        unsafe { ffi::bw_rigid_body_get_mass(self.ptr) }
    }

    pub fn clear_forces(&self) {
        unsafe { ffi::bw_rigid_body_clear_forces(self.ptr) }
    }

    pub fn apply_central_force(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_rigid_body_apply_central_force(self.ptr, x, y, z) }
    }

    pub fn force_activation_state(&self, state: i32) {
        unsafe { ffi::bw_rigid_body_force_activation_state(self.ptr, state) }
    }

    /// 获取原始指针（用于创建约束）
    pub fn as_ptr(&self) -> *mut ffi::BW_RigidBody {
        self.ptr
    }
}

impl Drop for BulletRigidBody {
    fn drop(&mut self) {
        unsafe { ffi::bw_rigid_body_destroy(self.ptr) }
    }
}

/// Bullet3 6DOF 弹簧约束
pub struct BulletConstraint {
    ptr: *mut ffi::BW_Constraint,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ConstraintConfiguration {
    pub lower: [f32; 6],
    pub upper: [f32; 6],
    pub spring_enabled: [bool; 6],
    pub stiffness: [f32; 6],
    pub frame_a: Mat4,
    pub frame_b: Mat4,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintParameters {
    /// damping6, equilibrium6, stopERP6, stopCFM6, normalCFM6.
    pub values: [f32; 30],
    pub flags: i32,
    pub frame_offset: bool,
    pub linear_reference_a: bool,
}

unsafe impl Send for BulletConstraint {}

impl BulletConstraint {
    pub fn parameters(&self) -> Option<ConstraintParameters> {
        let mut values=[0.;30];let mut flags=0;let mut frame_offset=false;let mut linear_reference_a=false;
        if !unsafe { ffi::bw_6dof_spring_get_parameters(self.ptr,values.as_mut_ptr(),&mut flags,&mut frame_offset,&mut linear_reference_a) } { return None; }
        Some(ConstraintParameters { values,flags,frame_offset,linear_reference_a })
    }

    pub fn clone_rebound(&self, a: &BulletRigidBody, b: &BulletRigidBody, frame_a: Mat4, frame_b: Mat4) -> Option<Self> {
        let fa=frame_a.to_cols_array();let fb=frame_b.to_cols_array();
        let ptr=unsafe { ffi::bw_6dof_spring_clone_rebound(self.ptr,a.ptr,b.ptr,fa.as_ptr(),fb.as_ptr()) };
        if ptr.is_null() { None } else { Some(Self { ptr }) }
    }
    pub fn configuration(&self) -> Option<ConstraintConfiguration> {
        let mut lower = [0.0; 6]; let mut upper = [0.0; 6];
        let mut enabled = [false; 6]; let mut stiffness = [0.0; 6];
        let mut frame_a = [0.0; 16]; let mut frame_b = [0.0; 16];
        if !unsafe { ffi::bw_6dof_spring_get_configuration(self.ptr, lower.as_mut_ptr(), upper.as_mut_ptr(),
            enabled.as_mut_ptr(), stiffness.as_mut_ptr(), frame_a.as_mut_ptr(), frame_b.as_mut_ptr()) } { return None; }
        Some(ConstraintConfiguration { lower, upper, spring_enabled: enabled, stiffness,
            frame_a: Mat4::from_cols_array(&frame_a), frame_b: Mat4::from_cols_array(&frame_b) })
    }
    /// 创建 6DOF 弹簧约束（C++ OOM 时返回 None）
    pub fn new_6dof_spring(
        rb_a: &BulletRigidBody,
        rb_b: &BulletRigidBody,
        frame_a: Mat4,
        frame_b: Mat4,
        use_linear_ref_a: bool,
    ) -> Option<Self> {
        let fa = mat4_to_col_major(frame_a);
        let fb = mat4_to_col_major(frame_b);
        let ptr = unsafe {
            ffi::bw_6dof_spring_create(
                rb_a.as_ptr(),
                rb_b.as_ptr(),
                fa.as_ptr(),
                fb.as_ptr(),
                use_linear_ref_a,
            )
        };
        if ptr.is_null() {
            log::error!("[Bullet3] bw_6dof_spring_create 失败：C++ 内存分配失败");
            return None;
        }
        Some(Self { ptr })
    }

    pub fn set_linear_lower_limit(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_6dof_spring_set_linear_lower_limit(self.ptr, x, y, z) }
    }

    pub fn set_linear_upper_limit(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_6dof_spring_set_linear_upper_limit(self.ptr, x, y, z) }
    }

    pub fn set_angular_lower_limit(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_6dof_spring_set_angular_lower_limit(self.ptr, x, y, z) }
    }

    pub fn set_angular_upper_limit(&self, x: f32, y: f32, z: f32) {
        unsafe { ffi::bw_6dof_spring_set_angular_upper_limit(self.ptr, x, y, z) }
    }

    pub fn enable_spring(&self, index: i32, on: bool) {
        unsafe { ffi::bw_6dof_spring_enable_spring(self.ptr, index, on) }
    }

    pub fn set_stiffness(&self, index: i32, stiffness: f32) {
        unsafe { ffi::bw_6dof_spring_set_stiffness(self.ptr, index, stiffness) }
    }

    pub fn set_damping(&self, index: i32, damping: f32) {
        unsafe { ffi::bw_6dof_spring_set_damping(self.ptr, index, damping) }
    }

    pub fn set_equilibrium_point(&self) {
        unsafe { ffi::bw_6dof_spring_set_equilibrium_point(self.ptr) }
    }

    pub fn set_param(&self, param: i32, value: f32, axis: i32) {
        unsafe { ffi::bw_6dof_spring_set_param(self.ptr, param, value, axis) }
    }

    pub fn use_frame_offset(&self, on: bool) {
        unsafe { ffi::bw_6dof_spring_use_frame_offset(self.ptr, on) }
    }
}

impl Drop for BulletConstraint {
    fn drop(&mut self) {
        unsafe { ffi::bw_constraint_destroy(self.ptr) }
    }
}

// ===== 分配统计 =====

/// C++ 侧存活对象计数
#[derive(Debug, Clone, Copy, Default)]
pub struct BulletAllocStats {
    pub worlds: i32,
    pub shapes: i32,
    pub rigid_bodies: i32,
    pub constraints: i32,
    pub motion_states: i32,
}

impl BulletAllocStats {
    /// 检查是否所有计数为零（无泄漏）
    pub fn is_clean(&self) -> bool {
        self.worlds == 0
            && self.shapes == 0
            && self.rigid_bodies == 0
            && self.constraints == 0
            && self.motion_states == 0
    }
}

/// 获取 C++ 侧当前存活的 Bullet3 对象计数
pub fn get_alloc_stats() -> BulletAllocStats {
    let s = unsafe { ffi::bw_get_alloc_stats() };
    BulletAllocStats {
        worlds: s.worlds,
        shapes: s.shapes,
        rigid_bodies: s.rigid_bodies,
        constraints: s.constraints,
        motion_states: s.motion_states,
    }
}

// ===== 工具函数 =====

/// glam Mat4 → 列主序 float[16]
fn mat4_to_col_major(m: Mat4) -> [f32; 16] {
    m.to_cols_array()
}

/// 列主序 float[16] → glam Mat4
fn col_major_to_mat4(m: [f32; 16]) -> Mat4 {
    Mat4::from_cols_array(&m)
}

#[cfg(test)]
mod timeline_tests {
    use super::*;
    use glam::Vec3;

    struct Fixture {
        world: BulletWorld,
        body: BulletRigidBody,
        _shape: BulletShape,
    }

    impl Fixture {
        fn new(kinematic: bool) -> Self {
            let world = BulletWorld::new(0.0, 0.0, 0.0).unwrap();
            let shape = BulletShape::sphere(0.1).unwrap();
            let body = BulletRigidBody::new(&RigidBodyInfo {
                mass: 1.0, linear_damping: 0.0, angular_damping: 0.0,
                friction: 0.0, restitution: 0.0, additional_damping: false,
                is_kinematic: kinematic, disable_deactivation: true,
                no_contact_response: false, initial_transform: Mat4::IDENTITY,
            }, &shape).unwrap();
            body.set_probe_identity(0, kinematic);
            world.add_rigid_body(&body, 1, 0xffff);
            assert!(world.configure_probe(true, false, &[0]));
            Self { world, body, _shape: shape }
        }

        fn step(&self, dt: f32, maximum: i32) -> ProbeFrame {
            let h = 1.0 / 60.0;
            self.world.begin_probe(dt, h, maximum);
            self.world.step(dt, maximum, h);
            self.world.probe_frame().unwrap()
        }

        fn target_x(&self, x: f32) {
            self.world.set_kinematic_target(&self.body, Mat4::from_translation(Vec3::new(x, 0.0, 0.0)));
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) { self.world.remove_rigid_body(&self.body); }
    }

    fn close(actual: f32, expected: f32) {
        assert!((actual - expected).abs() < 0.0002,
            "actual={actual}, expected={expected}");
    }

    #[test]
    fn residual_targets_use_real_sample_times_for_kinematic_velocity() {
        let fixture = Fixture::new(true);
        let h = 1.0 / 60.0;
        fixture.target_x(1.0);
        assert_eq!(fixture.step(h * 0.25, 5).actual_steps, 0);
        close(fixture.body.get_transform().w_axis.x, 0.0);
        fixture.target_x(2.0);
        let frame = fixture.step(h * 1.75, 5);
        assert_eq!(frame.actual_steps, 2);
        close(fixture.body.get_transform().w_axis.x, 2.0);
        // The input goes from (h/4,1) to (2h,2). The final fixed
        // step moves from 10/7 to 2, rather than assuming target/stepCount.
        close(fixture.body.get_linear_velocity().x, (4.0 / 7.0) / h);
    }

    #[test]
    fn no_step_display_interpolates_without_modifying_solved_state() {
        let fixture = Fixture::new(false);
        let h = 1.0 / 60.0;
        fixture.body.set_linear_velocity(1.0, 0.0, 0.0);
        assert_eq!(fixture.step(h, 5).actual_steps, 1);
        close(fixture.body.get_transform().w_axis.x, h);
        close(fixture.world.display_transform(&fixture.body).w_axis.x, 0.0);
        assert_eq!(fixture.step(h * 0.5, 5).actual_steps, 0);
        for _ in 0..4 {
            close(fixture.world.display_transform(&fixture.body).w_axis.x, h * 0.5);
            close(fixture.body.get_transform().w_axis.x, h);
            close(fixture.body.get_linear_velocity().x, 1.0);
        }
    }

    #[test]
    fn clamped_catchup_and_pose_reset_do_not_create_kinematic_velocity_spikes() {
        let fixture = Fixture::new(true);
        let h = 1.0 / 60.0;
        fixture.target_x(8.0);
        let frame = fixture.step(h * 8.0, 3);
        assert_eq!(frame.requested_steps, 8);
        assert_eq!(frame.actual_steps, 3);
        close(fixture.body.get_transform().w_axis.x, 8.0);
        close(fixture.body.get_linear_velocity().x, 1.0 / h);

        fixture.body.reset_transform(Mat4::from_translation(Vec3::new(100.0, 0.0, 0.0)));
        fixture.world.reset_timeline();
        fixture.target_x(100.0);
        assert_eq!(fixture.step(h, 5).actual_steps, 1);
        close(fixture.body.get_transform().w_axis.x, 100.0);
        close(fixture.body.get_linear_velocity().length(), 0.0);
        close(fixture.body.get_angular_velocity().length(), 0.0);
        close(fixture.world.display_transform(&fixture.body).w_axis.x, 100.0);
    }
}

#[cfg(test)]
mod mode2_anchor_tests {
    use super::*;
    use glam::{Quat, Vec3};

    struct Rig { world: BulletWorld, bodies: Vec<BulletRigidBody>, shapes: Vec<BulletShape> }
    impl Rig {
        fn new() -> Self {
            let world = BulletWorld::new(0., 0., 0.).unwrap();
            assert!(world.configure_probe(true, false, &[]));
            Self { world, bodies: Vec::new(), shapes: Vec::new() }
        }
        fn add(&mut self, pose: Mat4) -> usize {
            let shape = BulletShape::r#box(0.3, 0.2, 0.1).unwrap();
            let body = BulletRigidBody::new(&RigidBodyInfo {
                mass: 1., linear_damping: 0., angular_damping: 0., friction: 0., restitution: 0.,
                additional_damping: false, is_kinematic: false, disable_deactivation: true,
                no_contact_response: true, initial_transform: pose,
            }, &shape).unwrap();
            self.world.add_rigid_body(&body, 1, 0);
            self.shapes.push(shape); self.bodies.push(body); self.bodies.len()-1
        }
        fn add_colliding(&mut self, pose: Mat4, shape: BulletShape, kinematic: bool) -> usize {
            let body = BulletRigidBody::new(&RigidBodyInfo {
                mass: 1.0, linear_damping: 0.0, angular_damping: 0.0, friction: 0.0, restitution: 0.0,
                additional_damping: false, is_kinematic: kinematic, disable_deactivation: true,
                no_contact_response: false, initial_transform: pose,
            }, &shape).unwrap();
            self.world.add_rigid_body(&body, 1, 0xffff);
            self.shapes.push(shape); self.bodies.push(body); self.bodies.len()-1
        }
        fn step(&self, dt: f32) -> ProbeFrame {
            self.world.begin_probe(dt, 1./60., 5); self.world.step(dt, 5, 1./60.);
            self.world.probe_frame().unwrap()
        }
        fn assert_anchor(&self, index: usize, offset_inverse: Mat4, target: Vec3) {
            let body = &self.bodies[index];
            let actual = (body.get_transform()*offset_inverse).w_axis.truncate();
            // Finite solver/integration error is measured, not erased by a pin.
            assert!((actual-target).length() < 0.002, "actual={actual:?}, target={target:?}");
            let state = self.world.mode2_solver_state(body).unwrap();
            let radius = -(body.get_transform().transform_vector3(offset_inverse.w_axis.truncate()));
            let va = Vec3::from_array(state.target_velocity);
            assert!((body.get_linear_velocity()-va-body.get_angular_velocity().cross(radius)).length() < 0.05);
            assert!((Vec3::from_array(state.point_a)-Vec3::from_array(state.point_b)).length() < 0.002);
        }
    }
    impl Drop for Rig {
        fn drop(&mut self) { for body in &self.bodies { self.world.remove_rigid_body(body); } }
    }

    #[test]
    fn rotating_offset_solver_anchor_keeps_free_rotation_with_bounded_iterative_error() {
        let mut rig = Rig::new();
        let offset = Mat4::from_rotation_translation(Quat::from_rotation_z(0.3), Vec3::new(1., 0.2, -0.1));
        let animated = Mat4::from_rotation_y(0.4);
        let child = rig.add(animated*offset);
        assert!(rig.world.configure_mode2(&rig.bodies[child], None, offset.inverse(), Mat4::IDENTITY));
        rig.bodies[child].set_linear_velocity(0., 0.3, 0.4);
        rig.bodies[child].set_angular_velocity(0., 0., 1.);
        for _ in 0..12 {
            rig.world.set_mode2_animation_pose(&rig.bodies[child], animated);
            assert_eq!(rig.step(1./60.).actual_steps, 1);
            rig.assert_anchor(child, offset.inverse(), Vec3::ZERO);
            assert!(rig.bodies[child].get_angular_velocity().length() > 0.01);
            assert_eq!(rig.world.mode2_solver_state(&rig.bodies[child]).unwrap().solver_steps, 1);
        }
    }

    #[test]
    fn moving_anchor_velocity_survives_linear_limit_and_no_step_frames_do_not_project() {
        let mut rig = Rig::new(); let child = rig.add(Mat4::IDENTITY);
        assert!(rig.world.configure_mode2(&rig.bodies[child], None, Mat4::IDENTITY, Mat4::IDENTITY));
        rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::IDENTITY);
        rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::from_translation(Vec3::X));
        assert_eq!(rig.step(1./60.).actual_steps, 1);
        rig.assert_anchor(child, Mat4::IDENTITY, Vec3::X);
        assert!((rig.bodies[child].get_linear_velocity().x-60.).abs() < 0.001);
        let before = rig.bodies[child].get_transform();
        rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::from_translation(Vec3::X*10.));
        assert_eq!(rig.step(1./240.).actual_steps, 0);
        assert_eq!(rig.bodies[child].get_transform(), before);
        assert_eq!(rig.world.mode2_solver_state(&rig.bodies[child]).unwrap().solver_steps, 0);
    }

    #[test]
    fn multilevel_dynamic_ancestors_follow_solved_parent_rotation_in_topological_order() {
        let mut rig = Rig::new();
        let parent = rig.add(Mat4::IDENTITY);
        let off_a = Mat4::from_rotation_translation(Quat::from_rotation_z(0.6), Vec3::new(0.3, 0.7, 0.1));
        let off_b = Mat4::from_rotation_translation(Quat::from_rotation_x(-0.3), Vec3::new(0.2, 0.4, 0.));
        let rel_a = Mat4::from_rotation_translation(Quat::from_rotation_y(0.2), Vec3::new(0., 2., 0.));
        let rel_b = Mat4::from_rotation_translation(Quat::from_rotation_z(0.1), Vec3::new(0., 1., 0.1));
        let grandchild = rig.add(rel_a*rel_b*off_b);
        let child = rig.add(rel_a*off_a);
        // Intentionally configure the descendant first; body insertion order is
        // not the dependency order of the PMX skeleton.
        assert!(rig.world.configure_mode2(&rig.bodies[grandchild], Some(&rig.bodies[child]), off_b.inverse(), off_a.inverse()));
        assert!(rig.world.configure_mode2(&rig.bodies[child], Some(&rig.bodies[parent]), off_a.inverse(), Mat4::IDENTITY));
        rig.bodies[parent].set_linear_velocity(0.5, -0.2, 0.1);
        rig.bodies[parent].set_angular_velocity(0., 0.9, 0.);
        rig.bodies[child].set_angular_velocity(0.4, 0.2, 0.1);
        for _ in 0..6 {
            rig.world.set_mode2_animation_pose(&rig.bodies[child], rel_a);
            rig.world.set_mode2_animation_pose(&rig.bodies[grandchild], rel_b);
            rig.step(1./60.);
            let parent_bone = rig.bodies[parent].get_transform();
            rig.assert_anchor(child, off_a.inverse(), (parent_bone*rel_a).w_axis.truncate());
            let child_bone = rig.bodies[child].get_transform()*off_a.inverse();
            rig.assert_anchor(grandchild, off_b.inverse(), (child_bone*rel_b).w_axis.truncate());
        }
        assert!(!rig.world.configure_mode2(&rig.bodies[parent], Some(&rig.bodies[grandchild]), Mat4::IDENTITY, off_b.inverse()));
    }

    #[test]
    fn point_anchor_has_pivot_effective_inertia_and_carries_radial_gravity_in_the_solver() {
        let mut rig = Rig::new();
        let offset = Mat4::from_translation(-Vec3::Y);
        let child = rig.add(offset);
        assert!(rig.world.configure_mode2(&rig.bodies[child], None, offset.inverse(), Mat4::IDENTITY));
        rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::IDENTITY);
        rig.world.set_gravity(10.0, 0.0, 0.0);
        rig.step(1.0/60.0);
        let inertia_z = (0.3f32*0.3+0.2*0.2)/3.0;
        let expected_omega = 10.0/60.0/(1.0+inertia_z);
        assert!((rig.bodies[child].get_angular_velocity().z-expected_omega).abs() < 0.0003);

        rig.bodies[child].reset_transform(offset); rig.world.reset_timeline();
        rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::IDENTITY);
        rig.world.set_gravity(0.0, -10.0, 0.0);
        rig.step(1.0/60.0);
        let state = rig.world.mode2_solver_state(&rig.bodies[child]).unwrap();
        assert!((rig.bodies[child].get_transform().w_axis.y+1.0).abs() < 1e-5);
        assert!(rig.bodies[child].get_linear_velocity().length() < 1e-5);
        assert!((state.impulse_vector[1]-10.0/60.0).abs() < 0.001);
    }

    #[test]
    fn prescribed_anchor_start_error_avoids_erp_overshoot_across_render_rates_and_velocity_changes() {
        for rate in [30,60,120] {
            for changing_velocity in [false,true] {
                let mut rig=Rig::new();
                let parent=rig.add_colliding(Mat4::IDENTITY, BulletShape::sphere(0.01).unwrap(), true);
                let child=rig.add(Mat4::IDENTITY);
                assert!(rig.world.configure_mode2(&rig.bodies[child], Some(&rig.bodies[parent]), Mat4::IDENTITY, Mat4::IDENTITY));
                rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::IDENTITY);
                let position=|t:f32| if changing_velocity { if t<=0.5 {t} else {0.5-2.0*(t-0.5)} } else {2.0*t};
                let mut physical_time=0.0f32;
                for frame in 1..=rate {
                    let t=frame as f32/rate as f32;
                    rig.world.set_kinematic_target(&rig.bodies[parent], Mat4::from_translation(Vec3::X*position(t)));
                    rig.world.set_mode2_animation_pose(&rig.bodies[child], Mat4::IDENTITY);
                    let state=rig.step(1.0/rate as f32); physical_time+=state.actual_steps as f32/60.0;
                    let expected=position(physical_time.min(1.0));
                    assert!((rig.bodies[child].get_transform().w_axis.x-expected).abs() < 0.0005,
                        "rate={rate} frame={frame} actual={:?} expected={expected}",rig.bodies[child].get_transform());
                }
                let expected_velocity=if changing_velocity {-2.0} else {2.0};
                assert!((rig.bodies[child].get_linear_velocity().x-expected_velocity).abs() < 0.001);
            }
        }
    }

    #[test]
    fn rotating_kinematic_parent_uses_point_secant_not_end_tangent_twice() {
        for rate in [30,60,120] {
            let mut rig=Rig::new();
            let parent=rig.add_colliding(Mat4::IDENTITY, BulletShape::sphere(0.01).unwrap(), true);
            let child=rig.add(Mat4::from_translation(Vec3::X));
            assert!(rig.world.configure_mode2(&rig.bodies[child], Some(&rig.bodies[parent]), Mat4::IDENTITY, Mat4::IDENTITY));
            let relative=Mat4::from_translation(Vec3::X);
            rig.world.set_mode2_animation_pose(&rig.bodies[child], relative);
            let mut physical_time=0.0f32;
            for frame in 1..=rate {
                let angle=std::f32::consts::FRAC_PI_2*frame as f32/rate as f32;
                rig.world.set_kinematic_target(&rig.bodies[parent], Mat4::from_rotation_z(angle));
                rig.world.set_mode2_animation_pose(&rig.bodies[child], relative);
                let state=rig.step(1.0/rate as f32);physical_time+=state.actual_steps as f32/60.0;
                let angle=physical_time.min(1.0)*std::f32::consts::FRAC_PI_2;
                let expected=Vec3::new(angle.cos(),angle.sin(),0.0);
                assert!((rig.bodies[child].get_transform().w_axis.truncate()-expected).length() < 0.0005);
            }
        }
    }

    #[test]
    fn split_impulse_native_toggle_changes_deep_contact_push_without_changing_default() {
        let mut results = Vec::new();
        for enabled in [true, false] {
            let mut rig = Rig::new();
            assert!(rig.world.split_impulse(), "Production base must remain unchanged");
            rig.world.set_split_impulse(enabled);
            assert_eq!(rig.world.split_impulse(), enabled);
            rig.add_colliding(Mat4::from_translation(Vec3::new(-0.6,0.0,0.0)),
                BulletShape::r#box(1.0,2.0,2.0).unwrap(), true);
            let child = rig.add_colliding(Mat4::from_translation(Vec3::new(0.45,0.0,0.0)),
                BulletShape::sphere(0.1).unwrap(), false);
            rig.bodies[child].set_probe_identity(1, false);
            assert!(rig.world.configure_probe(true, true, &[1]));
            let frame = rig.step(1.0/60.0);
            assert!(frame.contacts.iter().take(frame.contact_count as usize).any(|c| c.distance < -0.04),
                "Fixture must exercise the deep-contact split branch");
            results.push((rig.bodies[child].get_transform().w_axis.x,
                rig.bodies[child].get_linear_velocity().x));
        }
        // Both correct penetration, but only unsplit correction creates real
        // outward velocity. This proves the native solver flag is effective.
        assert!(results[0].0 > 0.45 && results[1].0 > 0.45);
        assert!(results[0].1.abs() < 1e-5);
        assert!(results[1].1 > 0.1);
    }

    #[test]
    fn point_anchor_contact_rest_is_stable_without_added_damping_or_collision_exclusion() {
        let mut rig=Rig::new();
        let wall=rig.add_colliding(Mat4::from_translation(Vec3::new(-0.6,0.0,0.0)), BulletShape::r#box(1.0,2.0,2.0).unwrap(), true);
        let offset=Mat4::from_translation(-Vec3::Y);
        let bone=Mat4::from_rotation_translation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_6), Vec3::Y);
        let child=rig.add_colliding(bone*offset, BulletShape::sphere(0.1).unwrap(), false);
        rig.bodies[child].set_probe_identity(1,false);
        assert!(rig.world.configure_probe(true,true,&[1]));
        assert!(rig.world.configure_mode2(&rig.bodies[child], Some(&rig.bodies[wall]), offset.inverse(), Mat4::IDENTITY));
        let relative=Mat4::from_translation(Vec3::new(0.6,1.0,0.0));
        rig.world.set_mode2_animation_pose(&rig.bodies[child], relative);
        rig.world.set_gravity(0.0,-10.0,0.0);
        let mut contacts=0;let mut maximum_late_speed=0.0f32;let mut maximum_late_error=0.0f32;
        for step in 0..180 {
            rig.world.set_mode2_animation_pose(&rig.bodies[child], relative);
            let frame=rig.step(1.0/60.0);contacts+=frame.contact_count;
            if step>=120 {
                maximum_late_speed=maximum_late_speed.max(rig.bodies[child].get_linear_velocity().length());
                let state=rig.world.mode2_solver_state(&rig.bodies[child]).unwrap();
                maximum_late_error=maximum_late_error.max((Vec3::from_array(state.point_a)-Vec3::from_array(state.point_b)).length());
            }
        }
        assert!(contacts>0,"Helper must not silently disable parent collision");
        assert!(maximum_late_speed<0.02,"late speed={maximum_late_speed}");
        assert!(maximum_late_error<0.002,"late anchor error={maximum_late_error}");
    }

    #[test]
    fn dynamic_parent_receives_equal_opposite_reaction_from_the_solver_pin() {
        let mut rig=Rig::new();let parent=rig.add(Mat4::IDENTITY);let child=rig.add(Mat4::from_translation(Vec3::Y));
        assert!(rig.world.configure_mode2(&rig.bodies[child],Some(&rig.bodies[parent]),Mat4::IDENTITY,Mat4::IDENTITY));
        rig.world.set_mode2_animation_pose(&rig.bodies[child],Mat4::from_translation(Vec3::Y));
        rig.bodies[child].set_linear_velocity(1.0,0.0,0.0);
        for _ in 0..30 {rig.world.set_mode2_animation_pose(&rig.bodies[child],Mat4::from_translation(Vec3::Y));rig.step(1.0/60.0);}
        let momentum=rig.bodies[parent].get_linear_velocity()+rig.bodies[child].get_linear_velocity();
        assert!((momentum-Vec3::X).length()<0.0005);
        assert!(rig.bodies[parent].get_linear_velocity().x>0.05,"No parent reaction means the old one-way projection is still active");
    }

    #[test]
    fn current_pose_reset_updates_helper_pivot_immediately_and_discards_old_target_velocity() {
        let mut rig=Rig::new();let parent=rig.add_colliding(Mat4::IDENTITY,BulletShape::sphere(0.01).unwrap(),true);
        let offset=Mat4::from_rotation_translation(Quat::from_rotation_z(0.2),Vec3::new(0.3,-0.5,0.1));
        let child=rig.add(offset);
        assert!(rig.world.configure_mode2(&rig.bodies[child],Some(&rig.bodies[parent]),offset.inverse(),Mat4::IDENTITY));
        rig.world.set_mode2_animation_pose(&rig.bodies[child],Mat4::IDENTITY);rig.step(1.0/120.0);
        let parent_pose=Mat4::from_rotation_translation(Quat::from_rotation_y(0.4),Vec3::new(4.0,3.0,2.0));
        let relative=Mat4::from_rotation_translation(Quat::from_rotation_x(0.2),Vec3::new(0.7,1.3,-0.2));
        rig.bodies[parent].reset_transform(parent_pose);rig.bodies[child].reset_transform(parent_pose*relative*offset);
        rig.world.reset_timeline();rig.world.set_mode2_animation_pose(&rig.bodies[child],relative);
        let state=rig.world.mode2_solver_state(&rig.bodies[child]).unwrap();
        assert!((Vec3::from_array(state.point_a)-Vec3::from_array(state.point_b)).length()<1e-5);
        assert_eq!(state.solver_steps,0);
        rig.world.set_kinematic_target(&rig.bodies[parent],parent_pose);rig.world.set_mode2_animation_pose(&rig.bodies[child],relative);
        assert_eq!(rig.step(1.0/120.0).actual_steps,0);
        rig.world.set_kinematic_target(&rig.bodies[parent],parent_pose);rig.world.set_mode2_animation_pose(&rig.bodies[child],relative);
        assert_eq!(rig.step(1.0/120.0).actual_steps,1);
        assert!(rig.bodies[child].get_linear_velocity().length()<0.001);
        assert!(rig.bodies[child].get_angular_velocity().length()<0.001);
    }

    #[test]
    #[ignore = "Run alone with --ignored --test-threads=1: process-global native allocation counters"]
    fn solver_anchor_helpers_and_ghosts_have_no_leaks_across_repeated_lifetimes() {
        let before=get_alloc_stats();
        for _ in 0..24 {
            let mut rig=Rig::new();let child=rig.add(Mat4::IDENTITY);
            assert!(rig.world.configure_mode2(&rig.bodies[child],None,Mat4::IDENTITY,Mat4::IDENTITY));
            rig.world.set_mode2_animation_pose(&rig.bodies[child],Mat4::IDENTITY);rig.step(1.0/60.0);
            rig.world.clear_mode2_helpers();rig.world.clear_mode2_helpers();
        }
        let after=get_alloc_stats();
        assert_eq!((before.worlds,before.shapes,before.rigid_bodies,before.constraints,before.motion_states),
            (after.worlds,after.shapes,after.rigid_bodies,after.constraints,after.motion_states));
    }

    #[test]
    fn noncoincident_locked_joint_pivot_conflicts_with_free_rotation_about_a_hard_bone_anchor() {
        // Relative to bone344, actual joint207 lies about 0.294 MMD units away.
        // A permitted 10 degree X rotation about the hard bone anchor therefore
        // cannot also keep this different joint point fixed in all three axes.
        let joint_relative_to_bone = Vec3::new(0., -0.140833, -0.258279);
        let rotated = Quat::from_rotation_x(10f32.to_radians())*joint_relative_to_bone;
        assert!((rotated-joint_relative_to_bone).length() > 0.04);
    }
}
