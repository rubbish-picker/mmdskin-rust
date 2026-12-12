//! MMD 关节（约束）封装
//!
//! 移植自 babylon-mmd 的关节构建逻辑。
//! 使用 Bullet3 btGeneric6DofSpringConstraint。

use glam::{Mat4, Quat, Vec3};

use mmd::pmx::joint::Joint as PmxJoint;

use super::bullet_ffi::{BulletConstraint, BulletRigidBody, BT_CONSTRAINT_STOP_ERP};

/// MMD 关节数据
pub struct MmdJointData {
    pub source_index: usize,
    pub source_kind: u8,
    pub source_world_frame: Mat4,
    /// 关节名称
    pub name: String,
    /// 刚体 A 索引
    pub rigid_body_a_index: i32,
    /// 刚体 B 索引
    pub rigid_body_b_index: i32,
    /// Bullet3 约束
    pub constraint: Option<BulletConstraint>,
    pub original_linear_min: Vec3,
    pub original_linear_max: Vec3,
    pub original_linear_spring: Vec3,
    pub mode2_linear_released: bool,
}

impl MmdJointData {
    /// Preserve declarations skipped by the pre-existing native build policy.
    /// This records source identity without introducing a self/invalid constraint.
    pub fn uninstantiated_source(pmx: &PmxJoint, source_index: usize, reason: &str) -> serde_json::Value {
        let rotation=Quat::from_euler(glam::EulerRot::ZYX,pmx.rotation[2],pmx.rotation[1],pmx.rotation[0]);
        let world=Mat4::from_rotation_translation(rotation,Vec3::from_array(pmx.position));
        serde_json::json!({"sourceJoint":source_index,"sourceKind":pmx.type_ as u8,
            "originalBodies":[pmx.rigid_body_a_index,pmx.rigid_body_b_index],
            "effectiveBodies":[pmx.rigid_body_a_index,pmx.rigid_body_b_index],
            "nativeInstantiated":false,"reason":reason,"originalWorldFrame":world.to_cols_array(),
            "sourceParameters":{"linearLower":pmx.position_min,"linearUpper":pmx.position_max,
                "angularLower":pmx.rotation_min,"angularUpper":pmx.rotation_max,
                "linearSpring":pmx.position_spring,"angularSpring":pmx.rotation_spring},
            "nativeBefore":null,"nativeAfter":null,
            "preservation":"source declaration retained; legacy native omission unchanged by v5"})
    }
    /// 从 PMX 关节数据创建 Bullet3 6DOF 弹簧约束
    ///
    /// 移植自 babylon-mmd buildPhysics() 关节部分。
    /// 欧拉角与 Bullet btMatrix3x3::setEulerZYX(x, y, z) 一致。
    pub fn from_pmx(
        pmx_joint: &PmxJoint,
        source_index: usize,
        rb_a: &BulletRigidBody,
        rb_b: &BulletRigidBody,
        rb_a_initial_transform: Mat4,
        rb_b_initial_transform: Mat4,
    ) -> Self {
        let position = Vec3::new(
            pmx_joint.position[0],
            pmx_joint.position[1],
            pmx_joint.position[2],
        );

        // Bullet setEulerZYX(x, y, z) builds Rz * Ry * Rx.
        let rotation = Quat::from_euler(
            glam::EulerRot::ZYX,
            pmx_joint.rotation[2],
            pmx_joint.rotation[1],
            pmx_joint.rotation[0],
        );

        let joint_transform = Mat4::from_rotation_translation(rotation, position);

        // frameA = rbA_initialTransform.inverse() * jointTransform
        // frameB = rbB_initialTransform.inverse() * jointTransform
        let frame_a = rb_a_initial_transform.inverse() * joint_transform;
        let frame_b = rb_b_initial_transform.inverse() * joint_transform;

        // 创建 Bullet3 6DOF 弹簧约束
        let constraint = BulletConstraint::new_6dof_spring(rb_a, rb_b, frame_a, frame_b, true);

        // 配置约束参数（仅在创建成功时）
        if let Some(ref c) = constraint {
            for axis in 0..6 {
                c.set_param(BT_CONSTRAINT_STOP_ERP, 0.475, axis);
            }

            c.set_linear_lower_limit(
                pmx_joint.position_min[0],
                pmx_joint.position_min[1],
                pmx_joint.position_min[2],
            );
            c.set_linear_upper_limit(
                pmx_joint.position_max[0],
                pmx_joint.position_max[1],
                pmx_joint.position_max[2],
            );
            c.set_angular_lower_limit(
                pmx_joint.rotation_min[0],
                pmx_joint.rotation_min[1],
                pmx_joint.rotation_min[2],
            );
            c.set_angular_upper_limit(
                pmx_joint.rotation_max[0],
                pmx_joint.rotation_max[1],
                pmx_joint.rotation_max[2],
            );

            for i in 0..3 {
                let stiffness = pmx_joint.position_spring[i];
                if stiffness.abs() > 1e-6 {
                    c.set_stiffness(i as i32, stiffness);
                    c.enable_spring(i as i32, true);
                } else {
                    c.enable_spring(i as i32, false);
                }
            }

            for i in 0..3 {
                let stiffness = pmx_joint.rotation_spring[i];
                c.set_stiffness(i as i32 + 3, stiffness);
                c.enable_spring(i as i32 + 3, true);
            }
        }

        Self {
            source_index,
            source_kind: pmx_joint.type_ as u8,
            source_world_frame: joint_transform,
            name: pmx_joint.local_name.clone(),
            rigid_body_a_index: pmx_joint.rigid_body_a_index,
            rigid_body_b_index: pmx_joint.rigid_body_b_index,
            constraint,
            original_linear_min: Vec3::from_array(pmx_joint.position_min),
            original_linear_max: Vec3::from_array(pmx_joint.position_max),
            original_linear_spring: Vec3::from_array(pmx_joint.position_spring),
            mode2_linear_released: false,
        }
    }

    pub fn release_redundant_mode2_linear(&mut self) {
        if self.mode2_linear_released { return; }
        let has_limit = (0..3).any(|axis| self.original_linear_min[axis] <= self.original_linear_max[axis]);
        let has_spring = self.original_linear_spring.abs().max_element() > 1e-6;
        if !has_limit && !has_spring { return; }
        if let Some(constraint) = &self.constraint {
            // Bullet's lower > upper means free. Keep the same constraint,
            // frames, angular limits/springs and collision exclusion.
            constraint.set_linear_lower_limit(1.0, 1.0, 1.0);
            constraint.set_linear_upper_limit(-1.0, -1.0, -1.0);
            for axis in 0..3 { constraint.enable_spring(axis, false); }
            self.mode2_linear_released = true;
            log::info!("Mode2 ancestor joint {} '{}' releases redundant linear axes/springs: authored min={:?}, max={:?}, spring={:?}; frames/angular constraints retained",
                self.source_index, self.name, self.original_linear_min, self.original_linear_max, self.original_linear_spring);
        }
    }
}
