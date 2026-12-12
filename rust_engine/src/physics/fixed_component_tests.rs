//! Independent v5 qualification, native rebinding, exclusion ownership and lifetime tests.
//! Global allocation assertions are ignored by the parallel suite and run alone.

use std::collections::BTreeSet;

use glam::{Mat4, Quat, Vec3};
use mmd::pmx::joint::{Joint as PmxJoint, JointType};
use mmd::pmx::rigid_body::{RigidBody as PmxRigidBody, RigidBodyMode, RigidBodyShape};
use serde_json::Value;

use super::bullet_ffi::{
    self, BulletConstraint, BulletRigidBody, BulletShape, ConstraintConfiguration,
    ConstraintParameters, RigidBodyInfo, BT_CONSTRAINT_STOP_CFM, BT_CONSTRAINT_STOP_ERP,
};
use super::{MMDPhysics, MmdJointData, MmdRigidBodyData, PhysicsMode};

fn add_body(physics: &mut MMDPhysics, mass: f32, mode: PhysicsMode) {
    let index = physics.rigid_bodies.len();
    let initial = Mat4::from_rotation_translation(
        Quat::from_euler(glam::EulerRot::ZYX, 0.03 * index as f32, -0.02, 0.04),
        Vec3::new(
            index as f32 * 0.7,
            1.0 + index as f32 * 0.3,
            -0.2 * index as f32,
        ),
    );
    let shape = BulletShape::r#box(0.1, 0.2, 0.15).unwrap();
    let body = BulletRigidBody::new(
        &RigidBodyInfo {
            mass,
            linear_damping: 0.0,
            angular_damping: 0.0,
            friction: 0.0,
            restitution: 0.0,
            additional_damping: false,
            is_kinematic: mode == PhysicsMode::FollowBone,
            disable_deactivation: true,
            no_contact_response: true,
            initial_transform: initial,
        },
        &shape,
    )
    .unwrap();
    body.set_probe_identity(index as i32, mode == PhysicsMode::FollowBone);
    let group = index as u8 % 4;
    let mask = 0x5a5a;
    physics.world.add_rigid_body(&body, 1 << group, mask);
    physics.rigid_bodies.push(MmdRigidBodyData {
        name: format!("independent-fixed-{index}"),
        bone_index: index as i32,
        physics_mode: mode,
        group,
        group_mask: mask as u16,
        body_offset_matrix: initial,
        body_offset_matrix_inverse: initial.inverse(),
        initial_transform: initial,
        bullet_body: Some(body),
        bullet_shape: Some(shape),
        mass,
        probe_skip_alignment: false,
        probe_index: index,
    });
}

fn pmx_joint(source: usize, a: usize, b: usize, stiffness: f32) -> PmxJoint {
    PmxJoint {
        local_name: format!("independent-edge-{source}"),
        universal_name: String::new(),
        type_: JointType::Spring6DOF,
        rigid_body_a_index: a as i32,
        rigid_body_b_index: b as i32,
        position: [0.31 + source as f32 * 0.07, 1.2, -0.23],
        rotation: [0.13, -0.17, 0.11],
        position_min: [0.0; 3],
        position_max: [0.0; 3],
        rotation_min: [0.0; 3],
        rotation_max: [0.0; 3],
        position_spring: [stiffness; 3],
        rotation_spring: [stiffness; 3],
    }
}

fn add_joint(physics: &mut MMDPhysics, source: usize, a: usize, b: usize, stiffness: f32) {
    let authored = pmx_joint(source, a, b, stiffness);
    let left = &physics.rigid_bodies[a];
    let right = &physics.rigid_bodies[b];
    let joint = MmdJointData::from_pmx(
        &authored,
        source,
        left.bullet_body.as_ref().unwrap(),
        right.bullet_body.as_ref().unwrap(),
        left.initial_transform,
        right.initial_transform,
    );
    physics
        .world
        .add_constraint(joint.constraint.as_ref().unwrap(), true);
    physics.joints.push(joint);
}

fn body(physics: &MMDPhysics, index: usize) -> &BulletRigidBody {
    physics.rigid_bodies[index].bullet_body.as_ref().unwrap()
}

fn native(physics: &MMDPhysics, index: usize) -> &BulletConstraint {
    physics.joints[index].constraint.as_ref().unwrap()
}

fn collision_pairs(physics: &MMDPhysics) -> BTreeSet<(usize, usize)> {
    let mut result = BTreeSet::new();
    for a in 0..physics.rigid_bodies.len() {
        for b in a + 1..physics.rigid_bodies.len() {
            if body(physics, a).collision_ignored_with(body(physics, b)) {
                result.insert((a, b));
            }
        }
    }
    result
}

fn configurations(physics: &MMDPhysics) -> Vec<(ConstraintConfiguration, ConstraintParameters)> {
    physics
        .joints
        .iter()
        .map(|j| {
            let constraint = j.constraint.as_ref().unwrap();
            (
                constraint.configuration().unwrap(),
                constraint.parameters().unwrap(),
            )
        })
        .collect()
}

fn matrix_near(actual: Mat4, expected: Mat4) {
    let max_error = actual
        .to_cols_array()
        .iter()
        .zip(expected.to_cols_array())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f32, f32::max);
    assert!(max_error < 2e-5, "matrix difference {max_error}");
}

fn component(physics: &MMDPhysics) -> &Value {
    let components = physics.fixed_topology.inventory["components"]
        .as_array()
        .unwrap();
    assert_eq!(components.len(), 1);
    &components[0]
}

#[test]
fn branch_uses_maximum_mass_then_lowest_index_and_preserves_source_parameters_and_pairs() {
    for reverse_source_order in [false, true] {
        let mut physics = MMDPhysics::new().unwrap();
        for mass in [1.0, 10.0, 10.0, 2.0, 0.5] {
            add_body(&mut physics, mass, PhysicsMode::Physics);
        }
        let mut edges = vec![(0, 1), (1, 2), (1, 3), (3, 4)];
        if reverse_source_order {
            edges.reverse();
        }
        for (index, (a, b)) in edges.into_iter().enumerate() {
            add_joint(&mut physics, 100 + index, a, b, 0.0);
        }
        let before = configurations(&physics);
        let pairs = collision_pairs(&physics);
        let transforms: Vec<_> = (0..5).map(|i| body(&physics, i).get_transform()).collect();
        let filters: Vec<_> = (0..5)
            .map(|i| body(&physics, i).collision_filter())
            .collect();
        physics.configure_fixed_components();
        assert_eq!(component(&physics)["rootBody"], 1);
        assert_eq!(component(&physics)["status"], "reparameterized");
        assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 4);
        assert_eq!(
            physics.fixed_topology.inventory["endpointChangedJointCount"],
            2
        );
        assert_eq!(collision_pairs(&physics), pairs);
        let mappings = physics.fixed_topology.inventory["jointMappings"]
            .as_array()
            .unwrap();
        let mut leaves = BTreeSet::new();
        for mapping in mappings {
            assert_eq!(mapping["effectiveBodies"][0], 1);
            assert_eq!(mapping["selectedByPolicy"], true);
            let leaf = mapping["effectiveBodies"][1].as_u64().unwrap() as usize;
            leaves.insert(leaf);
            let source = mapping["sourceJoint"].as_u64().unwrap() as usize;
            let joint_index = physics
                .joints
                .iter()
                .position(|j| j.source_index == source)
                .unwrap();
            let after = native(&physics, joint_index).configuration().unwrap();
            assert_eq!(after.lower, before[joint_index].0.lower);
            assert_eq!(after.upper, before[joint_index].0.upper);
            assert_eq!(after.spring_enabled, before[joint_index].0.spring_enabled);
            assert_eq!(after.stiffness, before[joint_index].0.stiffness);
            assert_eq!(
                native(&physics, joint_index).parameters().unwrap(),
                before[joint_index].1
            );
            let world = physics.joints[joint_index].source_world_frame;
            matrix_near(
                physics.rigid_bodies[1].initial_transform * after.frame_a,
                world,
            );
            matrix_near(
                physics.rigid_bodies[leaf].initial_transform * after.frame_b,
                world,
            );
        }
        assert_eq!(leaves, BTreeSet::from([0, 2, 3, 4]));
        assert_eq!(physics.rigid_bodies.len(), 5);
        for i in 0..5 {
            matrix_near(body(&physics, i).get_transform(), transforms[i]);
            assert_eq!(body(&physics, i).collision_filter(), filters[i]);
        }
        let frozen_inventory = physics.fixed_topology.inventory.clone();
        let frozen_fingerprint = physics.fixed_topology.fingerprint.clone();
        let frozen_native = configurations(&physics);
        physics.configure_fixed_components();
        assert_eq!(physics.fixed_topology.inventory, frozen_inventory);
        assert_eq!(physics.fixed_topology.fingerprint, frozen_fingerprint);
        assert_eq!(configurations(&physics), frozen_native);
        assert_eq!(collision_pairs(&physics), pairs);
    }
}

#[test]
fn cycle_and_parallel_edge_reject_the_entire_component_including_its_tree_tail() {
    for edges in [
        vec![(0, 1), (1, 2), (2, 0), (2, 3)],
        vec![(0, 1), (0, 1), (1, 2), (2, 3)],
    ] {
        let mut physics = MMDPhysics::new().unwrap();
        for mass in [1.0, 2.0, 3.0, 4.0] {
            add_body(&mut physics, mass, PhysicsMode::Physics);
        }
        for (source, (a, b)) in edges.into_iter().enumerate() {
            add_joint(&mut physics, source, a, b, 0.0);
        }
        let before = configurations(&physics);
        let pairs = collision_pairs(&physics);
        physics.configure_fixed_components();
        assert_eq!(component(&physics)["status"], "rejected");
        assert!(component(&physics)["rejectionReasons"]
            .as_array()
            .unwrap()
            .iter()
            .any(|r| r == "cycle_or_parallel_edges"));
        assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 0);
        assert_eq!(
            physics.fixed_topology.inventory["endpointChangedJointCount"],
            0
        );
        assert!(physics.fixed_topology.inventory["jointMappings"]
            .as_array()
            .unwrap()
            .iter()
            .all(|mapping| mapping["selectedByPolicy"] == false));
        assert_eq!(configurations(&physics), before);
        assert_eq!(collision_pairs(&physics), pairs);
    }
}

#[test]
fn exact_tiny_free_nonzero_and_mode2_edges_remain_protected_without_epsilon_qualification() {
    for case in 0..6 {
        let mut physics = MMDPhysics::new().unwrap();
        add_body(&mut physics, 1.0, PhysicsMode::Physics);
        add_body(&mut physics, 2.0, PhysicsMode::Physics);
        add_body(
            &mut physics,
            3.0,
            if case == 5 {
                PhysicsMode::PhysicsWithBone
            } else {
                PhysicsMode::Physics
            },
        );
        add_joint(&mut physics, 10, 0, 1, 0.0);
        add_joint(&mut physics, 11, 1, 2, 0.0);
        match case {
            0 => native(&physics, 1).set_linear_lower_limit(1e-30, 0.0, 0.0),
            1 => native(&physics, 1).set_linear_upper_limit(0.0, 1e-30, 0.0),
            2 => {
                native(&physics, 1).set_linear_lower_limit(1.0, 0.0, 0.0);
                native(&physics, 1).set_linear_upper_limit(-1.0, 0.0, 0.0);
            }
            3 => {
                native(&physics, 1).set_linear_lower_limit(0.2, 0.0, 0.0);
                native(&physics, 1).set_linear_upper_limit(0.2, 0.0, 0.0);
            }
            4 => {
                native(&physics, 1).set_angular_lower_limit(0.0, -0.1, 0.0);
                native(&physics, 1).set_angular_upper_limit(0.0, -0.1, 0.0);
            }
            _ => {}
        }
        let before = configurations(&physics)[1].clone();
        let pairs = collision_pairs(&physics);
        physics.configure_fixed_components();
        assert_eq!(
            component(&physics)["bodyIndices"],
            serde_json::json!([0, 1])
        );
        assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 1);
        let protected = physics.fixed_topology.inventory["protectedJoints"]
            .as_array()
            .unwrap();
        let edge = protected
            .iter()
            .find(|edge| edge["sourceJoint"] == 11)
            .unwrap();
        assert_eq!(
            edge["reason"],
            if case == 5 {
                "not_both_mode1"
            } else {
                "nonzero_lock_limit_or_free_axis"
            }
        );
        assert_eq!(
            (
                native(&physics, 1).configuration().unwrap(),
                native(&physics, 1).parameters().unwrap()
            ),
            before
        );
        assert_eq!(collision_pairs(&physics), pairs);
    }
}

#[test]
fn incompatible_nonzero_internal_protected_edge_rejects_the_whole_zero_tree() {
    let mut physics = MMDPhysics::new().unwrap();
    for mass in [1.0, 3.0, 2.0] {
        add_body(&mut physics, mass, PhysicsMode::Physics);
    }
    add_joint(&mut physics, 20, 0, 1, 0.0);
    add_joint(&mut physics, 21, 1, 2, 0.0);
    add_joint(&mut physics, 22, 0, 2, 0.0);
    native(&physics, 2).set_linear_lower_limit(0.1, 0.0, 0.0);
    native(&physics, 2).set_linear_upper_limit(0.1, 0.0, 0.0);
    let before = configurations(&physics);
    physics.configure_fixed_components();
    assert_eq!(component(&physics)["status"], "rejected");
    assert!(component(&physics)["rejectionReasons"]
        .as_array()
        .unwrap()
        .iter()
        .any(|reason| reason == "incompatible_protected_internal_edge:22"));
    assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 0);
    assert_eq!(configurations(&physics), before);
}

#[test]
fn zero_hard_lock_with_spring100000_is_selected_without_dropping_any_spring_flag_or_value() {
    let mut physics = MMDPhysics::new().unwrap();
    for mass in [185.0, 0.01, 6500.0] {
        add_body(&mut physics, mass, PhysicsMode::Physics);
    }
    add_joint(&mut physics, 30, 0, 1, 0.0);
    add_joint(&mut physics, 31, 0, 2, 100_000.0);
    let before = configurations(&physics);
    assert_eq!(before[1].0.stiffness, [100_000.0; 6]);
    assert_eq!(before[1].0.spring_enabled, [true; 6]);
    let pairs = collision_pairs(&physics);
    physics.configure_fixed_components();
    assert_eq!(component(&physics)["rootBody"], 2);
    assert_eq!(component(&physics)["status"], "reparameterized");
    assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 2);
    assert!(physics.fixed_topology.inventory["protectedJoints"]
        .as_array()
        .unwrap()
        .is_empty());
    for i in 0..2 {
        let after = native(&physics, i).configuration().unwrap();
        assert_eq!(after.lower, before[i].0.lower);
        assert_eq!(after.upper, before[i].0.upper);
        assert_eq!(after.stiffness, before[i].0.stiffness);
        assert_eq!(after.spring_enabled, before[i].0.spring_enabled);
        assert_eq!(native(&physics, i).parameters().unwrap(), before[i].1);
    }
    assert_eq!(collision_pairs(&physics), pairs);
}

fn replace_and_drop_old(physics: &mut MMDPhysics, joint_index: usize, a: usize, b: usize) {
    let source = physics.joints[joint_index].source_world_frame;
    let prepared = native(physics, joint_index)
        .clone_rebound(
            body(physics, a),
            body(physics, b),
            physics.rigid_bodies[a].initial_transform.inverse() * source,
            physics.rigid_bodies[b].initial_transform.inverse() * source,
        )
        .unwrap();
    let before = native(physics, joint_index).configuration().unwrap();
    let after = prepared.configuration().unwrap();
    assert_eq!(after.lower, before.lower);
    assert_eq!(after.upper, before.upper);
    assert_eq!(after.stiffness, before.stiffness);
    assert_eq!(after.spring_enabled, before.spring_enabled);
    assert_eq!(
        prepared.parameters(),
        native(physics, joint_index).parameters()
    );
    assert!(physics
        .world
        .replace_fixed_constraint(native(physics, joint_index), &prepared));
    let old = physics.joints[joint_index]
        .constraint
        .replace(prepared)
        .unwrap();
    drop(old);
}

fn remove_and_drop(physics: &mut MMDPhysics, joint_index: usize) {
    physics
        .world
        .remove_constraint(native(physics, joint_index));
    drop(physics.joints[joint_index].constraint.take());
}

#[test]
fn rebound_guard_preserves_duplicate_old_pairs_and_probe_overlap_until_the_last_owner_leaves() {
    for removal_order in 0..3 {
        let mut physics = MMDPhysics::new().unwrap();
        add_body(&mut physics, 5.0, PhysicsMode::Physics); // new root
        add_body(&mut physics, 1.0, PhysicsMode::FollowBone); // old endpoint and probe follow
        add_body(&mut physics, 1.0, PhysicsMode::Physics); // leaf
        add_joint(&mut physics, 40, 1, 2, 0.0);
        add_joint(&mut physics, 41, 1, 2, 0.0); // second independent old-pair owner
        assert_eq!(collision_pairs(&physics), BTreeSet::from([(1, 2)]));
        physics.world.probe_ignore_follow(&[2]);
        assert!(physics.world.reserve_rebound_guards(2));
        replace_and_drop_old(&mut physics, 0, 0, 2);
        assert!(body(&physics, 1).collision_ignored_with(body(&physics, 2)));
        assert!(
            !body(&physics, 0).collision_ignored_with(body(&physics, 2)),
            "new root-leaf was not an authored exclusion"
        );
        // Replacing a replacement transfers the same original-pair guard.
        replace_and_drop_old(&mut physics, 0, 0, 2);
        assert_eq!(collision_pairs(&physics), BTreeSet::from([(1, 2)]));
        physics.world.reset_timeline();
        assert_eq!(collision_pairs(&physics), BTreeSet::from([(1, 2)]));
        if removal_order == 1 {
            remove_and_drop(&mut physics, 0);
            assert!(body(&physics, 1).collision_ignored_with(body(&physics, 2)));
            physics.world.probe_ignore_follow(&[]);
            assert!(
                body(&physics, 1).collision_ignored_with(body(&physics, 2)),
                "duplicate authored owner remains"
            );
            remove_and_drop(&mut physics, 1);
        } else if removal_order == 0 {
            physics.world.probe_ignore_follow(&[]);
            assert!(body(&physics, 1).collision_ignored_with(body(&physics, 2)));
            remove_and_drop(&mut physics, 1);
            assert!(
                body(&physics, 1).collision_ignored_with(body(&physics, 2)),
                "rebound original-pair guard remains"
            );
            remove_and_drop(&mut physics, 0);
        } else {
            remove_and_drop(&mut physics, 0);
            remove_and_drop(&mut physics, 1);
            assert!(
                body(&physics, 1).collision_ignored_with(body(&physics, 2)),
                "probe overlay is now the last remaining owner"
            );
            physics.world.probe_ignore_follow(&[]);
        }
        assert!(
            collision_pairs(&physics).is_empty(),
            "last owner removal must restore the original collision eligibility"
        );
    }
}

#[test]
fn clone_rebound_keeps_native_damping_equilibrium_erp_cfm_and_frame_flags() {
    let mut physics = MMDPhysics::new().unwrap();
    for _ in 0..3 {
        add_body(&mut physics, 1.0, PhysicsMode::Physics);
    }
    add_joint(&mut physics, 50, 1, 2, 100_000.0);
    let constraint = native(&physics, 0);
    for axis in 0..6 {
        constraint.set_damping(axis, 0.13 + axis as f32 * 0.07);
        constraint.set_param(BT_CONSTRAINT_STOP_ERP, 0.21 + axis as f32 * 0.01, axis);
        constraint.set_param(BT_CONSTRAINT_STOP_CFM, 0.001 + axis as f32 * 0.0001, axis);
        constraint.enable_spring(axis, axis % 2 == 0);
    }
    constraint.use_frame_offset(false);
    body(&physics, 2).set_transform(
        Mat4::from_translation(Vec3::new(0.2, -0.1, 0.3))
            * physics.rigid_bodies[2].initial_transform,
    );
    constraint.set_equilibrium_point();
    body(&physics, 2).set_transform(physics.rigid_bodies[2].initial_transform);
    let parameters = constraint.parameters().unwrap();
    assert!(!parameters.frame_offset);
    assert_ne!(parameters.flags, 0);
    assert!(parameters.values[6..12]
        .iter()
        .any(|value| value.abs() > 1e-4));
    assert!(physics.world.reserve_rebound_guards(1));
    replace_and_drop_old(&mut physics, 0, 0, 2);
    assert_eq!(native(&physics, 0).parameters().unwrap(), parameters);
    assert!(body(&physics, 1).collision_ignored_with(body(&physics, 2)));
    assert!(!body(&physics, 0).collision_ignored_with(body(&physics, 2)));
}

fn reset_fixture() -> MMDPhysics {
    let mut physics = MMDPhysics::new().unwrap();
    let bodies: Vec<_> = [1.0, 1.0, 1.0, 20.0, 0.0]
        .into_iter()
        .enumerate()
        .map(|(index, mass)| PmxRigidBody {
            local_name: format!("reset-component-{index}"),
            universal_name: String::new(),
            bone_index: index as i32,
            group: 0,
            un_collision_group_flag: 0,
            shape: RigidBodyShape::Sphere,
            size: [0.1, 0.0, 0.0],
            position: [index as f32 * 0.5, 1.0, 0.0],
            rotation: [0.0; 3],
            mass,
            move_attenuation: 0.0,
            rotation_attenuation: 0.0,
            repulsion: 0.0,
            friction: 0.0,
            mode: if index == 4 {
                RigidBodyMode::Static
            } else {
                RigidBodyMode::Dynamic
            },
        })
        .collect();
    let joints: Vec<_> = [(0, 1), (1, 2), (2, 3)]
        .into_iter()
        .enumerate()
        .map(|(i, (a, b))| pmx_joint(i, a, b, if i == 1 { 100_000.0 } else { 0.0 }))
        .collect();
    physics.build_physics(&bodies, &joints, &[Mat4::IDENTITY; 5]);
    physics.configure_fixed_components();
    physics.world.set_gravity(0.0, 0.0, 0.0);
    physics
}

#[test]
fn reset_and_current_pose_initialize_keep_topology_parameters_pairs_and_zero_velocities() {
    let mut physics = reset_fixture();
    assert_eq!(component(&physics)["rootBody"], 3);
    assert_eq!(physics.fixed_topology.inventory["selectedJointCount"], 3);
    let inventory = physics.fixed_topology.inventory.clone();
    let fingerprint = physics.fixed_topology.fingerprint.clone();
    let parameters = configurations(&physics);
    let authored_pairs = collision_pairs(&physics);
    assert!(
        !authored_pairs.contains(&(0, 3)),
        "rebound root-leaf collision is not newly disabled"
    );
    physics.configure_probe(r#"{"enabled":true,"contacts":true,"watchedBodies":[0,1,2,3],"ignoreFollowCollisionFor":[0]}"#).unwrap();
    assert!(body(&physics, 0).collision_ignored_with(body(&physics, 4)));
    for current_pose in [false, true] {
        for index in 0..4 {
            body(&physics, index).set_linear_velocity(3.0, -2.0, 1.0);
            body(&physics, index).set_angular_velocity(0.1, 0.2, -0.3);
        }
        if current_pose {
            physics.initialize(&[Mat4::IDENTITY; 5]);
        } else {
            physics.reset();
        }
        assert_eq!(physics.fixed_topology.inventory, inventory);
        assert_eq!(physics.fixed_topology.fingerprint, fingerprint);
        assert_eq!(configurations(&physics), parameters);
        for index in 0..5 {
            assert!(body(&physics, index).get_linear_velocity().length() < 1e-6);
            assert!(body(&physics, index).get_angular_velocity().length() < 1e-6);
            matrix_near(
                body(&physics, index).get_transform(),
                physics.rigid_bodies[index].initial_transform,
            );
        }
        assert!(body(&physics, 0).collision_ignored_with(body(&physics, 4)));
        for &(a, b) in &authored_pairs {
            assert!(body(&physics, a).collision_ignored_with(body(&physics, b)));
        }
        physics.sync_bodies(&[Mat4::IDENTITY; 5]);
        physics.step_simulation(1.0 / 60.0);
    }
    physics.configure_probe(r#"{"enabled":false}"#).unwrap();
    assert_eq!(
        collision_pairs(&physics),
        authored_pairs,
        "closing probe releases only its own follow pair"
    );
}

#[test]
#[ignore = "global native allocation counters: run this test alone with --ignored --test-threads=1"]
fn fixed_component_drop_releases_native_guards_probe_overlays_and_all_owned_objects() {
    assert!(
        bullet_ffi::get_alloc_stats().is_clean(),
        "run in an otherwise idle test process"
    );
    for _ in 0..12 {
        {
            let mut physics = reset_fixture();
            physics.configure_probe(r#"{"enabled":true,"contacts":true,"watchedBodies":[0,1,2,3],"ignoreFollowCollisionFor":[0]}"#).unwrap();
            physics.sync_bodies(&[Mat4::IDENTITY; 5]);
            physics.step_simulation(1.0 / 60.0);
            physics.reset();
            // Drop while both original-pair rebound guards and probe overlays exist.
        }
        assert!(
            bullet_ffi::get_alloc_stats().is_clean(),
            "native ownership leaked after component/probe drop: {:?}",
            bullet_ffi::get_alloc_stats()
        );
    }
}
