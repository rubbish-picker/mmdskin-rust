//! Explicit opt-in real-data fixture. Inputs/outputs are supplied by the QA
//! invocation; ordinary cargo tests do not depend on a developer filesystem.
use super::*;
use glam::{Mat4, Vec3};
use serde_json::Value;
use mmd::pmx::rigid_body::{RigidBody,RigidBodyMode,RigidBodyShape};
use mmd::pmx::joint::{Joint,JointType};

fn triple(value:&Value)->[f32;3] {
    std::array::from_fn(|i|value[i].as_f64().unwrap() as f32)
}

#[test]
#[ignore="Run explicitly with GRC_FIXED_DATA_FILE/GRC_FIXED_BONES_FILE/GRC_FIXED_OUTPUT_FILE; real frozen PMX QA fixture"]
fn real_pmx_fixed_component_inventory_and_probe_lifecycle() {
    let data_path=std::env::var("GRC_FIXED_DATA_FILE").expect("frozen PMX metadata path");
    let bones_path=std::env::var("GRC_FIXED_BONES_FILE").expect("frozen bone hierarchy path");
    let output=std::path::PathBuf::from(std::env::var("GRC_FIXED_OUTPUT_FILE").expect("explicit output file"));
    let metadata:Value=serde_json::from_slice(&std::fs::read(data_path).unwrap()).unwrap();
    let bones:Value=serde_json::from_slice(&std::fs::read(bones_path).unwrap()).unwrap();
    let bodies:Vec<_>=metadata["bodies"].as_array().unwrap().iter().map(|b|RigidBody {
        local_name:b["name"].as_str().unwrap().to_string(),universal_name:b["english_name"].as_str().unwrap().to_string(),
        bone_index:b["bone_index"].as_i64().unwrap() as i32,group:b["group"].as_u64().unwrap() as u8,
        un_collision_group_flag:b["collision_mask"].as_u64().unwrap() as u16,
        shape:match b["shape"].as_u64().unwrap(){0=>RigidBodyShape::Sphere,1=>RigidBodyShape::Box,2=>RigidBodyShape::Capsule,_=>panic!()},
        size:triple(&b["size"]),position:triple(&b["position"]),rotation:triple(&b["rotation"]),
        mass:b["mass"].as_f64().unwrap() as f32,move_attenuation:b["linear_damping"].as_f64().unwrap() as f32,
        rotation_attenuation:b["angular_damping"].as_f64().unwrap() as f32,repulsion:b["restitution"].as_f64().unwrap() as f32,
        friction:b["friction"].as_f64().unwrap() as f32,
        mode:match b["mode"].as_u64().unwrap(){0=>RigidBodyMode::Static,1=>RigidBodyMode::Dynamic,2=>RigidBodyMode::DynamicWithBonePosition,_=>panic!()},
    }).collect();
    let joints:Vec<_>=metadata["joints"].as_array().unwrap().iter().map(|j| {
        assert_eq!(j["kind"],0);
        Joint {local_name:j["name"].as_str().unwrap().to_string(),universal_name:j["english_name"].as_str().unwrap().to_string(),
            type_:JointType::Spring6DOF,rigid_body_a_index:j["rigid_a"].as_i64().unwrap() as i32,rigid_body_b_index:j["rigid_b"].as_i64().unwrap() as i32,
            position:triple(&j["position"]),rotation:triple(&j["rotation"]),position_min:triple(&j["linear_min"]),
            position_max:triple(&j["linear_max"]),rotation_min:triple(&j["angular_min"]),rotation_max:triple(&j["angular_max"]),
            position_spring:triple(&j["linear_spring"]),rotation_spring:triple(&j["angular_spring"])}
    }).collect();
    let transforms:Vec<_>=bones.as_array().unwrap().iter().map(|b| {
        let [x,y,z]=triple(&b["position_pmx_mmd"]);Mat4::from_translation(Vec3::new(x,y,-z))
    }).collect();
    let parents:Vec<_>=bones.as_array().unwrap().iter().map(|b|b["parent"].as_i64().unwrap() as i32).collect();
    let mut physics=MMDPhysics::new().unwrap();
    physics.build_physics(&bodies,&joints,&transforms);
    assert!(physics.configure_bone_parents(&parents));
    physics.initialize(&transforms);
    physics.configure_probe(r#"{"enabled":true,"contacts":true,"watchedBodies":[63,136,137,143,167,279,294]}"#).unwrap();
    let initial=physics.probe_frame_json();
    assert_eq!(initial,physics.probe_frame_json(),"Fresh inventory read must not consume state");
    assert!(initial.len()<=2*1024*1024,"Static inventory exceeds agreed2MiB");
    let initial_value:Value=serde_json::from_str(&initial).unwrap();
    let inventory=&initial_value["mode1FixedComponentInventory"];
    assert_eq!(inventory["components"].as_array().unwrap().len(),8);
    assert_eq!(inventory["selectedJointCount"],237);
    assert_eq!(inventory["endpointChangedJointCount"],230);
    assert_eq!(inventory["sourceJointCount"],633);
    assert_eq!(inventory["nativeInstantiatedJointCount"],624);
    assert_eq!(inventory["legacyUninstantiatedSourceJointCount"],9);
    assert_eq!(inventory["originalDistinctNonselfExclusionPairs"].as_array().unwrap().len(),619);
    assert_eq!(inventory["originalDistinctNonselfExclusionPairs"],inventory["effectiveDistinctNonselfExclusionPairs"]);
    let component=inventory["components"].as_array().unwrap().iter().find(|c|c["rootBody"]==143).unwrap();
    assert_eq!(component["bodyIndices"].as_array().unwrap().len(),130);
    std::fs::write(&output,&initial).unwrap();
    // Embed the returned JSON bytes directly: parsing/re-serializing f64 numbers
    // can change lexical representations and break a metadata fingerprint.
    std::fs::write(output.with_extension("model.json"),format!(
        r#"{{"sha256":"34ac64b52cddb4e2b5ee7cff159c82889699a64ba34da6990d8c154625d9081b","initialPhysicsProbeFrame":{},"initialPhysicsProbeFrameUtf8Bytes":{},"fixtureSource":"frozen PMX metadata and bones; native production build/configure; raw JSON embedded losslessly"}}"#,
        initial,initial.len())).unwrap();
    physics.sync_bodies(&transforms);physics.step_simulation(1./120.);
    let no_step=physics.probe_frame_json();let no_step_value:Value=serde_json::from_str(&no_step).unwrap();
    assert!(no_step_value.get("mode1FixedComponentInventory").is_none());
    assert_eq!(no_step_value["mode1FixedComponentMeasurement"]["hasActualStepSinceConfigOrReset"],false);
    assert!(no_step.len()<=65536);
    physics.sync_bodies(&transforms);physics.step_simulation(1./120.);
    let stepped=physics.probe_frame_json();let stepped_value:Value=serde_json::from_str(&stepped).unwrap();
    assert_eq!(stepped_value["mode1FixedComponentMeasurement"]["hasActualStepSinceConfigOrReset"],true);
    assert!(stepped.len()<=65536);
    std::fs::write(output.with_extension("frame.json"),&stepped).unwrap();
    physics.initialize(&transforms);
    let reset=physics.probe_frame_json();let reset_value:Value=serde_json::from_str(&reset).unwrap();
    assert!(reset_value.get("mode1FixedComponentInventory").is_none(),"Reset sequence0 is not fresh configure0");
    assert_eq!(reset_value["mode1FixedComponentMeasurement"]["hasActualStepSinceConfigOrReset"],false);
    assert!(reset.len()<=65536);
    assert_eq!(reset_value["mode1FixedComponentInventoryFingerprint"],stepped_value["mode1FixedComponentInventoryFingerprint"]);
    std::fs::write(output.with_extension("reset.json"),&reset).unwrap();
    println!("static_utf8_bytes={} normal_frame_utf8_bytes={} reset_utf8_bytes={}; components=8 selected=237 changed=230 original_pairs=619",initial.len(),stepped.len(),reset.len());
}
