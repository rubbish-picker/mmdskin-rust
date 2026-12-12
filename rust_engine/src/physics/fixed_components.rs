//! Equivalent zero-hard-lock tree reparameterization. Bodies and authored
//! exclusion pairs stay unchanged; non-tree and protected edges are retained.
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use glam::Mat4;
use serde_json::{json, Value};
use super::bullet_ffi::{ConstraintConfiguration, ConstraintParameters};
use super::mmd_physics::MMDPhysics;
use super::mmd_rigid_body::PhysicsMode;

#[derive(Clone)]
struct SourceEdge {
    joint: usize,
    a: usize,
    b: usize,
    before: ConstraintConfiguration,
    parameters: ConstraintParameters,
    effective: [usize; 2],
    component: Option<usize>,
    reason: String,
    selected: bool,
    changed: bool,
}

struct Component {
    id: usize,
    root: usize,
    members: Vec<(usize, Mat4)>,
    edges: Vec<usize>,
    status: String,
    reasons: Vec<String>,
}

#[derive(Default)]
pub(super) struct FixedTopology {
    pub inventory: Value,
    pub fingerprint: String,
    components: Vec<Component>,
    edges: Vec<SourceEdge>,
}

fn configuration_json(c: &ConstraintConfiguration, p: &ConstraintParameters) -> Value {
    json!({"linearLower": &c.lower[..3], "linearUpper": &c.upper[..3],
        "angularLower": &c.lower[3..], "angularUpper": &c.upper[3..],
        "springEnabled": c.spring_enabled, "springStiffness": c.stiffness,
        "frameA": c.frame_a.to_cols_array(), "frameB": c.frame_b.to_cols_array(),
        "springDamping": &p.values[..6], "springEquilibrium": &p.values[6..12],
        "storedStopERP": &p.values[12..18], "storedStopCFM": &p.values[18..24],
        "storedNormalCFM": &p.values[24..30], "parameterFlags": p.flags,
        "frameOffset": p.frame_offset, "linearReferenceA": p.linear_reference_a})
}

fn matrix_error(a: Mat4, b: Mat4) -> f32 {
    a.to_cols_array().iter().zip(b.to_cols_array()).map(|(x,y)|(x-y).abs()).fold(0.,f32::max)
}

fn angle_degrees(a: Mat4, b: Mat4) -> f64 {
    let qa=a.to_scale_rotation_translation().1.to_array();
    let qb=b.to_scale_rotation_translation().1.to_array();
    let dot=qa.iter().zip(qb).map(|(x,y)|*x as f64*y as f64).sum::<f64>();
    let na=qa.iter().map(|x|(*x as f64).powi(2)).sum::<f64>().sqrt();
    let nb=qb.iter().map(|x|(*x as f64).powi(2)).sum::<f64>().sqrt();
    2.*(dot.abs()/(na*nb)).clamp(0.,1.).acos().to_degrees()
}

fn percentile95(values: &mut [f64]) -> Option<f64> {
    if values.is_empty() { return None; }
    values.sort_by(f64::total_cmp);
    let at=0.95*(values.len()-1) as f64; let lo=at.floor() as usize; let hi=at.ceil() as usize;
    Some(values[lo]+(values[hi]-values[lo])*(at-lo as f64))
}

impl MMDPhysics {
    pub(super) fn configure_fixed_components(&mut self) {
        if !self.fixed_topology.fingerprint.is_empty() { return; }
        let before_pairs=self.fixed_collision_pairs();
        let original_native:Vec<_>=self.joints.iter().map(|j|j.constraint.as_ref().and_then(|c|
            Some((c.configuration()?,c.parameters()?)))).collect();
        let mut topology=FixedTopology::default();
        let mut protected=Vec::new();
        let mut adjacency=BTreeMap::<usize,Vec<(usize,usize)>>::new();
        for (joint_index,joint) in self.joints.iter().enumerate() {
            let (a,b)=(joint.rigid_body_a_index,joint.rigid_body_b_index);
            let reason=if !matches!(joint.source_kind,0|1) { "unsupported_joint_kind" }
                else if a<0 || b<0 || a as usize>=self.rigid_bodies.len() || b as usize>=self.rigid_bodies.len() { "invalid_body_index" }
                else if a==b { "self_edge_preserved" }
                else if self.rigid_bodies[a as usize].physics_mode!=PhysicsMode::Physics ||
                    self.rigid_bodies[b as usize].physics_mode!=PhysicsMode::Physics { "not_both_mode1" }
                else { "" };
            if !reason.is_empty() {
                protected.push(json!({"sourceJoint":joint.source_index,"originalBodies":[a,b],"reason":reason}));
                continue;
            }
            let Some(native)=&joint.constraint else {
                protected.push(json!({"sourceJoint":joint.source_index,"originalBodies":[a,b],"reason":"missing_native_constraint"})); continue;
            };
            let (Some(configuration),Some(parameters))=(native.configuration(),native.parameters()) else { continue; };
            // Exact equality is intentional. In particular 1e-30 is not zero.
            if configuration.lower.iter().chain(&configuration.upper).any(|x|*x!=0.) {
                protected.push(json!({"sourceJoint":joint.source_index,"originalBodies":[a,b],"reason":"nonzero_lock_limit_or_free_axis"})); continue;
            }
            let edge=topology.edges.len();
            topology.edges.push(SourceEdge { joint:joint_index,a:a as usize,b:b as usize,
                before:configuration,parameters,effective:[a as usize,b as usize],
                component:None,reason:"unclassified".into(),selected:false,changed:false });
            adjacency.entry(a as usize).or_default().push((b as usize,edge));
            adjacency.entry(b as usize).or_default().push((a as usize,edge));
        }
        let mut seen=BTreeSet::new();
        for start in adjacency.keys().copied().collect::<Vec<_>>() {
            if seen.contains(&start) { continue; }
            let mut nodes=BTreeSet::new(); let mut edges=BTreeSet::new(); let mut queue=vec![start];
            while let Some(a)=queue.pop() {
                if !nodes.insert(a) { continue; }
                seen.insert(a);
                for &(b,edge) in &adjacency[&a] { edges.insert(edge); queue.push(b); }
            }
            let id=topology.components.len();
            let root=*nodes.iter().min_by(|&&a,&&b|
                self.rigid_bodies[b].mass.total_cmp(&self.rigid_bodies[a].mass).then(a.cmp(&b))).unwrap();
            let mut reasons=Vec::new();
            if edges.len()+1!=nodes.len() { reasons.push("cycle_or_parallel_edges".to_string()); }
            for &body in &nodes {
                let rb=&self.rigid_bodies[body];
                if rb.bullet_body.is_none() || !rb.mass.is_finite() || rb.mass<=0. ||
                    !rb.initial_transform.is_finite() || (rb.initial_transform.determinant()-1.).abs()>1e-3 {
                    reasons.push(format!("non_dynamic_or_nonrigid_body:{body}"));
                }
            }
            for &edge in &edges {
                let source=&mut topology.edges[edge];source.component=Some(id);
                let world=self.joints[source.joint].source_world_frame;
                let fa=self.rigid_bodies[source.a].initial_transform*source.before.frame_a;
                let fb=self.rigid_bodies[source.b].initial_transform*source.before.frame_b;
                if !world.is_finite() || matrix_error(fa,world)>5e-4 || matrix_error(fb,world)>5e-4 {
                    reasons.push(format!("incompatible_or_driven_rest_frame:{}",self.joints[source.joint].source_index));
                }
                if source.parameters.values.iter().any(|v|!v.is_finite()) ||
                    source.before.stiffness.iter().any(|v|!v.is_finite()) {
                    reasons.push("nonfinite_native_parameters".into());
                }
            }
            // A protected internal nonzero lock excluding rest=0 is incompatible
            // with this fixed manifold. Preserve the whole original component.
            for joint in &self.joints {
                let (a,b)=(joint.rigid_body_a_index,joint.rigid_body_b_index);
                if a<0 || b<0 || a==b || !nodes.contains(&(a as usize)) || !nodes.contains(&(b as usize)) { continue; }
                if let Some(c)=joint.constraint.as_ref().and_then(|c|c.configuration()) {
                    if c.lower.iter().zip(c.upper).any(|(lo,hi)|*lo<=hi && (*lo>0. || hi<0.)) {
                        reasons.push(format!("incompatible_protected_internal_edge:{}",joint.source_index));
                    }
                }
            }
            let root_inverse=self.rigid_bodies[root].initial_transform.inverse();
            let members=nodes.iter().map(|&i|(i,root_inverse*self.rigid_bodies[i].initial_transform)).collect();
            let mut component=Component { id,root,members,edges:edges.iter().copied().collect(),
                status:"rejected".into(),reasons };
            if component.reasons.is_empty() && !self.world.reserve_rebound_guards(edges.len()) {
                component.reasons.push("native_guard_reservation_failed".into());
            }
            if component.reasons.is_empty() {
                let mut parent=BTreeMap::from([(root,root)]);let mut bfs=VecDeque::from([root]);
                let mut plan=Vec::new();
                while let Some(a)=bfs.pop_front() {
                    let mut neighbors=adjacency[&a].clone();
                    neighbors.sort_by_key(|&(b,edge)|(b,self.joints[topology.edges[edge].joint].source_index));
                    for (b,edge) in neighbors {
                        if parent.contains_key(&b) { continue; }
                        parent.insert(b,a);bfs.push_back(b);
                        let source=&topology.edges[edge];
                        if [source.a,source.b]==[root,b] { plan.push((edge,b,None)); continue; }
                        let world=self.joints[source.joint].source_world_frame;
                        let frame_a=self.rigid_bodies[root].initial_transform.inverse()*world;
                        let frame_b=self.rigid_bodies[b].initial_transform.inverse()*world;
                        let prepared=self.joints[source.joint].constraint.as_ref().unwrap().clone_rebound(
                            self.rigid_bodies[root].bullet_body.as_ref().unwrap(),
                            self.rigid_bodies[b].bullet_body.as_ref().unwrap(),frame_a,frame_b);
                        let valid=prepared.as_ref().map(|c| {
                            let cfg=c.configuration().unwrap();
                            cfg.lower==source.before.lower && cfg.upper==source.before.upper &&
                                cfg.stiffness==source.before.stiffness && cfg.spring_enabled==source.before.spring_enabled &&
                                c.parameters().as_ref()==Some(&source.parameters)
                        }).unwrap_or(false);
                        if !valid { component.reasons.push("native_clone_failed_or_parameter_changed".into());break; }
                        plan.push((edge,b,prepared));
                    }
                    if !component.reasons.is_empty() { break; }
                }
                if component.reasons.is_empty() {
                    let mut committed=Vec::new();
                    for (edge,_,prepared) in &mut plan {
                        let Some(prepared)=prepared.take() else { continue; };
                        let joint=topology.edges[*edge].joint;
                        if !self.world.replace_fixed_constraint(self.joints[joint].constraint.as_ref().unwrap(),&prepared) {
                            component.reasons.push("native_replace_failed_rolled_back".into());break;
                        }
                        let old=self.joints[joint].constraint.replace(prepared).unwrap();
                        committed.push((joint,old));
                    }
                    if !component.reasons.is_empty() {
                        for (joint,old) in committed.into_iter().rev() {
                            assert!(self.world.replace_fixed_constraint(self.joints[joint].constraint.as_ref().unwrap(),&old));
                            self.joints[joint].constraint=Some(old);
                        }
                    } else {
                        // Only after the complete transaction succeeds do old
                        // native owners drop. No body or authored pair changes.
                        drop(committed);
                        component.status="reparameterized".into();
                        for (edge,b,_) in plan {
                            let e=&mut topology.edges[edge];e.selected=true;e.effective=[root,b];
                            e.changed=e.effective!=[e.a,e.b];
                            e.reason=if e.changed {"root_star_binding"}else{"already_root_edge"}.into();
                        }
                    }
                }
            }
            if component.status=="rejected" {
                for &edge in &component.edges { topology.edges[edge].reason=component.reasons.join(";"); }
            }
            topology.components.push(component);
        }
        let after_pairs=self.fixed_collision_pairs();
        assert_eq!(before_pairs,after_pairs,"Fixed tree reparameterization changed authored collision exclusions");
        let components:Vec<_>=topology.components.iter().map(|c|json!({
            "componentId":c.id,"rootBody":c.root,"bodyIndices":c.members.iter().map(|(i,_)|*i).collect::<Vec<_>>(),
            "sourceJointIndices":c.edges.iter().map(|&e|self.joints[topology.edges[e].joint].source_index).collect::<Vec<_>>(),
            "status":c.status,"rejectionReasons":c.reasons})).collect();
        let mappings:Vec<_>=topology.edges.iter().map(|e| {
            let joint=&self.joints[e.joint];let native=joint.constraint.as_ref().unwrap();
            json!({"sourceJoint":joint.source_index,"originalBodies":[e.a,e.b],"effectiveBodies":e.effective,
                "componentId":e.component,"eligibleZeroHardLock":true,"selectedByPolicy":e.selected,
                "endpointsChanged":e.changed,"reason":e.reason,
                "originalWorldFrame":joint.source_world_frame.to_cols_array(),
                "nativeBefore":configuration_json(&e.before,&e.parameters),
                "nativeAfter":configuration_json(&native.configuration().unwrap(),&native.parameters().unwrap()),
                "originalCollisionPair":[e.a.min(e.b),e.a.max(e.b)]})
        }).collect();
        let bodies:Vec<_>=self.rigid_bodies.iter().enumerate().map(|(i,b)|json!({
            "body":i,"physicsMode":format!("{:?}",b.physics_mode),"sourceMass":b.mass,
            "sourceGroup":b.group,"sourceMask":b.group_mask,
            "nativeGroupMask":b.bullet_body.as_ref().and_then(|b|b.collision_filter()),
            "initialTransform":b.initial_transform.to_cols_array()})).collect();
        for protected_joint in &mut protected {
            let source=protected_joint["sourceJoint"].as_u64().unwrap() as usize;
            if let Some((index,joint))=self.joints.iter().enumerate().find(|(_,j)|j.source_index==source) {
                if let (Some((before,parameters)),Some(native))=(&original_native[index],&joint.constraint) {
                    let object=protected_joint.as_object_mut().unwrap();
                    object.insert("nativeBefore".into(),configuration_json(before,parameters));
                    object.insert("nativeAfter".into(),configuration_json(&native.configuration().unwrap(),&native.parameters().unwrap()));
                    object.insert("effectiveBodies".into(),json!([joint.rigid_body_a_index,joint.rigid_body_b_index]));
                    object.insert("originalWorldFrame".into(),json!(joint.source_world_frame.to_cols_array()));
                    object.insert("nativeInstantiated".into(),json!(true));
                }
            }
        }
        protected.extend(self.omitted_source_joints.iter().cloned());
        protected.sort_by_key(|j|j["sourceJoint"].as_u64());
        topology.inventory=json!({"version":1,"policy":"complete mode1 exact-six-zero-hard-lock trees; maximum mass then lowest body index root; authored spring values/enables retained; no body merging",
            "components":components,"jointMappings":mappings,"protectedJoints":protected,"bodies":bodies,
            "selectedJointCount":topology.edges.iter().filter(|e|e.selected).count(),
            "sourceJointCount":self.joints.len()+self.omitted_source_joints.len(),
            "nativeInstantiatedJointCount":self.joints.iter().filter(|j|j.constraint.is_some()).count(),
            "legacyUninstantiatedSourceJointCount":self.omitted_source_joints.len(),
            "endpointChangedJointCount":topology.edges.iter().filter(|e|e.changed).count(),
            "originalDistinctNonselfExclusionPairs":before_pairs,"effectiveDistinctNonselfExclusionPairs":after_pairs,
            "addedExclusionPairs":[],"removedExclusionPairs":[],
            "frameConvention":"Bullet left-handed MMD; all matrices column-major; original source frames and same rigid bodies",
            "inventoryGenerationPhase":"mode2 baseline linear-release policy already applied; nativeBefore/After bracket only the mode1 fixed-component transaction",
            "springQualificationEvidence":"btGeneric6DofConstraint hard-limit powered=false; native stiffness0/100000 row equality audit; no source spring flag/value/object dropped"});
        let mut fingerprint=14695981039346656037u64;
        for byte in topology.inventory.to_string().bytes() {fingerprint^=u64::from(byte);fingerprint=fingerprint.wrapping_mul(1099511628211);}
        topology.fingerprint=format!("fnv1a64:{fingerprint:016x}");
        log::info!("Mode1 fixed components: {} components, {} selected joints, {} effective endpoint changes; original pair exclusions preserved",
            topology.components.len(),topology.edges.iter().filter(|e|e.selected).count(),topology.edges.iter().filter(|e|e.changed).count());
        self.fixed_topology=topology;
    }

    fn fixed_collision_pairs(&self) -> Vec<[usize;2]> {
        let mut pairs=Vec::new();
        for a in 0..self.rigid_bodies.len() {
            let Some(body)=&self.rigid_bodies[a].bullet_body else {continue;};
            for b in a+1..self.rigid_bodies.len() {
                if self.rigid_bodies[b].bullet_body.as_ref().map(|other|body.collision_ignored_with(other)).unwrap_or(false) { pairs.push([a,b]); }
            }
        }
        pairs
    }

    pub(super) fn fixed_component_summaries(&self) -> Vec<Value> {
        let solved:Vec<_>=self.rigid_bodies.iter().map(|b|b.bullet_body.as_ref().map(|b|b.get_transform())).collect();
        self.fixed_topology.components.iter().map(|c| {
            let Some(root)=solved[c.root] else { return json!({"componentId":c.id,"available":false,"reason":"missing_root"}); };
            if !root.is_finite() { return json!({"componentId":c.id,"available":false,"reason":"nonfinite_root"}); }
            let mut positions=Vec::new();let mut angles=Vec::new();
            let (mut max_p,mut max_a)=(0f64,0f64);let (mut worst_p,mut worst_a)=(None,None);
            for &(body,relative) in &c.members {
                let Some(actual)=solved[body] else {continue;};
                let expected=root*relative;
                if !actual.is_finite() || !expected.is_finite() { continue; }
                let p=(expected.w_axis.truncate()-actual.w_axis.truncate()).length() as f64;
                let a=angle_degrees(expected,actual);
                if !p.is_finite() || !a.is_finite() { continue; }
                positions.push(p);angles.push(a);
                if worst_p.is_none() || p>max_p {max_p=p;worst_p=Some(body);}
                if worst_a.is_none() || a>max_a {max_a=a;worst_a=Some(body);}
            }
            let (mut max_gap,mut max_joint_angle)=(0f64,0f64);let (mut worst_gap,mut worst_angle)=(None,None);
            for &edge in &c.edges {
                let e=&self.fixed_topology.edges[edge];
                if let (Some(a),Some(b))=(solved[e.a],solved[e.b]) {
                    let a=a*e.before.frame_a;let b=b*e.before.frame_b;
                    if !a.is_finite() || !b.is_finite() { continue; }
                    let gap=(a.w_axis.truncate()-b.w_axis.truncate()).length() as f64;
                    let angle=angle_degrees(a,b);let source=self.joints[e.joint].source_index;
                    if !gap.is_finite() || !angle.is_finite() { continue; }
                    if worst_gap.is_none() || gap>max_gap {max_gap=gap;worst_gap=Some(source);}
                    if worst_angle.is_none() || angle>max_joint_angle {max_joint_angle=angle;worst_angle=Some(source);}
                }
            }
            json!({"componentId":c.id,"status":c.status,"available":positions.len()==c.members.len(),
                "rootBody":c.root,"rootSolvedTransform":root.to_cols_array(),"memberCount":c.members.len(),
                "observedMemberCount":positions.len(),"positionErrorMmdP95":percentile95(&mut positions),
                "positionErrorMmdMax":max_p,"positionWorstBody":worst_p,
                "angleErrorDegreesP95":percentile95(&mut angles),"angleErrorDegreesMax":max_a,"angleWorstBody":worst_a,
                "sourceJointGapMmdMax":max_gap,"sourceJointGapWorstJoint":worst_gap,
                "sourceJointAngleErrorDegreesMax":max_joint_angle,"sourceJointAngleWorstJoint":worst_angle})
        }).collect()
    }
}
