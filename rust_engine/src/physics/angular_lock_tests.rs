//! Runtime-only regression tests for authored zero-width angular limits.
use glam::{Mat4, Quat, Vec3};
use super::bullet_ffi::{BulletConstraint, BulletRigidBody, BulletShape, BulletWorld,
    RigidBodyInfo, BT_CONSTRAINT_STOP_ERP};

struct Rig {
    constraints: Vec<BulletConstraint>,
    bodies: Vec<BulletRigidBody>,
    shapes: Vec<BulletShape>,
    world: BulletWorld,
}
impl Rig {
    fn new() -> Self {
        Self { constraints:vec![],bodies:vec![],shapes:vec![],world:BulletWorld::new(0.,0.,0.).unwrap() }
    }
    fn body(&mut self, shape:BulletShape, pose:Mat4, kinematic:bool, collide:bool)->usize {
        let index=self.bodies.len();
        let body=BulletRigidBody::new(&RigidBodyInfo {mass:1.,linear_damping:0.,angular_damping:0.,
            friction:0.,restitution:0.,additional_damping:false,is_kinematic:kinematic,
            disable_deactivation:true,no_contact_response:!collide,initial_transform:pose},&shape).unwrap();
        body.set_probe_identity(index as i32,kinematic);
        self.world.add_rigid_body(&body,1,if collide {1}else{0});
        self.shapes.push(shape);self.bodies.push(body);index
    }
    fn joint(&mut self,a:usize,b:usize,lower:Vec3,upper:Vec3,springs:bool)->usize {
        let c=BulletConstraint::new_6dof_spring(&self.bodies[a],&self.bodies[b],Mat4::IDENTITY,Mat4::IDENTITY,true).unwrap();
        c.set_linear_lower_limit(1.,1.,1.);c.set_linear_upper_limit(-1.,-1.,-1.);
        c.set_angular_lower_limit(lower.x,lower.y,lower.z);c.set_angular_upper_limit(upper.x,upper.y,upper.z);
        for axis in 0..6 {c.set_stiffness(axis,0.);c.enable_spring(axis,axis>=3 && springs);c.set_param(BT_CONSTRAINT_STOP_ERP,0.475,axis);}
        c.set_equilibrium_point();self.world.add_constraint(&c,true);
        self.constraints.push(c);self.constraints.len()-1
    }
    fn pair(&mut self,springs:bool)->(usize,usize,usize) {
        let a=self.body(BulletShape::sphere(0.2).unwrap(),Mat4::IDENTITY,true,false);
        let b=self.body(BulletShape::sphere(0.2).unwrap(),Mat4::IDENTITY,false,false);
        let c=self.joint(a,b,Vec3::ZERO,Vec3::ZERO,springs);(a,b,c)
    }
    fn step(&self) {self.world.step(1./60.,1,1./60.);}
}
impl Drop for Rig {
    fn drop(&mut self) {
        for c in &self.constraints {self.world.remove_constraint(c);}
        for b in &self.bodies {self.world.remove_rigid_body(b);}
    }
}

#[test]
fn neutral_zero_stiffness_angular_locks_block_velocity_with_spring_flags_on_or_off() {
    for springs in [false,true] {
        let mut rig=Rig::new();let (_,b,c)=rig.pair(springs);
        let before=rig.constraints[c].configuration().unwrap();
        let parameters=rig.constraints[c].parameters().unwrap();
        rig.bodies[b].set_angular_velocity(0.7,-1.1,0.4);rig.step();
        assert!(rig.bodies[b].get_angular_velocity().length()<1e-5,"flags={springs}");
        assert!(rig.bodies[b].get_rotation().to_array()[..3].iter().all(|v|v.abs()<1e-6));
        let after=rig.constraints[c].configuration().unwrap();
        assert_eq!(before.lower,after.lower);assert_eq!(before.upper,after.upper);
        assert_eq!(before.spring_enabled,after.spring_enabled);assert_eq!(before.stiffness,after.stiffness);
        assert_eq!(parameters.values,rig.constraints[c].parameters().unwrap().values);
        assert_eq!(parameters.flags,rig.constraints[c].parameters().unwrap().flags);
    }
}

#[test]
fn free_and_finite_width_angular_axes_remain_unrestricted_at_the_neutral_pose() {
    for springs in [false,true] {
        for (lo,hi) in [(Vec3::ONE,-Vec3::ONE),(-Vec3::splat(0.4),Vec3::splat(0.4)),(Vec3::ZERO,Vec3::splat(0.4))] {
            let mut rig=Rig::new();let (_,b,c)=rig.pair(springs);
            rig.constraints[c].set_angular_lower_limit(lo.x,lo.y,lo.z);
            rig.constraints[c].set_angular_upper_limit(hi.x,hi.y,hi.z);
            let velocity=Vec3::new(0.7,-1.1,0.4);rig.bodies[b].set_angular_velocity(velocity.x,velocity.y,velocity.z);rig.step();
            assert!((rig.bodies[b].get_angular_velocity()-velocity).length()<1e-6,"flags={springs},lo={lo},hi={hi}");
        }
    }
}

#[test]
fn one_authored_locked_axis_does_not_lock_the_two_free_axes() {
    for springs in [false,true] {
        let mut rig=Rig::new();let (_,b,c)=rig.pair(springs);
        rig.constraints[c].set_angular_lower_limit(0.,1.,1.);rig.constraints[c].set_angular_upper_limit(0.,-1.,-1.);
        rig.bodies[b].set_angular_velocity(0.7,-1.1,0.4);rig.step();let omega=rig.bodies[b].get_angular_velocity();
        assert!(omega.x.abs()<1e-6);assert!((omega.y+1.1).abs()<1e-6);assert!((omega.z-0.4).abs()<1e-6);
    }
}

#[test]
fn returning_to_the_locked_target_discards_a_previous_nonzero_limit_error() {
    let mut rig=Rig::new();let (_,b,_)=rig.pair(true);
    rig.bodies[b].reset_transform(Mat4::from_quat(Quat::from_axis_angle(Vec3::new(1.,2.,3.).normalize(),0.01)));
    rig.step(); // cache a real nonzero limit error in all angular motors
    rig.bodies[b].reset_transform(Mat4::IDENTITY);rig.world.reset_timeline();
    rig.bodies[b].set_angular_velocity(0.7,-1.1,0.4);rig.step();
    assert!(rig.bodies[b].get_angular_velocity().length()<1e-5,"cached ERP error must not drive the neutral pose");
}

#[test]
fn nonzero_locked_target_and_nonzero_error_continue_to_correct_toward_the_authored_target() {
    let mut rig=Rig::new();let (_,b,c)=rig.pair(false);
    rig.constraints[c].set_angular_lower_limit(0.2,0.,0.);rig.constraints[c].set_angular_upper_limit(0.2,0.,0.);
    rig.bodies[b].reset_transform(Mat4::from_rotation_x(-0.2));rig.bodies[b].set_angular_velocity(0.7,-1.1,0.4);rig.step();
    assert!(rig.bodies[b].get_angular_velocity().length()<1e-5);
    rig.bodies[b].reset_transform(Mat4::from_rotation_x(-0.201));rig.world.reset_timeline();rig.step();
    let rotation=rig.bodies[b].get_rotation();
    assert!(rotation.angle_between(Quat::from_rotation_x(-0.2))<0.0007);
}

fn contact_torque(locked:bool)->(usize,f32,Vec3) {
    let mut rig=Rig::new();
    let a=rig.body(BulletShape::sphere(0.01).unwrap(),Mat4::IDENTITY,true,false);
    let b=rig.body(BulletShape::r#box(0.5,0.25,0.2).unwrap(),Mat4::IDENTITY,false,true);
    rig.body(BulletShape::sphere(0.2).unwrap(),Mat4::from_translation(Vec3::new(0.69,0.18,0.)),true,true);
    rig.joint(a,b,if locked {Vec3::ZERO}else{Vec3::ONE},if locked {Vec3::ZERO}else{-Vec3::ONE},true);
    assert!(rig.world.configure_probe(true,true,&[b as i32]));
    let mut contacts=0;let mut max_omega=0f32;
    for _ in 0..30 {
        rig.world.begin_probe(1./60.,1./60.,1);rig.step();
        contacts+=rig.world.probe_frame().unwrap().contact_count as usize;
        max_omega=max_omega.max(rig.bodies[b].get_angular_velocity().length());
    }
    (contacts,max_omega,rig.bodies[b].get_position())
}

#[test]
fn feasible_shallow_off_center_contact_can_translate_the_body_without_unlocking_its_angles() {
    let free=contact_torque(false);let locked=contact_torque(true);
    assert!(free.0>0 && locked.0>0,"The contact impulse must actually be exercised");
    assert!(free.1>0.01,"Free-axis control must show off-center contact torque: {free:?}");
    assert!(locked.1<1e-4,"Authored angular lock must resist the same torque: {locked:?}");
    assert!(locked.2.x< -0.005,"Free translation permits nonpenetrating contact response: {locked:?}");
}

#[test]
fn physics_probe_identifies_the_runtime_angular_limit_policy() {
    let mut physics=super::MMDPhysics::new().unwrap();
    physics.configure_probe(r#"{"enabled":true,"watchedBodies":[]}"#).unwrap();
    let frame:serde_json::Value=serde_json::from_str(&physics.probe_frame_json()).unwrap();
    assert_eq!(frame["angularLimitPolicy"],"v6: authored zero-width angular limits stay bilateral at zero error");
}
