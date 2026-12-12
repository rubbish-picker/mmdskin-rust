/**
 * Bullet3 C Wrapper API
 * 
 * 纯 C 接口封装 Bullet3 核心功能，供 Rust FFI 调用。
 * 仅包含 MMD 物理所需的最小 API 子集。
 */

#ifndef BW_API_H
#define BW_API_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 分配计数器（调试用） ===== */
typedef struct {
    int worlds;
    int shapes;
    int rigid_bodies;
    int constraints;
    int motion_states;
} BW_AllocStats;

/* 获取当前存活的 C++ 对象计数 */
BW_AllocStats bw_get_alloc_stats(void);

/* 不透明指针类型 */
typedef struct BW_World BW_World;
typedef struct BW_Shape BW_Shape;
typedef struct BW_RigidBody BW_RigidBody;
typedef struct BW_Constraint BW_Constraint;

/* Bullet3 激活状态常量 */
#define BW_ACTIVE_TAG 1
#define BW_ISLAND_SLEEPING 2
#define BW_WANTS_DEACTIVATION 3
#define BW_DISABLE_DEACTIVATION 4
#define BW_DISABLE_SIMULATION 5

/* Bullet3 约束参数常量 */
#define BW_CONSTRAINT_STOP_ERP 2
#define BW_CONSTRAINT_STOP_CFM 3

/* ===== 刚体构建信息 ===== */
typedef struct {
    float mass;
    float linear_damping;
    float angular_damping;
    float friction;
    float restitution;
    bool additional_damping;
    bool is_kinematic;
    bool disable_deactivation;
    bool no_contact_response;
    BW_Shape* shape;
    float initial_transform[16]; /* 4x4 列主序 */
} BW_RigidBodyInfo;

/* ===== 物理世界 ===== */
BW_World* bw_world_create(float gravity_x, float gravity_y, float gravity_z);
void bw_world_destroy(BW_World* world);
void bw_world_step(BW_World* world, float dt, int max_substeps, float fixed_dt);
/* Targets are sampled once per caller update; the wrapper owns the only fixed-step accumulator. */
void bw_world_set_kinematic_target(BW_World* world, BW_RigidBody* rb, const float* matrix4x4);
void bw_world_set_animation_reference(BW_World* world, BW_RigidBody* rb, const float* matrix4x4);
void bw_world_get_display_transform(BW_World* world, BW_RigidBody* rb, float* matrix4x4);
bool bw_world_get_display_reference(BW_World* world, BW_RigidBody* rb, float* matrix4x4);
void bw_world_reset_timeline(BW_World* world);
/* Mode2 anchors are animation poses relative to the nearest dynamic ancestor bone,
   or model-space poses when ancestor is null. Offsets are body->bone transforms. */
bool bw_world_configure_mode2(BW_World* world, BW_RigidBody* body, BW_RigidBody* ancestor,
    const float* body_offset_inverse, const float* ancestor_offset_inverse);
void bw_world_set_mode2_animation_pose(BW_World* world, BW_RigidBody* body, const float* relative_pose);
bool bw_world_get_mode2_display_animation_pose(BW_World* world, BW_RigidBody* body, float* relative_pose);
typedef struct {
    float anchor[3];
    float anchor_velocity[3];
    float radius[3];
    float momentum_before[3];
    float momentum_after[3];
    float relative_energy_before;
    float relative_energy_after;
    float position_correction;
    float velocity_residual;
    float velocity_limit_scale;
    int projection_count;
} BW_Mode2State;
bool bw_world_get_mode2_state(BW_World* world, BW_RigidBody* body, BW_Mode2State* state);
void bw_world_set_mode2_velocity_limits(BW_World* world, float relative_linear, float angular);
void bw_world_clear_mode2_helpers(BW_World* world);
typedef struct {
    float point_a[3];
    float point_b[3];
    float target_start[3];
    float target_end[3];
    float target_velocity[3];
    float velocity_error[3];
    float impulse_vector[3];
    float solver_impulse;
    float fixed_dt;
    float velocity_limit_scale;
    int solver_steps;
    int parent_kind; /* 0 dynamic, 1 prescribed static/kinematic, 2 owned no-collision ghost */
} BW_Mode2SolverState;
bool bw_world_get_mode2_solver_state(BW_World* world, BW_RigidBody* body, BW_Mode2SolverState* state);
void bw_world_set_gravity(BW_World* world, float x, float y, float z);
void bw_world_add_rigid_body(BW_World* world, BW_RigidBody* rb, int group, int mask);
void bw_world_remove_rigid_body(BW_World* world, BW_RigidBody* rb);
void bw_world_add_constraint(BW_World* world, BW_Constraint* c, bool disable_collision);
void bw_world_remove_constraint(BW_World* world, BW_Constraint* c);
/* Prepared replacement preserves solver ordering and the ORIGINAL exclusion pair. */
bool bw_world_reserve_rebound_guards(BW_World* world, int extra);
bool bw_world_replace_fixed_constraint(BW_World* world, BW_Constraint* old_constraint, BW_Constraint* prepared);
BW_Constraint* bw_6dof_spring_clone_rebound(BW_Constraint* source, BW_RigidBody* a, BW_RigidBody* b, const float* frame_a, const float* frame_b);
bool bw_6dof_spring_get_parameters(BW_Constraint* c, float* parameters30, int* flags, bool* frame_offset, bool* linear_ref_a);
bool bw_rigid_body_get_filter(BW_RigidBody* body, int* group, int* mask);
bool bw_rigid_body_collision_ignored(BW_RigidBody* a, BW_RigidBody* b);
void bw_world_set_kinematic_filter(BW_World* world, bool enabled);

/* Opt-in QA observation. Fixed capacities apply to one Rust physics update. */
#define BW_PROBE_MAX_CONTACTS 64
typedef struct {
    int substep;
    int body_a;
    int body_b;
    float distance;
    float position_a[3];
    float position_b[3];
    float normal_b[3]; /* Bullet world normal, B -> A */
    float impulse;
} BW_ProbeContact;
typedef struct {
    float requested_delta;
    float fixed_dt;
    float last_substep_dt;
    int max_substeps;
    int requested_steps; /* wrapper accumulator requested count; not the executed-step count */
    int actual_steps; /* counted in the post-substep callback */
    int contact_count;
    int dropped_contacts;
    BW_ProbeContact contacts[BW_PROBE_MAX_CONTACTS];
} BW_ProbeFrame;
bool bw_world_probe_configure(BW_World* world, bool enabled, bool contacts, const int* watched, int count);
void bw_world_probe_begin(BW_World* world, float delta, float fixed_dt, int max_substeps);
bool bw_world_probe_get_frame(BW_World* world, BW_ProbeFrame* frame);
void bw_world_probe_ignore_follow(BW_World* world, const int* indices, int count);
/* Per-world diagnostic override; caller preserves/restores its own base value. */
bool bw_world_get_split_impulse(BW_World* world);
void bw_world_set_split_impulse(BW_World* world, bool enabled);
void bw_rigid_body_set_probe_identity(BW_RigidBody* rb, int pmx_index, bool follows_bone);

/* ===== 碰撞形状 ===== */
BW_Shape* bw_shape_sphere(float radius);
BW_Shape* bw_shape_box(float hx, float hy, float hz);
BW_Shape* bw_shape_capsule(float radius, float height);
void bw_shape_destroy(BW_Shape* shape);

/* ===== 刚体 ===== */
BW_RigidBody* bw_rigid_body_create(const BW_RigidBodyInfo* info);
void bw_rigid_body_destroy(BW_RigidBody* rb);
void bw_rigid_body_get_transform(BW_RigidBody* rb, float* matrix4x4);
void bw_rigid_body_set_transform(BW_RigidBody* rb, const float* matrix4x4);
/* Explicit pose reset: actual body, MotionState, interpolation state, velocities and forces. */
void bw_rigid_body_reset_transform(BW_RigidBody* rb, const float* matrix4x4);
void bw_rigid_body_get_position(BW_RigidBody* rb, float* x, float* y, float* z);
void bw_rigid_body_get_rotation(BW_RigidBody* rb, float* x, float* y, float* z, float* w);
void bw_rigid_body_set_linear_velocity(BW_RigidBody* rb, float x, float y, float z);
void bw_rigid_body_set_angular_velocity(BW_RigidBody* rb, float x, float y, float z);
void bw_rigid_body_get_linear_velocity(BW_RigidBody* rb, float* x, float* y, float* z);
void bw_rigid_body_get_angular_velocity(BW_RigidBody* rb, float* x, float* y, float* z);
void bw_rigid_body_set_damping(BW_RigidBody* rb, float linear, float angular);
void bw_rigid_body_set_friction(BW_RigidBody* rb, float friction);
void bw_rigid_body_set_restitution(BW_RigidBody* rb, float restitution);
void bw_rigid_body_set_activation_state(BW_RigidBody* rb, int state);
void bw_rigid_body_force_activation_state(BW_RigidBody* rb, int state);
void bw_rigid_body_set_kinematic(BW_RigidBody* rb, bool kinematic);
float bw_rigid_body_get_mass(BW_RigidBody* rb);
void bw_rigid_body_clear_forces(BW_RigidBody* rb);
void bw_rigid_body_apply_central_force(BW_RigidBody* rb, float x, float y, float z);

/* ===== 6DOF 弹簧约束 ===== */
BW_Constraint* bw_6dof_spring_create(
    BW_RigidBody* a, BW_RigidBody* b,
    const float* frame_a_4x4, const float* frame_b_4x4,
    bool use_linear_ref_a);
void bw_constraint_destroy(BW_Constraint* c);
void bw_6dof_spring_set_linear_lower_limit(BW_Constraint* c, float x, float y, float z);
void bw_6dof_spring_set_linear_upper_limit(BW_Constraint* c, float x, float y, float z);
void bw_6dof_spring_set_angular_lower_limit(BW_Constraint* c, float x, float y, float z);
void bw_6dof_spring_set_angular_upper_limit(BW_Constraint* c, float x, float y, float z);
void bw_6dof_spring_enable_spring(BW_Constraint* c, int index, bool on);
void bw_6dof_spring_set_stiffness(BW_Constraint* c, int index, float stiffness);
void bw_6dof_spring_set_damping(BW_Constraint* c, int index, float damping);
void bw_6dof_spring_set_equilibrium_point(BW_Constraint* c);
void bw_6dof_spring_set_param(BW_Constraint* c, int param, float value, int axis);
void bw_6dof_spring_use_frame_offset(BW_Constraint* c, bool on);
bool bw_6dof_spring_get_configuration(BW_Constraint* c, float* lower6, float* upper6,
    bool* spring_enabled6, float* stiffness6, float* frame_a16, float* frame_b16);

#ifdef __cplusplus
}
#endif

#endif /* BW_API_H */
