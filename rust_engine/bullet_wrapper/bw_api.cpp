/**
 * Bullet3 C Wrapper 实现
 * 
 * 将 Bullet3 C++ API 封装为纯 C 接口，供 Rust FFI 调用。
 */

#include "bw_api.h"

#include <atomic>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <deque>
#include <functional>
#include <utility>
#include <vector>

static_assert(sizeof(BW_ProbeContact) == 56, "ProbeContact Rust/C ABI mismatch");
static_assert(sizeof(BW_ProbeFrame) == 3616, "ProbeFrame Rust/C ABI mismatch");
static_assert(sizeof(BW_Mode2State) == 84, "Mode2State Rust/C ABI mismatch");
static_assert(sizeof(BW_Mode2SolverState) == 104, "Mode2SolverState Rust/C ABI mismatch");

/* 
 * Bullet3 classes override operator new (btAlignedAlloc), 
 * so std::nothrow placement new is not available.
 * On MSVC (/EHsc), use try-catch to handle allocation failure.
 * On other platforms (-fno-exceptions), OOM will abort.
 */
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
  #define BW_TRY try {
  #define BW_CATCH_NULL } catch (...) { return nullptr; }
#else
  #define BW_TRY
  #define BW_CATCH_NULL
#endif

// LinearMath
#include "LinearMath/btDefaultMotionState.h"
#include "LinearMath/btAlignedAllocator.h"

// Collision
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btCapsuleShape.h"
#include "BulletCollision/CollisionShapes/btEmptyShape.h"

// Dynamics
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
#include "BulletDynamics/ConstraintSolver/btGeneric6DofSpringConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPoint2PointConstraint.h"

/* ===== 分配计数器（原子操作，线程安全） ===== */

static std::atomic<int> g_alloc_worlds{0};
static std::atomic<int> g_alloc_shapes{0};
static std::atomic<int> g_alloc_rigid_bodies{0};
static std::atomic<int> g_alloc_constraints{0};
static std::atomic<int> g_alloc_motion_states{0};

BW_AllocStats bw_get_alloc_stats(void) {
    BW_AllocStats s;
    s.worlds        = g_alloc_worlds.load(std::memory_order_relaxed);
    s.shapes        = g_alloc_shapes.load(std::memory_order_relaxed);
    s.rigid_bodies  = g_alloc_rigid_bodies.load(std::memory_order_relaxed);
    s.constraints   = g_alloc_constraints.load(std::memory_order_relaxed);
    s.motion_states = g_alloc_motion_states.load(std::memory_order_relaxed);
    return s;
}

/* ===== 辅助：列主序 float[16] ↔ btTransform ===== */

static btTransform mat4_to_bt(const float* m) {
    // 输入: 列主序 4x4 (OpenGL/glam 格式)
    // m[0..3] = col0, m[4..7] = col1, m[8..11] = col2, m[12..15] = col3
    btMatrix3x3 basis(
        m[0], m[4], m[8],   // row 0
        m[1], m[5], m[9],   // row 1
        m[2], m[6], m[10]   // row 2
    );
    btVector3 origin(m[12], m[13], m[14]);
    return btTransform(basis, origin);
}

static void bt_to_mat4(const btTransform& t, float* m) {
    // 输出: 列主序 4x4
    const btMatrix3x3& b = t.getBasis();
    const btVector3& o = t.getOrigin();
    // col 0
    m[0]  = b[0][0]; m[1]  = b[1][0]; m[2]  = b[2][0]; m[3]  = 0.0f;
    // col 1
    m[4]  = b[0][1]; m[5]  = b[1][1]; m[6]  = b[2][1]; m[7]  = 0.0f;
    // col 2
    m[8]  = b[0][2]; m[9]  = b[1][2]; m[10] = b[2][2]; m[11] = 0.0f;
    // col 3
    m[12] = o[0];    m[13] = o[1];    m[14] = o[2];    m[15] = 1.0f;
}

/* ===== 物理世界 ===== */

// Keep authored group masks. Only two bone-following bodies can skip collision.
struct KinematicDynamicFilter : public btOverlapFilterCallback {
    bool needBroadphaseCollision(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1) const override {
        bool collides = (proxy0->m_collisionFilterGroup & proxy1->m_collisionFilterMask) != 0;
        collides = collides && (proxy1->m_collisionFilterGroup & proxy0->m_collisionFilterMask) != 0;
        if (!collides) return false;

        auto* obj0 = static_cast<btCollisionObject*>(proxy0->m_clientObject);
        auto* obj1 = static_cast<btCollisionObject*>(proxy1->m_clientObject);
        if (!obj0 || !obj1) return true;

        bool k0 = obj0->isKinematicObject();
        bool k1 = obj1->isKinematicObject();
        if (k0 && k1) return false;

        return true;
    }
};

struct BW_ProbeState {
    bool contacts = false;
    int watched[32] = {};
    int watchedCount = 0;
    BW_ProbeFrame frame = {};
};

struct BW_PoseSample {
    double time;
    btTransform pose;
};

class BW_AnchorConstraint : public btPoint2PointConstraint {
public:
    btJointFeedback feedback;
    btVector3 targetStart = btVector3(0,0,0);
    btVector3 targetEnd = btVector3(0,0,0);
    btVector3 extraVelocity = btVector3(0,0,0);
    btVector3 pivotStart = btVector3(0,0,0);
    btVector3 pivotEnd = btVector3(0,0,0);
    bool prescribedParent = false;
    BW_AnchorConstraint(btRigidBody& child, btRigidBody& parent,
        const btVector3& childPivot, const btVector3& parentPivot)
        : btPoint2PointConstraint(child, parent, childPivot, parentPivot) {
        // The principal-axis row basis is equivalent only for an unbounded
        // bilateral pin; never introduce finite axis-wise impulse limits.
        m_setting.m_impulseClamp = 0;
        feedback.m_appliedForceBodyA.setZero(); feedback.m_appliedForceBodyB.setZero();
        feedback.m_appliedTorqueBodyA.setZero(); feedback.m_appliedTorqueBodyB.setZero();
        setJointFeedback(&feedback);
        enableFeedback(true);
    }
    void getInfo2(btConstraintInfo2* info) override {
        btPoint2PointConstraint::getInfo2(info);
        const auto childPoint = m_rbA.getCenterOfMassTransform() * getPivotInA();
        const btScalar erp = (getFlags() & BT_P2P_FLAGS_ERP) ? getParam(BT_CONSTRAINT_ERP) : info->erp;
        btVector3 rhs = (targetStart - childPoint) * (info->fps * erp) + extraVelocity;
        if (prescribedParent) {
            // saveKinematicState has already placed the parent at End. J2
            // subtracts its End point velocity; cancel that contribution so
            // desired point speed is the actual Start->End secant, not secant
            // plus an ERP correction for that same prescribed displacement.
            const auto lever = m_rbB.getCenterOfMassTransform().getBasis() * getPivotInB();
            rhs -= m_rbB.getLinearVelocity() + m_rbB.getAngularVelocity().cross(lever);
        }
        // Express the same three bilateral point rows in the principal basis
        // of J M^-1 J^T. World XYZ rows are strongly coupled when a long
        // pivot lever meets a small rotational inertia: scalar PGS can then
        // balance gravity/contact at a false, persistently displaced anchor.
        // Orthogonal row rotation preserves the pin, ERP and both reactions,
        // while removing that within-pin conditioning from the iteration.
        const auto leverA = m_rbA.getCenterOfMassTransform().getBasis() * getPivotInA();
        const auto leverB = m_rbB.getCenterOfMassTransform().getBasis() * getPivotInB();
        btVector3 angularA[3], angularB[3];
        for (int axis = 0; axis < 3; ++axis) {
            btVector3 unit(0,0,0); unit[axis] = 1;
            angularA[axis] = leverA.cross(unit);
            angularB[axis] = -leverB.cross(unit);
        }
        btMatrix3x3 mobility;
        for (int row=0; row<3; ++row) for (int col=0; col<3; ++col) {
            mobility[row][col] = angularA[row].dot(m_rbA.getInvInertiaTensorWorld()*angularA[col]) +
                angularB[row].dot(m_rbB.getInvInertiaTensorWorld()*angularB[col]) +
                (row==col ? m_rbA.getInvMass()+m_rbB.getInvMass() : btScalar(0));
        }
        btMatrix3x3 basis;
        mobility.diagonalize(basis, btScalar(1e-6), 16);
        // Bullet convertJoint starts non-contact row impulses at zero each
        // substep, so a changing eigenbasis cannot reuse stale row lambdas.
        for (int row = 0; row < 3; ++row) {
            const auto axis = basis.getColumn(row);
            const auto ja = leverA.cross(axis), jb = -leverB.cross(axis);
            for (int col=0; col<3; ++col) {
                const int slot = row*info->rowskip+col;
                info->m_J1linearAxis[slot]=axis[col]; info->m_J2linearAxis[slot]=-axis[col];
                info->m_J1angularAxis[slot]=ja[col]; info->m_J2angularAxis[slot]=jb[col];
            }
            info->m_constraintError[row*info->rowskip] = axis.dot(rhs);
        }
    }
};

struct BW_BodyTrack {
    btRigidBody* body;
    btTransform previousSolved;
    btTransform currentSolved;
    btTransform pendingTarget;
    btTransform pendingReference;
    bool targetPending = false;
    bool referencePending = false;
    std::deque<BW_PoseSample> targets;
    std::deque<BW_PoseSample> references;
    bool mode2 = false;
    btRigidBody* dynamicAncestor = nullptr;
    btTransform bodyOffsetInverse = btTransform::getIdentity();
    btTransform ancestorOffsetInverse = btTransform::getIdentity();
    btTransform pendingAnchor = btTransform::getIdentity();
    bool anchorPending = false;
    std::deque<BW_PoseSample> anchors;
    BW_Mode2State mode2State = {};
    bool mode2StateValid = false;
    BW_AnchorConstraint* anchorConstraint = nullptr;
    btRigidBody* anchorGhost = nullptr;
    btEmptyShape* ghostShape = nullptr;
    BW_Mode2SolverState solverState = {};
    bool solverStateValid = false;
    bool anchorSeeded = false;
};

class BW_DynamicsWorld : public btDiscreteDynamicsWorld {
public:
    using btDiscreteDynamicsWorld::btDiscreteDynamicsWorld;
    bool replaceInOrder(btTypedConstraint* oldConstraint, btTypedConstraint* prepared) {
        const int index = m_constraints.findLinearSearch(oldConstraint);
        if (index == m_constraints.size()) return false;
        oldConstraint->getRigidBodyA().removeConstraintRef(oldConstraint);
        oldConstraint->getRigidBodyB().removeConstraintRef(oldConstraint);
        // Same row-group ordering; never register the new root-leaf as an exclusion.
        m_constraints[index] = prepared;
        return true;
    }
    bool contains(btTypedConstraint* constraint) const {
        return m_constraints.findLinearSearch(constraint) < m_constraints.size();
    }
};

struct BW_ReboundGuard {
    btTypedConstraint* effective;
    btRigidBody* originalA;
    btRigidBody* originalB;
};

struct BW_World {
    btDefaultCollisionConfiguration* config;
    btCollisionDispatcher* dispatcher;
    btDbvtBroadphase* broadphase;
    btSequentialImpulseConstraintSolver* solver;
    btDiscreteDynamicsWorld* world;
    KinematicDynamicFilter* kinematicFilter;
    BW_ProbeState* probe = nullptr;
    // Only explicit experiment requests populate this list. Authored exclusions are untouched.
    std::vector<std::pair<btCollisionObject*, btCollisionObject*>> probeIgnoredPairs;
    std::vector<BW_BodyTrack> tracks;
    double renderTime = 0.0;
    double residual = 0.0;
    double fixedStep = 0.0;
    std::vector<size_t> mode2Order;
    bool mode2OrderDirty = false;
    btScalar mode2MaxRelativeLinear = 20;
    btScalar mode2MaxAngular = 20;
    std::vector<BW_ReboundGuard> reboundGuards;
};

static void release_rebound_guards(BW_World* w, btRigidBody* removingBody = nullptr,
    btTypedConstraint* removingConstraint = nullptr) {
    auto& guards = w->reboundGuards;
    for (auto it=guards.begin(); it!=guards.end();) {
        if ((!removingBody && !removingConstraint) || it->originalA==removingBody ||
            it->originalB==removingBody || it->effective==removingConstraint) {
            // Bullet's ignore array stores one entry per owner, including
            // duplicate authored joints and overlapping probe references.
            it->originalA->setIgnoreCollisionCheck(it->originalB, false);
            it->originalB->setIgnoreCollisionCheck(it->originalA, false);
            it=guards.erase(it);
        } else ++it;
    }
}

static btTransform interpolate_pose(const btTransform& a, const btTransform& b, btScalar alpha) {
    return btTransform(a.getRotation().slerp(b.getRotation(), alpha).normalized(),
                       a.getOrigin().lerp(b.getOrigin(), alpha));
}

static BW_BodyTrack* body_track(BW_World* w, btRigidBody* body) {
    for (auto& track : w->tracks) if (track.body == body) return &track;
    return nullptr;
}

static btTransform sample_pose(const std::deque<BW_PoseSample>& samples, double time) {
    if (time <= samples.front().time) return samples.front().pose;
    for (size_t i = 1; i < samples.size(); ++i) {
        if (time <= samples[i].time) {
            const auto& a = samples[i - 1]; const auto& b = samples[i];
            const double span = b.time - a.time;
            const btScalar alpha = span > 0.0 ? static_cast<btScalar>((time - a.time) / span) : btScalar(1);
            return interpolate_pose(a.pose, b.pose, alpha);
        }
    }
    return samples.back().pose;
}

static void append_sample(std::deque<BW_PoseSample>& samples, double time, const btTransform& pose) {
    if (!samples.empty() && samples.back().time == time) samples.back().pose = pose;
    else samples.push_back({time, pose});
}

static void prune_samples(std::deque<BW_PoseSample>& samples, double oldestRequired) {
    while (samples.size() > 2 && samples[1].time <= oldestRequired) samples.pop_front();
}

static void update_mode2_order(BW_World* w) {
    if (!w->mode2OrderDirty) return;
    w->mode2Order.clear();
    for (size_t i = 0; i < w->tracks.size(); ++i) if (w->tracks[i].mode2) w->mode2Order.push_back(i);
    auto depth = [w](size_t index) {
        size_t result = 0;
        auto* ancestor = w->tracks[index].dynamicAncestor;
        while (ancestor && result < w->tracks.size()) {
            auto* parent = body_track(w, ancestor);
            if (!parent || !parent->mode2) break;
            ++result; ancestor = parent->dynamicAncestor;
        }
        return result;
    };
    std::stable_sort(w->mode2Order.begin(), w->mode2Order.end(),
        [&depth](size_t a, size_t b) { return depth(a) < depth(b); });
    w->mode2OrderDirty = false;
}

static void destroy_mode2_helpers(BW_World* w) {
    for (auto& track : w->tracks) {
        if (track.anchorConstraint) {
            w->world->removeConstraint(track.anchorConstraint);
            delete track.anchorConstraint; track.anchorConstraint = nullptr;
            g_alloc_constraints.fetch_sub(1, std::memory_order_relaxed);
        }
        if (track.anchorGhost) {
            w->world->removeRigidBody(track.anchorGhost);
            if (track.anchorGhost->getMotionState()) {
                delete track.anchorGhost->getMotionState();
                g_alloc_motion_states.fetch_sub(1, std::memory_order_relaxed);
            }
            delete track.anchorGhost; track.anchorGhost = nullptr;
            g_alloc_rigid_bodies.fetch_sub(1, std::memory_order_relaxed);
        }
        if (track.ghostShape) {
            delete track.ghostShape; track.ghostShape = nullptr;
            g_alloc_shapes.fetch_sub(1, std::memory_order_relaxed);
        }
        track.anchorSeeded = false; track.solverStateValid = false;
    }
}

static void seed_mode2_anchor(BW_World* w, BW_BodyTrack& track, const btTransform& animated) {
    if (!track.anchorConstraint) return;
    if (track.anchorGhost) {
        const btTransform pose(btQuaternion::getIdentity(), animated.getOrigin());
        float matrix[16]; bt_to_mat4(pose, matrix);
        bw_rigid_body_reset_transform(reinterpret_cast<BW_RigidBody*>(track.anchorGhost), matrix);
        w->world->updateSingleAabb(track.anchorGhost);
        track.anchorConstraint->setPivotB(btVector3(0,0,0));
    } else {
        track.anchorConstraint->setPivotB(track.ancestorOffsetInverse * animated.getOrigin());
    }
    track.anchorConstraint->extraVelocity.setZero();
    track.anchorConstraint->internalSetAppliedImpulse(0);
    track.anchorConstraint->feedback.m_appliedForceBodyA.setZero();
    track.anchorConstraint->feedback.m_appliedForceBodyB.setZero();
    track.anchorConstraint->feedback.m_appliedTorqueBodyA.setZero();
    track.anchorConstraint->feedback.m_appliedTorqueBodyB.setZero();
    track.anchorConstraint->pivotStart = track.anchorConstraint->pivotEnd = track.anchorConstraint->getPivotInB();
    const auto pointA = track.body->getWorldTransform() * track.anchorConstraint->getPivotInA();
    auto* parent = track.dynamicAncestor ? track.dynamicAncestor : track.anchorGhost;
    const auto pointB = parent->getWorldTransform() * track.anchorConstraint->getPivotInB();
    track.anchorConstraint->targetStart = track.anchorConstraint->targetEnd = pointB;
    track.solverState = BW_Mode2SolverState{};
    for (int axis=0;axis<3;++axis) {
        track.solverState.point_a[axis]=pointA[axis]; track.solverState.point_b[axis]=pointB[axis];
        track.solverState.target_start[axis]=track.solverState.target_end[axis]=pointB[axis];
    }
    track.solverState.velocity_limit_scale=1;
    track.solverState.parent_kind=track.anchorGhost ? 2 : (parent->isStaticOrKinematicObject() ? 1 : 0);
    track.anchorSeeded = true; track.solverStateValid = true;
}

static void prepare_mode2_anchors(BW_World* w, double startTime, double endTime, double h) {
    update_mode2_order(w);
    for (size_t index : w->mode2Order) {
        auto& track = w->tracks[index];
        if (!track.anchorConstraint || track.anchors.empty()) continue;
        const auto start = sample_pose(track.anchors, startTime);
        const auto end = sample_pose(track.anchors, endTime);
        if (!track.anchorSeeded) seed_mode2_anchor(w, track, start);
        auto* pin = track.anchorConstraint;
        auto* parent = track.dynamicAncestor ? track.dynamicAncestor : track.anchorGhost;
        if (track.anchorGhost) {
            pin->pivotStart = pin->pivotEnd = btVector3(0,0,0);
            pin->targetStart = start.getOrigin(); pin->targetEnd = end.getOrigin();
            track.anchorGhost->getMotionState()->setWorldTransform(btTransform(btQuaternion::getIdentity(), end.getOrigin()));
        } else {
            pin->pivotStart = track.ancestorOffsetInverse * start.getOrigin();
            pin->pivotEnd = track.ancestorOffsetInverse * end.getOrigin();
            btTransform parentStart = parent->getWorldTransform(), parentEnd = parentStart;
            if (parent->isStaticOrKinematicObject()) {
                auto* parentTrack = body_track(w, parent);
                if (parentTrack && !parentTrack->targets.empty()) {
                    parentStart = sample_pose(parentTrack->targets, startTime);
                    parentEnd = sample_pose(parentTrack->targets, endTime);
                }
            }
            pin->targetStart = parentStart * pin->pivotStart;
            pin->targetEnd = parentEnd * pin->pivotEnd;
        }
        pin->prescribedParent = parent->isStaticOrKinematicObject();
        if (pin->prescribedParent) {
            pin->setPivotB(pin->pivotEnd);
            pin->extraVelocity = (pin->targetEnd - pin->targetStart) / static_cast<btScalar>(h);
        } else {
            pin->setPivotB(pin->pivotStart);
            pin->extraVelocity = parent->getWorldTransform().getBasis() *
                ((pin->pivotEnd-pin->pivotStart) / static_cast<btScalar>(h));
        }
    }
}

static void finish_mode2_anchors(BW_World* w, double h) {
    for (size_t index : w->mode2Order) {
        auto& track = w->tracks[index]; auto* pin = track.anchorConstraint;
        if (!pin || !track.anchorSeeded) continue;
        auto* body = track.body;
        auto* parent = track.dynamicAncestor ? track.dynamicAncestor : track.anchorGhost;
        // Updating a local target after integration changes no body state.
        pin->setPivotB(pin->pivotEnd);
        const auto pointA = body->getWorldTransform() * pin->getPivotInA();
        const auto pointB = parent->getWorldTransform() * pin->getPivotInB();
        const auto parentLever = parent->getWorldTransform().getBasis() * pin->getPivotInB();
        const auto localVelocity = parent->getWorldTransform().getBasis() *
            ((pin->pivotEnd-pin->pivotStart) / static_cast<btScalar>(h));
        const auto targetVelocity = pin->prescribedParent ? pin->extraVelocity :
            parent->getLinearVelocity() + parent->getAngularVelocity().cross(parentLever) + localVelocity;
        const auto radius = body->getWorldTransform().getOrigin() - pointA;
        const auto oldOmega = body->getAngularVelocity();
        const auto pointResidual = body->getLinearVelocity() - targetVelocity - oldOmega.cross(radius);
        btScalar limitScale = 1;
        const auto angularSpeed = oldOmega.length(), tangentSpeed = oldOmega.cross(radius).length();
        if (angularSpeed > w->mode2MaxAngular) limitScale = w->mode2MaxAngular/angularSpeed;
        if (tangentSpeed > w->mode2MaxRelativeLinear) limitScale = btMin(limitScale, w->mode2MaxRelativeLinear/tangentSpeed);
        if (limitScale < 1) {
            const auto omega = oldOmega * limitScale;
            body->setAngularVelocity(omega);
            body->setLinearVelocity(targetVelocity + omega.cross(radius) + pointResidual);
        }
        const auto pointVelocity = body->getLinearVelocity() + body->getAngularVelocity().cross(-radius);
        const auto velocityError = pointVelocity-targetVelocity;
        auto& state = track.solverState;
        for (int axis=0; axis<3; ++axis) {
            state.point_a[axis]=pointA[axis]; state.point_b[axis]=pointB[axis];
            state.target_start[axis]=pin->targetStart[axis];
            state.target_end[axis]=(pin->prescribedParent ? pin->targetEnd : pointB)[axis];
            state.target_velocity[axis]=targetVelocity[axis]; state.velocity_error[axis]=velocityError[axis];
            state.impulse_vector[axis]=pin->feedback.m_appliedForceBodyA[axis] * static_cast<btScalar>(h);
        }
        state.solver_impulse=pin->getAppliedImpulse(); state.fixed_dt=static_cast<float>(h);
        state.velocity_limit_scale=limitScale; ++state.solver_steps;
        state.parent_kind=track.anchorGhost ? 2 : (pin->prescribedParent ? 1 : 0);
        track.solverStateValid=true;
    }
}

static bool probe_watches(const BW_ProbeState* probe, int index) {
    for (int i = 0; i < probe->watchedCount; ++i) if (probe->watched[i] == index) return true;
    return false;
}

static void probe_post_substep(btDynamicsWorld* world, btScalar dt) {
    auto* wrapper = static_cast<BW_World*>(world->getWorldUserInfo());
    if (!wrapper || !wrapper->probe) return;
    auto* probe = wrapper->probe;
    auto& frame = probe->frame;
    ++frame.actual_steps;
    frame.last_substep_dt = static_cast<float>(dt);
    if (!probe->contacts) return;
    for (int i = 0; i < wrapper->dispatcher->getNumManifolds(); ++i) {
        auto* manifold = wrapper->dispatcher->getManifoldByIndexInternal(i);
        int a = manifold->getBody0()->getUserIndex();
        int b = manifold->getBody1()->getUserIndex();
        if (!probe_watches(probe, a) && !probe_watches(probe, b)) continue;
        for (int j = 0; j < manifold->getNumContacts(); ++j) {
            if (frame.contact_count == BW_PROBE_MAX_CONTACTS) { ++frame.dropped_contacts; continue; }
            const auto& point = manifold->getContactPoint(j);
            auto& out = frame.contacts[frame.contact_count++];
            out.substep = frame.actual_steps;
            out.body_a = a; out.body_b = b;
            out.distance = static_cast<float>(point.getDistance());
            out.impulse = static_cast<float>(point.getAppliedImpulse());
            for (int axis = 0; axis < 3; ++axis) {
                out.position_a[axis] = static_cast<float>(point.getPositionWorldOnA()[axis]);
                out.position_b[axis] = static_cast<float>(point.getPositionWorldOnB()[axis]);
                out.normal_b[axis] = static_cast<float>(point.m_normalWorldOnB[axis]);
            }
        }
    }
}

BW_World* bw_world_create(float gravity_x, float gravity_y, float gravity_z) {
    BW_TRY
    BW_World* w = new BW_World();
    w->config     = new btDefaultCollisionConfiguration();
    w->dispatcher = new btCollisionDispatcher(w->config);
    w->broadphase = new btDbvtBroadphase();
    w->solver     = new btSequentialImpulseConstraintSolver();
    w->world      = new BW_DynamicsWorld(
        w->dispatcher, w->broadphase, w->solver, w->config);
    // Dense PMX cloth rigs need more iterations than Bullet's ten-step default.
    w->world->getSolverInfo().m_numIterations = 60;
    w->world->getSolverInfo().m_splitImpulse = true;
    w->world->setGravity(btVector3(gravity_x, gravity_y, gravity_z));
    w->kinematicFilter = nullptr;
    g_alloc_worlds.fetch_add(1, std::memory_order_relaxed);
    return w;
    BW_CATCH_NULL
}

bool bw_world_get_split_impulse(BW_World* w) {
    return w && w->world->getSolverInfo().m_splitImpulse;
}

void bw_world_set_split_impulse(BW_World* w, bool enabled) {
    if (w) w->world->getSolverInfo().m_splitImpulse = enabled;
}

void bw_world_destroy(BW_World* w) {
    if (!w) return;
    release_rebound_guards(w);
    destroy_mode2_helpers(w);
    delete w->kinematicFilter;
    delete w->probe;
    delete w->world;
    delete w->solver;
    delete w->broadphase;
    delete w->dispatcher;
    delete w->config;
    delete w;
    g_alloc_worlds.fetch_sub(1, std::memory_order_relaxed);
}

void bw_world_step(BW_World* w, float dt, int max_substeps, float fixed_dt) {
    if (!w) return;
    if (!std::isfinite(dt) || dt < 0 || !std::isfinite(fixed_dt) || fixed_dt <= 0) return;
    const double h = fixed_dt;
    // Cadence changes are explicit time-boundary changes, not a second accumulator.
    if (w->fixedStep != 0.0 && std::abs(w->fixedStep - h) > 1e-9) {
        w->residual = 0.0;
        for (auto& track : w->tracks) track.previousSolved = track.currentSolved;
    }
    w->fixedStep = h;
    const double endTime = w->renderTime + static_cast<double>(dt);
    for (auto& track : w->tracks) {
        track.mode2State.projection_count = 0;
        track.solverState.solver_steps = 0;
        if (track.body->isKinematicObject()) {
            const btTransform target = track.targetPending ? track.pendingTarget :
                (track.targets.empty() ? track.body->getWorldTransform() : track.targets.back().pose);
            append_sample(track.targets, endTime, target);
            track.targetPending = false;
        }
        if (track.referencePending) {
            // The first reference belongs to this frame's input pose; no artificial
            // rest-pose rotation is introduced before that first real input.
            if (track.references.empty()) append_sample(track.references, w->renderTime, track.pendingReference);
            append_sample(track.references, endTime, track.pendingReference);
            track.referencePending = false;
        }
        if (track.anchorPending) {
            if (track.anchors.empty()) append_sample(track.anchors, w->renderTime, track.pendingAnchor);
            append_sample(track.anchors, endTime, track.pendingAnchor);
            track.anchorPending = false;
        }
    }
    w->renderTime = endTime;
    w->residual += static_cast<double>(dt);
    const int requested = static_cast<int>(std::floor((w->residual + 1e-9) / h));
    const int count = std::min(requested, std::max(0, max_substeps));
    w->residual = std::max(0.0, w->residual - static_cast<double>(requested) * h);
    if (w->probe) w->probe->frame.requested_steps = requested;
    const double startTime = endTime - w->residual - count * h;
    if (requested > count) {
        // Discard old catch-up time explicitly. Reseed kinematic velocity history
        // at the retained window's start, rather than dividing a skipped jump by h.
        for (auto& track : w->tracks) {
            track.previousSolved = track.currentSolved = track.body->getWorldTransform();
            if (track.body->isKinematicObject() && !track.targets.empty()) {
                const auto startPose = sample_pose(track.targets, startTime);
                track.body->setWorldTransform(startPose);
                track.body->setInterpolationWorldTransform(startPose);
                track.body->getMotionState()->setWorldTransform(startPose);
            }
        }
    }
    for (int step = 0; step < count; ++step) {
        const double time = startTime + (step + 1) * h;
        prepare_mode2_anchors(w, time - h, time, h);
        for (auto& track : w->tracks) {
            track.previousSolved = track.body->getWorldTransform();
            if (track.body->isKinematicObject() && !track.targets.empty()) {
                track.body->getMotionState()->setWorldTransform(sample_pose(track.targets, time));
            }
        }
        // maxSubSteps=0 means exactly one step of h. Bullet has no accumulating
        // remainder here; saveKinematicState computes each substep's true velocity.
        w->world->stepSimulation(fixed_dt, 0, fixed_dt);
        finish_mode2_anchors(w, h);
        for (auto& track : w->tracks) track.currentSolved = track.body->getWorldTransform();
    }
    const double oldest = endTime - w->residual - h;
    for (auto& track : w->tracks) {
        prune_samples(track.targets, oldest);
        prune_samples(track.references, oldest);
        prune_samples(track.anchors, oldest);
    }
}

void bw_world_set_kinematic_target(BW_World* w, BW_RigidBody* rb, const float* matrix) {
    if (!w || !rb || !matrix) return;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        track->pendingTarget = mat4_to_bt(matrix); track->targetPending = true;
    }
}

void bw_world_set_animation_reference(BW_World* w, BW_RigidBody* rb, const float* matrix) {
    if (!w || !rb || !matrix) return;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        track->pendingReference = mat4_to_bt(matrix); track->referencePending = true;
        if (track->references.empty()) append_sample(track->references, w->renderTime, track->pendingReference);
    }
}

void bw_world_get_display_transform(BW_World* w, BW_RigidBody* rb, float* matrix) {
    if (!w || !rb || !matrix) return;
    auto* body = reinterpret_cast<btRigidBody*>(rb);
    if (auto* track = body_track(w, body)) {
        const btScalar alpha = w->fixedStep > 0.0 ?
            static_cast<btScalar>(std::max(0.0, std::min(1.0, w->residual / w->fixedStep))) : btScalar(1);
        bt_to_mat4(interpolate_pose(track->previousSolved, track->currentSolved, alpha), matrix);
    } else bt_to_mat4(body->getWorldTransform(), matrix);
}

bool bw_world_get_display_reference(BW_World* w, BW_RigidBody* rb, float* matrix) {
    if (!w || !rb || !matrix) return false;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        if (track->references.empty()) return false;
        bt_to_mat4(sample_pose(track->references, w->renderTime - w->fixedStep), matrix);
        return true;
    }
    return false;
}

void bw_world_reset_timeline(BW_World* w) {
    if (!w) return;
    w->renderTime = 0.0; w->residual = 0.0; w->fixedStep = 0.0;
    for (auto& track : w->tracks) {
        track.previousSolved = track.currentSolved = track.body->getWorldTransform();
        track.targets.clear(); track.references.clear();
        track.anchors.clear(); track.anchorPending = false;
        track.mode2State = BW_Mode2State{}; track.mode2StateValid = false;
        track.solverState = BW_Mode2SolverState{}; track.solverStateValid = false;
        track.anchorSeeded = false;
        if (track.anchorConstraint) {
            track.anchorConstraint->extraVelocity.setZero();
            track.anchorConstraint->internalSetAppliedImpulse(0);
        }
        track.targetPending = false; track.referencePending = false;
        if (track.body->isKinematicObject()) append_sample(track.targets, 0.0, track.currentSolved);
        if (track.body->getBroadphaseHandle()) {
            w->world->getPairCache()->cleanProxyFromPairs(track.body->getBroadphaseHandle(), w->dispatcher);
        }
        w->world->updateSingleAabb(track.body);
    }
    w->solver->reset();
    if (w->probe) w->probe->frame = BW_ProbeFrame{};
}

bool bw_world_configure_mode2(BW_World* w, BW_RigidBody* rb, BW_RigidBody* ancestor,
    const float* bodyOffsetInverse, const float* ancestorOffsetInverse) {
    if (!w || !rb || !bodyOffsetInverse || !ancestorOffsetInverse || rb == ancestor) return false;
    auto* body = reinterpret_cast<btRigidBody*>(rb);
    auto* parent = reinterpret_cast<btRigidBody*>(ancestor);
    auto* track = body_track(w, body);
    if (!track || (parent && !body_track(w, parent))) return false;
    if (track->anchorConstraint && track->dynamicAncestor != parent) return false;
    // Reject cycles rather than silently selecting a different physical parent.
    auto* next = parent;
    for (size_t depth = 0; next && depth <= w->tracks.size(); ++depth) {
        if (next == body || depth == w->tracks.size()) return false;
        auto* entry = body_track(w, next);
        next = entry && entry->mode2 ? entry->dynamicAncestor : nullptr;
    }
    track->mode2 = true; track->dynamicAncestor = parent;
    track->bodyOffsetInverse = mat4_to_bt(bodyOffsetInverse);
    track->ancestorOffsetInverse = mat4_to_bt(ancestorOffsetInverse);
    if (track->anchorConstraint) return true;
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
    try {
#endif
    btRigidBody* parentBody = parent;
    if (!parentBody) {
        track->ghostShape = new btEmptyShape();
        g_alloc_shapes.fetch_add(1, std::memory_order_relaxed);
        track->anchorGhost = new btRigidBody(0, nullptr, track->ghostShape);
        g_alloc_rigid_bodies.fetch_add(1, std::memory_order_relaxed);
        track->anchorGhost->setMotionState(new btDefaultMotionState());
        g_alloc_motion_states.fetch_add(1, std::memory_order_relaxed);
        track->anchorGhost->setCollisionFlags(track->anchorGhost->getCollisionFlags() |
            btCollisionObject::CF_KINEMATIC_OBJECT | btCollisionObject::CF_NO_CONTACT_RESPONSE);
        track->anchorGhost->setActivationState(DISABLE_DEACTIVATION);
        w->world->addRigidBody(track->anchorGhost, 0, 0);
        parentBody = track->anchorGhost;
    }
    const auto childPoint = body->getWorldTransform() * track->bodyOffsetInverse.getOrigin();
    track->anchorConstraint = new BW_AnchorConstraint(*body, *parentBody,
        track->bodyOffsetInverse.getOrigin(), parentBody->getWorldTransform().inverse() * childPoint);
    g_alloc_constraints.fetch_add(1, std::memory_order_relaxed);
    // A runtime helper must not invent new collision exclusions.
    w->world->addConstraint(track->anchorConstraint, false);
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
    } catch (...) { return false; }
#endif
    w->mode2OrderDirty = true;
    return true;
}

void bw_world_set_mode2_animation_pose(BW_World* w, BW_RigidBody* rb, const float* relativePose) {
    if (!w || !rb || !relativePose) return;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        track->pendingAnchor = mat4_to_bt(relativePose); track->anchorPending = true;
        if (track->anchors.empty()) append_sample(track->anchors, w->renderTime, track->pendingAnchor);
        if (!track->anchorSeeded && w->fixedStep == 0.0) seed_mode2_anchor(w, *track, track->pendingAnchor);
    }
}

bool bw_world_get_mode2_display_animation_pose(BW_World* w, BW_RigidBody* rb, float* relativePose) {
    if (!w || !rb || !relativePose) return false;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        if (track->anchors.empty()) return false;
        bt_to_mat4(sample_pose(track->anchors, w->renderTime - w->fixedStep), relativePose);
        return true;
    }
    return false;
}

bool bw_world_get_mode2_state(BW_World* w, BW_RigidBody* rb, BW_Mode2State* state) {
    if (!w || !rb || !state) return false;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        if (!track->mode2StateValid) return false;
        *state = track->mode2State; return true;
    }
    return false;
}

void bw_world_set_mode2_velocity_limits(BW_World* w, float relativeLinear, float angular) {
    if (!w || !std::isfinite(relativeLinear) || !std::isfinite(angular)) return;
    w->mode2MaxRelativeLinear = btMax(btScalar(0), btScalar(relativeLinear));
    w->mode2MaxAngular = btMax(btScalar(0), btScalar(angular));
}

void bw_world_clear_mode2_helpers(BW_World* w) {
    if (w) destroy_mode2_helpers(w);
}

bool bw_world_get_mode2_solver_state(BW_World* w, BW_RigidBody* rb, BW_Mode2SolverState* state) {
    if (!w || !rb || !state) return false;
    if (auto* track = body_track(w, reinterpret_cast<btRigidBody*>(rb))) {
        if (!track->solverStateValid) return false;
        *state=track->solverState; return true;
    }
    return false;
}

bool bw_world_probe_configure(BW_World* w, bool enabled, bool contacts, const int* watched, int count) {
    if (!w || count < 0 || count > 32 || (count && !watched)) return false;
    if (!enabled) {
        if (w->probe) {
            w->world->setInternalTickCallback(nullptr, nullptr, false);
            delete w->probe; w->probe = nullptr;
        }
        return true;
    }
    BW_TRY
    if (!w->probe) w->probe = new BW_ProbeState();
    w->probe->contacts = contacts;
    w->probe->watchedCount = count;
    for (int i = 0; i < count; ++i) w->probe->watched[i] = watched[i];
    w->probe->frame = BW_ProbeFrame{};
    w->world->setInternalTickCallback(probe_post_substep, w, false);
    return true;
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
    } catch (...) { return false; }
#endif
}

void bw_world_probe_begin(BW_World* w, float delta, float fixed_dt, int max_substeps) {
    if (!w || !w->probe) return;
    w->probe->frame = BW_ProbeFrame{};
    w->probe->frame.requested_delta = delta;
    w->probe->frame.fixed_dt = fixed_dt;
    w->probe->frame.max_substeps = max_substeps;
}

bool bw_world_probe_get_frame(BW_World* w, BW_ProbeFrame* frame) {
    if (!w || !w->probe || !frame) return false;
    *frame = w->probe->frame;
    return true;
}

void bw_rigid_body_set_probe_identity(BW_RigidBody* rb, int pmx_index, bool follows_bone) {
    if (!rb) return;
    auto* body = reinterpret_cast<btRigidBody*>(rb);
    body->setUserIndex(pmx_index);
    body->setUserIndex2(follows_bone ? 1 : 0);
}

void bw_world_probe_ignore_follow(BW_World* w, const int* indices, int count) {
    if (!w || count < 0 || count > 32 || (count && !indices)) return;
    // Baseline's empty request does not touch collision checks or broadphase caches.
    if (w->probeIgnoredPairs.empty() && count == 0) return;
    std::vector<btCollisionObject*> refresh;
    for (auto pair : w->probeIgnoredPairs) {
        pair.first->setIgnoreCollisionCheck(pair.second, false);
        pair.second->setIgnoreCollisionCheck(pair.first, false);
        refresh.push_back(pair.first);
    }
    w->probeIgnoredPairs.clear();
    auto& bodies = w->world->getCollisionObjectArray();
    for (int i = 0; i < bodies.size(); ++i) {
        auto* target = bodies[i];
        bool selected = false;
        for (int j = 0; j < count; ++j) if (target->getUserIndex() == indices[j]) selected = true;
        if (!selected) continue;
        for (int j = 0; j < bodies.size(); ++j) {
            auto* follow = bodies[j];
            if (target == follow || follow->getUserIndex2() != 1) continue;
            // Own exactly one reference even when an authored joint already
            // excludes this pair. Closing/reconfiguring the probe then removes
            // only this reference; authored and rebound references survive.
            target->setIgnoreCollisionCheck(follow, true);
            follow->setIgnoreCollisionCheck(target, true);
            w->probeIgnoredPairs.emplace_back(target, follow);
        }
        refresh.push_back(target);
    }
    std::sort(refresh.begin(), refresh.end(), std::less<btCollisionObject*>());
    refresh.erase(std::unique(refresh.begin(), refresh.end()), refresh.end());
    // Clear pre-existing contact algorithms only when the explicit experiment changed exclusions.
    for (auto* body : refresh) if (body->getBroadphaseHandle()) w->world->refreshBroadphaseProxy(body);
}

void bw_world_set_gravity(BW_World* w, float x, float y, float z) {
    if (!w) return;
    w->world->setGravity(btVector3(x, y, z));
}

void bw_world_add_rigid_body(BW_World* w, BW_RigidBody* rb, int group, int mask) {
    if (!w || !rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    w->world->addRigidBody(body, (short)group, (short)mask);
    BW_BodyTrack track;
    track.body = body;
    track.previousSolved = track.currentSolved = body->getWorldTransform();
    if (body->isKinematicObject()) append_sample(track.targets, w->renderTime, track.currentSolved);
    w->tracks.push_back(std::move(track));
    w->mode2OrderDirty = true;
}

void bw_world_remove_rigid_body(BW_World* w, BW_RigidBody* rb) {
    if (!w || !rb) return;
    destroy_mode2_helpers(w);
    btRigidBody* body = (btRigidBody*)rb;
    release_rebound_guards(w, body);
    for(auto it=w->probeIgnoredPairs.begin();it!=w->probeIgnoredPairs.end();) {
        if(it->first==body || it->second==body) {
            it->first->setIgnoreCollisionCheck(it->second,false);
            it->second->setIgnoreCollisionCheck(it->first,false);
            it=w->probeIgnoredPairs.erase(it);
        } else ++it;
    }
    w->world->removeRigidBody(body);
    w->tracks.erase(std::remove_if(w->tracks.begin(), w->tracks.end(),
        [body](const BW_BodyTrack& track) { return track.body == body; }), w->tracks.end());
    w->mode2OrderDirty = true;
}

void bw_world_add_constraint(BW_World* w, BW_Constraint* c, bool disable_collision) {
    if (!w || !c) return;
    btTypedConstraint* constraint = (btTypedConstraint*)c;
    w->world->addConstraint(constraint, disable_collision);
}

void bw_world_remove_constraint(BW_World* w, BW_Constraint* c) {
    if (!w || !c) return;
    btTypedConstraint* constraint = (btTypedConstraint*)c;
    release_rebound_guards(w, nullptr, constraint);
    w->world->removeConstraint(constraint);
}

bool bw_world_reserve_rebound_guards(BW_World* w, int extra) {
    if (!w || extra<0) return false;
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
    try {
#endif
        w->reboundGuards.reserve(w->reboundGuards.size()+static_cast<size_t>(extra));
        return true;
#if defined(_MSC_VER) || defined(__cpp_exceptions) || defined(__EXCEPTIONS)
    } catch (...) { return false; }
#endif
}

bool bw_world_replace_fixed_constraint(BW_World* w, BW_Constraint* original, BW_Constraint* prepared) {
    if (!w || !original || !prepared || original==prepared) return false;
    auto* oldConstraint=reinterpret_cast<btTypedConstraint*>(original);
    auto* newConstraint=reinterpret_cast<btTypedConstraint*>(prepared);
    auto* world=static_cast<BW_DynamicsWorld*>(w->world);
    if (!world->contains(oldConstraint) || world->contains(newConstraint)) return false;
    for (auto& guard:w->reboundGuards) if (guard.effective==oldConstraint) {
        if (!world->replaceInOrder(oldConstraint,newConstraint)) return false;
        guard.effective=newConstraint;
        return true;
    }
    auto* a=&oldConstraint->getRigidBodyA(); auto* b=&oldConstraint->getRigidBodyB();
    bool excludedByOriginal=false;
    for (int i=0;i<a->getNumConstraintRefs();++i)
        if (a->getConstraintRef(i)==oldConstraint) excludedByOriginal=true;
    if (excludedByOriginal && a!=b) {
        if (w->reboundGuards.size()==w->reboundGuards.capacity()) return false;
        // Add our ownership BEFORE removing the old linked-constraint refs.
        // No gap and no removal of a probe's or another joint's reference.
        a->setIgnoreCollisionCheck(b,true); b->setIgnoreCollisionCheck(a,true);
        w->reboundGuards.push_back({newConstraint,a,b});
    }
    return world->replaceInOrder(oldConstraint,newConstraint);
}

bool bw_rigid_body_get_filter(BW_RigidBody* rb, int* group, int* mask) {
    if (!rb || !group || !mask) return false;
    auto* proxy=reinterpret_cast<btRigidBody*>(rb)->getBroadphaseHandle();
    if (!proxy) return false;
    *group=static_cast<unsigned short>(proxy->m_collisionFilterGroup);
    *mask=static_cast<unsigned short>(proxy->m_collisionFilterMask);
    return true;
}

bool bw_rigid_body_collision_ignored(BW_RigidBody* aa, BW_RigidBody* bb) {
    if (!aa || !bb) return false;
    auto* a=reinterpret_cast<btRigidBody*>(aa);auto* b=reinterpret_cast<btRigidBody*>(bb);
    return !a->checkCollideWith(b) && !b->checkCollideWith(a);
}

void bw_world_set_kinematic_filter(BW_World* w, bool enabled) {
    if (!w) return;
    if (enabled) {
        if (!w->kinematicFilter) {
            w->kinematicFilter = new KinematicDynamicFilter();
        }
        w->world->getPairCache()->setOverlapFilterCallback(w->kinematicFilter);
    } else {
        w->world->getPairCache()->setOverlapFilterCallback(nullptr);
        delete w->kinematicFilter;
        w->kinematicFilter = nullptr;
    }
}

/* ===== 碰撞形状 ===== */

BW_Shape* bw_shape_sphere(float radius) {
    BW_TRY
    auto* s = new btSphereShape(radius);
    g_alloc_shapes.fetch_add(1, std::memory_order_relaxed);
    return (BW_Shape*)s;
    BW_CATCH_NULL
}

BW_Shape* bw_shape_box(float hx, float hy, float hz) {
    BW_TRY
    auto* s = new btBoxShape(btVector3(hx, hy, hz));
    g_alloc_shapes.fetch_add(1, std::memory_order_relaxed);
    return (BW_Shape*)s;
    BW_CATCH_NULL
}

BW_Shape* bw_shape_capsule(float radius, float height) {
    BW_TRY
    auto* s = new btCapsuleShape(radius, height);
    g_alloc_shapes.fetch_add(1, std::memory_order_relaxed);
    return (BW_Shape*)s;
    BW_CATCH_NULL
}

void bw_shape_destroy(BW_Shape* shape) {
    if (!shape) return;
    delete (btCollisionShape*)shape;
    g_alloc_shapes.fetch_sub(1, std::memory_order_relaxed);
}

/* ===== 刚体 ===== */

BW_RigidBody* bw_rigid_body_create(const BW_RigidBodyInfo* info) {
    if (!info || !info->shape) return nullptr;
    BW_TRY
    btCollisionShape* shape = (btCollisionShape*)info->shape;
    btTransform startTransform = mat4_to_bt(info->initial_transform);
    
    btVector3 localInertia(0, 0, 0);
    float mass = info->is_kinematic ? 0.0f : info->mass;
    if (mass > 0.0f) {
        shape->calculateLocalInertia(mass, localInertia);
    }
    
    btDefaultMotionState* motionState = new btDefaultMotionState(startTransform);
    g_alloc_motion_states.fetch_add(1, std::memory_order_relaxed);
    
    btRigidBody::btRigidBodyConstructionInfo rbInfo(mass, motionState, shape, localInertia);
    rbInfo.m_linearDamping = info->linear_damping;
    rbInfo.m_angularDamping = info->angular_damping;
    rbInfo.m_friction = info->friction;
    rbInfo.m_restitution = info->restitution;
    rbInfo.m_additionalDamping = info->additional_damping;
    
    btRigidBody* body = new btRigidBody(rbInfo);
    
    if (info->is_kinematic) {
        body->setCollisionFlags(
            body->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
        body->setActivationState(DISABLE_DEACTIVATION);
    } else if (info->disable_deactivation) {
        body->setActivationState(DISABLE_DEACTIVATION);
    }
    
    if (info->no_contact_response) {
        body->setCollisionFlags(
            body->getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
    }
    
    g_alloc_rigid_bodies.fetch_add(1, std::memory_order_relaxed);
    return (BW_RigidBody*)body;
    BW_CATCH_NULL
}

void bw_rigid_body_destroy(BW_RigidBody* rb) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    if (body->getMotionState()) {
        delete body->getMotionState();
        g_alloc_motion_states.fetch_sub(1, std::memory_order_relaxed);
    }
    delete body;
    g_alloc_rigid_bodies.fetch_sub(1, std::memory_order_relaxed);
}

void bw_rigid_body_get_transform(BW_RigidBody* rb, float* matrix4x4) {
    if (!rb || !matrix4x4) return;
    btRigidBody* body = (btRigidBody*)rb;
    // Physics-to-bone synchronization must use the solved body transform.
    // MotionState is an interpolated render pose; feeding it back into PMX mode 2
    // bodies changes the next simulation step, especially on frames without a substep.
    bt_to_mat4(body->getWorldTransform(), matrix4x4);
}

void bw_rigid_body_set_transform(BW_RigidBody* rb, const float* matrix4x4) {
    if (!rb || !matrix4x4) return;
    btRigidBody* body = (btRigidBody*)rb;
    btTransform t = mat4_to_bt(matrix4x4);
    if (!body->isKinematicObject()) {
        body->setWorldTransform(t);
        body->updateInertiaTensor();
    }
    // Bullet samples kinematic MotionState once per fixed step and computes its
    // contact velocity. Updating the center of mass here bypasses that calculation.
    body->getMotionState()->setWorldTransform(t);
}

void bw_rigid_body_reset_transform(BW_RigidBody* rb, const float* matrix4x4) {
    if (!rb || !matrix4x4) return;
    auto* body = reinterpret_cast<btRigidBody*>(rb);
    const auto pose = mat4_to_bt(matrix4x4);
    body->setCenterOfMassTransform(pose);
    body->setInterpolationWorldTransform(pose);
    body->getMotionState()->setWorldTransform(pose);
    body->setLinearVelocity(btVector3(0, 0, 0));
    body->setAngularVelocity(btVector3(0, 0, 0));
    body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
    body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
    body->clearForces();
    body->activate(true);
}

void bw_rigid_body_get_position(BW_RigidBody* rb, float* x, float* y, float* z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    btTransform t;
    body->getMotionState()->getWorldTransform(t);
    const btVector3& o = t.getOrigin();
    if (x) *x = o.x();
    if (y) *y = o.y();
    if (z) *z = o.z();
}

void bw_rigid_body_get_rotation(BW_RigidBody* rb, float* x, float* y, float* z, float* w) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    btTransform t;
    body->getMotionState()->getWorldTransform(t);
    btQuaternion q = t.getRotation();
    if (x) *x = q.x();
    if (y) *y = q.y();
    if (z) *z = q.z();
    if (w) *w = q.w();
}

void bw_rigid_body_set_linear_velocity(BW_RigidBody* rb, float x, float y, float z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setLinearVelocity(btVector3(x, y, z));
}

void bw_rigid_body_set_angular_velocity(BW_RigidBody* rb, float x, float y, float z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setAngularVelocity(btVector3(x, y, z));
}

void bw_rigid_body_get_linear_velocity(BW_RigidBody* rb, float* x, float* y, float* z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    const btVector3& v = body->getLinearVelocity();
    if (x) *x = v.x();
    if (y) *y = v.y();
    if (z) *z = v.z();
}

void bw_rigid_body_get_angular_velocity(BW_RigidBody* rb, float* x, float* y, float* z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    const btVector3& v = body->getAngularVelocity();
    if (x) *x = v.x();
    if (y) *y = v.y();
    if (z) *z = v.z();
}

void bw_rigid_body_set_damping(BW_RigidBody* rb, float linear, float angular) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setDamping(linear, angular);
}

void bw_rigid_body_set_friction(BW_RigidBody* rb, float friction) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setFriction(friction);
}

void bw_rigid_body_set_restitution(BW_RigidBody* rb, float restitution) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setRestitution(restitution);
}

void bw_rigid_body_set_activation_state(BW_RigidBody* rb, int state) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->setActivationState(state);
}

void bw_rigid_body_force_activation_state(BW_RigidBody* rb, int state) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->forceActivationState(state);
}

void bw_rigid_body_set_kinematic(BW_RigidBody* rb, bool kinematic) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    int flags = body->getCollisionFlags();
    if (kinematic) {
        flags |= btCollisionObject::CF_KINEMATIC_OBJECT;
    } else {
        flags &= ~btCollisionObject::CF_KINEMATIC_OBJECT;
    }
    body->setCollisionFlags(flags);
    body->setActivationState(DISABLE_DEACTIVATION);
}

float bw_rigid_body_get_mass(BW_RigidBody* rb) {
    if (!rb) return 0.0f;
    btRigidBody* body = (btRigidBody*)rb;
    float inv = body->getInvMass();
    return (inv > 0.0f) ? (1.0f / inv) : 0.0f;
}

void bw_rigid_body_clear_forces(BW_RigidBody* rb) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->clearForces();
}

void bw_rigid_body_apply_central_force(BW_RigidBody* rb, float x, float y, float z) {
    if (!rb) return;
    btRigidBody* body = (btRigidBody*)rb;
    body->applyCentralForce(btVector3(x, y, z));
}

/* ===== 6DOF 弹簧约束 ===== */

// The old rotational limit test reports no active limit exactly at a locked
// target. With a zero-force spring motor this admits an unconstrained velocity
// step. Preserve the authored zero-width angular constraint at that boundary.
class BW_6DofSpringConstraint final : public btGeneric6DofSpringConstraint {
public:
    BT_DECLARE_ALIGNED_ALLOCATOR();
    BW_6DofSpringConstraint(btRigidBody& a, btRigidBody& b,
        const btTransform& frameA, const btTransform& frameB, bool referenceA)
        : btGeneric6DofSpringConstraint(a,b,frameA,frameB,referenceA) {}

    void getInfo1(btConstraintInfo1* info) override {
        btGeneric6DofSpringConstraint::getInfo1(info);
        if (m_useSolveConstraintObsolete) return;
        for (int axis=0;axis<3;++axis) {
            auto* motor=getRotationalLimitMotor(axis);
            if (motor->m_loLimit==motor->m_hiLimit && motor->m_currentLimit==0 &&
                motor->m_currentPosition==motor->m_loLimit) {
                const bool rowAlreadyPresent=motor->needApplyTorques();
                // testLimitValue leaves its previous error cached at the exact
                // target; clear that transient error, not any authored setting.
                // Either limit side emits the same bilateral row for lo==hi.
                motor->m_currentLimit=1;
                motor->m_currentLimitError=0;
                if (!rowAlreadyPresent) {
                    ++info->m_numConstraintRows;
                    --info->nub;
                }
            }
        }
        // The production solver next calls virtual Spring::getInfo2, which
        // updates springs then uses Generic6Dof::getInfo2 without re-testing
        // limits. Do not replace that path with getInfo2NonVirtual: it would
        // re-test the neutral angular limits and erase the repair above.
    }
};

BW_Constraint* bw_6dof_spring_create(
    BW_RigidBody* a, BW_RigidBody* b,
    const float* frame_a_4x4, const float* frame_b_4x4,
    bool use_linear_ref_a)
{
    if (!a || !b || !frame_a_4x4 || !frame_b_4x4) return nullptr;
    
    btRigidBody* bodyA = (btRigidBody*)a;
    btRigidBody* bodyB = (btRigidBody*)b;
    btTransform frameA = mat4_to_bt(frame_a_4x4);
    btTransform frameB = mat4_to_bt(frame_b_4x4);
    
    BW_TRY
    btGeneric6DofSpringConstraint* constraint = new BW_6DofSpringConstraint(
        *bodyA, *bodyB, frameA, frameB, use_linear_ref_a);
    g_alloc_constraints.fetch_add(1, std::memory_order_relaxed);
    return (BW_Constraint*)constraint;
    BW_CATCH_NULL
}

void bw_constraint_destroy(BW_Constraint* c) {
    if (!c) return;
    delete (btTypedConstraint*)c;
    g_alloc_constraints.fetch_sub(1, std::memory_order_relaxed);
}

void bw_6dof_spring_set_linear_lower_limit(BW_Constraint* c, float x, float y, float z) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setLinearLowerLimit(btVector3(x, y, z));
}

void bw_6dof_spring_set_linear_upper_limit(BW_Constraint* c, float x, float y, float z) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setLinearUpperLimit(btVector3(x, y, z));
}

void bw_6dof_spring_set_angular_lower_limit(BW_Constraint* c, float x, float y, float z) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setAngularLowerLimit(btVector3(x, y, z));
}

void bw_6dof_spring_set_angular_upper_limit(BW_Constraint* c, float x, float y, float z) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setAngularUpperLimit(btVector3(x, y, z));
}

void bw_6dof_spring_enable_spring(BW_Constraint* c, int index, bool on) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->enableSpring(index, on);
}

void bw_6dof_spring_set_stiffness(BW_Constraint* c, int index, float stiffness) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setStiffness(index, stiffness);
}

void bw_6dof_spring_set_damping(BW_Constraint* c, int index, float damping) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setDamping(index, damping);
}

void bw_6dof_spring_set_equilibrium_point(BW_Constraint* c) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setEquilibriumPoint();
}

void bw_6dof_spring_set_param(BW_Constraint* c, int param, float value, int axis) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setParam(param, value, axis);
}

void bw_6dof_spring_use_frame_offset(BW_Constraint* c, bool on) {
    if (!c) return;
    btGeneric6DofSpringConstraint* con = (btGeneric6DofSpringConstraint*)c;
    con->setUseFrameOffset(on);
}

BW_Constraint* bw_6dof_spring_clone_rebound(BW_Constraint* source, BW_RigidBody* a,
    BW_RigidBody* b, const float* frameA, const float* frameB) {
    if (!source || !a || !b || a==b || !frameA || !frameB) return nullptr;
    auto* old=reinterpret_cast<btGeneric6DofSpringConstraint*>(source);
    if (old->getConstraintType()!=D6_SPRING_CONSTRAINT_TYPE) return nullptr;
    btVector3 lo,hi;
    old->getLinearLowerLimit(lo);old->getLinearUpperLimit(hi);
    for(int i=0;i<3;++i)if(lo[i]!=0 || hi[i]!=0)return nullptr;
    old->getAngularLowerLimit(lo);old->getAngularUpperLimit(hi);
    for(int i=0;i<3;++i)if(lo[i]!=0 || hi[i]!=0)return nullptr;
    auto* result=bw_6dof_spring_create(a,b,frameA,frameB,old->getUseLinearReferenceFrameA());
    if (!result) return nullptr;
    auto* copy=reinterpret_cast<btGeneric6DofSpringConstraint*>(result);
    *copy->getTranslationalLimitMotor()=*old->getTranslationalLimitMotor();
    for(int i=0;i<3;++i)*copy->getRotationalLimitMotor(i)=*old->getRotationalLimitMotor(i);
    for(int i=0;i<6;++i) {
        copy->setStiffness(i,old->getStiffness(i));
        copy->setDamping(i,old->getDamping(i));
        copy->setEquilibriumPoint(i,old->getEquilibriumPoint(i));
        copy->enableSpring(i,old->isSpringEnabled(i));
        for(const auto& flag: {std::make_pair(BT_6DOF_FLAGS_ERP_STOP,BT_CONSTRAINT_STOP_ERP),
            std::make_pair(BT_6DOF_FLAGS_CFM_STOP,BT_CONSTRAINT_STOP_CFM),
            std::make_pair(BT_6DOF_FLAGS_CFM_NORM,BT_CONSTRAINT_CFM)})
            if(old->getFlags() & (flag.first << (i*BT_6DOF_FLAGS_AXIS_SHIFT)))
                copy->setParam(flag.second,old->getParam(flag.second,i),i);
    }
    copy->setUseFrameOffset(old->getUseFrameOffset());
    copy->setEnabled(old->isEnabled());
    copy->setBreakingImpulseThreshold(old->getBreakingImpulseThreshold());
    copy->setOverrideNumSolverIterations(old->getOverrideNumSolverIterations());
    copy->setDbgDrawSize(old->getDbgDrawSize());
    copy->setUserConstraintType(old->getUserConstraintType());
    copy->setUserConstraintId(old->getUserConstraintId());
    copy->setJointFeedback(old->getJointFeedback());
    copy->enableFeedback(old->needsFeedback());
    return result;
}

bool bw_6dof_spring_get_parameters(BW_Constraint* c, float* values, int* flags,
    bool* frameOffset, bool* linearRefA) {
    if(!c || !values || !flags || !frameOffset || !linearRefA)return false;
    auto* con=reinterpret_cast<btGeneric6DofSpringConstraint*>(c);
    for(int i=0;i<6;++i) {
        values[i]=con->getDamping(i);values[i+6]=con->getEquilibriumPoint(i);
        if(i<3) {
            auto* motor=con->getTranslationalLimitMotor();
            values[i+12]=motor->m_stopERP[i];values[i+18]=motor->m_stopCFM[i];values[i+24]=motor->m_normalCFM[i];
        } else {
            auto* motor=con->getRotationalLimitMotor(i-3);
            values[i+12]=motor->m_stopERP;values[i+18]=motor->m_stopCFM;values[i+24]=motor->m_normalCFM;
        }
    }
    *flags=con->getFlags();*frameOffset=con->getUseFrameOffset();*linearRefA=con->getUseLinearReferenceFrameA();
    return true;
}

bool bw_6dof_spring_get_configuration(BW_Constraint* c, float* lower6, float* upper6,
    bool* enabled6, float* stiffness6, float* frameA16, float* frameB16) {
    if (!c || !lower6 || !upper6 || !enabled6 || !stiffness6 || !frameA16 || !frameB16) return false;
    const auto* con = reinterpret_cast<const btGeneric6DofSpringConstraint*>(c);
    btVector3 lowerLinear, upperLinear, lowerAngular, upperAngular;
    con->getLinearLowerLimit(lowerLinear); con->getLinearUpperLimit(upperLinear);
    con->getAngularLowerLimit(lowerAngular); con->getAngularUpperLimit(upperAngular);
    for (int axis = 0; axis < 3; ++axis) {
        lower6[axis] = lowerLinear[axis]; upper6[axis] = upperLinear[axis];
        lower6[axis+3] = lowerAngular[axis]; upper6[axis+3] = upperAngular[axis];
    }
    for (int axis = 0; axis < 6; ++axis) {
        enabled6[axis] = con->isSpringEnabled(axis); stiffness6[axis] = con->getStiffness(axis);
    }
    bt_to_mat4(con->getFrameOffsetA(), frameA16); bt_to_mat4(con->getFrameOffsetB(), frameB16);
    return true;
}
