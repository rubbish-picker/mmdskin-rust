"""Retarget the bundled walk/run poses to the supplied Vodyanitsa reference.

Produces model-local overrides with coordinated pelvis, torso and foot targets.
The authored cadence stays fixed. Values are MMD units; native forward is +Z.
"""
from pathlib import Path
import json
import math
import struct

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'common/src/main/resources/assets/mmdskin/default_anim'
OUTPUT = ROOT / 'rendering-profiles/vodyanitsa/anims'
LINEAR = bytes([20]*8 + [107]*8 + [0]*48)


def unit(v):
    length = math.sqrt(sum(x*x for x in v))
    return [x/length for x in v]


def multiply(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return [w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z]


def inverse(q):
    return [-q[0], -q[1], -q[2], q[3]]


def from_to(a, b):
    a,b = unit(a),unit(b)
    return unit([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
                 a[0]*b[1]-a[1]*b[0], 1+sum(x*y for x,y in zip(a,b))])


def vmd_rotation(native):
    # The loader reflects Z; quaternion signs differ from the native space.
    return [-native[0], -native[1], native[2], native[3]]


def body_rotation(pitch=0, yaw=0, roll=0):
    """Native-space Euler angles, converted only at the VMD boundary."""
    x,y,z = (math.radians(v)/2 for v in (pitch,yaw,roll))
    return vmd_rotation(multiply(multiply([0,math.sin(y),0,math.cos(y)],
                                         [math.sin(x),0,0,math.cos(x)]),
                                [0,0,math.sin(z),math.cos(z)]))


def key(name, frame, position=(0,0,0), rotation=(0,0,0,1)):
    return (name.encode('shift_jis').ljust(15,b'\0') +
            struct.pack('<I7f',frame,*position,*rotation) + LINEAR)


def arm_pose(side, swing, bend, spread=0.18):
    """Solve the upper/forearm directions in chest space, then parent-local.

    Bind directions come from the supplied PMX. The wrist follows the forearm;
    the old clip's independent wrist twist must not survive this retargeting.
    """
    sign = 1 if side == '左' else -1
    a,b = math.radians(swing),math.radians(swing+bend)
    upper = from_to([sign*2.11436,-1.49808,-.05438],
                    [sign*spread,-math.cos(a),math.sin(a)])
    fore = from_to([sign*2.07584,-1.47096,.11625],
                   [sign*spread*.6,-math.cos(b),math.sin(b)])
    # Supinate the relaxed hand so the palm faces inward beside the body.
    # Twisting about the forearm bind direction preserves the wrist position.
    axis = unit([sign*2.07584,-1.47096,.11625])
    twist = sign*math.radians(60)/2
    wrist = [v*math.sin(twist) for v in axis]+[math.cos(twist)]
    return {side+'腕': vmd_rotation(upper),
            side+'ひじ': vmd_rotation(multiply(inverse(upper),fore)),
            side+'手首': vmd_rotation(wrist)}


def hand_pose(side, amount):
    sign = -1 if side == '左' else 1
    result = {}
    for finger in ('人指','中指','薬指','小指'):
        for joint,base in zip('１２３',(.48,.68,.42)):
            angle = base*amount
            result[side+finger+joint] = [0,0,sign*math.sin(angle/2),math.cos(angle/2)]
    angle = .30*amount
    result[side+'親指２'] = [0,0,sign*math.sin(angle/2),math.cos(angle/2)]
    return result


def torso_pitches(running, pulse):
    # One source for torso rotations and the arm's parent-space compensation.
    return ((12+pulse,21+1.8*pulse,4) if running
            else (5+.5*pulse,9+.8*pulse,3))


def author_arms(records, running):
    end = max(struct.unpack_from('<I',r,15)[0] for r in records)
    affected = set()
    for side in ('左','右'):
        affected.update(arm_pose(side,0,0))
        affected.update(hand_pose(side,1))
    result = [r for r in records if r[:15].split(b'\0')[0].decode('shift_jis') not in affected]
    cycle = 20 if running else 24
    for frame in range(end+1):
        for side in ('左','右'):
            # Match the opposite contacting leg. A forward-pitched parent turns
            # a downward arm backward. Add that pitch in chest space to retain
            # the intended world-space swing instead of throwing elbows behind.
            phase = 2*math.pi*((frame % cycle)/cycle) + (0 if side=='左' else math.pi)
            wave = math.sin(phase)
            pulse = math.cos(((frame % cycle)*20/cycle-5)*math.pi/5)
            chest_pitch = sum(torso_pitches(running,pulse))
            swing = chest_pitch-7+27*wave if running else chest_pitch-8+23*wave
            bend = 65+24*wave if running else 51+22*wave
            pose = arm_pose(side,swing,bend)
            pose.update(hand_pose(side,1 if running else .55))
            result.extend(key(n,frame,rotation=q) for n,q in pose.items())
    return result


def airborne_clip(kind):
    """One-shot poses; world height is supplied by Minecraft, not the clip."""
    # time, root compression, left ankle lift/fore-aft, right ankle lift/fore-aft,
    # upper arm forward angle, elbow bend, lateral arm spread.
    poses = {
        'jump': [(0,-.35,.15,0,.15,0,-12,40,.18),
                 (3,0,.9,-.4,1.8,1.1,-24,58,.22),
                 (7,0,1.6,-.8,2.4,1.5,-15,65,.22)],
        'air': [(0,0,1.6,-.8,2.4,1.5,-15,65,.22),
                (5,0,.7,-.3,1.1,.5,-6,42,.28),
                (12,0,.45,0,.55,.1,-3,35,.3)],
        'land': [(0,-.35,.04,0,.04,0,5,38,.25),
                 (2,-1.05,.04,0,.04,0,10,45,.23),
                 (6,0,.04,0,.04,0,-5,22,.13)]
    }[kind]
    records = []
    for pose in poses:
        frame,root,ly,lz,ry,rz,swing,bend,spread = pose
        records.append(key('センター',frame,(0,root,0)))
        # Reset torso tracks left by locomotion while retaining a small lean.
        records.extend(key(n,frame,rotation=(-math.sin(math.radians(4)/2),0,0,
                                             math.cos(math.radians(4)/2)) if n=='上半身' else (0,0,0,1))
                       for n in ('上半身','上半身2','下半身','首'))
        for side,y,z in (('左',ly,lz),('右',ry,rz)):
            records.append(key(side+'足ＩＫ',frame,(0,y,z)))
            records.append(key(side+'つま先ＩＫ',frame))
            arms = arm_pose(side,swing,bend,spread)
            arms.update(hand_pose(side,.5))
            records.extend(key(n,frame,rotation=q) for n,q in arms.items())
    header = b'Vocaloid Motion Data 0002'.ljust(30,b'\0') + b'MMD airborne'.ljust(20,b'\0')
    data = header + struct.pack('<I',len(records)) + b''.join(records) + bytes(20)
    for directory in (SOURCE,OUTPUT):
        directory.mkdir(parents=True,exist_ok=True)
        (directory/(kind+'.vmd')).write_bytes(data)
    return {'clip':kind,'boneKeys':len(records),'durationSeconds':poses[-1][0]/30}


def curve(knots, time):
    """Cubic Hermite curve with explicit tangents, in units per VMD frame."""
    for (t0, v0, d0), (t1, v1, d1) in zip(knots, knots[1:]):
        if t0 <= time <= t1:
            span = t1 - t0
            u = (time - t0) / span
            return ((2*u**3 - 3*u*u + 1) * v0
                    + (u**3 - 2*u*u + u) * span * d0
                    + (-2*u**3 + 3*u*u) * v1
                    + (u**3 - u*u) * span * d1)
    raise ValueError(f'Time {time} outside trajectory')


def locomotion_trajectories(running):
    """Author the body and independent ankle/toe IK in the same gait phase.

    Rotating only the center leaves world-space IK targets behind. Here the
    pelvis advances, the foot lands close ahead of the hip, then extends behind
    it during push-off. Lift shortens that extension before the knee folds.
    Native +Z is forward, so foot and center translations negate Z in the VMD.
    """
    cycle = 20 if running else 24
    support = 5.5 if running else 7.4
    if running:
        foot_y = [(0,.05,0),(4,.05,0),(5.5,1.15,1.3),(8,4.55,1.0),
                  (10,5.5,0),(14,3.25,-.65),(17,1.5,-.5),(20,.05,0)]
        foot_z = [(0,2,-1.09),(5.5,-4,-1.09),(8,-5,0),
                  (10,-3.2,1.1),(14,.9,.95),(17,3.1,0),(20,2,-1.09)]
        toe_y = [(0,0,0),(4,0,0),(5.5,-.8,-.25),(8,-.4,0),
                 (12,-.2,0),(17,0,0),(20,0,0)]
    else:
        foot_y = [(0,.16,0),(5.8,.16,0),(7.4,.96,1.0),(10,3.66,.6),
                  (12,4.21,0),(15,2.81,-.6),(18,1.01,-.55),(20,.16,0)]
        foot_z = [(0,1.8,-.62),(7.4,-2.8,-.62),(10,-3.5,0),
                  (12,-2.6,.9),(15,.3,.85),(18,2.4,0),(20,1.8,-.62)]
        toe_y = [(0,0,0),(5.8,0,0),(7.4,-.6,-.2),(10,-.3,0),
                 (15,-.1,0),(18,0,0),(20,0,0)]
    result = []
    for frame in range(cycle+1):
        # Evaluate endpoints with identical phase to keep every channel closed.
        phase = (frame % cycle)*20/cycle
        step = (phase-5) % 10
        wave = math.sin(phase*math.pi/10)
        pulse = math.cos(step*math.pi/5)
        if step <= support:
            root_y = curve([(0,-.75,-.35),(1.5,-1.10,0),(support,-.35,.9)],step) if running else curve(
                [(0,-.35,-.25),(1.8,-.75,0),(support,-.15,.5)],step)
        else:
            u = (step-support)/(10-support)
            start,end,arch = (-.35,-.75,1.05) if running else (-.15,-.35,.48)
            root_y = start*(1-u)+end*u+4*arch*u*(1-u)
        root_forward = (.65+.12*pulse) if running else (.30+.06*pulse)
        center_pitch,spine_pitch,chest_pitch = torso_pitches(running,pulse)
        result.append(key('センター',frame,(.06*wave,root_y,-root_forward),
                          body_rotation(center_pitch)))
        # Hip and chest yaw oppose one another; pitch is shared between pelvis
        # and spine instead of bending only the chest over unchanged legs.
        result.append(key('下半身',frame,rotation=body_rotation(0,3.5*wave,-.7*wave)))
        result.append(key('上半身',frame,rotation=body_rotation(
            spine_pitch,-5*wave,1.1*wave)))
        result.append(key('上半身2',frame,rotation=body_rotation(chest_pitch,-1.5*wave)))
        result.append(key('首',frame,rotation=body_rotation(-14 if running else -6)))
        for side,contact in (('左',15),('右',5)):
            t=(phase-contact)%20
            result.append(key(side+'足ＩＫ',frame,(0,curve(foot_y,t),-curve(foot_z,t))))
            # Toe controller is parented to ankle IK. Only author its relative
            # roll, never cancel the ankle lift through the entire swing.
            result.append(key(side+'つま先ＩＫ',frame,(0,curve(toe_y,t),0)))
    return result


def tune(kind):
    original = (SOURCE / (kind + '.vmd')).read_bytes()
    count = struct.unpack_from('<I', original, 50)[0]
    running = kind == 'sprint'
    # These source locomotion clips have no timed morph/camera/light sections.
    # Reject additions instead of silently leaving a second timeline unretimed.
    tail = original[54 + count * 111:]
    assert all(v == 0 for v in tail), 'Source gained non-bone tracks; retime those explicitly'
    records = author_arms(locomotion_trajectories(running),running)
    count = len(records)
    data = original[:50] + struct.pack('<I', count) + b''.join(records) + tail
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / (kind + '.vmd')).write_bytes(data)
    return {'clip': kind, 'boneKeys': count, 'cycleSeconds': 20/30 if running else 24/30}


if __name__ == '__main__':
    print(json.dumps([tune('walk'), tune('sprint')] +
                     [airborne_clip(c) for c in ('jump','air','land')], indent=2))
