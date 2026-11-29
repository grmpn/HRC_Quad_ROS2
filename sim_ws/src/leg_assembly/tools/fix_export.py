#!/usr/bin/env python3
"""Clean a SolidWorks-exported URDF for ROS 2 / Gazebo Harmonic.

Usage: fix_export.py <raw.urdf> <out.urdf> <package_name> [--global-meshes]

What it does (re-run it after every SolidWorks re-export):
  * robot name and package:// paths -> <package_name>
  * spaces in link/joint names and mesh filenames -> underscores
  * hip and knee limits are set per joint in JOINT_LIMITS_DEG to match the exported axes
  * joints exported with lower=upper=0 get default effort/velocity (10 N*m, 5 rad/s)
  * base_link collision (huge STL) -> bounding box, so Gazebo stays fast
  * --parent-frame-meshes=A,B: those links' STLs were exported in their PARENT link's frame
    (e.g. the leg's Shin_Link). Their visual/collision origin becomes the inverse of the joint origin.
  * --body-leg-fixes (body only, see README_FIXES.md): re-anchors legs 1 and 2 so the hip joint is at
    the hip (it was exported at the knee), and rebuilds leg 4 as leg 3 shifted forward by the
    hip spacing (the export contained a duplicate of leg 2 instead).
  * --global-meshes: the STLs were exported in the assembly/world frame instead of each
    link's own frame, so visual/collision origins are set to the inverse of the link's
    rest pose. Only use when the mesh bounding boxes sit far from their link frames.
  * --foot-collisions: add the 40 mm MuJoCo foot ball to each shin, with a matching visual.
"""
import re, sys, struct, copy
import numpy as np
import xml.etree.ElementTree as ET

JOINT_LIMITS_DEG = {
    'Leg_1_Hip': (-90, 60),
    'Leg_1_Knee': (0, 45),
    'Leg_2_Hip': (-60, 90),
    'Leg_2_Knee': (0, 45),
    'Leg_3_Hip': (-90, 60),
    'Leg_3_Knee': (-45, 0),
    'Leg_4_Hip': (-90, 60),
    'Leg_4_Knee': (-45, 0),
    'Quad_Joint': (-90, 60),
    'Knee_Joint': (0, 45),
}

raw, out, pkg = sys.argv[1:4]
global_meshes = '--global-meshes' in sys.argv
body_leg_fixes = '--body-leg-fixes' in sys.argv
foot_collisions = '--foot-collisions' in sys.argv
parent_frame_links = []
for a in sys.argv:
    if a.startswith('--parent-frame-meshes='):
        parent_frame_links = a.split('=', 1)[1].split(',')
mesh_dir = None
for a in sys.argv:
    if a.startswith('--mesh-dir='):
        mesh_dir = a.split('=', 1)[1]

def clean(s):
    s = re.sub(r'^Leg(\d)', r'Leg \1', s)       # "Leg1 Hip" -> "Leg 1 Hip"
    return re.sub(r'\s+', '_', s.strip())

def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx

def R_to_rpy(R):
    p = -np.arcsin(np.clip(R[2, 0], -1, 1))
    if abs(np.cos(p)) > 1e-6:
        return np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])
    return 0.0, p, np.arctan2(-R[0, 1], R[1, 1])

def T_of(origin):
    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    T = np.eye(4); T[:3, :3] = rpy_to_R(*rpy); T[:3, 3] = xyz
    return T

def load_stl(path):
    d = open(path, 'rb').read()
    if d[:5] == b'solid' and b'facet' in d[:400]:
        return np.array(re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)', d), dtype=float)
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3).astype(float)

def fmt(v): return ' '.join(f'{x:.6g}' for x in v)

tree = ET.parse(raw)
robot = tree.getroot()
robot.set('name', pkg)


# ---------------------------------------------------------------------------
# body-only fixes for CAD problems in the export (see README_FIXES.md)
# ---------------------------------------------------------------------------
mesh_src = {}   # link -> link whose world pose the mesh coordinates belong to
if body_leg_fixes:
    HIP_TO_KNEE = 0.125
    byname = {e.get('name'): e for e in robot if e.tag in ('link', 'joint')}
    def jfind(k, part):
        return byname[f'Leg {k} {part}'] if f'Leg {k} {part}' in byname else byname[f'Leg{k} {part}']
    for k in (1, 2):
        hip, knee, quad = jfind(k, 'Hip'), jfind(k, 'Knee'), byname[f'Leg {k} Quad']
        o = hip.find('origin')
        xyz = np.array([float(v) for v in o.get('xyz').split()])
        R = rpy_to_R(*[float(v) for v in o.get('rpy').split()])
        o.set('xyz', fmt(xyz + R @ np.array([0, HIP_TO_KNEE, 0])))      # hip moves up to the real hip
        io = quad.find('inertial/origin')
        c = np.array([float(v) for v in io.get('xyz').split()]) - np.array([0, HIP_TO_KNEE, 0])
        io.set('xyz', fmt(c))                                           # COM now relative to the hip frame
        knee.find('origin').set('xyz', fmt([0, -HIP_TO_KNEE, 0]))        # knee is one quad length below
    kids = list(robot)
    for part in ('Quad', 'Shin'):
        src_link, dst_link = byname[f'Leg 3 {part}'], byname[f'Leg 4 {part}']
        new = copy.deepcopy(src_link); new.set('name', dst_link.get('name'))
        robot[kids.index(dst_link)] = new
        mesh_src[dst_link.get('name')] = f'Leg 3 {part}'

links = {l.get('name'): l for l in robot.findall('link')}
joints = robot.findall('joint')

# world pose of every link at rest (all joints = 0)
parent_of = {j.find('child').get('link'): j for j in joints}
def world_T(name):
    T = np.eye(4)
    while name in parent_of:
        j = parent_of[name]
        T = T_of(j.find('origin')) @ T
        name = j.find('parent').get('link')
    return T

for link in links.values():
    lname = link.get('name')
    Tinv = np.linalg.inv(world_T(mesh_src.get(lname, lname)))
    for tag in ('visual', 'collision'):
        for el in link.findall(tag):
            mesh = el.find('geometry/mesh')
            if mesh is not None:
                fn = mesh.get('filename').split('meshes/')[-1]
                mesh.set('filename', f'package://{pkg}/meshes/{clean(fn)}')
            if global_meshes or lname in parent_frame_links:
                M = Tinv if global_meshes else np.linalg.inv(T_of(parent_of[lname].find('origin')))
                o = el.find('origin')
                o.set('xyz', fmt(M[:3, 3])); o.set('rpy', fmt(R_to_rpy(M[:3, :3])))
    # base_link: box collision instead of the giant mesh
    if lname == 'base_link' and mesh_dir:
        col = link.find('collision')
        v = load_stl(f'{mesh_dir}/base_link.STL')
        lo, hi = v.min(0), v.max(0)
        col.find('geometry').clear()
        ET.SubElement(col.find('geometry'), 'box').set('size', fmt(hi - lo))
        o = col.find('origin')
        c = (lo + hi) / 2
        if global_meshes:
            c = (Tinv @ np.append(c, 1))[:3]
        o.set('xyz', fmt(c)); o.set('rpy', '0 0 0')
    for mat in link.iter('material'):
        if not mat.get('name'): mat.set('name', 'grey')

for l in links.values(): l.set('name', clean(l.get('name')))
for j in joints:
    j.set('name', clean(j.get('name')))
    for t in ('parent', 'child'): j.find(t).set('link', clean(j.find(t).get('link')))
    lim = j.find('limit')
    if j.get('type') == 'revolute' and lim is not None and float(lim.get('lower')) == float(lim.get('upper')) == 0:
        lim.set('lower', '-1.5708'); lim.set('upper', '1.5708')
        lim.set('effort', '10'); lim.set('velocity', '5')
        j.insert(0, ET.Comment(' Default effort/velocity: 10 N*m, 5 rad/s. Replace with motor specifications. '))
    if j.get('type') == 'revolute' and lim is not None and j.get('name') in JOINT_LIMITS_DEG:
        lower, upper = JOINT_LIMITS_DEG[j.get('name')]
        lim.set('lower', f'{np.deg2rad(lower):.10g}')
        lim.set('upper', f'{np.deg2rad(upper):.10g}')

if foot_collisions:
    # leg_assembly/mujoco/leg.xml: ball pose in the MuJoCo shin frame.
    foot_center = np.array([0.05, -0.11660254, 0.004])
    foot_radius = '0.02'
    for link in links.values():
        name = link.get('name')
        if pkg == 'leg_assembly' and name == 'Shin_Link':
            # MJCF positions the shared STL at (0, 0.125, 0.001). Convert the ball
            # to STL coordinates, then through this URDF's different mesh origin.
            mesh_center = foot_center - np.array([0, 0.125, 0.001])
            center = (T_of(link.find('visual/origin')) @ np.append(mesh_center, 1))[:3]
        elif pkg == 'body_full_assembly' and name in (
                'Leg_1_Shin', 'Leg_2_Shin', 'Leg_3_Shin', 'Leg_4_Shin'):
            center = foot_center.copy()
            # Full-body legs 3 and 4 have the shin geometry reflected across x=0.
            if name in ('Leg_3_Shin', 'Leg_4_Shin'):
                center[0] *= -1
        else:
            continue
        link.append(ET.Comment(' 40 mm foot ball from leg_assembly/mujoco/leg.xml. '))
        for tag in ('visual', 'collision'):
            element = ET.SubElement(link, tag, name=f'{name}_foot_{tag}')
            ET.SubElement(element, 'origin', xyz=' '.join(f'{v:.10g}' for v in center), rpy='0 0 0')
            ET.SubElement(ET.SubElement(element, 'geometry'), 'sphere', radius=foot_radius)
            if tag == 'visual':
                material = ET.SubElement(element, 'material', name='foot_ball')
                ET.SubElement(material, 'color', rgba='0.1 0.1 0.1 1')

ET.indent(tree, space='  ')
tree.write(out, encoding='utf-8', xml_declaration=True)
print('wrote', out)
