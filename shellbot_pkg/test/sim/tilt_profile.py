#!/usr/bin/env python3
"""Static tilt profile of the closed robot. Reads the shell meshes in their current Gazebo poses (as com.py)
and, treating the robot as rigid, prints the height of the mass centre above the ground as the robot is tilted
0-180 deg towards a sector, for the present mass centre and for it raised 6.8 / 13.7 / 20.1 mm (chassis mass
moved up 25 / 51 / 75 mm). Also prints the ground footprint. With an argument, saves the shell points, mass
centre, mass, yaw and the base_chassis pose (Wb, for the bottom cap) to that .npz for round_cap.py.
args: [out.npz]"""
import rospy, numpy as np, struct, xml.etree.ElementTree as ET
from gazebo_msgs.msg import LinkStates
from tf.transformations import quaternion_matrix, euler_matrix
rospy.init_node('com')
urdf = ET.fromstring(rospy.get_param('/robot_description'))
inert = {}
for l in urdf.findall('link'):
    i = l.find('inertial')
    if i is None: continue
    o = i.find('origin'); xyz = [float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()]
    inert[l.get('name')] = (float(i.find('mass').get('value')), np.array(xyz))
# fixed children merged into their parent in Gazebo
fixed = {}
for j in urdf.findall('joint'):
    if j.get('type') == 'fixed':
        o = j.find('origin'); fixed[j.find('child').get('link')] = (j.find('parent').get('link'),
            np.array([float(v) for v in o.get('xyz').split()]), [float(v) for v in o.get('rpy').split()])
m = rospy.wait_for_message('/gazebo/link_states', LinkStates)
pose = {n.split('::')[1]: p for n, p in zip(m.name, m.pose) if n.startswith('shellbot::')}
def T(p):
    R = quaternion_matrix([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]); R[:3, 3] = [p.position.x, p.position.y, p.position.z]; return R
def world_T(name):
    if name in pose: return T(pose[name])
    parent, xyz, rpy = fixed[name]; E = euler_matrix(*rpy); E[:3, 3] = xyz
    return world_T(parent).dot(E)
tot, M = np.zeros(3), 0.
groups = {}
for n, (mass, c) in inert.items():
    try: W = world_T(n)
    except KeyError: continue
    w = W.dot(np.append(c, 1))[:3]
    tot += mass * w; M += mass
    g = n if not n[-1].isdigit() else n.rsplit('_', 2)[0] + '_x_' + n[-1] if n.startswith('leg_B') else n.rsplit('_', 2)[0] + '_x_' + n[-1]
    a = groups.setdefault(g, [0., 0.]); a[0] += mass; a[1] += mass * w[2]
com = tot / M
def stl(path):
    d = open(path, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    return np.frombuffer(d[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3).astype(float) * 0.001
pts = []
for name, mesh in (('leg_B_%d_4', 'bottom_shell.stl'), ('L_U_%d_2', 'upper_shell.stl')):
    V = stl('/catkin_ws/src/shellbot_pkg/meshes/' + mesh)
    for i in range(1, 7):
        W = world_T(name % i); pts.append((W[:3, :3].dot(V.T)).T + W[:3, 3])

import math, sys
OUT = sys.argv[1] if len(sys.argv) > 1 else None
sys.path.insert(0, '/catkin_ws/src/shellbot_pkg/src')
from shellbot_pkg import shellbot_kinematic_laws as k
P = np.vstack(pts)
print('mass %.3f kg, COM z %.4f, lowest shell point z %.4f' % (M, com[2], P[:, 2].min()))
foot = P[P[:, 2] < P[:, 2].min() + 0.002]
print('footprint (points within 2 mm of the ground): %d pts, radius from COM vertical: max %.1f mm' % (len(foot), 1000 * np.hypot(*(foot[:, :2] - com[:2]).T).max()))
yaw = None
q = rospy.wait_for_message('/gazebo/link_states', LinkStates)
for n, p in zip(q.name, q.pose):
    if n == 'shellbot::base_link':
        from tf.transformations import euler_from_quaternion
        yaw = euler_from_quaternion([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])[2]
def U(points, c, axis_dir, a):
    # tilt by a about a horizontal axis through c, so that the side towards axis_dir goes down; COM height over lowest point
    ux, uy = -math.sin(axis_dir), math.cos(axis_dir)
    R = np.array(quaternion_matrix(__import__('tf').transformations.quaternion_about_axis(a, [ux, uy, 0.]))[:3, :3])
    Q = (R.dot((points - c).T)).T
    return -Q[:, 2].min()
for lbl, toward in (('towards sector 2 (gait tip)', 2), ('towards sector 5', 5), ('towards the seam 2|3', 2.5)):
    h = k.shell_heading(int(toward)) + (math.pi / 6 if toward % 1 else 0) + k.IK_TO_BASE + yaw
    print('tilt', lbl)
    for dz in (0., 6.8, 13.7, 20.1):
        c = com + [0, 0, dz / 1000]
        hs = [U(P, c, h, math.radians(a)) for a in range(0, 181, 5)]
        h0 = hs[0]; mx = max(hs[:19]); amax = 5 * int(np.argmax(hs[:19]))
        print('  COM +%4.1f mm: h(0)=%.1f mm, barrier %.1f mm at %d deg (%.2f J), h(90)-h(0) %.1f mm; h every 15 deg: %s' % (
            dz, 1000 * h0, 1000 * (mx - h0), amax, M * 9.81 * (mx - h0), 1000 * (hs[18] - h0),
            ' '.join('%.0f' % (1000 * (v - h0)) for v in hs[::3])))
if OUT:
    np.savez(OUT, P=P, com=com, M=M, yaw=yaw, Wb=world_T('base_chassis'))
    print('saved', OUT)
