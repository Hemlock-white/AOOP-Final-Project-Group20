"""Robot mass centre (URDF inertials + Gazebo link poses) vs the centre of the sphere fitted to the shell meshes.
The last line refers to the lower shells only, which stay closed when the upper shells open (the all-shell fit
moves with them). Note the lower- and upper-shell sphere centres differ by about 9 mm."""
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
def fit(P):
    A = np.c_[2 * P, np.ones(len(P))]; b = (P ** 2).sum(1)
    x = np.linalg.lstsq(A, b, rcond=None)[0]; c = x[:3]; return c, np.sqrt(x[3] + c.dot(c))
P = np.vstack(pts)
c, r = fit(P)
c_low, r_low = fit(np.vstack(pts[:6]))     # lower shells only: they stay closed when the upper shells open
print('mass %.3f kg, COM (%.4f %.4f %.4f), fitted sphere centre (%.4f %.4f %.4f) r %.4f, lowest point z %.4f' % (M, *com, *c, r, P[:, 2].min()))
for g, (mg, mz) in sorted(groups.items()):
    print('  %-14s mass %.3f kg  mean z %.4f  (%+.1f mm from sphere centre)' % (g, mg, mz / mg, (mz / mg - c[2]) * 1000))
print('COM below sphere centre by %.1f mm; horizontal offset %.1f mm' % ((c[2] - com[2]) * 1000, np.hypot(*(com - c)[:2]) * 1000))
print('COM world z %.4f; lower-shell sphere centre z %.4f (r %.4f); COM below it %.1f mm' % (com[2], c_low[2], r_low, (c_low[2] - com[2]) * 1000))
