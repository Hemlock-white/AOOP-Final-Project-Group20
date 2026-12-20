#!/usr/bin/env python3
"""Offline (no ROS). Round the bottom of the closed robot: points of the lower-shell mesh within CAP deg of the
pole (closed pose) move radially out by the recess depth, and each shell gets a patch of the outer sphere from
its tip to the pole, with GAP free on each side. Writes the new STL and prints the tilt profile before/after.
Note: in Gazebo this mesh alone does not work (closing ends at the flat-bottom height, q3 cannot carry the
weight near the pole); see README, ideal-ball test.
args: shell_pts.npz (from tilt_profile.py) meshes/bottom_shell.stl out.stl"""
import sys, math, struct, numpy as np
d = np.load(sys.argv[1]); P = d['P']; com = d['com']; M = float(d['M']); yaw = float(d['yaw'])
raw = open(sys.argv[2], 'rb').read(); nt = struct.unpack('<I', raw[80:84])[0]
tri = np.frombuffer(raw[84:84 + 50 * nt], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
V = tri['v'].reshape(-1, 3).astype(float) * 0.001
n = len(V); low = P[:6 * n]
A = np.c_[2 * low, np.ones(len(low))]; b = (low ** 2).sum(1); x = np.linalg.lstsq(A, b, rcond=None)[0]; c = x[:3]
CAP = 15.5
def polar(W):
    v = W - c; rho = np.linalg.norm(v, axis=1); return v, rho, np.degrees(np.arccos(np.clip(-v[:, 2] / rho, -1, 1)))
v, rho, th = polar(low)
R_out = rho[(th > 20) & (th < 60)].max(); cap_out = rho[th < CAP].max(); delta = R_out - cap_out
print('centre z %.4f, outer radius %.1f mm, cap outer radius %.1f mm, shift %.1f mm' % (c[2], 1000 * R_out, 1000 * cap_out, 1000 * delta))
def shift(W):
    v, rho, th = polar(W); s = np.where(th < CAP, delta, 0.)
    return W + v / rho[:, None] * s[:, None]
# shell 1 world points <-> local vertices: rigid transform (Kabsch)
W1 = P[:n]; mv, mw = V.mean(0), W1.mean(0)
U, S, Vt = np.linalg.svd((V - mv).T.dot(W1 - mw)); Rm = (U.dot(Vt)).T
if np.linalg.det(Rm) < 0: raise SystemExit('reflection')
print('fit residual %.3f mm' % (1000 * np.abs(Rm.dot((V - mv).T).T + mw - W1).max()))
W1n = shift(W1); Vn = Rm.T.dot((W1n - mw).T).T + mv
tv = Vn.reshape(-1, 3, 3); nrm = np.cross(tv[:, 1] - tv[:, 0], tv[:, 2] - tv[:, 0]); nrm /= np.maximum(np.linalg.norm(nrm, axis=1)[:, None], 1e-12)
out = np.zeros(nt, dtype=tri.dtype); out['n'] = nrm; out['v'] = (Vn * 1000).reshape(-1, 9); out['a'] = 0
open(sys.argv[3], 'wb').write(raw[:80] + struct.pack('<I', nt) + out.tobytes())
print('moved %d of %d vertices' % ((np.linalg.norm(Vn - V, axis=1) > 1e-6).sum(), len(V)))
# offline check: energy profile with all six shells rounded (shift in world, same rule)
Pn = P.copy(); Pn[:6 * n] = shift(low)
h2 = -72 * math.pi / 180 + 2 * math.pi / 3 + math.pi / 3 + yaw; ax = np.array([-math.sin(h2), math.cos(h2), 0.])
def Rot(a):
    x_, y_, z_ = ax; cc, s = math.cos(a), math.sin(a); C = 1 - cc
    return np.array([[cc+x_*x_*C, x_*y_*C-z_*s, x_*z_*C+y_*s], [y_*x_*C+z_*s, cc+y_*y_*C, y_*z_*C-x_*s], [z_*x_*C-y_*s, z_*y_*C+x_*s, cc+z_*z_*C]])
for lbl, PP in (('original', P), ('rounded', Pn)):
    for dz in (0., 13.7):
        cm = com + [0, 0, dz / 1000]
        hs = np.array([-(Rot(math.radians(a)).dot((PP - cm).T))[2].min() for a in range(0, 121)]); hs = 1000 * (hs - hs[0])
        print('%-8s COM +%4.1f: start torque %.2f N m; h every 10 deg: %s' % (lbl, dz, M * 9.81 * (hs[1] / 1000) / math.radians(1),
              ' '.join('%.1f' % v_ for v_ in hs[0:121:10])))

# ---- pole patch: extend each shell's sector of the sphere (radius R_out) from its inner edge to the pole ----
v1, rho1, th1 = polar(W1n)
az1 = np.arctan2(v1[:, 1], v1[:, 0])
cap = th1 < CAP + 3
ref = np.angle(np.exp(1j * az1[cap]).mean())
daz = np.angle(np.exp(1j * (az1[cap] - ref)))
a0, a1 = ref + daz.min(), ref + daz.max(); tin = th1[cap].min()
print('shell 1 cap azimuth %.1f..%.1f deg, inner polar edge %.1f deg' % (math.degrees(a0), math.degrees(a1), tin))
GAP = 1.0e-3                                       # [m] kept free on each sector edge: the shells self-collide
smax = R_out * math.sin(math.radians(tin + 1.0)); sg = np.linspace(2.5 * GAP / math.sin((a1 - a0) / 2), smax, 8)
def P3(s, a): return c + np.array([s * math.cos(a), s * math.sin(a), -math.sqrt(R_out ** 2 - s ** 2)])
G = np.array([[P3(s, a0 + math.asin(GAP / s) + u * (a1 - a0 - 2 * math.asin(GAP / s))) for u in np.linspace(0, 1, 13)] for s in sg])
thg = sg; azg = range(13)
tris = []
for i in range(len(thg) - 1):
    for j in range(len(azg) - 1):
        q = [G[i, j], G[i + 1, j], G[i + 1, j + 1], G[i, j + 1]]
        for t3 in ([q[0], q[1], q[2]], [q[0], q[2], q[3]]):
            tris.append(t3); tris.append([t3[0], t3[2], t3[1]])     # both windings
T3 = np.array(tris); L3 = Rm.T.dot((T3.reshape(-1, 3) - mw).T).T + mv
nn = np.cross(T3[:, 1] - T3[:, 0], T3[:, 2] - T3[:, 0])
nn = Rm.T.dot(nn.T).T; nn /= np.maximum(np.linalg.norm(nn, axis=1)[:, None], 1e-12)
ext = np.zeros(len(T3), dtype=tri.dtype); ext['n'] = nn; ext['v'] = (L3 * 1000).reshape(-1, 9); ext['a'] = 0
open(sys.argv[3], 'wb').write(raw[:80] + struct.pack('<I', nt + len(T3)) + out.tobytes() + ext.tobytes())
print('patch: %d triangles added' % len(T3))
# offline check with the patch on all six shells (rotate shell 1's patch by k*60 deg about the polar axis)
pts_patch = T3.reshape(-1, 3)
def rotz(W, a):
    cc, s = math.cos(a), math.sin(a); Rz = np.array([[cc, -s, 0], [s, cc, 0], [0, 0, 1.]]); return (Rz.dot((W - c).T)).T + c
Pp = np.vstack([Pn] + [rotz(pts_patch, k * math.pi / 3) for k in range(6)])
for dz in (0., 13.7):
    cm = com + [0, 0, dz / 1000]
    hs = np.array([-(Rot(math.radians(a)).dot((Pp - cm).T))[2].min() for a in range(0, 121)]); hs = 1000 * (hs - hs[0])
    print('rounded+patch COM +%4.1f: start torque %.2f N m; h every 10 deg: %s' % (dz, M * 9.81 * (hs[1] / 1000) / math.radians(1), ' '.join('%.1f' % v_ for v_ in hs[0:121:10])))
print('closed sphere now rests %.1f mm lower than before (body rises by this much)' % (1000 * (Pp[:, 2].min() - P[:, 2].min()) * -1))
