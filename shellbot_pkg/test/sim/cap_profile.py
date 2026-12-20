#!/usr/bin/env python3
"""Offline (numpy, scipy, PIL; no ROS). Why the closed robot with a bottom cap rests at a tilt, and which cap removes it.

Input: the .npz from tilt_profile.py (shell points of the closed robot in Gazebo, mass centre, base_chassis pose Wb).
Everything is moved into the base_chassis frame; the outer-shell sphere has its centre at (0, 0, -4.3 mm) and
radius 0.1681 m (make_cap.py). The robot is treated as rigid: tilted so that body direction u points straight down,
the mass centre stands h(u) = max_p (p - com).u above the ground (support function of the hull). Stable rests are
local minima of h over the sphere of directions; the gravity torque about the contact is M g dh/dtheta.

Prints, for each cap (polar extent in deg; 0 = no cap):
  * the radial deficit of the shells w.r.t. the outer sphere vs polar angle (min / median / max over azimuth),
  * h(tilt) in 0.5 deg steps towards each sector centre and each seam, local minima and barriers,
  * 2-D local minima of h(tilt, azimuth) and the points that carry the contact there.
Writes PNG pictures to the output folder.
args: pts.npz out_dir [cap_deg ...]   (default caps: 0 17 25 30 35 40)
      options: --com-dz MM  move the mass centre up along the body axis (chassis mass raised)
               --cap-dr MM  cap radius change (make_cap.py dr_mm), negative = cap inside the outer sphere"""
import sys, math, os, numpy as np
from scipy.spatial import ConvexHull
from PIL import Image, ImageDraw

R, CZ = 0.1681, -0.0043
args = [a for a in sys.argv[1:]]
dz = 0.; cdr = 0.
if '--cap-dr' in args:
    i = args.index('--cap-dr'); cdr = float(args[i + 1]) / 1000; del args[i:i + 2]
if '--com-dz' in args:
    i = args.index('--com-dz'); dz = float(args[i + 1]) / 1000; del args[i:i + 2]
npz, out = args[0], args[1]
caps = [float(a) for a in args[2:]] or [0., 17., 25., 30., 35., 40.]
os.makedirs(out, exist_ok=True)
d = np.load(npz)
Wb = d['Wb']; Ri, ti = Wb[:3, :3].T, -Wb[:3, :3].T.dot(Wb[:3, 3])
P = (Ri.dot(d['P'].T)).T + ti                       # shell points, base_chassis frame
com = Ri.dot(d['com']) + ti + [0, 0, dz]
M = float(d['M']); g = 9.81
c = np.array([0, 0, CZ])
NB, NU = 17352, 33372                               # vertices of bottom_shell.stl / upper_shell.stl
assert len(P) == 6 * (NB + NU)
owner = np.r_[np.repeat(np.arange(6), NB), np.repeat(np.arange(6, 12), NU)]   # 6 bottom, then 6 upper (tilt_profile.py)
print('mass %.3f kg, COM in base_chassis (mm): %s, %.1f mm below the sphere centre' % (M, np.round(1000 * com, 1), 1000 * (CZ - com[2])))

# azimuth of each bottom shell's centre (body frame), for sector / seam directions
az_sh = []
for i in range(6):
    Q = P[owner == i] - c; Q = Q[Q[:, 2] < -0.05]
    az_sh.append(math.degrees(math.atan2(Q[:, 1].mean(), Q[:, 0].mean())) % 360)
order = np.argsort(az_sh); az_sorted = np.array(az_sh)[order]
print('bottom shell centre azimuths (deg, shell index 0-5):', ', '.join('%d:%.1f' % (i, az_sh[i]) for i in range(6)))
seams = [((az_sorted[k] + ((az_sorted[(k + 1) % 6] - az_sorted[k]) % 360) / 2) % 360) for k in range(6)]
print('seam azimuths:', ' '.join('%.1f' % s for s in seams))

def cap_points(deg, nt=60, na=360):
    if deg <= 0: return np.zeros((0, 3))
    t = np.radians(np.linspace(0, deg, nt)); a = np.radians(np.linspace(0, 360, na, endpoint=False))
    T, A = np.meshgrid(t, a)
    Rc = R + cdr
    return np.c_[(Rc * np.sin(T) * np.cos(A)).ravel(), (Rc * np.sin(T) * np.sin(A)).ravel(), CZ - (Rc * np.cos(T)).ravel()]

def support(U, Q):       # max_q q.u for every direction in U (..., 3); row by row to keep memory small (< ~50 MB)
    out = np.empty(U.shape[:-1])
    for i in range(U.shape[0]): out[i] = (U[i].reshape(-1, 3).dot(Q.T)).max(-1).reshape(U.shape[1:-1])
    return out

def u_of(theta, beta):   # body direction that points down when tilted by theta towards azimuth beta
    return np.stack([np.sin(theta) * np.cos(beta), np.sin(theta) * np.sin(beta), -np.cos(theta)], -1)

# radial deficit of the shells: support of the shells in direction u minus R (negative = inside the sphere)
low = P[(P - c).dot([0, 0, -1]) > -0.06]            # lower part is enough for polar < ~110 deg
hull_sh = low[ConvexHull(low).vertices]
pol = np.arange(0, 60.5, 0.5); azs = np.arange(0, 360, 1.)
TT, BB = np.meshgrid(np.radians(pol), np.radians(azs), indexing='ij')
U = u_of(TT, BB)
supp = support(U, hull_sh - c) - R
print('\nshell surface vs the outer sphere (support - R, mm) by polar angle, over azimuth: min / median / max')
for k in range(0, len(pol), 4):
    print('  %5.1f deg: %6.1f %6.1f %6.1f' % (pol[k], *(1000 * np.percentile(supp[k], [0, 50, 100]))))
# picture: deficit map, polar 0-60 (rows) x azimuth 0-360 (cols)
def heat(a, lo, hi, path, marks=()):
    x = np.clip((a - lo) / (hi - lo), 0, 1)
    rgb = np.stack([np.interp(x, [0, .5, 1], [40, 245, 200]), np.interp(x, [0, .5, 1], [60, 245, 40]), np.interp(x, [0, .5, 1], [200, 245, 40])], -1).astype(np.uint8)
    im = Image.fromarray(rgb).resize((a.shape[1] * 3, a.shape[0] * 4), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    for row, txt in marks: dr.line([(0, row * 4), (im.width, row * 4)], fill=(0, 0, 0)); dr.text((4, row * 4 + 2), txt, fill=(0, 0, 0))
    for s in seams: dr.line([(s * 3, 0), (s * 3, im.height)], fill=(90, 90, 90))
    im.save(path)
heat(1000 * supp, -12, 4, os.path.join(out, 'shell_deficit.png'), [(int(p * 2), '%d deg' % p) for p in (10, 17, 20, 30, 40, 50)])
print('  picture: shell_deficit.png (rows polar 0-60 deg, 0.5 deg/row; cols azimuth 0-360; blue = inside the sphere, -12 mm; red = outside, +4 mm; grey lines = seams)')

def analyse(deg):
    pts = np.vstack([hull_sh, cap_points(deg)])
    pts = pts[ConvexHull(pts).vertices]
    tag = 'cap %g deg' % deg if deg else 'no cap (shells only)'
    th = np.arange(0, 120.5, 0.5); be = np.arange(0, 360, 1.)
    TT, BB = np.meshgrid(np.radians(th), np.radians(be), indexing='ij')
    H = support(u_of(TT, BB), pts - com)          # COM height (m)
    h0 = H[0].mean()
    print('\n=== %s: h(0) = %.1f mm' % (tag, 1000 * h0))
    res = {}
    for lbl, b in [('sector %d' % i, az_sh[i]) for i in range(6)] + [('seam %d' % k, seams[k]) for k in range(6)]:
        j = int(round(b)) % 360
        h = H[:, j]
        mins = [k for k in range(1, len(th) - 1) if h[k] < h[k - 1] and h[k] <= h[k + 1] and th[k] > 1]
        txt = ', '.join('min %.1f deg (%.1f mm below the barrier at %.1f deg)' % (th[k], 1000 * (h[:k].max() - h[k]), th[int(np.argmax(h[:k]))]) for k in mins) or 'no local minimum'
        print('  towards %-8s (az %5.1f): h-h0 at 10/20/25/30/35/40/50 deg: %s mm; %s' % (lbl, b,
              ' '.join('%5.1f' % (1000 * (h[int(a * 2)] - h0)) for a in (10, 20, 25, 30, 35, 40, 50)), txt))
        res[lbl] = (b, h)
    # 2-D rests: minima of h within +-2 deg tilt and +-4 deg azimuth (removes sub-degree mesh-facet minima), tilt > 2 deg
    from scipy.ndimage import minimum_filter
    mf = minimum_filter(H, size=(9, 9), mode=('nearest', 'wrap'))
    ii, jj = np.where((H <= mf + 1e-12) & (th[:, None] > 2) & (th[:, None] < th[-1] - 2))
    mins2 = [(th[i], be[j], H[i, j]) for i, j in zip(ii, jj)]
    if mins2:
        print('  2-D rests (tilt, azimuth, h-h0 mm; contact points owner@(polar, az), owner 0-5 lower shells, 6-11 upper, -1 cap):')
        for t, b, v in mins2:
            u = u_of(math.radians(t), math.radians(b))
            s = (pts - com).dot(u); top = np.argsort(-s)[:40]; top = top[s[top] > s.max() - 0.0005]
            cps = []
            for k in top:
                p = pts[k]; q = p - c
                if deg and abs(np.linalg.norm(q) - R - cdr) < 1e-7 and math.degrees(math.acos(-q[2] / np.linalg.norm(q))) <= deg + 1e-6:
                    o = -1
                else:
                    o = int(owner[np.argmin(np.abs(P - p).sum(1))])
                cps.append((o, math.degrees(math.acos(-q[2] / np.linalg.norm(q))), math.degrees(math.atan2(q[1], q[0])) % 360))
            uniq = sorted(set((o, round(a), round(b2)) for o, a, b2 in cps))
            i0 = int(round(t * 2)); j0 = int(round(b)) % 360; depth = min(H[:i0, j0].max(), H[i0:, j0].max()) - v
            print('    %5.1f deg, az %5.1f: %.1f mm, depth along the tilt %.2f mm (%.3f J); contacts %s' % (t, b, 1000 * (v - h0), 1000 * depth, M * g * depth, ' '.join('%d@(%d,%d)' % x for x in uniq[:8])))
    else:
        print('  2-D rests: none beyond 2 deg')
    return th, H, h0, res, mins2

prof = {deg: analyse(deg) for deg in caps}

# picture: h(theta) towards sector 0..5 and seams for each cap, one panel per cap
Wp, Hp, pad = 360, 220, 30
im = Image.new('RGB', (Wp * len(caps) + pad, Hp + 2 * pad), 'white'); dr = ImageDraw.Draw(im)
for n, deg in enumerate(caps):
    th, H, h0, res, _ = prof[deg]
    x0 = pad + n * Wp
    def xy(t, v): return (x0 + t / 90 * (Wp - 20), pad + Hp - (v * 1000 + 5) / 45 * Hp)
    dr.rectangle([xy(0, 0.040), xy(90, -0.005)], outline=(0, 0, 0))
    for t in (17, 30, 45, 60): dr.line([xy(t, -0.005), xy(t, 0.040)], fill=(220, 220, 220)); dr.text(xy(t, -0.004), str(t), fill=(0, 0, 0))
    for mm in (0, 10, 20, 30): dr.line([xy(0, mm / 1000), xy(90, mm / 1000)], fill=(230, 230, 230)); dr.text(xy(1, mm / 1000), '%d' % mm, fill=(120, 120, 120))
    for lbl, (b, h) in res.items():
        col = (200, 40, 40) if lbl.startswith('sector') else (40, 40, 200)
        dr.line([xy(t, v - h0) for t, v in zip(th, h)], fill=col, width=1)
    dr.text((x0 + 5, 5), ('cap %g deg' % deg if deg else 'no cap') + ': COM height - h(0), mm vs tilt deg', fill=(0, 0, 0))
dr.text((pad, Hp + pad + 8), 'red: towards a sector centre, blue: towards a seam (rigid closed robot, k50 Gazebo pose)', fill=(0, 0, 0))
im.save(os.path.join(out, 'tilt_profiles.png'))
print('\npicture: tilt_profiles.png')
np.savez(os.path.join(out, 'profiles.npz'), caps=caps, **{'H_%g' % k: v[1] for k, v in prof.items()}, th=prof[caps[0]][0])
