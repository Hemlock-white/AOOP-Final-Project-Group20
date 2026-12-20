#!/usr/bin/env python3
"""Offline. Writes the bottom-cap collision mesh used by model_variant.sh (bottom cap): a 5 mm thick spherical cap of
the outer shell radius (0.1681 m) covering POLAR deg around the pole, in the base_chassis frame (sphere centre
4.3 mm below base_chassis), metres. args: out.stl [polar_deg, default 17] [dr_mm, default 0: radius change, negative =
cap inside the outer sphere so that the shells take over the contact with no proud rim]"""
import sys, math, struct, numpy as np
out = sys.argv[1]; TH = math.radians(float(sys.argv[2]) if len(sys.argv) > 2 else 17.)
dr = float(sys.argv[3]) / 1000 if len(sys.argv) > 3 else 0.
c = np.array([0, 0, -0.0043]); ro, ri = 0.1681 + dr, 0.1631 + dr; NA, NT = 72, 17
def p(r, t, a): return c + r * np.array([math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), -math.cos(t)])
tris = []
ts = np.linspace(0, TH, NT + 1); az = np.linspace(0, 2 * math.pi, NA + 1)
for r, outer in ((ro, True), (ri, False)):
    for i in range(NT):
        for j in range(NA):
            a, b, cc, d = p(r, ts[i], az[j]), p(r, ts[i + 1], az[j]), p(r, ts[i + 1], az[j + 1]), p(r, ts[i], az[j + 1])
            tris += [(a, cc, b), (a, d, cc)] if outer else [(a, b, cc), (a, cc, d)]
for j in range(NA):                      # rim
    a, b, cc, d = p(ro, TH, az[j]), p(ri, TH, az[j]), p(ri, TH, az[j + 1]), p(ro, TH, az[j + 1])
    tris += [(a, b, cc), (a, cc, d)]
buf = bytearray(b'bottom cap' + b' ' * 70) + struct.pack('<I', len(tris))
for t in tris:
    n = np.cross(t[1] - t[0], t[2] - t[0]); n = n / (np.linalg.norm(n) + 1e-15)
    buf += struct.pack('<12fH', *n, *t[0], *t[1], *t[2], 0)
open(out, 'wb').write(buf)
print('%d triangles, rim radius %.1f mm' % (len(tris), 1000 * ro * math.sin(TH)))
