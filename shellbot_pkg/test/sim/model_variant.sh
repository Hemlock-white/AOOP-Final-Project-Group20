#!/bin/bash
# model_variant.sh <name> <clamp 50|100|lock> <bottom flat|cap|ball> <chassis_dz_mm> <angular_decay> [cap_stl, default /tmp/cap.stl]
# Inside the container. Writes /tmp/models_<name> (a copy of models/) and /tmp/urdf_<name>.xml; launch with
# model:=/tmp/models_<name>/shell_robot.urdf.xacro. Report section 6.6, realistic re-run:
#   back-EMF damping b = stall torque / no-load speed on every joint (AX-12A 0.24, AX-18A 0.18 N m s/rad),
#   implicit (ODE's explicit damping diverges on the light upper-leg links);
#   clamp 50 = repository effort limits (half stall), 100 = full stall (1.471 / 1.765 N m), lock = 50 but all lower-shell joints
#   q1-q4 at 10 N m (an ideal latch that keeps the closed shells rigid; not a real motor);
#   bottom cap = /tmp/cap.stl from make_cap.py, ball = ideal sphere r 0.1681 m;
#   chassis mass moved up chassis_dz_mm; angular velocity decay on the body (0.0003 ~ 5-8 s spin time constant).
set -e; n=$1; d=/tmp/models_$n; P=$(rospack find shellbot_pkg); CAP=${6:-/tmp/cap.stl}
rm -rf $d; cp -r $P/models $d; sed -i "s#\$(find shellbot_pkg)/models/#$d/#g" $d/*.xacro
B=$d/shell_robot_bottom_leg.urdf.xacro; U=$d/shell_robot_upper_leg.urdf.xacro
for l in 104 113 131; do sed -i "${l}s#damping=\"6e-10\"#damping=\"0.24\"#" $B; done      # AX-12A: 1.5 N m / 6.2 rad/s
sed -i "122s#damping=\"6e-10\"#damping=\"0.18\"#" $B                                   # AX-18A: 1.8 N m / 10.2 rad/s
for l in 41 69; do sed -i "${l}s#damping=\"6e-10\"#damping=\"0.24\"#" $U; done
if [ "$2" = lock ]; then for l in 103 112 121 130; do sed -i "${l}s#effort=\"\${AX_1[28]A_maxeffort}\"#effort=\"10\"#" $B; done; fi   # lower q1-q4 at 10 N m: an ideal latch
if [ "$2" = 100 ]; then sed -i 's#name="AX_12A_maxeffort" value="0.736"#name="AX_12A_maxeffort" value="1.471"#; s#name="AX_18A_maxeffort" value="0.882"#name="AX_18A_maxeffort" value="1.765"#' $d/variables.urdf.xacro; fi
python3 - $d/chassis.urdf.xacro "$3" "$4" "$5" "$CAP" <<PY
import sys
f, bottom, dz, dec, cap = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4], sys.argv[5]
t = open(f).read()
a = '<origin rpy ="0 0 0" xyz="0 0 0"/>'
assert t.count(a) == 1; t = t.replace(a, '<origin rpy ="0 0 0" xyz="0 0 %.3f"/>' % (dz / 1000))
v = """        <visual>
        	<xacro:visual_off_base_link/>"""
assert t.count(v) == 1
if bottom == 'cap':
    t = t.replace(v, '        <collision name="bottom_cap"><origin rpy="0 0 0" xyz="0 0 0"/><geometry><mesh filename="file://' + cap + '" scale="1 1 1"/></geometry></collision>\n' + v)
elif bottom == 'ball':
    t = t.replace(v, '        <collision name="ideal_ball"><origin rpy="0 0 0" xyz="0 0 -0.0043"/><geometry><sphere radius="0.1681"/></geometry></collision>\n' + v)
g = '<gazebo reference="base_chassis"></gazebo>'
assert t.count(g) == 1
t = t.replace(g, '<gazebo reference="base_chassis"><velocity_decay><linear>0</linear><angular>%s</angular></velocity_decay></gazebo>' % dec)
open(f, 'w').write(t)
PY
python3 - $d/shell_robot.urdf.xacro <<PY2
import sys
f = sys.argv[1]; t = open(f).read()
names = ['q_b_%d_%d' % (i, j) for i in range(1, 7) for j in range(1, 5)] + ['q_u_%d_%d' % (i, j) for i in range(1, 7) for j in (1, 2)]
tags = ''.join('  <gazebo reference="%s"><implicitSpringDamper>true</implicitSpringDamper></gazebo>\n' % n for n in names)
i = t.rindex('</robot>'); t = t[:i] + tags + t[i:]; open(f, 'w').write(t)
PY2
xacro $d/shell_robot.urdf.xacro > /tmp/urdf_$n.xml
echo "$n: implicit $(grep -c implicitSpringDamper /tmp/urdf_$n.xml), damping $(grep -o 'damping="0.2[4]"' /tmp/urdf_$n.xml | wc -l)x0.24 $(grep -o 'damping="0.18"' /tmp/urdf_$n.xml | wc -l)x0.18, q_b_1_3 $(grep -A3 'joint name="q_b_1_3"' /tmp/urdf_$n.xml | grep -o 'effort="[0-9.]*"'), q_b_1_1 $(grep -A3 'joint name="q_b_1_1"' /tmp/urdf_$n.xml | grep -o 'effort="[0-9.]*"'), cap $(grep -c bottom_cap /tmp/urdf_$n.xml), ball $(grep -c ideal_ball /tmp/urdf_$n.xml), decay $(grep -o '<angular>[0-9.e-]*</angular>' /tmp/urdf_$n.xml), chassis $(grep -m1 -A1 '<mass value="1.007"' /tmp/urdf_$n.xml | grep -o 'xyz="[^"]*"')"
