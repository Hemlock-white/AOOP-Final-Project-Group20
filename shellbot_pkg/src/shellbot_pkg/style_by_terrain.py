#!/usr/bin/env python3
"""Demo: walk the mixed course and pick the gait style for the terrain under the robot (known map).

Classes: TerrainMap (x segments -> terrain class), StyleTable (the style speed table YAML) and
TablePolicy.act(terrain) -> style, which minimises the expected time per metre
1/speed + fail_rate * FAIL_PENALTY_S over the styles that can traverse the terrain.
The node publishes /gait_style on a change (trajectory_handler applies it at the next cycle boundary) and
/cmd_vel = that style's nominal speed straight ahead, and stops at the end of the course.
Position: ground truth from /gazebo/model_states (demo only; the robot's own localisation would replace it).

params: ~table (yaml path), ~segments "x_end:terrain,..." (default = terrain_course.world), ~stop_x
"""
import rospy
import yaml
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates
try:
    import gait_styles
except ImportError:
    from shellbot_pkg import gait_styles

FAIL_PENALTY_S = 60.    # cost of one failure (recovery / re-plan), in seconds


class TerrainMap(object):
    def __init__(self, segments, default='smooth'):
        """segments: list of (x_end, terrain), sorted by x_end"""
        self.segments = sorted(segments)
        self.default = default

    @classmethod
    def parse(cls, text):
        return cls([(float(x), t.strip()) for x, t in (s.split(':') for s in text.split(','))])

    def terrain_at(self, x):
        for x_end, t in self.segments:
            if x < x_end:
                return t
        return self.default


class StyleTable(object):
    def __init__(self, data):
        self.styles = list(data['styles'])
        self.speed = data['speed']
        self.fail = data['fail_rate']

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(yaml.safe_load(f))


class TablePolicy(object):
    """Policy interface: act(observation) -> action; here observation = terrain class, action = style."""

    def __init__(self, table, fallback='careful'):
        self.table = table
        self.fallback = fallback

    def cost(self, style, terrain):
        v = self.table.speed[style][terrain]
        return float('inf') if v <= 0 else 1. / v + self.table.fail[style][terrain] * FAIL_PENALTY_S

    def act(self, terrain):
        best = min(self.table.styles, key=lambda s: self.cost(s, terrain))
        return best if self.cost(best, terrain) < float('inf') else self.fallback


def main():
    rospy.init_node('style_by_terrain')
    table = StyleTable.load(rospy.get_param('~table'))
    tmap = TerrainMap.parse(rospy.get_param('~segments', '0.4:smooth,1.6:smooth,2.8:bumpy,4.0:slippery,5.2:soft'))
    stop_x = float(rospy.get_param('~stop_x', 6.2))
    policy = TablePolicy(table)
    pos = {}

    def on_states(m):
        if 'shellbot' in m.name:
            pos['x'] = m.pose[m.name.index('shellbot')].position.x
    rospy.Subscriber('/gazebo/model_states', ModelStates, on_states, queue_size=1)
    style_pub = rospy.Publisher('gait_style', String, queue_size=1, latch=True)
    cmd_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
    current = None
    rate = rospy.Rate(10)
    rospy.sleep(3.)
    while not rospy.is_shutdown():
        if 'x' not in pos:
            rate.sleep()
            continue
        x = pos['x']
        if x >= stop_x:
            cmd_pub.publish(Twist())
            rospy.loginfo_throttle(10, 'style_by_terrain: end of course at x = %.2f' % x)
            rate.sleep()
            continue
        # look ahead by the foot reach so the style changes before the front feet reach a new terrain
        terrain = tmap.terrain_at(x + 0.3)
        style = policy.act(terrain)
        if style != current:
            style_pub.publish(String(data=style))
            rospy.loginfo('style_by_terrain: x %.2f terrain %s -> %s' % (x, terrain, style))
            current = style
        msg = Twist()
        msg.linear.x = gait_styles.STYLES[style].nominal_speed
        cmd_pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
