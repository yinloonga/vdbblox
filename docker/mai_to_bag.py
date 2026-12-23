"""MaiCity to ROS 1 bag: mai_to_bag.py IN.db3 OUT.bag

IN.db3 is the ROS 2 (CDR) conversion of the official 01.bag with /velodyne_points and /tf.
Clouds and transforms are copied; each transform is written just before its cloud.
"""
import sqlite3
import struct
import sys

import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage


class Cdr:
    """Little-endian CDR reader (offsets are relative to the 4-byte encapsulation header)."""

    def __init__(self, buf):
        self.buf, self.pos = buf[4:], 0

    def get(self, code):
        size = struct.calcsize(code)
        self.pos += -self.pos % size
        val = struct.unpack_from("<" + code, self.buf, self.pos)[0]
        self.pos += size
        return val

    def string(self):
        n = self.get("I")
        val = self.buf[self.pos:self.pos + n - 1].decode()
        self.pos += n
        return val

    def raw(self):
        n = self.get("I")
        val = self.buf[self.pos:self.pos + n]
        self.pos += n
        return val

    def header(self, header):
        header.stamp = rospy.Time(self.get("i"), self.get("I"))
        header.frame_id = self.string()


def cloud(buf):
    c, m = Cdr(buf), PointCloud2()
    c.header(m.header)
    m.height, m.width = c.get("I"), c.get("I")
    for _ in range(c.get("I")):
        m.fields.append(PointField(c.string(), c.get("I"), c.get("B"), c.get("I")))
    m.is_bigendian = bool(c.get("B"))
    m.point_step, m.row_step = c.get("I"), c.get("I")
    m.data = c.raw()
    m.is_dense = bool(c.get("B"))
    return m


def transforms(buf):
    c, m = Cdr(buf), TFMessage()
    for _ in range(c.get("I")):
        t = TransformStamped()
        c.header(t.header)
        t.child_frame_id = c.string()
        v, q = t.transform.translation, t.transform.rotation
        v.x, v.y, v.z = c.get("d"), c.get("d"), c.get("d")
        q.x, q.y, q.z, q.w = c.get("d"), c.get("d"), c.get("d"), c.get("d")
        m.transforms.append(t)
    return m


def main():
    db = sqlite3.connect("file:%s?mode=ro&immutable=1" % sys.argv[1], uri=True)
    topics = dict(db.execute("select id, name from topics"))
    rows = []
    for topic, data in db.execute("select topic_id, data from messages"):
        if topics[topic] == "/tf":
            msg = transforms(data)
            rows.append((msg.transforms[0].header.stamp.to_sec(), 0, "/tf", msg))
        elif topics[topic] == "/velodyne_points":
            msg = cloud(data)
            rows.append((msg.header.stamp.to_sec(), 1, "/velodyne_points", msg))
    rows.sort(key=lambda r: r[:2])
    with rosbag.Bag(sys.argv[2], "w") as out:
        for stamp, _, topic, msg in rows:
            out.write(topic, msg, rospy.Time.from_sec(max(stamp, 0.001)))
    first = next(r for r in rows if r[1] == 1)[3]
    print("[mai] messages %d, first cloud %d points, fields %s, frame %s" % (
        len(rows), first.width * first.height, [f.name for f in first.fields], first.header.frame_id))
    print("[mai] first tf %s, stamps %.3f to %.3f" % (rows[0][3], rows[0][0], rows[-1][0]))


if __name__ == "__main__":
    main()
