"""Zero the index_pos field of a (truncated) ROS bag v2.0 so `rosbag reindex` accepts it."""
import struct
import sys

path = sys.argv[1]
with open(path, 'r+b') as f:
    head = f.read(4096)
    i = head.find(b'index_pos=')
    if not head.startswith(b'#ROSBAG V2.0\n') or i < 0:
        sys.exit('[unindex] %s: not a rosbag v2.0 file' % path)
    old = struct.unpack('<Q', head[i + 10:i + 18])[0]
    f.seek(i + 10)
    f.write(struct.pack('<Q', 0))
    print('[unindex] %s: index_pos %d -> 0' % (path, old))
