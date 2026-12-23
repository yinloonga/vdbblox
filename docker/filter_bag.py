"""Keep every n-th cloud of a bag (first one included) and all other messages of the given topics.

usage: filter_bag.py IN OUT CLOUD_TOPIC EVERY_N [SKIP_SECONDS] [OTHER_TOPIC ...]
The output is uncompressed, so that playback speed does not depend on bz2. The index is used to skip the
unwanted clouds, so that their (compressed) chunks are never read.
"""
import sys

import rosbag
import rospy


def main():
    src, dst, cloud, every = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
    skip = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
    others = sys.argv[6:]
    with rosbag.Bag(src) as bag, rosbag.Bag(dst, "w") as out:
        start = rospy.Time(bag.get_start_time() + skip)
        clouds = list(bag._get_entries(bag._get_connections([cloud]), start))
        rest = list(bag._get_entries(bag._get_connections(others), start)) if others else []
        wanted = sorted(clouds[::every] + rest, key=lambda e: e.time.to_nsec())
        for entry in wanted:
            topic, msg, stamp = bag._reader.seek_and_read_message_data_record((entry.chunk_pos, entry.offset), True)
            out.write(topic, msg, stamp, raw=True)
    print("[filter] clouds in %d, kept %d, other messages %d" % (len(clouds), len(clouds[::every]), len(rest)))


if __name__ == "__main__":
    main()
