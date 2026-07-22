#!/usr/bin/env python
"""Convert binary PCL PointXYZI .pcd files into a single rosbag of sensor_msgs/PointCloud2,
for inspection in Foxglove. No pcl_ros dependency; hand-parses the PCD header/binary body."""
import sys
import struct
import rospy
import rosbag
from sensor_msgs.msg import PointField
from sensor_msgs import point_cloud2

TYPE_MAP = {
    ('F', 4): (PointField.FLOAT32, 'f'),
    ('F', 8): (PointField.FLOAT64, 'd'),
    ('U', 1): (PointField.UINT8, 'B'),
    ('U', 2): (PointField.UINT16, 'H'),
    ('U', 4): (PointField.UINT32, 'I'),
    ('I', 4): (PointField.INT32, 'i'),
}


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError('unexpected EOF reading PCD header: %s' % path)
            line = line.decode('ascii', errors='ignore').strip()
            if not line or line.startswith('#'):
                continue
            key, _, rest = line.partition(' ')
            header[key] = rest
            if key == 'DATA':
                break

        if header['DATA'].strip() != 'binary':
            raise ValueError('only DATA binary PCDs are supported, got: %s' % header['DATA'])

        fields = header['FIELDS'].split()
        sizes = [int(x) for x in header['SIZE'].split()]
        types = header['TYPE'].split()
        counts = [int(x) for x in header['COUNT'].split()]
        n_points = int(header['POINTS'])

        point_fields = []
        struct_fmt = '<'
        offset = 0
        for name, size, typ, count in zip(fields, sizes, types, counts):
            if count != 1:
                raise ValueError('only COUNT 1 fields supported, field %s has COUNT %d' % (name, count))
            datatype, fmt_char = TYPE_MAP[(typ, size)]
            point_fields.append(PointField(name=name, offset=offset, datatype=datatype, count=1))
            struct_fmt += fmt_char
            offset += size

        point_step = offset
        raw = f.read(n_points * point_step)
        if len(raw) != n_points * point_step:
            raise ValueError('truncated PCD data in %s: expected %d bytes, got %d' % (path, n_points * point_step, len(raw)))

        unpacker = struct.Struct(struct_fmt)
        points = [unpacker.unpack_from(raw, i * point_step) for i in range(n_points)]
        return point_fields, points


def main():
    if len(sys.argv) < 3:
        print('usage: pcd_to_bag.py out.bag name1.pcd:/topic1 [name2.pcd:/topic2 ...]')
        sys.exit(1)

    out_bag = sys.argv[1]
    bag = rosbag.Bag(out_bag, 'w')
    try:
        stamp = rospy.Time.from_sec(0.0)
        try:
            stamp = rospy.Time.now()
        except Exception:
            pass
        for spec in sys.argv[2:]:
            pcd_path, _, topic = spec.partition(':')
            if not topic:
                raise ValueError('spec must be path.pcd:/topic_name, got: %s' % spec)
            fields, points = read_pcd(pcd_path)
            print('%s -> %s : %d points' % (pcd_path, topic, len(points)))
            cloud_msg = point_cloud2.create_cloud(
                header=rospy.Header(frame_id='map', stamp=stamp),
                fields=fields,
                points=points,
            )
            bag.write(topic, cloud_msg, t=stamp)
    finally:
        bag.close()
    print('wrote', out_bag)


if __name__ == '__main__':
    main()
