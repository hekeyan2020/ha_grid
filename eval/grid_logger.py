#!/usr/bin/env python3
"""Logs every /projected_map message: header stamp, receive time (sim and wall), and zlib-compressed int8 data.
The raw serialized message is parsed directly (rospy would expand int8[] into a Python tuple).
Output: ~out (pickle) written on shutdown."""
import rospy, zlib, pickle, time, struct

rospy.init_node('grid_logger')
OUT = rospy.get_param('~out')
rec = {'info': None, 'frames': []}


def cb(raw):
    b = raw._buff
    o = 4
    sec, nsec = struct.unpack_from('<II', b, o); o += 8
    L, = struct.unpack_from('<I', b, o); o += 4 + L
    o += 8  # map_load_time
    res, w, h = struct.unpack_from('<fII', b, o); o += 12
    ox, oy, oz, qx, qy, qz, qw = struct.unpack_from('<7d', b, o); o += 56
    n, = struct.unpack_from('<I', b, o); o += 4
    if rec['info'] is None:
        rec['info'] = dict(res=res, w=w, h=h, ox=ox, oy=oy)
    rec['frames'].append((sec + nsec * 1e-9, rospy.Time.now().to_sec(), time.time(), zlib.compress(bytes(b[o:o + n]), 1)))


def save():
    with open(OUT, 'wb') as f:
        pickle.dump(rec, f, protocol=4)


rospy.Subscriber('/projected_map', rospy.AnyMsg, cb, queue_size=5, buff_size=2 ** 27)
rospy.on_shutdown(save)
rospy.spin()
