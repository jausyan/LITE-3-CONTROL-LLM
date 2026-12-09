import argparse
import atexit
import os
import sys
import time

from .api import App, serve
from .procs import ProcessManager
from .waypoints import WaypointStore


def _broadcast_loop(app, rate):
    while True:
        time.sleep(1.0 / rate)
        if not app.clients:
            continue
        try:
            app.push('state', app.state())
            app.push('scan', {'points': app.backend.scan()})
        except Exception:
            pass


def build(args, ros_params=None):
    ws = os.path.expanduser(args.workspace)
    here = os.path.dirname(os.path.abspath(__file__))
    if args.fake:
        from .fake import FakeBackend
        backend = FakeBackend()
        script_dir = here
    else:
        import rospkg
        import rospy
        from .ros_io import RosBackend
        p = ros_params
        backend = RosBackend(p['map_frame'], p['base_frame'], p['map_topic_slam'], p['map_topic_static'],
                             p['scan_topic'], p['scan_max_points'], p['state_rate_hz'],
                             p['cloud_topic_slam'], p['cloud_topic_static'])
        script_dir = os.path.join(rospkg.RosPack().get_path('lite3_slam'), 'script')
    procs = ProcessManager(ws, script_dir, fake=args.fake)
    waypoints = WaypointStore(os.path.join(ws, 'config', 'waypoints.yaml'))
    return App(backend, waypoints, procs, args.token), backend, procs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fake', action='store_true', help='no ROS: pretend robot')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8088)
    ap.add_argument('--workspace', default='~/lite3_ws')
    ap.add_argument('--token', default='')
    args, _ = ap.parse_known_args(sys.argv[1:])

    ros_params = None
    if not args.fake:
        import rospy
        rospy.init_node('lite3_bridge')
        g = rospy.get_param
        args.host, args.port = g('~host', args.host), int(g('~port', args.port))
        args.workspace, args.token = g('~workspace', args.workspace), str(g('~token', args.token))
        ros_params = {
            'map_frame': g('~map_frame', 'map'), 'base_frame': g('~base_frame', 'base_link'),
            'map_topic_slam': g('~map_topic_slam', '/projected_map'),
            'map_topic_static': g('~map_topic_static', '/map'), 'scan_topic': g('~scan_topic', '/scan'),
            'cloud_topic_slam': g('~cloud_topic_slam', '/hdl_graph_slam/map_points'),
            'cloud_topic_static': g('~cloud_topic_static', '/globalmap'),
            'scan_max_points': int(g('~scan_max_points', 360)), 'state_rate_hz': float(g('~state_rate_hz', 5.0))}

    app, backend, procs = build(args, ros_params)
    backend.start()
    atexit.register(procs.stop_all)             # do not leave SLAM running without its manager
    serve(app, args.host, args.port)
    import threading
    threading.Thread(target=_broadcast_loop, args=(app, 5.0), daemon=True).start()
    print('lite3_bridge: http://%s:%d  (%s)' % (args.host, args.port, 'FAKE' if args.fake else 'ROS'), flush=True)

    if args.fake:
        _fake_sync(app, backend, procs)
    else:
        import rospy
        rospy.on_shutdown(procs.stop_all)
        rospy.spin()


def _fake_sync(app, backend, procs):
    while True:
        time.sleep(0.5)
        backend.set_mapping(procs.running('slam'))


if __name__ == '__main__':
    main()
