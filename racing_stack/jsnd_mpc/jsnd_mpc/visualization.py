"""RViz overlays derived exclusively from an accepted MPCC rollout."""
from math import cos, hypot, pi, sin

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from .safety import swept_discs


_CIRCLE = tuple((cos(i*pi/16), sin(i*pi/16)) for i in range(32))


def clear_prediction(stamp):
    # This publisher owns the entire prediction_markers topic.
    marker = Marker(action=Marker.DELETEALL)
    marker.header.frame_id, marker.header.stamp = 'map', stamp
    return MarkerArray(markers=[marker])


def prediction_markers(stamp, states, intervals, length, width):
    """Draw the optimized CG path and one geometric sweep per interval."""
    msg = MarkerArray()

    def add(ns, kind, index=0):
        marker = Marker(ns=ns, id=index, type=kind)
        marker.header.frame_id, marker.header.stamp = 'map', stamp
        marker.pose.orientation.w = 1.
        marker.lifetime.nanosec = 300_000_000  # also expire after a lost publisher
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .055, .025, 1.
        msg.markers.append(marker)
        return marker

    line = add('trajectory', Marker.LINE_STRIP)
    line.scale.x = .085
    line.points = [Point(x=float(x), y=float(y), z=.08) for x, y in states[:, :2]]

    # These are the same swept body discs used in the recovery guard.
    # A longer step covers more ground, without implying a GP covariance.
    centers, radii = swept_discs(states, length, width)
    for i, ((x, y), radius) in enumerate(zip(centers, radii)):
        ring = add('swept_body', Marker.LINE_STRIP, i)
        ring.pose.position = Point(x=float(x), y=float(y), z=.045)
        ring.scale.x, ring.color.a = .032, .72
        radius = float(radius)
        ring.points = [Point(x=radius*c, y=radius*s) for c, s in _CIRCLE]
        ring.points.append(ring.points[0])

    label = add('horizon', Marker.TEXT_VIEW_FACING)
    x, y, yaw, vx, vy = states[-1, :5]
    offset = float(radii[-1]) + .42
    label.pose.position = Point(x=float(x)-offset*sin(yaw), y=float(y)+offset*cos(yaw), z=.24)
    # RViz can render spaces as very large gaps in TEXT_VIEW_FACING.
    label.scale.z, label.color.r = .32, .84
    label.text = f'+{sum(intervals):.2f}s\n{hypot(vx, vy):.1f}m/s'
    return msg
