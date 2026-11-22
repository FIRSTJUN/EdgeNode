"""RViz snapshot markers only; never consumed as driving evidence."""
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from edgenode_planning.current_path_occupancy import map_to_base


def markers(report):
    result = MarkerArray()
    delete = Marker(); delete.action = Marker.DELETEALL
    result.markers.append(delete)
    safety = report.get('driving_path_safety', {})
    stamp = safety.get('stamp_s')
    if not isinstance(stamp, (float, int)) or stamp <= 0:
        return result

    def add(name, kind, color):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        ns = round(stamp*1e9)
        marker.header.stamp.sec, marker.header.stamp.nanosec = divmod(ns, 10**9)
        marker.ns = name; marker.id = len(result.markers)
        marker.type = kind; marker.action = Marker.ADD
        marker.pose.orientation.w = 1.
        marker.lifetime.nanosec = 500000000
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        result.markers.append(marker)
        return marker

    def point(x, y, z=0.):
        return Point(x=float(x), y=float(y), z=float(z))

    if report.get('local_points_xyz') and report.get('ego_map'):
        path = add('operational_path', Marker.LINE_STRIP, (0., .8, 1., 1.))
        path.scale.x = .08
        path.points = [point(*p) for p in map_to_base(report['local_points_xyz'], report['ego_map'])]
    footprint = add('swept_body_trial_unless_qualified', Marker.LINE_LIST, (1., .8, 0., .7))
    footprint.scale.x = .035
    for rectangle in safety.get('footprints_base_m', []):
        for i in range(4):
            footprint.points.extend([point(*rectangle[i]), point(*rectangle[(i+1) % 4])])
    size = report.get('spatial_occupancy', {}).get('voxel_size_m')
    if isinstance(size, (float, int)) and size > 0:
        occupied = report.get('spatial_occupied_voxels', [])
        # Rendering limit only, never a collision-processing filter.
        for name, cells, color in (
            ('occupied_first_5000_render_only', occupied[:5000], (.6, .6, .6, .4)),
            ('swept_intersections', safety.get('intersecting_voxels', []), (1., 0., 0., 1.))):
            m = add(name, Marker.CUBE_LIST, color)
            m.scale.x = m.scale.y = m.scale.z = float(size)
            m.points = [point(*[(v+.5)*size for v in cell]) for cell in cells]
    text = add('path_safety', Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.))
    text.pose.position.z = 3.; text.scale.z = .5
    text.text = (safety.get('status', 'PATH_UNKNOWN')+' '+str(safety.get('distance_lower_m'))
        +'m; '+safety.get('footprint_basis', 'UNVERIFIED')
        +'\nEXECUTION_NOT_AUTHORIZED / observation snapshot')
    return result
