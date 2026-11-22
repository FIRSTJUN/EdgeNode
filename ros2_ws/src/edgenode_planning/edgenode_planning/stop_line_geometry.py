"""XY stop-line crossings on the complete ordered route, including repeated roads."""
import math


def crossings(points,line):
    if len(points)<2 or len(line)<2:raise ValueError('STOP_LINE_GEOMETRY_MISSING')
    if any(len(p)<2 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in p[:2]) for p in [*points,*line]):raise ValueError('NONFINITE_STOP_LINE')
    hits=[];arc=0.
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
        if length<=1e-9:continue
        for c,d in zip(line,line[1:]):
            ex,ey=d[0]-c[0],d[1]-c[1];ln=math.hypot(ex,ey);den=dx*ey-dy*ex
            if ln<=1e-9 or abs(den)<=1e-10:continue
            t=((c[0]-a[0])*ey-(c[1]-a[1])*ex)/den
            u=((c[0]-a[0])*dy-(c[1]-a[1])*dx)/den
            if -1e-9<=t<=1+1e-9 and -1e-9<=u<=1+1e-9:
                angle=math.degrees(math.asin(min(1.,abs(den)/(length*ln))))
                if angle<45:continue  # longitudinal markings are not stop-line proof
                value=arc+min(1.,max(0.,t))*length
                if not any(abs(h['arc_m']-value)<1e-6 for h in hits):
                    hits.append(dict(arc_m=value,xy=[a[0]+t*dx,a[1]+t*dy],crossing_angle_deg=angle,
                        route_heading_rad=math.atan2(dy,dx)))
        arc+=length
    return sorted(hits,key=lambda h:h['arc_m'])


def resolve(points,line,expected_arc):
    matches=[h for h in crossings(points,line) if abs(h['arc_m']-expected_arc)<=.1]
    if len(matches)!=1:raise ValueError('STOP_LINE_ROUTE_CROSSING_AMBIGUOUS_OR_MISMATCHED')
    return matches[0]


def stop_speed_cap(distance_m,deceleration_mps2=1.5,reaction_sec=1.):
    """Solve d = tau*v + v²/(2a); derivative is bounded in feasible tracking."""
    if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in [distance_m,deceleration_mps2,reaction_sec]) or deceleration_mps2<=0 or reaction_sec<0:raise ValueError('INVALID_STOP_POLICY')
    a=deceleration_mps2;t=reaction_sec
    return max(0.,math.sqrt((a*t)**2+2*a*max(0.,distance_m))-a*t)*3.6
