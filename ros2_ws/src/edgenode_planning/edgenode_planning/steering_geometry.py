"""Geometry evidence only. Never moves map points or changes the speed envelope."""
import math
from bisect import bisect_right


def sample(points, start_arc, horizon, spacing):
    if (not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (start_arc,horizon,spacing))
            or start_arc<0 or horizon<=0 or spacing<=0):return None
    clean=[];arcs=[]
    for p in points:
        if len(p)<2 or not all(math.isfinite(v) for v in p[:2]):return None
        xy=tuple(p[:2])
        if clean and xy==clean[-1]:continue
        arcs.append(arcs[-1]+math.dist(clean[-1],xy) if clean else 0.)
        clean.append(xy)
    if len(clean)<2 or start_arc>=arcs[-1]:return None
    first=max(0.,math.floor((start_arc-spacing)/spacing)*spacing)
    end=min(arcs[-1],start_arc+horizon+2*spacing)
    n=math.floor((end-first)/spacing)+1
    if not 3<=n<=512:return None
    aa=[first+i*spacing for i in range(n)];xy=[]
    for a in aa:
        i=min(len(clean)-2,max(0,bisect_right(arcs,a)-1));f=(a-arcs[i])/(arcs[i+1]-arcs[i])
        xy.append(tuple(x+f*(y-x) for x,y in zip(clean[i],clean[i+1])))
    values=[]
    for i in range(1,len(xy)-1):
        a,b,c=xy[i-1:i+2];ab,bc,ac=math.dist(a,b),math.dist(b,c),math.dist(a,c)
        if min(ab,bc,ac)<=1e-9:return None
        cross=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        values.append([aa[i],2*cross/(ab*bc*ac)])
    return dict(spacing_m=spacing,start_m=0. if first==0 else aa[1],end_m=aa[-2],samples=values)


def preview(points,start_arc,horizon=100.):
    fine=sample(points,start_arc,horizon,1.)
    spatial=sample(points,start_arc,horizon,3.)
    road=sample(points,start_arc,horizon,5.)
    if fine is None or spatial is None:return None
    return dict(schema=1,fine=fine,spatial=spatial,road=road)
