"""D 선택적 도형 속성 재사용. 관측·합집합·확인·퇴출 규칙은 그대로다."""
import math
from shapely.geometry import Polygon,LineString,GeometryCollection
from shapely.ops import unary_union
from shapely.strtree import STRtree
from shapely.prepared import prep
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from .geometry_ops import inflate
from .geometry_bounds import bounds


class CachedObservationProperties(NormalObservationMemory):
    def update(self,observed,index,ego,rear,padding,*,pose,stamp,now):
        if stamp is None or stamp==self.stamp:
            return self.geometry if self.geometry is not None else unary_union([])
        self.stamp=stamp;self.sequence+=1
        current=[Polygon(inflate(p,padding)) for p in observed];union=unary_union(current)
        tree=STRtree(current);identifiers={id(s):i for i,s in enumerate(current)}
        properties=getattr(self,'_shape_properties',{})
        def prop(shape,name):
            key=id(shape)
            record=properties.get(key)
            if record is None:
                record=(shape,{}) # 소유한 불변 GEOS 도형의 id 재사용도 방지한다.
                properties[key]=record
            values=record[1]
            if name not in values:values[name]=bounds(shape)if name=='bounds'else getattr(shape,name)
            return values[name]
        centers=[prop(s,'centroid') for s in current];prepared=prep(union)
        matches=set();retained=[];threshold=ego-rear-.5
        c=math.cos(pose[2]);s=math.sin(pose[2])
        origin=(pose[0]+1.19*c,pose[1]+1.19*s)
        for track in self.tracks:
            shape=track['shape'];x0,y0,x1,y1=prop(shape,'bounds')
            corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
            if (all(c*(x-pose[0])+s*(y-pose[1]) < -rear-.5 for x,y in corners)
                and all(index.project(p)<threshold for p in corners)):continue
            found=[]
            for solid in tree.query(shape):
                i=identifiers[id(solid)]
                if i in matches:continue
                a,b,right,top=prop(solid,'bounds')
                if right<x0 or x1<a or top<y0 or y1<b:continue
                if (prop(shape,'centroid').distance(centers[i])>.75 or
                    max(prop(shape,'area'),prop(solid,'area'))>4*min(prop(shape,'area'),prop(solid,'area'))):continue
                if shape.intersection(solid).area<.5*min(prop(shape,'area'),prop(solid,'area')):continue
                found.append(i)
            if found:
                i=min(found,key=lambda v:prop(shape,'centroid').distance(centers[v]));matches.add(i)
                track['count']=track['count']+1 if track['seen_sequence']==self.sequence-1 else 1
                track['seen_sequence']=self.sequence;track['confirmed']=track['confirmed'] or track['count']>=2
                track['shape']=shape.union(current[i]);track['last_seen']=now;track['clear_frames']=0
            else:
                center=prop(shape,'centroid');dx=center.x-pose[0];dy=center.y-pose[1]
                forward=c*dx+s*dy;lateral=-s*dx+c*dy
                visible=(-8<=forward<=100 and abs(lateral)<=40)
                distance=math.hypot(center.x-origin[0],center.y-origin[1])
                end=(origin[0]+(center.x-origin[0])*max(0.,distance-.25)/max(distance,1e-12),
                     origin[1]+(center.y-origin[1])*max(0.,distance-.25)/max(distance,1e-12))
                hidden=not union.is_empty and prepared.intersects(LineString((origin,end)))
                if visible and not hidden:track['clear_frames']+=1
                else:track['clear_frames']=0
                if not track['confirmed'] and now-track['last_seen']>=.6 and track['clear_frames']>=3:continue
            retained.append(track)
        for i,solid in enumerate(current):
            if i not in matches:retained.append(dict(shape=solid,count=1,seen_sequence=self.sequence,confirmed=False,last_seen=now,clear_frames=0))
        self.tracks=retained;shapes=[t['shape'] for t in retained]
        retained_ids={id(shape)for shape in shapes}
        self._shape_properties={key:value for key,value in properties.items()if key in retained_ids}
        self.tree=STRtree(shapes);self.geometry=GeometryCollection(shapes)
        self.debug=dict(confirmed=sum(t['confirmed'] for t in retained),provisional=sum(not t['confirmed'] for t in retained),source_sequence=self.sequence)
        self._shape_properties={id(shape):properties[id(shape)]for shape in shapes if id(shape)in properties}
        return self.geometry
