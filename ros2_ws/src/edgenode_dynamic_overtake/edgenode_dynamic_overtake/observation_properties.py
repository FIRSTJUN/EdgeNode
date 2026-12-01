"""D 선택적 도형 속성 재사용. 관측·합집합·확인·퇴출 규칙은 그대로다."""
import math,time
from shapely.geometry import Polygon,LineString,GeometryCollection
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.strtree import STRtree
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from .geometry_ops import inflate
from .geometry_bounds import bounds


class CachedObservationProperties(NormalObservationMemory):
    accepts_prepared_shapes=True

    def update(self,observed,index,ego,rear,padding,*,pose,stamp,now):
        timing={};started=time.perf_counter();mark=started
        if stamp is None or stamp==self.stamp:
            self.timing_ms=dict(duplicate_frame=True,
                total=(time.perf_counter()-started)*1000.)
            return self.geometry if self.geometry is not None else unary_union([])
        self.stamp=stamp;self.sequence+=1
        # SceneMemory already owns the immutable padded Polygon for every
        # current source.  Reuse it exactly, just as DStaticObservationMemory
        # does, so property caching does not silently rebuild the same GEOS
        # geometry or lose same-source raw provenance during deduplication.
        current=[p if isinstance(p,Polygon) else Polygon(inflate(p,padding))
                 for p in observed]
        timing['inflate']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        # ``union`` is used only for a boolean line-of-sight intersection.
        # Sparse frames stay on the already-required STRtree.  In a dense
        # frame, however, hundreds of retained rays each repeat an STRtree
        # query over hundreds of current pieces.  The original exact union
        # predicate is cheaper there, so prepare it once and reuse it.  Both
        # branches ask the same set-intersection question and retain the
        # unchanged confirmation/retirement rules below.
        has_current=bool(current)
        prepared_current=(prep(unary_union(current)) if
            has_current and len(current)*len(self.tracks)>=20_000 else None)
        timing['current_union']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        timing['prepared_current_union']=prepared_current is not None
        tree=STRtree(current);identifiers={id(s):i for i,s in enumerate(current)}
        properties=getattr(self,'_shape_properties',{})
        def prop(shape,name):
            key=id(shape)
            record=properties.get(key)
            if record is None:
                record=(shape,{}) # 소유한 불변 GEOS 도형의 id 재사용도 방지한다.
                properties[key]=record
            values=record[1]
            if name not in values:
                if name=='bounds':values[name]=bounds(shape)
                elif name=='prepared':values[name]=prep(shape)
                elif name=='center_xy':
                    center=values.get('centroid')
                    if center is None:
                        center=shape.centroid;values['centroid']=center
                    values[name]=(center.x,center.y)
                else:values[name]=getattr(shape,name)
            return values[name]
        centers=[prop(s,'center_xy') for s in current]
        timing['current_index']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        matches=set();retained=[];threshold=ego-rear-.5
        c=math.cos(pose[2]);s=math.sin(pose[2])
        origin=(pose[0]+1.19*c,pose[1]+1.19*s)
        for track in self.tracks:
            shape=track['shape'];x0,y0,x1,y1=prop(shape,'bounds')
            center=prop(shape,'centroid')
            center_x,center_y=prop(shape,'center_xy')
            corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
            if (all(c*(x-pose[0])+s*(y-pose[1]) < -rear-.5 for x,y in corners)
                and all(index.project(p)<threshold for p in corners)):continue
            found=[]
            for solid in tree.query(shape):
                i=identifiers[id(solid)]
                if i in matches:continue
                # STRtree.query(shape) already returns only envelope-
                # intersecting candidates.  Retain the exact centroid
                # distance once so selection does not recompute it after all
                # unchanged overlap/area predicates pass.
                current_x,current_y=centers[i]
                distance=math.hypot(center_x-current_x,
                                    center_y-current_y)
                if (distance>.75 or
                    max(prop(shape,'area'),prop(solid,'area'))>4*min(prop(shape,'area'),prop(solid,'area'))):continue
                # Containment proves the original overlap-area threshold
                # exactly.  Ambiguous overlaps retain the unchanged GEOS
                # intersection-area decision.
                old_covers_new=prop(shape,'prepared').covers(solid)
                new_covers_old=(False if old_covers_new else
                    solid.covers(shape))
                if (not old_covers_new and not new_covers_old and
                    shape.intersection(solid).area<
                        .5*min(prop(shape,'area'),prop(solid,'area'))):continue
                found.append((distance,i))
            if found:
                _,i=min(found,key=lambda row:row[0]);matches.add(i)
                track['count']=track['count']+1 if track['seen_sequence']==self.sequence-1 else 1
                track['seen_sequence']=self.sequence;track['confirmed']=track['confirmed'] or track['count']>=2
                track['shape']=self._merge_recent(track,current[i]);track['last_seen']=now;track['clear_frames']=0
            else:
                dx=center_x-pose[0];dy=center_y-pose[1]
                forward=c*dx+s*dy;lateral=-s*dx+c*dy
                visible=(-8<=forward<=100 and abs(lateral)<=40)
                if visible:
                    distance=math.hypot(center.x-origin[0],center.y-origin[1])
                    end=(origin[0]+(center.x-origin[0])*max(0.,distance-.25)/max(distance,1e-12),
                         origin[1]+(center.y-origin[1])*max(0.,distance-.25)/max(distance,1e-12))
                    ray=LineString((origin,end))
                    hidden=(prepared_current.intersects(ray)
                        if prepared_current is not None else
                        has_current and any(ray.intersects(solid)
                            for solid in tree.query(ray)))
                    if not hidden:track['clear_frames']+=1
                    else:track['clear_frames']=0
                else:
                    track['clear_frames']=0
                if self._retire_after_clear(track,now):continue
            retained.append(track)
        timing['match_retire']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
        for i,solid in enumerate(current):
            if i not in matches:retained.append(dict(shape=solid,
                recent_shapes=(solid,),count=1,seen_sequence=self.sequence,
                confirmed=False,last_seen=now,clear_frames=0))
        self.tracks=retained;shapes=[t['shape'] for t in retained]
        retained_ids={id(shape)for shape in shapes}
        self._shape_properties={key:value for key,value in properties.items()if key in retained_ids}
        self.tree=STRtree(shapes);self.geometry=GeometryCollection(shapes)
        self.debug=dict(confirmed=sum(t['confirmed'] for t in retained),provisional=sum(not t['confirmed'] for t in retained),source_sequence=self.sequence)
        self._shape_properties={id(shape):properties[id(shape)]for shape in shapes if id(shape)in properties}
        timing['finalize_index']=(time.perf_counter()-mark)*1000.
        timing['total']=(time.perf_counter()-started)*1000.
        self.timing_ms=timing
        return self.geometry
