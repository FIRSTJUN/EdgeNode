#!/usr/bin/env python3
"""Extract conditional saved mesh triangles; never identifies runtime instances."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import UnityPy
from UnityPy.helpers.MeshHelper import MeshHandler


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset-report',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();report=json.loads(args.asset_report.read_text())
    path=Path(report['source'])
    if hashlib.sha256(path.read_bytes()).hexdigest()!=report['sha256']:raise ValueError('SAVED_ASSET_HASH_CHANGED')
    objects=report['objects'];transforms={o['path_id']:o['data'] for o in objects if o['type']=='Transform'}
    go_t={o['data']['m_GameObject']['m_PathID']:o['path_id'] for o in objects if o['type']=='Transform'}
    names={o['path_id']:o['data']['m_Name'] for o in objects if o['type']=='GameObject'}
    def local(d):
        x,y,z,w=[d['m_LocalRotation'][k] for k in 'xyzw'];m=np.eye(4)
        m[:3,:3]=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])@np.diag([d['m_LocalScale'][k] for k in 'xyz'])
        m[:3,3]=[d['m_LocalPosition'][k] for k in 'xyz'];return m
    cache={}
    def root(k):
        if k not in cache:
            d=transforms[k];father=d['m_Father']['m_PathID'];cache[k]=(root(father) if father else np.eye(4))@local(d)
        return cache[k]
    env=UnityPy.load(str(path));meshes={}
    for obj in env.objects:
        if obj.type.name=='Mesh':
            mesh=MeshHandler(obj.read());mesh.process()
            tri=np.array([v for group in mesh.get_triangles() for v in group],dtype=int).reshape(-1,3)
            meshes[obj.path_id]=(np.array(mesh.m_Vertices,float),tri)
    all_tri=[];labels=[];parts=[];enabled_tri=[]
    renderers={o['data']['m_GameObject']['m_PathID']:o['data'] for o in objects if o['type']=='MeshRenderer'}
    gameobjects={o['path_id']:o['data'] for o in objects if o['type']=='GameObject'}
    def active(k):
        d=transforms[k];go=d['m_GameObject']['m_PathID'];father=d['m_Father']['m_PathID']
        return bool(gameobjects[go].get('m_IsActive',False)) and (active(father) if father else True)
    # Unity left-handed x-right/y-up/z-forward -> conditional ROS body x-forward/y-left/z-up.
    axes=np.array([[0,0,1],[-1,0,0],[0,1,0]],float)
    for obj in objects:
        if obj['type']!='MeshFilter':continue
        d=obj['data'];go=d['m_GameObject']['m_PathID'];ptr=d['m_Mesh']
        if go not in go_t or ptr['m_FileID'] or ptr['m_PathID'] not in meshes:continue
        vertices,indices=meshes[ptr['m_PathID']];m=root(go_t[go]);vertices=(vertices@m[:3,:3].T+m[:3,3])@axes.T
        tri=vertices[indices];part=len(parts)
        enabled=bool(renderers.get(go,{}).get('m_Enabled',False)) and active(go_t[go])
        parts.append(dict(name=names[go],mesh_path_id=ptr['m_PathID'],triangles=len(tri),saved_renderer_enabled_and_active=enabled))
        all_tri.extend(tri);labels.extend([part]*len(tri));enabled_tri.extend([enabled]*len(tri))
    collider_vertices=[];collider_offsets=[0];collider_parts=[]
    for obj in objects:
        if obj['type']!='MeshCollider':continue
        d=obj['data'];go=d['m_GameObject']['m_PathID'];ptr=d['m_Mesh']
        if go not in go_t or ptr['m_FileID'] or ptr['m_PathID'] not in meshes:continue
        vertices,_=meshes[ptr['m_PathID']];m=root(go_t[go]);vertices=(vertices@m[:3,:3].T+m[:3,3])@axes.T
        collider_vertices.extend(vertices);collider_offsets.append(len(collider_vertices))
        collider_parts.append(dict(name=names[go],saved_convex=bool(d['m_Convex']),
            saved_enabled=bool(d['m_Enabled']) and not bool(d['m_IsTrigger']) and active(go_t[go]),
            trigger=bool(d['m_IsTrigger']),source_mesh_id=ptr['m_PathID']))
    args.output.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(args.output/'saved_sonata_mesh.npz',triangles=np.array(all_tri),part_ids=np.array(labels),stored_enabled=np.array(enabled_tri,dtype=bool),
        collider_vertices=np.array(collider_vertices),collider_offsets=np.array(collider_offsets))
    meta=dict(asset_sha256=report['sha256'],scope='CONDITIONAL_SAVED_MESH_ROOT_ALIGNED_TO_BASE_LINK_NOT_RUNTIME',
        axis_mapping='baseX=UnityZ,baseY=-UnityX,baseZ=UnityY',runtime_root_to_base_link='UNKNOWN',parts=parts,collider_parts=collider_parts)
    (args.output/'saved_mesh_metadata.json').write_text(json.dumps(meta,indent=2));print(len(all_tri),'visual triangles; runtime identity UNKNOWN')


if __name__=='__main__':main()
