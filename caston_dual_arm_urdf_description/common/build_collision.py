'''Generate per-link collision boxes from the exported Fusion STL triangles.
All STL vertices are in world millimetres. Boxes use local link metres.
A scanline parity voxelization fills closed surfaces; contiguous cells are
merged into boxes. Meshes remain separate visual geometry.
'''
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
SOURCE = PACKAGE.parent / 'urdf' / 'caston_dual_arm_urdf.xacro'
OUTPUT = PACKAGE / 'collision_geometry.json'


def triangles(path):
    with path.open('rb') as f:
        n = struct.unpack('<I', f.read(84)[80:])[0]
        assert path.stat().st_size == 84 + 50*n
        for _ in range(n):
            a = struct.unpack('<12fH', f.read(50))
            yield (a[3:6], a[6:9], a[9:12])


def voxel_boxes(tris, step):
    lo = [min(v[i] for tri in tris for v in tri) for i in range(3)]
    hi = [max(v[i] for tri in tris for v in tri) for i in range(3)]
    order = sorted(range(3), key=lambda i: hi[i]-lo[i], reverse=True)
    dims = [max(1, math.ceil((hi[i]-lo[i])/step)) for i in order]
    spacing = [(hi[i]-lo[i])/n for i,n in zip(order,dims)]
    if min(spacing) <= 0:
        return []
    ceil = math.ceil
    rows = {}
    # A minimum offset avoids rays that pass exactly through tessellation edges.
    shift = 0.500173
    for tri in tris:
        a,c,d = sorted([tuple((v[i]-lo[i])/h-shift for i,h in zip(order,spacing)) for v in tri], key=lambda q:q[2])
        for u,v in ((a,c),(c,d)):
            for z in range(max(0,ceil(u[2])),min(dims[2],ceil(v[2]))):
                t=(z-u[2])/(v[2]-u[2])
                w=(z-a[2])/(d[2]-a[2])
                x=u[0]+t*(v[0]-u[0]); y=u[1]+t*(v[1]-u[1])
                X=a[0]+w*(d[0]-a[0]); Y=a[1]+w*(d[1]-a[1])
                for j in range(max(0,ceil(min(y,Y))),min(dims[1],ceil(max(y,Y)))):
                    h=max(0,min(dims[0],ceil(x+(j-y)*(X-x)/(Y-y))))
                    rows[z,j]=rows.get((z,j),0)^((1<<h)-1)
    # Run-length rectangles for each z plane, then merge identical rectangles in z.
    active={}
    boxes=[]
    for z in range(dims[2]+1):
        rectangles=[]
        yactive={}
        for y in range(dims[1]+1):
            bits=rows.get((z,y),0)
            runs=set()
            while bits:
                start=(bits & -bits).bit_length()-1
                shifted=bits>>start
                length=(shifted^(shifted+1)).bit_length()-1
                runs.add((start,start+length))
                bits &= ~(((1<<length)-1)<<start)
            for run,first in list(yactive.items()):
                if run not in runs:
                    rectangles.append((*run,first,y))
                    del yactive[run]
            for run in runs:
                yactive.setdefault(run,y)
        current=set(rectangles)
        for rect,first in list(active.items()):
            if rect not in current:
                boxes.append((*rect,first,z))
                del active[rect]
        for rect in current:
            active.setdefault(rect,z)
    out=[]
    for x0,x1,y0,y1,z0,z1 in boxes:
        center=[0.0]*3;size=[0.0]*3
        for i,h,a,b in zip(order,spacing,(x0,y0,z0),(x1,y1,z1)):
            center[i]=lo[i]+h*(a+b)/2
            size[i]=h*(b-a)
        out.append((center,size))
    return out



def collision_policy(result, root, origins):
    import itertools
    excluded = {}
    def pair(a,b):
        return tuple(sorted((a,b)))
    def exclude(a,b,reason):
        excluded.setdefault(pair(a,b),reason)
    for joint in root.findall('joint'):
        exclude(joint.find('parent').get('link'),joint.find('child').get('link'),'direct_joint')
    # Intentionally mating pieces within the closed loops require accurate
    # local contact geometry. CAD sweep limits protect internal travel.
    for side in ('left','right'):
        for group in (
            ('wrist_yaw','wrist_roll','wrist_pitch','rod_a','rod_b','crank_a','crank_b'),
            ('wrist_pitch','gripper_horn','outer_follower','outer_rocker','outer_coupler','outer_finger',
             'inner_follower','inner_rocker','inner_coupler','inner_finger')):
            for a,b in itertools.combinations(group,2):
                exclude(f'{side}_{a}_1',f'{side}_{b}_1','closed_loop_internal')
    def bounds(name,geom):
        center=[a+b for a,b in zip(origins[name],geom['pos'])]
        size=geom.get('size')
        if size is None:
            size=[2*geom['halfheight'],2*geom['radius'],2*geom['radius']]
        return tuple(v-s/2 for v,s in zip(center,size)),tuple(v+s/2 for v,s in zip(center,size))
    def overlap(a,b):
        return all(min(a[1][k],b[1][k])-max(a[0][k],b[0][k])>0.0001 for k in range(3))
    boxes={n:[bounds(n,g) for g in gs] for n,gs in result.items()}
    overall={n:(tuple(min(b[0][k] for b in bs) for k in range(3)),tuple(max(b[1][k] for b in bs) for k in range(3))) for n,bs in boxes.items()}
    for a,b in itertools.combinations(result,2):
        if pair(a,b) in excluded or not overlap(overall[a],overall[b]):
            continue
        if any(overlap(x,y) for x in boxes[a] for y in boxes[b]):
            exclude(a,b,'neutral_proxy_overlap')
    policy=[dict(body1=a,body2=b,reason=reason) for (a,b),reason in sorted(excluded.items())]
    (PACKAGE/'collision_policy.json').write_text(json.dumps(policy,indent=2),encoding='utf-8')
    print('excluded pairs',len(policy),'neutral proxy overlaps',sum(x['reason']=='neutral_proxy_overlap' for x in policy))


def build():
    root=ET.parse(SOURCE).getroot()
    result={}
    for link in root.findall('link'):
        name=link.get('name')
        mesh=Path(link.find('visual/geometry/mesh').get('filename')).name
        origin=tuple(-float(v)*1000 for v in link.find('visual/origin').get('xyz').split())
        tris=list(triangles(PACKAGE.parent/'meshes'/mesh))
        # Larger stationary volumes use coarse cells; small linkage uses finer cells.
        step=10.0 if name=='base_link' else 7.0 if any(k in name for k in ('shoulder','elbow')) else 5.0 if 'wrist_' in name else 3.0
        if name.endswith(('_drive_wheel_1','_caster_wheel_1')):
            lo=[min(v[i] for t in tris for v in t) for i in range(3)]
            hi=[max(v[i] for t in tris for v in t) for i in range(3)]
            center=[(a+b)/2 for a,b in zip(lo,hi)]
            result[name]=[dict(type='cylinder',axis='X',pos=[(v-o)/1000 for v,o in zip(center,origin)],
                               radius=max(hi[1]-lo[1],hi[2]-lo[2])/2000,
                               halfheight=(hi[0]-lo[0])/2000)]
            print(name,'1 cylinder')
            continue
        boxes=voxel_boxes(tris,step)
        if not boxes:
            raise ValueError(f'No occupied cells for {name}')
        # Round only for file compactness. World -> link local in metres.
        result[name]=[dict(pos=[round((v-o)/1000,8) for v,o in zip(c,origin)],
                           size=[round(v/1000,8) for v in size]) for c,size in boxes]
        print(name,len(boxes),f'grid <= {step:g} mm')
    # Add CAD-derived thin parts which may disappear at the coarse raster spacing.
    origins={link.get('name'):tuple(-float(v) for v in link.find('visual/origin').get('xyz').split()) for link in root.findall('link')}
    for name,body,center,size in json.loads((PACKAGE/'collision_thin_parts.json').read_text(encoding='utf-8')):
        result[name].append(dict(pos=[v-o for v,o in zip(center,origins[name])],size=size,source=body))
    OUTPUT.write_text(json.dumps(result,separators=(',',':')),encoding='utf-8')
    print('total boxes',sum(len(v) for v in result.values()))
    collision_policy(result,root,origins)

if __name__=='__main__':
    build()
