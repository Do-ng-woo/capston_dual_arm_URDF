'''Build a native USD Physics scene from the verified MuJoCo/URDF model.
Requires only Python standard library; output is an ASCII USD file.
'''
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
SOURCE = PACKAGE.parent / 'mujoco' / 'caston_dual_arm_mujoco.xml'
OUTPUT = PACKAGE / 'caston_dual_arm_isaac.usda'
ROOT = '/World/CASTON'
BODY_ROOT = ROOT + '/Links'


def vec(text):
    return tuple(float(x) for x in text.split())


def plus(a, b):
    return tuple(x+y for x,y in zip(a,b))


def minus(a, b):
    return tuple(x-y for x,y in zip(a,b))


def tup(values):
    return '(' + ', '.join(f'{v:.12g}' for v in values) + ')'


def principal_inertia(values):
    # Jacobi rotations of the symmetric tensor in link coordinates.
    xx, yy, zz, xy, xz, yz = values
    original = [[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]]
    a = [row[:] for row in original]
    v = [[float(i == j) for j in range(3)] for i in range(3)]
    for _ in range(40):
        p, q = max(((0,1),(0,2),(1,2)), key=lambda ij: abs(a[ij[0]][ij[1]]))
        if abs(a[p][q]) < 1e-14 * max(abs(a[i][i]) for i in range(3)):
            break
        angle = 0.5 * math.atan2(2*a[p][q], a[q][q]-a[p][p])
        c, s = math.cos(angle), math.sin(angle)
        app, aqq, apq = a[p][p],a[q][q],a[p][q]
        for k in range(3):
            if k != p and k != q:
                akp, akq = a[k][p],a[k][q]
                a[k][p]=a[p][k]=c*akp-s*akq
                a[k][q]=a[q][k]=s*akp+c*akq
            vkp, vkq = v[k][p],v[k][q]
            v[k][p]=c*vkp-s*vkq
            v[k][q]=s*vkp+c*vkq
        a[p][p]=c*c*app-2*c*s*apq+s*s*aqq
        a[q][q]=s*s*app+2*c*s*apq+c*c*aqq
        a[p][q]=a[q][p]=0.0
    d = tuple(a[i][i] for i in range(3))
    assert min(d)>0 and max(d)<=sum(d)/2+1e-12, d
    error=max(abs(sum(v[i][k]*d[k]*v[j][k] for k in range(3))-original[i][j]) for i in range(3) for j in range(3))
    assert error < 1e-10 * max(d), error
    # Convert proper rotation matrix (columns = principal axes) to wxyz quaternion.
    trace=sum(v[i][i] for i in range(3))
    if trace>0:
        t=math.sqrt(trace+1)*2
        quat=(t/4,(v[2][1]-v[1][2])/t,(v[0][2]-v[2][0])/t,(v[1][0]-v[0][1])/t)
    else:
        i=max(range(3),key=lambda k:v[k][k])
        j,k=(i+1)%3,(i+2)%3
        t=math.sqrt(1+v[i][i]-v[j][j]-v[k][k])*2
        q=[0.0]*4
        q[0]=(v[k][j]-v[j][k])/t
        q[i+1]=t/4
        q[j+1]=(v[j][i]+v[i][j])/t
        q[k+1]=(v[k][i]+v[i][k])/t
        quat=tuple(q)
    return d,quat


def read_mesh(file, offset):
    vertices, indices, lookup = [], [], {}
    with file.open('rb') as handle:
        n=struct.unpack('<I',handle.read(84)[80:])[0]
        assert file.stat().st_size==84+n*50
        for _ in range(n):
            record=struct.unpack('<12fH',handle.read(50))
            for i in (3,6,9):
                key=record[i:i+3]
                idx=lookup.get(key)
                if idx is None:
                    idx=len(vertices)
                    lookup[key]=idx
                    vertices.append(tuple(key[j]*0.001+offset[j] for j in range(3)))
                indices.append(idx)
    return vertices,indices


def write_array(out, declaration, values, formatter, indent='            ', per_line=8):
    out.write(f'{indent}{declaration} = [\n')
    for i in range(0,len(values),per_line):
        out.write(indent+'    '+', '.join(formatter(v) for v in values[i:i+per_line])+',\n')
    out.write(indent+']\n')


def write_joint(out, name, joint_type, parent, child, anchor, origins,
                axis=None, limits=None, excluded=False, drive=None, root=False):
    schemas=[]
    if root: schemas.extend(('PhysicsArticulationRootAPI','PhysxArticulationAPI'))
    if drive is not None: schemas.append('PhysicsDriveAPI:angular')
    out.write(f'            def {joint_type} "{name}"')
    if schemas: out.write(' (\n                prepend apiSchemas = ['+', '.join(f'"{s}"' for s in schemas)+']\n            )')
    out.write('\n            {\n')
    if root: out.write('                bool physxArticulation:enabledSelfCollisions = true\n')
    for index, body in enumerate((parent,child)):
        if body is not None:
            out.write(f'                rel physics:body{index} = <{BODY_ROOT}/{body}>\n')
        origin=origins[body] if body is not None else (0,0,0)
        out.write(f'                point3f physics:localPos{index} = {tup(minus(anchor,origin))}\n')
        out.write(f'                quatf physics:localRot{index} = (1, 0, 0, 0)\n')
    out.write(f'                uniform bool physics:excludeFromArticulation = {str(excluded).lower()}\n')
    out.write('                bool physics:jointEnabled = true\n                bool physics:collisionEnabled = false\n')
    if axis: out.write(f'                uniform token physics:axis = "{axis}"\n')
    if limits:
        out.write(f'                float physics:lowerLimit = {limits[0]}\n                float physics:upperLimit = {limits[1]}\n')
    if drive is not None:
        out.write('                uniform token drive:angular:physics:type = "force"\n')
        out.write('                float drive:angular:physics:stiffness = 0\n                float drive:angular:physics:damping = 0\n')
        if drive: out.write(f'                float drive:angular:physics:maxForce = {drive}\n')
    out.write('            }\n')


def build():
    model=ET.parse(SOURCE).getroot()
    origins, links, joints, sites = {}, {}, [], {}
    def visit(body, parent=None, position=(0,0,0)):
        name=body.get('name')
        origin=plus(position,vec(body.get('pos')))
        origins[name]=origin
        links[name]=body
        joint=body.find('joint')
        if joint is not None: joints.append((parent,name,joint))
        for site in body.findall('site'):
            sites[site.get('name')]=(name,plus(origin,vec(site.get('pos'))))
        for child in body.findall('body'):
            visit(child,name,origin)
    visit(model.find('worldbody/body'))
    motors={m.get('joint'):m for m in model.findall('actuator/motor')}
    filters={name:[] for name in links}
    for pair in model.findall('contact/exclude'):
        a,b=pair.get('body1'),pair.get('body2')
        filters[a].append(b)
        filters[b].append(a)
    meshes={m.get('name'):m for m in model.findall('asset/mesh')}
    total_mass=0
    ntri=0
    with OUTPUT.open('w',encoding='utf-8',newline='\n') as out:
        out.write('#usda 1.0\n(\n    defaultPrim = "World"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1\n    upAxis = "Z"\n)\n')
        out.write('def Xform "World"\n{\n    def PhysicsScene "PhysicsScene"\n    {\n        vector3f physics:gravityDirection = (0, 0, -1)\n        float physics:gravityMagnitude = 9.81\n    }\n')
        out.write('    def Xform "CASTON"\n    {\n        def Scope "Links"\n        {\n')
        for name,body in links.items():
            inertia=body.find('inertial')
            mass=float(inertia.get('mass'))
            total_mass+=mass
            d,q=principal_inertia(vec(inertia.get('fullinertia')))
            geom=body.find('geom')
            points,indices=read_mesh(PACKAGE.parent/'meshes'/meshes[geom.get('mesh')].get('file'),vec(geom.get('pos')))
            ntri+=len(indices)//3
            out.write(f'            def Xform "{name}" (\n                prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsFilteredPairsAPI"]\n            )\n            {{\n')
            out.write(f'                double3 xformOp:translate = {tup(origins[name])}\n                uniform token[] xformOpOrder = ["xformOp:translate"]\n')
            out.write(f'                float physics:mass = {mass:.12g}\n                point3f physics:centerOfMass = {tup(vec(inertia.get("pos")))}\n                float3 physics:diagonalInertia = {tup(d)}\n                quatf physics:principalAxes = {tup(q)}\n')
            if filters[name]:
                out.write('                rel physics:filteredPairs = ['+', '.join(f'<{BODY_ROOT}/{other}>' for other in filters[name])+']\n')
            out.write('                bool physics:rigidBodyEnabled = true\n                def Mesh "Visual"\n                {\n                    uniform token subdivisionScheme = "none"\n                    color3f[] primvars:displayColor = [(0.7, 0.7, 0.75)]\n')
            write_array(out,'point3f[] points',points,tup,'                    ',5)
            write_array(out,'int[] faceVertexCounts',[3]*(len(indices)//3),str,'                    ',32)
            write_array(out,'int[] faceVertexIndices',indices,str,'                    ',24)
            out.write('                }\n')
            for shape in body.findall('geom'):
                if shape.get('contype') != '1':
                    continue
                collider=shape.get('name')
                size=vec(shape.get('size'))
                if shape.get('type')=='cylinder':
                    out.write(f'                def Cylinder "{collider}" (prepend apiSchemas = ["PhysicsCollisionAPI"])\n                {{\n')
                    out.write(f'                    uniform token axis = "X"\n                    double radius = {size[0]}\n                    double height = {2*size[1]}\n')
                    out.write(f'                    double3 xformOp:translate = {tup(vec(shape.get("pos")))}\n                    uniform token[] xformOpOrder = ["xformOp:translate"]\n')
                else:
                    out.write(f'                def Cube "{collider}" (prepend apiSchemas = ["PhysicsCollisionAPI"])\n                {{\n')
                    out.write('                    double size = 2\n')
                    out.write(f'                    double3 xformOp:translate = {tup(vec(shape.get("pos")))}\n                    double3 xformOp:scale = {tup(size)}\n                    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]\n')
                out.write('                    token visibility = "invisible"\n                    bool physics:collisionEnabled = true\n                }\n')
            out.write('            }\n')
        out.write('        }\n        def Scope "Joints"\n        {\n')
        write_joint(out,'fixed_base','PhysicsFixedJoint',None,'base_link',origins['base_link'],origins,root=True)
        for parent,child,joint in joints:
            name=joint.get('name')
            ball=joint.get('type')=='ball'
            axis=None
            if not ball:
                direction=vec(joint.get('axis'))
                i=max(range(3),key=lambda i:abs(direction[i]))
                assert direction[i]>0.999 and sum(abs(v) for n,v in enumerate(direction) if n!=i)<1e-6
                axis='XYZ'[i]
            motor=motors.get(name)
            drive=None if motor is None else (3.0 if '_crank_' in name else 0.0)
            limits=vec(joint.get('range')) if joint.get('range') else None
            write_joint(out,name,'PhysicsSphericalJoint' if ball else 'PhysicsRevoluteJoint',
                        parent,child,origins[child],origins,axis,limits,drive=drive)
        closures=model.findall('equality/connect')
        for eq in closures:
            first,anchor=sites[eq.get('site1')]
            second,other=sites[eq.get('site2')]
            assert math.dist(anchor,other)<1e-9
            write_joint(out,eq.get('name'),'PhysicsSphericalJoint',first,second,anchor,origins,excluded=True)
        out.write('        }\n    }\n}\n')
    print(f'{OUTPUT.name}: {len(links)} rigid bodies, {len(joints)} tree joints, {len(closures)} closing joints, {ntri} triangles, {total_mass:.9f} kg')

if __name__=='__main__':
    build()
