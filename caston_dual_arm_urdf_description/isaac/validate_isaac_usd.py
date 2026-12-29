"""Static OpenUSD inspection of the Isaac export; does not run PhysX."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

PACKAGE = Path(__file__).resolve().parent
SOURCE = PACKAGE / 'caston_dual_arm_isaac.usda'
OUTPUT = PACKAGE


def validate(path=SOURCE):
    stage = Usd.Stage.Open(str(path))
    if not stage:
        raise RuntimeError(f'Cannot open stage: {path}')
    errors = []
    warnings = []
    bodies = {}
    joints = []
    meshes = []
    colliders = []
    filtered = set()
    total_mass = 0.
    max_inertia_error = 0.
    max_mass_error = 0.
    mjcf = ET.parse(PACKAGE.parent / 'mujoco' / 'caston_dual_arm_mujoco.xml').getroot()
    source_bodies = {b.get('name'): b for b in mjcf.findall('.//body')}
    xforms = UsdGeom.XformCache()
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[str(prim.GetPath())] = prim
            mass_api = UsdPhysics.MassAPI(prim)
            mass = mass_api.GetMassAttr().Get()
            if mass is None or not math.isfinite(mass) or mass <= 0:
                errors.append(f'Invalid mass: {prim.GetPath()}')
                continue
            total_mass += mass
            diag = np.array(mass_api.GetDiagonalInertiaAttr().Get(), dtype=float)
            q = mass_api.GetPrincipalAxesAttr().Get()
            qd = Gf.Quatd(float(q.GetReal()), Gf.Vec3d(*q.GetImaginary()))
            if abs(qd.GetLength()-1) > 1e-5 or min(diag) <= 0 or max(diag) > sum(diag)/2+1e-10:
                errors.append(f'Invalid inertia/axes: {prim.GetPath()}')
            columns = [list(qd.Transform(Gf.Vec3d(*basis))) for basis in np.eye(3)]
            rotation = np.array(columns).T
            tensor = rotation @ np.diag(diag) @ rotation.T
            inertial = source_bodies[prim.GetName()].find('inertial')
            xx, yy, zz, xy, xz, yz = map(float, inertial.get('fullinertia').split())
            original = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
            relative = float(np.linalg.norm(tensor-original)/np.linalg.norm(original))
            max_inertia_error = max(max_inertia_error, relative)
            max_mass_error = max(max_mass_error, abs(float(mass)-float(inertial.get('mass'))))
            if relative > 1e-5:
                errors.append(f'Inertia differs from MJCF: {prim.GetPath()}, relative={relative}')
            com = np.array(mass_api.GetCenterOfMassAttr().Get(), dtype=float)
            if not np.allclose(com, np.fromstring(inertial.get('pos'), sep=' '), atol=1e-7, rtol=1e-5):
                errors.append(f'Center of mass differs: {prim.GetPath()}')
            for target in UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets():
                filtered.add(tuple(sorted((str(prim.GetPath()), str(target)))))
                if not stage.GetPrimAtPath(target):
                    errors.append(f'Unresolved collision filter: {target}')
        if prim.IsA(UsdPhysics.Joint):
            joints.append(prim)
        if prim.IsA(UsdGeom.Mesh):
            mesh = UsdGeom.Mesh(prim)
            points = mesh.GetPointsAttr().Get()
            counts = mesh.GetFaceVertexCountsAttr().Get()
            indices = mesh.GetFaceVertexIndicesAttr().Get()
            valid, reason = UsdGeom.Mesh.ValidateTopology(indices, counts, len(points))
            if not valid or not np.isfinite(np.array(points)).all():
                errors.append(f'Invalid mesh {prim.GetPath()}: {reason}')
            meshes.append((str(prim.GetPath()), len(counts)))
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            colliders.append(prim)
            if not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                warnings.append(f'Collision disabled: {prim.GetPath()}')

    parents = {}
    closures = []
    max_anchor = 0.
    max_frame_angle = 0.
    anchors = {}
    zero_gain_drives = []
    roots = []
    limits = 0
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            roots.append(str(prim.GetPath()))
    for prim in joints:
        joint = UsdPhysics.Joint(prim)
        if not joint.GetJointEnabledAttr().Get():
            errors.append(f'Disabled joint: {prim.GetPath()}')
        body0 = joint.GetBody0Rel().GetTargets()
        body1 = joint.GetBody1Rel().GetTargets()
        positions = []
        rotations = []
        for index, targets in enumerate((body0, body1)):
            if len(targets) > 1 or (targets and str(targets[0]) not in bodies):
                errors.append(f'Invalid body relation: {prim.GetPath()}: {targets}')
                continue
            matrix = xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(targets[0])) if targets else Gf.Matrix4d(1)
            local = getattr(joint, f'GetLocalPos{index}Attr')().Get()
            positions.append(matrix.Transform(Gf.Vec3d(*local)))
            rotation = getattr(joint, f'GetLocalRot{index}Attr')().Get()
            rotations.append(matrix.ExtractRotationQuat()*Gf.Quatd(float(rotation.GetReal()), Gf.Vec3d(*rotation.GetImaginary())))
        if len(positions) == 2:
            residual = (positions[0]-positions[1]).GetLength()*1000
            max_anchor = max(max_anchor, residual)
            anchors[prim.GetName()] = residual
            if residual > 0.001:
                errors.append(f'Initial anchor mismatch: {prim.GetPath()}: {residual} mm')
            if not prim.IsA(UsdPhysics.SphericalJoint):
                angle = Gf.Rotation(rotations[0].GetInverse()*rotations[1]).GetAngle()
                max_frame_angle = max(max_frame_angle, abs(angle))
                if abs(angle) > 1e-3:
                    errors.append(f'Initial frame mismatch: {prim.GetPath()}')
        if joint.GetExcludeFromArticulationAttr().Get():
            closures.append(prim.GetName())
            if not prim.IsA(UsdPhysics.SphericalJoint):
                errors.append(f'Expected spherical closing joint: {prim.GetPath()}')
        elif body1:
            child = str(body1[0])
            if child in parents:
                errors.append(f'Articulation has multiple parents: {child}')
            parents[child] = str(body0[0]) if body0 else 'world'
        if prim.IsA(UsdPhysics.RevoluteJoint):
            revolute = UsdPhysics.RevoluteJoint(prim)
            lo, hi = revolute.GetLowerLimitAttr().Get(), revolute.GetUpperLimitAttr().Get()
            if math.isfinite(lo) and math.isfinite(hi):
                limits += 1
                if not lo <= 0 <= hi:
                    errors.append(f'Neutral pose outside joint limits: {prim.GetPath()}')
        if prim.HasAPI(UsdPhysics.DriveAPI, 'angular'):
            drive = UsdPhysics.DriveAPI(prim, 'angular')
            if not drive.GetStiffnessAttr().Get() and not drive.GetDampingAttr().Get():
                zero_gain_drives.append(prim.GetName())
    for name in bodies:
        seen = set()
        current = name
        while current in parents and current not in seen:
            seen.add(current)
            current = parents[current]
        if current != 'world':
            errors.append(f'Articulation not connected to world / cyclic: {name}')
    if stage.GetCompositionErrors():
        errors.extend(str(e) for e in stage.GetCompositionErrors())
    if len(bodies) != 47 or len(closures) != 12 or len(meshes) != 47 or len(colliders) != 2657:
        errors.append('Unexpected source export counts')
    if len(roots) != 1:
        errors.append(f'Expected exactly one articulation root, got {roots}')
    if zero_gain_drives:
        warnings.append(f'{len(zero_gain_drives)} drives have zero stiffness and damping; source has no holding controller')
    warnings.append('usd-core does not register PhysxSchema; PhysX-specific attributes are retained but not runtime-validated')
    report = dict(static_usd_passed=not errors, physx_simulation_executed=False, usd_version=Usd.GetVersion(),
                  source=str(path), source_bytes=path.stat().st_size, errors=errors, warnings=warnings,
                  rigid_bodies=len(bodies), joint_types=dict(Counter(p.GetTypeName() for p in joints)),
                  joints=len(joints), excluded_closure_joints=closures, articulation_roots=roots,
                  visual_meshes=len(meshes), triangles=sum(count for _, count in meshes), colliders=len(colliders),
                  collision_excluded_pairs=len(filtered), finite_joint_limits=limits, mass_kg=total_mass,
                  max_mass_difference_kg=max_mass_error, max_relative_inertia_error=max_inertia_error,
                  max_initial_anchor_error_mm=max_anchor, max_initial_frame_angle_deg=max_frame_angle,
                  initial_anchor_errors_mm=anchors, zero_gain_drives=zero_gain_drives,
                  meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage), up_axis=UsdGeom.GetStageUpAxis(stage))
    OUTPUT.mkdir(exist_ok=True)
    destination = OUTPUT / 'static_usd_report.json'
    destination.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({key: report[key] for key in ('static_usd_passed', 'physx_simulation_executed', 'errors', 'rigid_bodies', 'joints', 'colliders', 'mass_kg', 'max_relative_inertia_error', 'max_initial_anchor_error_mm')}, indent=2))
    print(destination)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=SOURCE)
    args = parser.parse_args()
    result = validate(args.source)
    raise SystemExit(0 if result['static_usd_passed'] else 1)
