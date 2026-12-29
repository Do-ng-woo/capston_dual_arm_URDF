"""Prepare an isolated USD layer for a first, low-torque Isaac/PhysX test.

This authors USD only. It neither installs Isaac Sim nor starts a simulation.
"""
import argparse
import json
import math
import os
from pathlib import Path

from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from validate_isaac_usd import OUTPUT, SOURCE


def prepare():
    OUTPUT.mkdir(exist_ok=True)
    path = OUTPUT / 'closed_loop_first_test.usda'
    if path.exists():
        path.unlink()
    stage = Usd.Stage.CreateNew(str(path))
    layer = stage.GetRootLayer()
    layer.subLayerPaths.append(os.path.relpath(SOURCE, OUTPUT))
    source_stage = Usd.Stage.Open(str(SOURCE))
    UsdGeom.SetStageMetersPerUnit(stage, UsdGeom.GetStageMetersPerUnit(source_stage))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(source_stage))
    stage.SetDefaultPrim(stage.GetPrimAtPath(source_stage.GetDefaultPrim().GetPath()))
    layer.customLayerData = {'purpose': 'Initial zero-gravity, collision-disabled, low-torque closed-loop fixture',
                             'physxSimulationVerified': False}
    scene = UsdPhysics.Scene(stage.GetPrimAtPath('/World/PhysicsScene'))
    scene.CreateGravityMagnitudeAttr(0.)
    locked = []
    motors = []
    closures = []
    disabled_colliders = 0
    for prim in list(stage.Traverse()):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            disabled_colliders += 1
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = UsdPhysics.Joint(prim)
        name = prim.GetName()
        if joint.GetExcludeFromArticulationAttr().Get():
            closures.append(name)
            continue
        if name == 'fixed_base':
            prim.CreateAttribute('physxArticulation:enabledSelfCollisions', Sdf.ValueTypeNames.Bool).Set(False)
            continue
        active = any(t in name for t in ('_wrist_roll_', '_wrist_pitch_', '_crank_', '_rod_', '_gripper_', '_outer_', '_inner_'))
        if not active:
            if prim.HasAPI(UsdPhysics.DriveAPI, 'angular'):
                prim.RemoveAPI(UsdPhysics.DriveAPI, 'angular')
            prim.SetTypeName('PhysicsFixedJoint')
            locked.append(name)
            continue
        if '_crank_' in name or '_gripper_horn_' in name:
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            drive.CreateTypeAttr('force')
            # Conservative initial authoring values; runtime tuning is pending.
            drive.CreateStiffnessAttr(0.02)
            drive.CreateDampingAttr(0.001)
            drive.CreateMaxForceAttr(0.3 if '_crank_' in name else 0.05)
            drive.CreateTargetPositionAttr(0.)
            drive.CreateTargetVelocityAttr(0.)
            motors.append(name)
        elif prim.HasAPI(UsdPhysics.DriveAPI, 'angular'):
            prim.RemoveAPI(UsdPhysics.DriveAPI, 'angular')
    layer.Save()
    reopened = Usd.Stage.Open(str(path))
    assert not reopened.GetCompositionErrors()
    for name in locked:
        assert reopened.GetPrimAtPath('/World/CASTON/Joints/'+name).IsA(UsdPhysics.FixedJoint)
    assert len(locked) == 16 and len(motors) == 6 and len(closures) == 12
    enabled_colliders = [str(p.GetPath()) for p in reopened.Traverse()
                         if p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()]
    assert not enabled_colliders
    drives = [str(p.GetPath()) for p in reopened.Traverse() if p.HasAPI(UsdPhysics.DriveAPI, 'angular')]
    assert len(drives) == 6
    report = dict(prepared=True, usd_composition_verified=True, physx_simulation_executed=False,
                  fixture=str(path), source=str(SOURCE), locked_joints=locked, driven_joints=motors,
                  excluded_closure_joints=closures, disabled_colliders=disabled_colliders,
                  gravity=0., torque_caps_nm={'crank': 0.3, 'gripper': 0.05},
                  initial_target_degrees=0., drive_stiffness=0.02, drive_damping=0.001,
                  next_test='Start with neutral settling, then pitch 5 deg, roll 2 deg and gripper 5 deg; measure all 12 closure anchors',
                  limitations=['USD composition verified only; PhysX parsing and dynamics not tested',
                               'Drive gains and caps are provisional first-test settings',
                               'Collisions and gravity disabled; other arm/wheel joints fixed'])
    (OUTPUT / 'fixture_preparation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return path


if __name__ == '__main__':
    prepare()
