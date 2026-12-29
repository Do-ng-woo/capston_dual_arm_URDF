"""Build and step the warehouse test scene inside a running Isaac Sim app."""
import math
import time

import omni.physx
import omni.usd
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade


def simulate(app, package, warehouse_url, joint_root, dt, period, headless):
    context = omni.usd.get_context()
    source = package / "closed_loop_first_test.usda"
    if not context.open_stage(str(source)):
        raise RuntimeError(f"Cannot open {source}")
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    original = Sdf.Layer.FindOrOpen(str(package / "caston_dual_arm_isaac.usda"))
    scene = package / "warehouse_wave.usda"
    overlay = Sdf.Layer.CreateAnonymous("WarehouseWave")
    stage.GetSessionLayer().subLayerPaths = [overlay.identifier]
    stage.SetEditTarget(overlay)

    driven = []
    for side in ("left", "right"):
        for part, amplitude in (("shoulder_pitch", 24.), ("elbow_pitch", 32.)):
            path = joint_root + f"{side}_{part}_joint"
            prim = stage.GetPrimAtPath(path)
            prim.SetTypeName("PhysicsRevoluteJoint")
            revolute = UsdPhysics.RevoluteJoint(prim)
            joint_spec = original.GetPrimAtPath(path)
            for attr in ("axis", "lowerLimit", "upperLimit"):
                prim.GetAttribute(f"physics:{attr}").Set(joint_spec.attributes[f"physics:{attr}"].default)
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(0.8)
            drive.CreateDampingAttr(0.08)
            drive.CreateMaxForceAttr(8. if part == "shoulder_pitch" else 4.)
            target = drive.CreateTargetPositionAttr(0.)
            driven.append((revolute, target, amplitude, side))

    physics = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/World/PhysicsScene"))
    physics.CreateEnableGPUDynamicsAttr(False)
    physics.CreateTimeStepsPerSecondAttr(round(1 / dt))
    warehouse = UsdGeom.Xform.Define(stage, "/World/Warehouse")
    asset = UsdGeom.Xform.Define(stage, "/World/Warehouse/Environment").GetPrim()
    asset.GetReferences().AddReference(warehouse_url)
    if not asset.GetChildren():
        raise RuntimeError(f"Warehouse reference did not resolve: {warehouse_url}")
    # The robot USD uses meters, and its base origin is above the wheel bottoms.
    floor = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    robot_min = floor.ComputeWorldBound(stage.GetPrimAtPath("/World/CASTON")).ComputeAlignedRange().GetMin()
    warehouse.AddTranslateOp().Set(Gf.Vec3d(0, 0, float(robot_min[2])))
    camera = UsdGeom.Camera.Define(stage, "/World/ValidationCamera")
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 120.))
    camera.CreateFocalLengthAttr(27.)
    view = Gf.Matrix4d(1).SetLookAt(Gf.Vec3d(1.06, 1.9, .83), Gf.Vec3d(0, .1, .13), Gf.Vec3d(0, 0, 1))
    camera.AddTransformOp().Set(view.GetInverse())
    # Local lights illuminate the robot from inside the warehouse roof.
    for name, position, intensity in (
        ("Key", (.8, 1.0, 1.7), 4000.),
        ("Fill", (-1.0, .4, 1.3), 2300.),
        ("Overhead", (0., -.9, 2.2), 3200.),
    ):
        light = UsdLux.SphereLight.Define(stage, f"/World/DemoLighting/{name}")
        light.CreateIntensityAttr(intensity)
        light.CreateRadiusAttr(.18)
        light.AddTranslateOp().Set(Gf.Vec3d(*position))
    # A small emissive component keeps geometry visible even during lighting or
    # remote material initialization. Use local preview shaders for this demo.
    for name, prim, color in (
        ("Robot", stage.GetPrimAtPath("/World/CASTON"), Gf.Vec3f(.24, .55, .75)),
        ("Warehouse", warehouse.GetPrim(), Gf.Vec3f(.48, .40, .31)),
    ):
        material = UsdShade.Material.Define(stage, f"/World/DemoMaterials/{name}")
        shader = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("Preview"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(color * .3)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.8)
        shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.strongerThanDescendants)
    # Export only the authored overrides and refer to the existing test layer.
    saved = Sdf.Layer.CreateAnonymous("warehouse_wave.usda")
    saved.TransferContent(overlay)
    saved.subLayerPaths = [source.name]
    saved.defaultPrim = "World"
    saved.pseudoRoot.SetInfo("metersPerUnit", 1.0)
    saved.pseudoRoot.SetInfo("upAxis", "Z")
    if not saved.Export(str(scene)):
        raise RuntimeError(f"Cannot export {scene}")

    if not headless:
        import carb.settings
        from omni.kit.viewport.menubar.lighting.actions import _set_lighting_mode
        from omni.kit.viewport.utility import get_active_viewport

        for _ in range(4):
            app.update()
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = "/World/ValidationCamera"
            viewport.resolution_scale = .75
            _set_lighting_mode(lighting_mode="camera", viewport=viewport)
            settings = carb.settings.get_settings()
            print(f"CASTON_VIEWPORT resolution={viewport.resolution} "
                  f"renderer={settings.get('/rtx/rendermode')}", flush=True)

    closures = [UsdPhysics.Joint(p) for p in stage.Traverse()
                if p.IsA(UsdPhysics.Joint) and p.GetPath().pathString.startswith(joint_root)
                and UsdPhysics.Joint(p).GetExcludeFromArticulationAttr().Get()]
    if len(closures) != 12:
        raise RuntimeError(f"Expected twelve closing joints, got {len(closures)}")
    session = omni.physx.get_physx_simulation_interface()
    physx = omni.physx.get_physx_interface()
    if not session.attach_stage(context.get_stage_id()):
        raise RuntimeError("PhysX did not attach to the warehouse stage")
    print(f"CASTON_WAREHOUSE_LOADED {scene}", flush=True)
    peak = [0.] * len(driven)
    largest_gap = 0.

    def frames(cache, joint):
        result = []
        for body, pos in ((joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
                          (joint.GetBody1Rel(), joint.GetLocalPos1Attr())):
            matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body.GetTargets()[0]))
            result.append((matrix.Transform(Gf.Vec3d(*pos.Get())), matrix.ExtractRotationQuat()))
        return result

    try:
        step = 0
        cycle = round(period / dt)
        deadline = time.monotonic()
        while app.is_running() and (not headless or step < cycle):
            t = step * dt
            phase = (step % cycle) / cycle
            for _, target, amplitude, side in driven:
                # Each arm lifts and returns once, with the right following the left.
                u = min(1., max(0., (phase - (0. if side == "left" else .25)) / .75))
                target.Set(-amplitude * math.sin(math.pi * u) ** 2)
            session.simulate(dt, t)
            session.fetch_results()
            if step % 4 == 0 or step + 1 == cycle:
                physx.update_transformations(False, True)
                stage.SetEditTarget(overlay)
                cache = UsdGeom.XformCache()
                for i, (joint, _, _, _) in enumerate(driven):
                    (_, a), (_, b) = frames(cache, joint)
                    angle = Gf.Rotation(a.GetInverse() * b).GetAngle()
                    peak[i] = max(peak[i], abs((angle + 180) % 360 - 180))
                for joint in closures:
                    (a, _), (b, _) = frames(cache, joint)
                    largest_gap = max(largest_gap, 1000 * (a - b).GetLength())
                if not headless:
                    app.update()
                    deadline += 4 * dt
                    remaining = deadline - time.monotonic()
                    if remaining > 0:
                        time.sleep(remaining)
                    else:
                        deadline = time.monotonic()
            step += 1
            if step == cycle:
                print(f"CASTON_WAVE_RESULT peak_deg={peak} max_gap_mm={largest_gap:.4f}", flush=True)
                if min(peak) < 5 or not math.isfinite(largest_gap) or largest_gap > 2:
                    raise RuntimeError("Arm motion or closure check failed")
    finally:
        session.detach_stage()
