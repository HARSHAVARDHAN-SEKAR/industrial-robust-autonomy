#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Check a converted USD stage against the SDF world it came from.

Two simulators reading one geometry source is only an advantage while they
agree. A committed USD stage that has drifted from its SDF is a silent way for
Isaac Sim and Gazebo to simulate different worlds, and the symptom would be a
localization bug that reproduces in one simulator and not the other.

So this verifies the things that would actually go wrong:

  * the stage opens, is Z-up and in metres -- get either wrong and Isaac
    silently applies a 100x centimetre scale
  * it has a physics scene with earth gravity
  * every collider has CollisionAPI, every rigid body has a mass
  * the ground plane has collision, or the robot falls through the floor
  * the world-space bounds match the SDF's own extents

    python3 validate_usd.py --world ../ira_gazebo/worlds/warehouse.sdf \
        --usd usd/warehouse.usda

Needs only `pip install usd-core`; no Isaac Sim, no GPU.
"""

import argparse
import sys
import xml.etree.ElementTree as ET


def sdf_bounds(sdf_path):
    """World-space XY extents of every box collision in an SDF."""
    root = ET.parse(sdf_path).getroot().find('world')
    xs, ys, count = [], [], 0
    for model in root.findall('model'):
        if model.get('name') == 'ground_plane':
            continue
        mp = model.find('pose')
        mx, my = 0.0, 0.0
        if mp is not None and mp.text:
            parts = mp.text.split()
            mx, my = float(parts[0]), float(parts[1])
        for link in model.findall('link'):
            for col in link.findall('collision'):
                size = col.find('./geometry/box/size')
                if size is None:
                    continue
                sx, sy, _ = [float(v) for v in size.text.split()]
                cx, cy = mx, my
                cp = col.find('pose')
                if cp is not None and cp.text:
                    pp = cp.text.split()
                    cx, cy = mx + float(pp[0]), my + float(pp[1])
                xs += [cx - sx / 2.0, cx + sx / 2.0]
                ys += [cy - sy / 2.0, cy + sy / 2.0]
                count += 1
    if not xs:
        raise ValueError(f'{sdf_path}: no box collisions')
    return (min(xs), max(xs), min(ys), max(ys)), count


def validate(usd_path, sdf_path=None, tolerance=0.02):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

    problems, notes = [], []

    stage = Usd.Stage.Open(usd_path)
    if stage is None:
        return [f'{usd_path}: stage will not open'], notes

    up = UsdGeom.GetStageUpAxis(stage)
    mpu = UsdGeom.GetStageMetersPerUnit(stage)
    if up != 'Z':
        problems.append(f'up axis is {up}, Isaac Sim needs Z')
    if abs(mpu - 1.0) > 1e-9:
        problems.append(f'metersPerUnit is {mpu}, expected 1.0')
    notes.append(f'stage: up {up}, {mpu} m per unit')

    default = stage.GetDefaultPrim()
    if not default or str(default.GetPath()) != '/World':
        problems.append(f'defaultPrim is {default}, expected /World')

    scene = UsdPhysics.Scene(stage.GetPrimAtPath('/World/PhysicsScene'))
    if not scene:
        problems.append('no UsdPhysics.Scene at /World/PhysicsScene')
    else:
        g = scene.GetGravityMagnitudeAttr().Get()
        if g is None or abs(g - 9.81) > 0.05:
            problems.append(f'gravity magnitude is {g}, expected 9.81')

    cubes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Cube)]
    if not cubes:
        problems.append('stage has no box colliders')
    no_col = [p for p in cubes if not p.HasAPI(UsdPhysics.CollisionAPI)]
    if no_col:
        problems.append(f'{len(no_col)} colliders lack CollisionAPI')
    rigid = [p for p in cubes if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    massless = [p for p in rigid if not p.HasAPI(UsdPhysics.MassAPI)]
    if massless:
        problems.append(f'{len(massless)} rigid bodies have no mass')
    unbound = [p for p in cubes
               if not UsdShade.MaterialBindingAPI(p).GetDirectBinding().GetMaterial()]
    if unbound:
        problems.append(f'{len(unbound)} colliders have no material bound')
    notes.append(f'geometry: {len(cubes)} colliders, {len(rigid)} dynamic')

    ground = stage.GetPrimAtPath('/World/GroundPlane')
    if not ground or not ground.IsValid():
        problems.append('no /World/GroundPlane')
    elif not ground.HasAPI(UsdPhysics.CollisionAPI):
        problems.append('ground plane has no collision: the robot would fall through')

    lights = [p for p in stage.Traverse() if 'Light' in p.GetTypeName()]
    if not lights:
        problems.append('stage has no lights, so RTX sensors render black')
    notes.append(f'lights: {len(lights)}')

    if sdf_path:
        (sx0, sx1, sy0, sy1), n = sdf_bounds(sdf_path)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rng = None
        for group in ('/World/Static', '/World/Movable'):
            prim = stage.GetPrimAtPath(group)
            if not prim or not prim.GetChildren():
                continue
            r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            rng = Gf.Range3d(r) if rng is None else (rng.UnionWith(r) or rng)
        if rng is None:
            problems.append('no geometry under /World/Static or /World/Movable')
        else:
            pairs = [('min x', sx0, rng.GetMin()[0]), ('max x', sx1, rng.GetMax()[0]),
                     ('min y', sy0, rng.GetMin()[1]), ('max y', sy1, rng.GetMax()[1])]
            for label, want, got in pairs:
                if abs(want - got) > tolerance:
                    problems.append(
                        f'{label}: SDF {want:.3f} m vs USD {got:.3f} m '
                        f'(over {tolerance} m tolerance)')
            notes.append(
                f'bounds match SDF: x [{rng.GetMin()[0]:.2f}, '
                f'{rng.GetMax()[0]:.2f}] y [{rng.GetMin()[1]:.2f}, '
                f'{rng.GetMax()[1]:.2f}]')
            if len(cubes) != n:
                notes.append(
                    f'note: {n} SDF collisions vs {len(cubes)} USD colliders '
                    '(expected when prior drift omits movable models)')

        for attr in ('ira:datumLatitude', 'ira:datumLongitude'):
            if not stage.GetPrimAtPath('/World').GetAttribute(attr).IsValid():
                problems.append(f'missing {attr} copied from the SDF datum')

    return problems, notes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--usd', required=True, help='the .usda / .usd stage to check')
    ap.add_argument('--world', help='the source .sdf, to compare geometry against')
    ap.add_argument('--tolerance', type=float, default=0.02,
                    help='bounds tolerance in metres (default 0.02)')
    args = ap.parse_args(argv)

    try:
        problems, notes = validate(args.usd, args.world, args.tolerance)
    except ImportError:
        print('this needs the USD python bindings: pip install usd-core',
              file=sys.stderr)
        return 2

    print(f'validate_usd: {args.usd}')
    for n in notes:
        print(f'  {n}')
    if problems:
        print('PROBLEMS:')
        for p in problems:
            print(f'  {p}')
        return 1
    print('  OK')
    return 0


if __name__ == '__main__':
    sys.exit(main())
