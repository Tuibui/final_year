"""Export the SolidCraft assembly and author a standalone OpenUSD reach scene."""
import json
import math
import subprocess
import warnings

import numpy as np
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdLux, UsdShade, Vt

from scipy.spatial.transform import Rotation

from rack import FPS, OUT, PARTS, PER_REACH, ROOT, SCENE, TARGETS, pose


def export_parts():
    OUT.mkdir(parents=True, exist_ok=True)
    obj = OUT / "rack.obj"
    subprocess.run(["solidcraft-cli", "run", "--in", ROOT / "cad/rack_gl_vm40hp.sc",
                    "--out", obj, "--json-out", obj.with_suffix(".json"), "--chord", "0.25",
                    "--flat-faces", "compact", "--curved-faces", "chord"], check=True)
    colors = {}
    for line in obj.with_suffix(".mtl").read_text().splitlines():
        if line.startswith("newmtl "):
            key = line.split()[1]
        elif line.startswith("Kd "):
            colors[key] = tuple(map(float, line.split()[1:]))
    # SolidCraft compact OBJ uses one material per body and global vertex indices.
    first = 1
    for body in obj.read_text().split("\no ")[1:]:
        name, *lines = body.splitlines()
        color = (.74, .77, .80)
        vertices, faces = [], []
        for line in lines:
            if line.startswith("usemtl "):
                color = colors[line.split()[1]]
            elif line.startswith("v "):
                vertices.append(line.split()[1:])
            elif line.startswith("f "):
                faces.append([int(v.split("/")[0]) - first for v in line.split()[1:]])
        first += len(vertices)
        # CAD mm: +Y up, +Z forward. World metres: +Z up, +Y into the shelf.
        xyz = np.array(vertices, dtype=float)[:, [0, 2, 1]] * [1, -1, 1]
        xyz = (xyz + [16.502181376, 120.918474181, 653.812447794]) * .001
        indices = np.array(faces, dtype=np.int32)
        if indices.shape[1] != 3 or indices.min() < 0 or indices.max() >= len(xyz):
            raise ValueError(f"Unexpected SolidCraft face format for {name}")
        yield name, color, np.ascontiguousarray(xyz, dtype=np.float32), indices


def glv_lenses(xyz, facing):
    """Locate each circular recess in the placed GL-VM40HP STEP mesh, in metres."""
    # The local Z=5.015 mm rings are 3.260 mm behind the housing lip.
    # Unlike the outer 5.025 mm level, this plane contains only lens circles.
    lip = xyz[:, 2].min() if facing < 0 else xyz[:, 2].max()
    rings = xyz[np.abs(xyz[:, 2] - (lip - facing * .003260)) < 1e-6]
    rings = rings[rings[:, 0].argsort()]
    groups = np.split(rings, np.flatnonzero(np.diff(rings[:, 0]) > .010) + 1)
    if len(groups) != 40 or any(len(group) < 4 for group in groups):
        raise ValueError(f"Expected 40 GL-VM40HP lens rings, found {len(groups)}")
    centres = []
    for group in groups:
        centre = (group.min(axis=0) + group.max(axis=0)) / 2
        np.testing.assert_allclose(np.linalg.norm(group[:, :2] - centre[:2], axis=1),
                                   .002, atol=1e-6)
        centre[2] += facing * .000010  # front rim of the circular feature
        centres.append(centre)
    centres = np.asarray(centres)
    np.testing.assert_allclose(np.diff(centres[:, 0]), .020, atol=1e-6)
    return centres


def add_rack(stage, paint):
    bounds, lenses = {}, {}
    UsdGeom.Xform.Define(stage, "/World/Rack")
    for i, (name, color, xyz, faces) in enumerate(export_parts(), 1):
        path = f"/World/Rack/P{i:03d}_" + Tf.MakeValidIdentifier(name.split(" (all_shelf")[0])
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.GetPrim().SetDisplayName(name)
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()))
        low, high = xyz.min(axis=0), xyz.max(axis=0)
        mesh.CreateExtentAttr([Gf.Vec3f(*low.tolist()), Gf.Vec3f(*high.tolist())])
        bounds[name] = (low, high)
        if name == "GL-VM40HP_N":
            lenses["TX"] = glv_lenses(xyz, -1)
        elif name == "GL-VM40HP_N (2)":
            lenses["RX"] = glv_lenses(xyz, 1)
        paint(mesh, color)
    if len(bounds) != 154:
        raise ValueError(f"Expected 154 unique CAD parts, found {len(bounds)}")
    return bounds, lenses


def add_beams(stage, bounds, lenses):
    guide = UsdGeom.Xform.Define(stage, "/World/Beams")
    guide.CreatePurposeAttr("guide")
    tx, rx = lenses["TX"], lenses["RX"]
    np.testing.assert_allclose(tx[:, :2], rx[:, :2], atol=1e-6)
    if np.any(tx[:, 2] <= rx[:, 2]):
        raise ValueError("GL-V transmitter must be above the receiver")
    glv = np.stack((tx, rx), axis=1).reshape(-1, 3)
    # The inherited side housings have no per-beam lens geometry.
    left, right = bounds["NONE (73)"], bounds["NONE (74)"]
    glr = [(x, np.mean(left, axis=0)[1], .260 + i * .020)
           for i in range(52) for x in (left[1][0], right[0][0])]
    for name, points, color in (("GLR", glr, (.05, .7, 1)), ("GLV", glv, (1, .4, .05))):
        lines = UsdGeom.BasisCurves.Define(stage, "/World/Beams/" + name)
        lines.CreateTypeAttr("linear")
        lines.CreateCurveVertexCountsAttr([2] * (len(points) // 2))
        lines.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(points, np.float32)))
        lines.CreateWidthsAttr([.001])
        lines.SetWidthsInterpolation("constant")
        lines.CreateDisplayColorAttr([color])


def add_fitted_camera(stage, position):
    profile = json.loads((SCENE.parent / "hikvision.json").read_text())
    if not np.allclose(position, profile["lens_m"], atol=1e-5):
        warnings.warn("Camera moved since the reference fit. Recheck the Hikvision orientation.")
    cam = UsdGeom.Camera.Define(stage, "/World/Hikvision")
    prim = cam.GetPrim()
    prim.SetDisplayName("Hikvision 2.8 mm (single-frame fit)")
    # Convert world-to-OpenCV rotation to USD's row-vector camera-to-world pose.
    axes = np.diag([1., -1., -1.])
    rotation = Rotation.from_euler("xyz", profile["rotation_xyz_deg"], degrees=True)
    pose = Gf.Matrix4d(1)
    pose.SetRotateOnly(Gf.Matrix3d(*(axes @ rotation.as_matrix() @ axes).ravel().tolist()))
    pose.SetTranslateOnly(Gf.Vec3d(*position))
    cam.AddTransformOp().Set(pose)
    cam.CreateClippingRangeAttr((.01, 20))
    cam.CreateFocalLengthAttr(.028)
    size = np.array([2688, 1520])
    half_angle = np.deg2rad(profile["fov_deg"]) / 2
    cam.CreateHorizontalApertureAttr(float(.056 * np.tan(half_angle[0])))
    cam.CreateVerticalApertureAttr(float(.056 * np.tan(half_angle[1])))
    k1 = profile["k1"]
    fx, fy = size / (2 * half_angle * (1 + k1 * half_angle**2))
    prim.AddAppliedSchema("OmniLensDistortionOpenCvFisheyeAPI")
    prim.CreateAttribute("omni:lensdistortion:model", Sdf.ValueTypeNames.Token).Set("opencvFisheye")
    prefix = "omni:lensdistortion:opencvFisheye:"
    prim.CreateAttribute(prefix + "imageSize", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(*size.tolist()))
    for key, value in dict(cx=size[0] / 2, cy=size[1] / 2, fx=fx, fy=fy,
                           k1=k1, k2=0, k3=0, k4=0).items():
        prim.CreateAttribute(prefix + key, Sdf.ValueTypeNames.Float).Set(float(value))


def add_cameras(stage, bounds):
    optical = bounds["Optical glass"]
    x, y = np.mean(optical, axis=0)[:2]
    add_fitted_camera(stage, [float(x), float(y), float(optical[0][2])])
    cam = UsdGeom.Camera.Define(stage, "/World/Overhead")
    cam.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), float(optical[0][2])))
    # USD focal length and apertures are in tenths of a metre. Match both
    # datasheet angles independently, without guessing distortion coefficients.
    cam.GetPrim().SetDisplayName("Hikvision DS-2CD2046G2-I (2.8 mm)")
    focal = .028
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(2 * focal * math.tan(math.radians(103 / 2)))
    cam.CreateVerticalApertureAttr(2 * focal * math.tan(math.radians(55 / 2)))
    cam.CreateClippingRangeAttr((.01, 20))
    overview = UsdGeom.Camera.Define(stage, "/World/Overview")
    overview.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        (1.35, -2.65, 1.95), (0, 0, .91), (0, 0, 1)).GetInverse())
    overview.CreateFocalLengthAttr(15)
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Overview"}}


def build():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    materials = {}

    def paint(shape, rgb):
        color = Gf.Vec3f(*(v**2.2 for v in rgb))
        if rgb not in materials:
            path = f"/World/Looks/Finish{len(materials)}"
            material = UsdShade.Material.Define(stage, path)
            shader = UsdShade.Shader.Define(stage, path + "/Shader")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.55)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            materials[rgb] = material
        shape.CreateDisplayColorAttr([color])
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(materials[rgb])

    bounds, lenses = add_rack(stage, paint)
    add_beams(stage, bounds, lenses)
    add_cameras(stage, bounds)
    UsdLux.DomeLight.Define(stage, "/World/Fill").CreateIntensityAttr(420)
    key = UsdLux.DistantLight.Define(stage, "/World/Key")
    key.CreateIntensityAttr(1250)
    key.AddRotateXYZOp().Set((42, -25, -20))
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.AddTranslateOp().Set((0, 0, -.01))
    floor.AddScaleOp().Set((8, 8, .01))
    paint(floor, (.35, .39, .43))

    hand = UsdGeom.Xform.Define(stage, "/World/Hand")
    for name, (offset, radii) in PARTS.items():
        part = UsdGeom.Sphere.Define(stage, "/World/Hand/" + name)
        part.CreateRadiusAttr(1)
        part.AddTranslateOp().Set(offset)
        part.AddScaleOp().Set(radii)
        paint(part, (.15, .21, .32) if name == "Sleeve" else (.08, .55, .87))
    move = hand.AddTranslateOp()
    move.Set(pose(0))
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(PER_REACH * len(TARGETS))
    for frame in range(int(stage.GetEndTimeCode()) + 1):
        move.Set(pose(frame % int(stage.GetEndTimeCode())), frame)
    stage.GetRootLayer().Export(str(SCENE))
    print(f"Exported {SCENE}")


if __name__ == "__main__":
    build()
