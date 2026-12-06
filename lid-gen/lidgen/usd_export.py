"""Write Isaac Sim-ready USDA files (same approach as pushbutton-gen's usd_export.py).

Layout (metres, Z up, as Isaac Sim expects):

  <out>/<name>/<name>.usda
      /<name>                         (defaultPrim, ArticulationRoot if enabled)
          base                        rigid body = bottle + cap base (welded, can't move relative)
              bottle                  mesh + collider (effective bottle density)
              cap_base                mesh + collider (PP density)
          lid                         rigid body, closed pose
              geom                    mesh + collider (PP density)
          lid_hinge                   revolute joint about +Y at the hinge, limit [0, open_limit] deg
          world_fixed                 (only when base_mode: fixed) pins the base to the world
          Looks                       display + physics materials

Every mesh is written in the variation's world frame (closed pose), and both rigid bodies sit at
the identity, so the hinge is simply at the same point in both bodies' frames.
Joint angle 0 = closed, positive opens the lid up and over toward +x.
"""
from __future__ import annotations

import json
import os

import cadquery as cq
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

MM = 0.001  # mm -> m

COLORS = {"bottle": (0.36, 0.54, 0.66), "cap_base": (0.50, 0.55, 0.55), "lid": (0.75, 0.22, 0.17)}


# ------------------------------------------------------------------ tessellation
def _mesh_vertex_normals(P, T):
    """Area-weighted vertex normals from triangle winding (fallback)."""
    N = np.zeros_like(P)
    tn = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
    for k in range(3):
        np.add.at(N, T[:, k], tn)
    L = np.linalg.norm(N, axis=1, keepdims=True)
    L[L == 0] = 1.0
    return N / L


def _face_normals(f, vs, P, T):
    """Exact surface normals, with a mesh-based fallback at singular points
    (sphere poles, cone tips, degenerate fillet edges) where OCC can't define one."""
    out = np.empty_like(P)
    fallback = None
    for i, v in enumerate(vs):
        try:
            n = f.normalAt(v)
            out[i] = (n.x, n.y, n.z)
        except Exception:
            if fallback is None:
                fallback = _mesh_vertex_normals(P, T)
            out[i] = fallback[i]
    return out


def tessellate(shape: cq.Shape, tol=0.05, ang=0.2):
    """Per-face tessellation so normals stay sharp at real edges and smooth on curves."""
    pts, idx, nrm, count = [], [], [], 0
    for f in shape.Faces():
        vs, tris = f.tessellate(tol, ang)
        #meshes each CAD face separtely
        if not tris:
            continue
        P = np.array([[v.x, v.y, v.z] for v in vs])
        T = np.array(tris)
        N = _face_normals(f, vs, P, T) #normals helps for shading
        # flip shading normals if they disagree with the triangle winding (keeps them outward)
        tn = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
        if (tn * N[T].mean(1)).sum() < 0:
            N = -N
            #direction check
        pts.append(P)
        nrm.append(N)
        #joins faces into one mesh
        idx.append(T + count)
        count += len(P)
    P = np.vstack(pts)
    N = np.vstack(nrm)
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    return P, np.vstack(idx), N


# ------------------------------------------------------------------ USD helpers
def _new_stage(path: str):
    #defines the right units
    if os.path.exists(path):
        os.remove(path)
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    return stage


def _mesh(stage, path, shape, tol=0.05):
    #one USD mesh per CAD shape, with normals for shading
    P, T, N = tessellate(shape, tol=tol)
    P = P * MM
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(P.astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(T)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(T.flatten().tolist()))
    m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
    m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(*P.min(0)), Gf.Vec3f(*P.max(0))])
    return m


def _display_material(stage, path, rgb, roughness=0.45, metallic=0.0):
    #the color
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/PreviewSurface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _physics_material(stage, path, static_f, dynamic_f, restitution=0.0):
    #defines friction
    mat = UsdShade.Material.Define(stage, path)
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(static_f)
    pm.CreateDynamicFrictionAttr(dynamic_f)
    pm.CreateRestitutionAttr(restitution)
    return mat


def _bind(prim, display=None, physics=None):
    #attaches materials to a mesh
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    if display is not None:
        api.Bind(display)
    if physics is not None:
        api.Bind(physics, UsdShade.Tokens.weakerThanDescendants, "physics")


def _collider(prim, approximation: str, density_kg_m3: float | None):
    #makes a collider for the mesh, with a physics material that defines the density (kg/m^3)
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)
    if density_kg_m3 is not None:
        # density on each collider -> PhysX computes the body's mass, COM and inertia
        UsdPhysics.MassAPI.Apply(prim).CreateDensityAttr(density_kg_m3)


# ------------------------------------------------------------------ main writer
def write_variation_usd(path: str, v, parts: dict, hinge_origin_mm, phys: dict | None) -> None:
    """v: lidgen.params.Variation; parts: {'bottle'?, 'cap_base', 'lid'} CadQuery Workplanes (mm)."""
    name = v.name
    stage = _new_stage(path)
    root = UsdGeom.Xform.Define(stage, f"/{name}")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind("component")

    looks = {n: _display_material(stage, f"/{name}/Looks/{n}_mat", COLORS[n]) for n in parts} #one colour material per part
    pmat = None
    if phys: #if physics is enabled then friction shared, but geometry-only if physics is skipped
        pmat = _physics_material(stage, f"/{name}/Looks/plastic_physics",
                                 phys["friction_static"], phys["friction_dynamic"])

    # --- base rigid body: bottle + cap base welded together
    base = UsdGeom.Xform.Define(stage, f"/{name}/base") #two meshes in one rigid body, so the lid can open without colliding with the base
    for n in ("bottle", "cap_base"): #handles cap -only objects by skipping the bottle if it's not present
        if n not in parts:
            continue
        m = _mesh(stage, f"/{name}/base/{n}", parts[n].val())
        _bind(m.GetPrim(), looks[n], pmat)
        if phys: #density if physics is enabled, otherwise no collider
            dens = (v.bottle.density_g_cm3 if n == "bottle" else v.cap.density_g_cm3) * 1000.0
            approx = phys["collision"][n]
            if n == "bottle" and approx == "convexHull" and (v.bottle.waist > 0 or v.bottle.shape == "shampoo"):
                approx = "convexDecomposition"   # a hull would fill in the waist
            _collider(m.GetPrim(), approx, dens)

    # --- lid rigid body
    lid = UsdGeom.Xform.Define(stage, f"/{name}/lid")
    lg = _mesh(stage, f"/{name}/lid/geom", parts["lid"].val())
    _bind(lg.GetPrim(), looks["lid"], pmat)

    h = Gf.Vec3f(*(c * MM for c in hinge_origin_mm))
    if phys: #collision physicvs for the lid, and a revolute joint to the base, if physics is enabled
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(lid.GetPrim())
        _collider(lg.GetPrim(), phys["collision"]["lid"], v.cap.density_g_cm3 * 1000.0)

        #Articulation, fixed-base, and revolute joint so that hinge-joint is defined
        #Articulation is PHYSX-only, but fixed-base is a more general way to pin the base to the world (no body0)
        if phys.get("articulation", True):
            UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
        if phys.get("base_mode", "dynamic") == "fixed":
            # Isaac's fixed-base convention: a fixed joint from the world (no body0) to the base.
            # (Kinematic links aren't allowed inside a PhysX articulation, so we don't use that.)
            fj = UsdPhysics.FixedJoint.Define(stage, f"/{name}/world_fixed")
            fj.CreateBody1Rel().SetTargets([base.GetPath()])
            fj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
            fj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))

        j = UsdPhysics.RevoluteJoint.Define(stage, f"/{name}/lid_hinge")
        j.CreateAxisAttr("Y")
        j.CreateBody0Rel().SetTargets([base.GetPath()])
        j.CreateBody1Rel().SetTargets([lid.GetPath()])
        j.CreateLocalPos0Attr(h)
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateLocalPos1Attr(h)
        j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateLowerLimitAttr(0.0)                       # degrees
        j.CreateUpperLimitAttr(float(v.cap.open_limit_deg))
        j.CreateCollisionEnabledAttr(False)               # lid rests on the cap base without jitter
        hd = phys.get("hinge_damping", 0.0)
        hs = phys.get("hinge_stiffness", 0.0)
        if hd or hs:
            d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
            d.CreateTypeAttr("force")
            d.CreateTargetPositionAttr(0.0)               # stiffness > 0 pulls the lid closed
            d.CreateStiffnessAttr(hs)
            d.CreateDampingAttr(hd)

        p = root.GetPrim()
        p.CreateAttribute("lg:joint_path", Sdf.ValueTypeNames.String).Set(str(j.GetPath()))
        p.CreateAttribute("lg:open_limit_deg", Sdf.ValueTypeNames.Float).Set(float(v.cap.open_limit_deg))
        p.CreateAttribute("lg:open_threshold_deg", Sdf.ValueTypeNames.Float).Set(
            float(phys.get("open_threshold_deg", 60.0)))

    p = root.GetPrim()
    p.CreateAttribute("lg:bottle_shape", Sdf.ValueTypeNames.String).Set(v.bottle.shape if v.bottle else "none")
    p.CreateAttribute("lg:cap_outline", Sdf.ValueTypeNames.String).Set(v.cap.outline)
    p.CreateAttribute("lg:cap_top", Sdf.ValueTypeNames.String).Set(v.cap.top)
    p.CreateAttribute("lg:hinge_origin_m", Sdf.ValueTypeNames.Float3).Set(h)
    p.CreateAttribute("lg:params_json", Sdf.ValueTypeNames.String).Set(json.dumps({
        "cap": v.cap.to_dict(), "bottle": None if not v.bottle else dict(v.bottle.__dict__)}))
    stage.GetRootLayer().Save()
