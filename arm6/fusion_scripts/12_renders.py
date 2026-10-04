"""12_renders.py - arm6 v2 Block D: viewport renders (and optional ray-traced local render).

Viewport images: app.activeViewport.saveAsImageFile, 1920 x 1080, shaded without edges, Fusion's light
background, skeleton/sketches/joints hidden. Joints are driven for the posed shots and reset to zero after.
Output: ~\\Documents\\arm6\\renders\\
Runner globals: SHOTS (list of names, default all), RAYTRACE (name of one shot to also send to the local
ray-trace renderer via Rendering.startLocalRender, default None).
"""
import sys, os, math, json, time
D = os.path.expanduser(r"~\Documents\arm6\fusion_scripts")
if D not in sys.path:
    sys.path.insert(0, D)
import adsk.core, adsk.fusion

OUT = os.path.expanduser(r"~\Documents\arm6\renders")
W, H = 1920, 1080
ALL = ["j1", "j2", "j3", "j4", "j5", "j6", "finger_l", "finger_r"]
# name: (pose, target mm or None (fit), eye direction, view extent mm or None (fit))
SHOT_DEFS = {
    "arm6_v2_iso": ({}, None, (1.0, -1.15, 0.75), None),
    "arm6_v2_front": ({}, None, (0.0, -1.0, 0.0), None),
    "arm6_v2_side": ({}, None, (1.0, 0.0, 0.0), None),
    "arm6_v2_picking": ({"j2": 40, "j3": 100, "j5": 40}, None, (0.9, -1.2, 0.6), None),
    "arm6_v2_reaching": ({"j2": 70, "j3": 20}, None, (0.25, -1.0, 0.35), None),
    "arm6_v2_home": ({"j2": 15, "j3": 80, "j5": 85}, None, (1.0, -1.15, 0.75), None),   # v2.1 named pose "home"
    "arm6_v2_gripper": ({"finger_l": 15, "finger_r": 15}, (6.0, -4.0, 478.0), (-0.8, -1.0, 0.45), 170.0),
}
SHOTS = globals().get("SHOTS", list(SHOT_DEFS))
RAYTRACE = globals().get("RAYTRACE", None)


def set_pose(J, pose):
    for n in ALL:
        v = pose.get(n, 0.0)
        jm = J[n].jointMotion
        if n.startswith("finger"):
            jm.slideValue = v / 10.0
        else:
            jm.rotationValue = math.radians(v)


def camera_for(vp, target, edir, extent):
    cam = vp.camera
    cam.isSmoothTransition = False
    # orthographic camera: fitted shots fill the frame, and the gripper close-up's viewExtents frames
    # reliably around its target whatever the window aspect (perspective + viewExtents drifted between runs)
    cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
    t = adsk.core.Point3D.create(*(v / 10.0 for v in (target or (0.0, 0.0, 260.0))))
    n = math.sqrt(sum(c * c for c in edir))
    dist = max(3.0 * extent / 10.0, 40.0) if extent else 150.0      # cm
    cam.target = t
    cam.eye = adsk.core.Point3D.create(t.x + dist * edir[0] / n, t.y + dist * edir[1] / n, t.z + dist * edir[2] / n)
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    if extent:
        cam.isFitView = False
        cam.viewExtents = extent / 10.0
    vp.camera = cam
    if not extent:
        vp.fit()


def run(context):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    for c in [root] + [o.component for o in root.occurrences]:
        c.isSketchFolderLightBulbOn = False
        c.isConstructionFolderLightBulbOn = False
        c.isJointsFolderLightBulbOn = False
    root.isOriginFolderLightBulbOn = False
    vp = app.activeViewport
    vp.visualStyle = adsk.core.VisualStyles.ShadedVisualStyle      # shaded, no edges
    os.makedirs(OUT, exist_ok=True)
    J = {j.name: j for j in root.asBuiltJoints}
    done, rt = [], None
    try:
        for name in SHOTS:
            pose, target, edir, ext = SHOT_DEFS[name]
            set_pose(J, pose)
            camera_for(vp, target, edir, ext)
            p = os.path.join(OUT, name + ".png")
            vp.saveAsImageFile(p, W, H)
            done.append(name)
            if RAYTRACE == name:
                try:
                    r = des.renderManager.rendering
                    r.aspectRatio = adsk.fusion.RenderAspectRatios.Widescreen16to9RenderAspectRatio
                    r.resolution = adsk.fusion.RenderResolutions.Video1920x1080RenderResolution
                    r.renderQuality = 50
                    fut = r.startLocalRender(os.path.join(OUT, name + "_raytrace.png"), vp.camera)
                    rt = {"started": True, "state": int(fut.renderState)}
                except Exception as e:
                    rt = {"started": False, "error": str(e)[:300]}
    finally:
        set_pose(J, {})
    print(json.dumps({"saved": done, "raytrace": rt}))
