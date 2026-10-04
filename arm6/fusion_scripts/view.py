"""view.py - helper for screenshots: show only some links, hide the skeleton, aim the camera.
Usage from a runner: exec this file, then call show(links, eye, target) (mm)."""
import adsk.core, adsk.fusion


def show(links=None, eye=(300, -400, 300), target=(0, 0, 150), skeleton=False, fit=True):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    for coll in (root.sketches, root.constructionPoints, root.constructionAxes):
        for i in range(coll.count):
            coll.item(i).isLightBulbOn = skeleton
    for o in root.occurrences:
        o.isLightBulbOn = (links is None) or (o.component.name in links)
    vp = app.activeViewport
    cam = vp.camera
    cam.target = adsk.core.Point3D.create(target[0] / 10, target[1] / 10, target[2] / 10)
    cam.eye = adsk.core.Point3D.create(eye[0] / 10, eye[1] / 10, eye[2] / 10)
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    cam.isSmoothTransition = False
    vp.camera = cam
    if fit:
        vp.fit()
    adsk.doEvents()


def run(context):
    show()
