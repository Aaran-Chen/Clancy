"""Render review images of the soft gripper with Blender (run by PrepareSoftGripper.py).

  & "C:\\Program Files\\Blender Foundation\\Blender 5.1\\blender.exe" -b --python Cad\\RenderSoftGripper.py
Reads the STLs and RenderPoses.json that PrepareSoftGripper.py wrote; writes PNGs next to them.
"""
import json as Json
import math as Math
from pathlib import Path

import bpy as Bpy
from mathutils import Matrix, Vector

Output = Path.home() / "Aaran 3D Prints/SO101/Soft Gripper"
SourceRoot = Path.home() / "Downloads/SO101Cad/Original"
Poses = Json.loads((Output / "RenderPoses.json").read_text())
Colours = {"Body": (0.86, 0.86, 0.84, 1), "Jaw": (0.72, 0.76, 0.84, 1), "Tpu": (0.95, 0.45, 0.12, 1), "Servo": (0.12, 0.12, 0.13, 1),
           "Object": (0.15, 0.65, 0.35, 1)}


def Clear():
    for Object in list(Bpy.data.objects):
        Bpy.data.objects.remove(Object, do_unlink=True)


def Material(Name):
    Item = Bpy.data.materials.get(Name) or Bpy.data.materials.new(Name)
    Item.diffuse_color = Colours[Name]
    return Item


def Import(File, Name, Placement=None):
    Bpy.ops.wm.stl_import(filepath=str(File))
    Object = Bpy.context.object
    Object.data.materials.clear()
    Object.data.materials.append(Material(Name))
    if Placement is not None:
        Object.matrix_world = Matrix(Placement)
    return Object


def Cylinder(Diameter, CentreXZ, Length=110):
    Bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=Diameter / 2, depth=Length, location=(CentreXZ[0], 0, CentreXZ[1]), rotation=(Math.pi / 2, 0, 0))
    Object = Bpy.context.object
    Object.data.materials.append(Material("Object"))
    return Object


def Scene(Size=(1100, 1100)):
    Settings = Bpy.context.scene
    Settings.render.engine = "BLENDER_WORKBENCH"
    Settings.display.shading.light = "STUDIO"
    Settings.display.shading.color_type = "MATERIAL"
    Settings.display.shading.show_cavity = True
    Settings.display.shading.show_shadows = False
    Settings.display.shading.background_type = "WORLD"
    Settings.world.color = (0.045, 0.055, 0.07)
    Settings.render.resolution_x, Settings.render.resolution_y = Size
    Settings.render.resolution_percentage = 100
    Settings.render.image_settings.file_format = "PNG"
    return Settings


def Shoot(File, Direction, Centre=(10, 0, 70), Scale=230, Up="Y"):
    Settings = Bpy.context.scene
    Bpy.ops.object.camera_add()
    Camera = Bpy.context.object
    Camera.data.type = "ORTHO"
    Camera.data.ortho_scale = Scale
    Camera.data.clip_end = 5000
    Camera.location = Vector(Centre) + Vector(Direction).normalized() * 800
    Camera.rotation_euler = (Vector(Centre) - Camera.location).to_track_quat("-Z", Up).to_euler()
    Settings.camera = Camera
    Settings.render.filepath = str(Output / File)
    Bpy.ops.render.render(write_still=True)
    Bpy.data.objects.remove(Camera, do_unlink=True)


def Gripper(Angle):
    Import(Output / "SoftGripperFixedJawBody.stl", "Body")
    JawPlacement = Matrix(Poses["JawToBody"][Angle])
    Import(Output / "SoftGripperMovingJaw.stl", "Jaw", JawPlacement)
    Import(Output / "SoftFingerFixed.stl", "Tpu", Poses["FingerPlacement"]["SoftFingerFixed"])
    # The moving finger's placement is for the jaw at 0 deg: turn it with the jaw.
    Import(Output / "SoftFingerMoving.stl", "Tpu", JawPlacement @ Matrix(Poses["JawToBody0Inverse"]) @ Matrix(Poses["FingerPlacement"]["SoftFingerMoving"]))
    Import(SourceRoot / "Simulation/SO101/assets/sts3215_03a_v1.stl", "Servo", Poses["ServoInBodyMetres"])


Scene()
Closed, Hand = str(Poses["Closed"]), str(Poses["Hand"])
Front, Iso = (0, -1, 0), (0.9, -1.5, 0.7)
Clear(); Gripper(Closed); Shoot("SoftGripperClosed.png", Iso); Shoot("SoftGripperClosedFront.png", Front)
Clear(); Gripper(Hand); Shoot("SoftGripperHandOpening.png", Iso, Centre=(35, 0, 70), Scale=260); Shoot("SoftGripperHandOpeningFront.png", Front, Centre=(35, 0, 70), Scale=260)
for Diameter, Grasp in Poses["Grasps"].items():
    Clear(); Gripper(str(Grasp["Angle"])); Cylinder(float(Diameter), Grasp["CentreXZ"])
    Shoot(f"SoftGripperHolding{Diameter}mm.png", Front, Centre=(35, 0, 75), Scale=260)
