"""Build the other arm's CAD surface: every moving part of the SO-101 as the 3D view draws it (SO101Parts.glb), in its
own link's frame, for the bridge's CAD-exact check between two arms (back end/ArmSurface.py, 2026-11-18).

Each part keeps its exact triangles (cm, float32 as the GLB stores them), sorted into cells: groups of at most CellFaces
triangles no wider than CellCm, each triangle in exactly one cell, so a cell's box (computed again from its triangles
when loaded) holds all of them and a box that misses every cell misses the part. Watertight pieces are marked solid (a
box inside one meets it). The base link (the mounting bracket and pan servo, on the cart) is left out, as in
CollisionModel.json's ArmBoxes.

Run:  python Cad/PrepareArmSurface.py [output folder]   (default: back end)
Rerun it after any change to SO101Parts.glb (Cad/ReadMe.md "Soft gripper"); TestArmSurface checks it is current.
"""
import hashlib as Hashlib
import json as Json
import sys as Sys
from pathlib import Path

import numpy as Np
import trimesh as Trimesh

Root = Path(__file__).resolve().parents[1]
Output = Path(Sys.argv[1]) if len(Sys.argv) > 1 else Root / "back end"
Asset = Root / "AI Controlled WebApp/public/Cad/SO101Parts.glb"
Model = Json.loads((Root / "back end/CadModel.json").read_text())
Version = "arm-surface-v1"
CellCm, CellFaces = 1.0, 48


def Cells(Triangles):
    """Face order and cell offsets: a median split along the widest axis until a cell is small enough."""
    Low, High = Triangles.min(axis=1), Triangles.max(axis=1)
    Centers = (Low + High) / 2
    Order, Offsets, Pending = [], [0], [Np.arange(len(Triangles))]
    while Pending:
        Indices = Pending.pop()
        Extent = High[Indices].max(axis=0) - Low[Indices].min(axis=0)
        if len(Indices) <= CellFaces or (float(Extent.max()) <= CellCm and len(Indices) <= 4 * CellFaces):
            Order.extend(Indices.tolist())
            Offsets.append(len(Order))
            continue
        Axis = int(Np.argmax(Extent))
        Sorted = Indices[Np.argsort(Centers[Indices, Axis], kind="stable")]
        Middle = len(Sorted) // 2
        Pending.extend((Sorted[Middle:], Sorted[:Middle]))
    return Np.array(Order), Np.array(Offsets, dtype=Np.int32)


Scene = Trimesh.load(Asset, force="scene")
Arrays, Names, Links, Total = {}, [], [], 0
for Visual in Model["Visuals"]:
    if Visual["Link"] == Model["Root"]:
        continue
    Transform, Geometry = Scene.graph[Visual["Name"]]
    Mesh = Scene.geometry[Geometry].copy()
    Mesh.apply_transform(Transform)  # the link's frame, metres
    Vertices, Faces, Components, Solids = [], [], [], []
    for Index, Piece in enumerate(Mesh.split(only_watertight=False)):
        Offset = len(Vertices)
        Vertices.extend((Piece.vertices * 100).tolist())
        Faces.extend((Piece.faces + Offset).tolist())
        Components.extend([Index] * len(Piece.faces))
        Solids.append(bool(Piece.is_watertight))
    Vertices = Np.array(Vertices, dtype=Np.float32)
    Faces, Components = Np.array(Faces, dtype=Np.int32), Np.array(Components, dtype=Np.int32)
    Order, Offsets = Cells(Vertices.astype(float)[Faces])
    Part = len(Names)
    Arrays.update({f"{Part}_vertices": Vertices, f"{Part}_faces": Faces[Order], f"{Part}_components": Components[Order],
                   f"{Part}_cells": Offsets, f"{Part}_solids": Np.array(Solids, dtype=bool)})
    Names.append(Visual["Name"])
    Links.append(Visual["Link"])
    Total += len(Faces)
    print(f"{Visual['Name']}: {len(Faces)} triangles in {len(Offsets) - 1} cells, {sum(Solids)}/{len(Solids)} pieces solid")
Arrays.update({"names": Np.array(Names), "links": Np.array(Links), "version": Np.array(Version),
               "source_sha256": Np.array(Hashlib.sha256(Asset.read_bytes()).hexdigest())})
Path_ = Output / "ArmSurface.npz"
Np.savez_compressed(Path_, **Arrays)
print(f"Wrote {Path_} ({Path_.stat().st_size / 1e6:.1f} MB): {len(Names)} parts, {Total} triangles")
