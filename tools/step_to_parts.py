"""Vendor STEP assembly -> placed, tessellated parts (the same shape of data as the REV package's robot.json).

    ~/frc2026_sim/.venv/bin/python tools/step_to_parts.py <in.step> <out_dir> [--defl 0.6]

Uses OpenCASCADE's XDE reader directly and walks the assembly tree itself, so repeated component names
(which CadQuery's assembly importer rejects) are fine. Each distinct part shape is tessellated once in its
own frame; every placed instance is recorded with its assembly path, colour and 4x4 placement.

Writes <out_dir>/parts.json (parts, units = metres) and <out_dir>/geoms.npz (v{i}: float32 Nx3 m, f{i}: int32 Mx3).
The STEP file is not modified.
"""
import argparse, json, pathlib, sys, time
import numpy as np

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType, XCAFDoc_ColorTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static


def label_name(lab):
    attr = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def trsf_matrix(loc):
    T = loc.Transformation()
    M = np.eye(4)
    for i in range(3):
        for j in range(4):
            M[i, j] = T.Value(i + 1, j + 1)
    return M


def tessellate(shape, defl):
    BRepMesh_IncrementalMesh(shape, defl, False, 0.5, True)
    vs, fs, n = [], [], 0
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            T = loc.Transformation()
            nb = tri.NbNodes()
            v = np.empty((nb, 3))
            for i in range(1, nb + 1):
                p = tri.Node(i).Transformed(T)
                v[i - 1] = (p.X(), p.Y(), p.Z())
            nt = tri.NbTriangles()
            f = np.empty((nt, 3), np.int64)
            for i in range(1, nt + 1):
                a, b, c = tri.Triangle(i).Get()
                f[i - 1] = (a - 1, b - 1, c - 1)
            if face.Orientation() == TopAbs_REVERSED:
                f = f[:, ::-1]
            vs.append(v); fs.append(f + n); n += nb
        exp.Next()
    if not vs:
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    return np.vstack(vs), np.vstack(fs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step"); ap.add_argument("out"); ap.add_argument("--defl", type=float, default=0.6, help="mm")
    a = ap.parse_args()
    out = pathlib.Path(a.out); out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True); rd.SetNameMode(True); rd.SetLayerMode(False)
    if rd.ReadFile(a.step) != IFSelect_RetDone:
        sys.exit("STEP read failed")
    print(f"read {time.time() - t0:.0f}s", flush=True)
    rd.Transfer(doc)
    print(f"transfer {time.time() - t0:.0f}s", flush=True)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def color_of(lab, shape=None):
        c = Quantity_Color()
        types = (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen)
        for t in types:
            if XCAFDoc_ColorTool.GetColor_s(lab, t, c):
                return [c.Red(), c.Green(), c.Blue()]
            if shape is not None and ct.GetColor(shape, t, c):
                return [c.Red(), c.Green(), c.Blue()]
        if shape is not None:            # SolidWorks often colours faces only: take the first coloured face
            e = TopExp_Explorer(shape, TopAbs_FACE)
            k = 0
            while e.More() and k < 40:
                for t in types:
                    if ct.GetColor(e.Current(), t, c):
                        return [c.Red(), c.Green(), c.Blue()]
                e.Next(); k += 1
        return None

    protos, parts = {}, []          # proto key -> geom index

    def walk(lab, M, path, color):
        if st.IsAssembly_s(lab):
            comps = TDF_LabelSequence()
            st.GetComponents_s(lab, comps, False)
            for i in range(1, comps.Length() + 1):
                c = comps.Value(i)
                ref = TDF_Label()
                st.GetReferredShape_s(c, ref)
                Mc = M @ trsf_matrix(st.GetLocation_s(c))
                nm = label_name(ref) or label_name(c)
                walk(ref, Mc, path + [nm], color_of(c) or color_of(ref) or color)
            return
        shape = st.GetShape_s(lab)
        key = lab.Tag()
        if key not in protos:
            v, f = tessellate(shape, a.defl)
            protos[key] = len(protos)
            np_v[protos[key]], np_f[protos[key]] = (v / 1000.0).astype(np.float32), f.astype(np.int32)
            nsol = 0
            e = TopExp_Explorer(shape, TopAbs_SOLID)
            while e.More():
                nsol += 1; e.Next()
            proto_info[protos[key]] = dict(name=label_name(lab), solids=nsol)
            if len(protos) % 50 == 0:
                print(f"  {len(protos)} shapes tessellated, {time.time() - t0:.0f}s", flush=True)
        col = color_of(lab, shape) or color
        Mm = M.copy(); Mm[:3, 3] /= 1000.0
        parts.append(dict(name=path[-1] if path else label_name(lab), path="/".join(path), g=protos[key],
                          color=[round(x, 3) for x in (col or [0.6, 0.6, 0.6])], matrix=Mm.round(9).tolist()))

    np_v, np_f, proto_info = {}, {}, {}
    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        r = roots.Value(i)
        walk(r, np.eye(4), [label_name(r)], color_of(r))
    print(f"{len(parts)} placed parts, {len(protos)} distinct shapes, {time.time() - t0:.0f}s", flush=True)
    np.savez_compressed(out / "geoms.npz", **{f"v{i}": np_v[i] for i in np_v}, **{f"f{i}": np_f[i] for i in np_f})
    json.dump(dict(source=str(a.step), units="m", deflection_mm=a.defl, parts=parts,
                   geoms=[proto_info[i] for i in range(len(proto_info))]), open(out / "parts.json", "w"))
    tri = sum(len(np_f[p["g"]]) for p in parts)
    print(f"wrote {out}: {tri / 1e6:.2f} M placed triangles, {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
