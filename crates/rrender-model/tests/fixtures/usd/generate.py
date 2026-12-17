"""Regenerate the usdc/usdz fixtures and their expected dumps for rrender-model's crate reader tests.

usage: python -I generate.py <out dir>     (needs usd-core 0.26; dump_layer.py must sit next to this script)
The crate version is chosen through USD_WRITE_NEW_USDC_FILES_AS_VERSION, which pxr reads once per process, so every
file is written by a child process.
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LEGACY_VERSIONS = ["0.4.0", "0.5.0", "0.6.0", "0.7.0"]

if len(sys.argv) == 4:
    os.environ["USD_WRITE_NEW_USDC_FILES_AS_VERSION"] = sys.argv[3]

from pxr import Gf, Sdf, Ts, Usd, Vt  # noqa: E402

T = Sdf.ValueTypeNames


def attr(prim, name, type_name, value=None, **kw):
    a = Sdf.AttributeSpec(prim, name, type_name, kw.pop("variability", Sdf.VariabilityVarying), kw.pop("custom", False))
    if value is not None:
        a.default = value
    for k, v in kw.items():
        a.SetInfo(k, v)
    return a


def features(layer, newest):
    layer.documentation = "fixture \"doc\"\nline two"
    layer.comment = "a comment"
    layer.defaultPrim = "World"
    layer.startTimeCode = 1
    layer.endTimeCode = 24
    layer.timeCodesPerSecond = 24
    layer.subLayerPaths.append("./sub_a.usda")
    layer.subLayerPaths.append("sub_b.usdc")
    layer.subLayerOffsets[1] = Sdf.LayerOffset(10, 2)
    layer.customLayerData = {"creator": "gen_fixtures", "number": 3, "nested": {"x": 1.5, "flag": True}}

    world = Sdf.PrimSpec(layer, "World", Sdf.SpecifierDef, "Xform")
    world.kind = "assembly"
    world.customData = {
        "string": "text", "int": -7, "double": 0.25, "bool": False, "vec": Gf.Vec3f(1, 2, 3.5),
        "ints": Vt.IntArray([1, 2, 3]), "tokens": Vt.TokenArray(["a", "b"]), "inner": {"deep": {"leaf": "x"}},
        "empty": {}, "asset": Sdf.AssetPath("tex.png"), "matrix": Gf.Matrix4d(2),
    }
    world.assetInfo = {"identifier": Sdf.AssetPath("./world.usd"), "name": "world"}
    world.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["MaterialBindingAPI", "CollectionAPI:c"]))
    world.SetInfo("instanceable", True)
    world.SetInfo("active", True)
    world.SetInfo("hidden", False)

    scalars = Sdf.PrimSpec(world, "Scalars", Sdf.SpecifierDef, "Scope")
    attr(scalars, "b", T.Bool, True)
    attr(scalars, "uc", T.UChar, 200)
    for n, t in [("i", T.Int), ("i64", T.Int64)]:
        attr(scalars, n + "_small", t, -5)
        attr(scalars, n + "_big", t, -2 ** 31 + 1 if t == T.Int else -2 ** 40)
    attr(scalars, "u", T.UInt, 4000000000)
    attr(scalars, "u64_small", T.UInt64, 17)
    attr(scalars, "u64_big", T.UInt64, 2 ** 40 + 3)
    attr(scalars, "h", T.Half, 0.333)
    attr(scalars, "f", T.Float, 0.1)
    attr(scalars, "d_inline", T.Double, 0.5)
    attr(scalars, "d", T.Double, 0.1)
    if newest:
        attr(scalars, "tc", T.TimeCode, Sdf.TimeCode(12.5))
    attr(scalars, "s", T.String, "hello \"world\"\\")
    attr(scalars, "s_empty", T.String, "")
    attr(scalars, "t", T.Token, "tok")
    attr(scalars, "a", T.Asset, Sdf.AssetPath("./textures/a.png"))
    for n in (2, 3, 4):
        for s in "dfhi":
            vt = getattr(T, "Float%d" % n if s == "f" else "Double%d" % n if s == "d" else "Half%d" % n if s == "h" else "Int%d" % n)
            gf = getattr(Gf, "Vec%d%s" % (n, s))
            attr(scalars, "v%d%s_inline" % (n, s), vt, gf(*[i - 1 for i in range(n)]))
            attr(scalars, "v%d%s" % (n, s), vt, gf(*[(i * 1000 + 3) if s == "i" else i + 0.5 for i in range(n)]))
    attr(scalars, "color", T.Color3f, Gf.Vec3f(0.2, 0.4, 0.6))
    attr(scalars, "qd", T.Quatd, Gf.Quatd(0.5, Gf.Vec3d(0.1, 0.2, 0.3)))
    attr(scalars, "qf", T.Quatf, Gf.Quatf(0.25, Gf.Vec3f(-1, 2, 3)))
    attr(scalars, "qh", T.Quath, Gf.Quath(1, Gf.Vec3h(0, 0.5, 0)))
    attr(scalars, "m2", T.Matrix2d, Gf.Matrix2d(1, 2, 3, 4))
    attr(scalars, "m3_inline", T.Matrix3d, Gf.Matrix3d(2))
    attr(scalars, "m3", T.Matrix3d, Gf.Matrix3d(1, 2, 3, 4, 5, 6, 7, 8, 9.5))
    attr(scalars, "m4", T.Matrix4d, Gf.Matrix4d(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16.25))
    attr(scalars, "m4_identity", T.Matrix4d, Gf.Matrix4d(1))
    attr(scalars, "blocked", T.Float, Sdf.ValueBlock())
    attr(scalars, "uniform_token", T.Token, "u", variability=Sdf.VariabilityUniform)
    attr(scalars, "custom_attr", T.Float, 1.0, custom=True, documentation="doc", displayGroup="group", interpolation="vertex", elementSize=2)
    p = attr(scalars, "private_attr", T.Float, 2.0)
    p.permission = Sdf.PermissionPrivate
    attr(scalars, "allowed", T.Token, "x", allowedTokens=Vt.TokenArray(["x", "y"]))

    arrays = Sdf.PrimSpec(world, "Arrays", Sdf.SpecifierDef, "Scope")
    attr(arrays, "bools", T.BoolArray, Vt.BoolArray([True, False, True]))
    attr(arrays, "uchars", T.UCharArray, Vt.UCharArray([0, 1, 255]))
    attr(arrays, "ints_small", T.IntArray, Vt.IntArray([3, -1, 4]))
    attr(arrays, "ints_empty", T.IntArray, Vt.IntArray())
    attr(arrays, "ints_big", T.IntArray, Vt.IntArray([(i * 7919) % 1000 - 500 for i in range(200)] + [2 ** 31 - 1, -2 ** 31, 0, 100000]))
    attr(arrays, "ints_runs", T.IntArray, Vt.IntArray([i // 3 for i in range(300)]))
    attr(arrays, "uints_big", T.UIntArray, Vt.UIntArray([4000000000 - i * 12345 for i in range(64)]))
    attr(arrays, "int64s_big", T.Int64Array, Vt.Int64Array([i * i * (2 ** 33) - 5 for i in range(-40, 40)]))
    attr(arrays, "uint64s_big", T.UInt64Array, Vt.UInt64Array([2 ** 63 + i * 3 for i in range(40)]))
    attr(arrays, "halfs", T.HalfArray, Vt.HalfArray([0.5, -2, 1e-6, 65504]))
    attr(arrays, "halfs_big", T.HalfArray, Vt.HalfArray([((i * 37) % 11) * 0.125 for i in range(64)]))
    attr(arrays, "floats", T.FloatArray, Vt.FloatArray([0.1, 0.2, 0.3]))
    attr(arrays, "floats_integral", T.FloatArray, Vt.FloatArray([float(i * 3 - 50) for i in range(100)]))
    attr(arrays, "floats_lut", T.FloatArray, Vt.FloatArray([[0.1, 0.25, 0.7][i % 3] for i in range(120)]))
    attr(arrays, "floats_random", T.FloatArray, Vt.FloatArray([((i * 7919) % 1013) / 997.0 for i in range(100)]))
    attr(arrays, "doubles", T.DoubleArray, Vt.DoubleArray([((i * 7919) % 1013) / 997.0 for i in range(40)]))
    attr(arrays, "doubles_lut", T.DoubleArray, Vt.DoubleArray([[0.1, 0.25][i % 2] for i in range(40)]))
    attr(arrays, "doubles_integral", T.DoubleArray, Vt.DoubleArray([float(i) for i in range(40)]))
    if newest:
        attr(arrays, "timecodes", T.TimeCodeArray, Sdf.TimeCodeArray([Sdf.TimeCode(1.5), Sdf.TimeCode(3)]))
    attr(arrays, "strings", T.StringArray, Vt.StringArray(["a", "b c", ""]))
    attr(arrays, "tokens", T.TokenArray, Vt.TokenArray(["x", "y", "x"]))
    attr(arrays, "assets", T.AssetArray, Sdf.AssetPathArray([Sdf.AssetPath("a.png"), Sdf.AssetPath("b/c.exr")]))
    for n in (2, 3, 4):
        for s in "dfhi":
            vt = getattr(T, ("Float%d" if s == "f" else "Double%d" if s == "d" else "Half%d" if s == "h" else "Int%d") % n + "Array")
            arr = getattr(Vt, "Vec%d%sArray" % (n, s))
            gf = getattr(Gf, "Vec%d%s" % (n, s))
            attr(arrays, "v%d%s" % (n, s), vt, arr([gf(*[(j * 10 + i) if s == "i" else j + i * 0.25 for i in range(n)]) for j in range(20)]))
    attr(arrays, "points", T.Point3fArray, Vt.Vec3fArray([Gf.Vec3f(i, -i, i * 0.5) for i in range(30)]))
    attr(arrays, "qds", T.QuatdArray, Vt.QuatdArray([Gf.Quatd(1, 0, 0, 0), Gf.Quatd(0.5, 0.5, 0.5, 0.5)]))
    attr(arrays, "qfs", T.QuatfArray, Vt.QuatfArray([Gf.Quatf(0.1, 0.2, 0.3, 0.4)]))
    attr(arrays, "qhs", T.QuathArray, Vt.QuathArray([Gf.Quath(0.5, 1, 2, 3)]))
    attr(arrays, "m2s", T.Matrix2dArray, Vt.Matrix2dArray([Gf.Matrix2d(1, 2, 3, 4)]))
    attr(arrays, "m3s", T.Matrix3dArray, Vt.Matrix3dArray([Gf.Matrix3d(1), Gf.Matrix3d(*range(9))]))
    attr(arrays, "m4s", T.Matrix4dArray, Vt.Matrix4dArray([Gf.Matrix4d(*range(16)), Gf.Matrix4d(3)]))

    animated = Sdf.PrimSpec(world, "Animated", Sdf.SpecifierDef, "Xform")
    t = attr(animated, "xformOp:translate", T.Double3)
    for time, v in [(3, Gf.Vec3d(1, 2, 3)), (1, Gf.Vec3d(0, 0, 0)), (2.5, Gf.Vec3d(0.5, 0.25, -1))]:
        layer.SetTimeSample(t.path, time, v)
    f = attr(animated, "weights", T.FloatArray, Vt.FloatArray([1, 2]))
    layer.SetTimeSample(f.path, -1, Vt.FloatArray([float(i) for i in range(20)]))
    layer.SetTimeSample(f.path, 0, Sdf.ValueBlock())
    layer.SetTimeSample(f.path, 10, Vt.FloatArray([0.5] * 32))
    v = attr(animated, "visibility", T.Token, variability=Sdf.VariabilityVarying)
    layer.SetTimeSample(v.path, 0, "inherited")
    layer.SetTimeSample(v.path, 5, "invisible")
    s = attr(animated, "label", T.String)
    layer.SetTimeSample(s.path, 1, "one")
    o = attr(animated, "xformOpOrder", T.TokenArray, Vt.TokenArray(["xformOp:translate"]), variability=Sdf.VariabilityUniform)
    assert o

    rels = Sdf.PrimSpec(world, "Rels", Sdf.SpecifierDef, "Scope")
    r = Sdf.RelationshipSpec(rels, "material:binding", False)
    r.targetPathList.explicitItems = ["/World/Looks/M"]
    r2 = Sdf.RelationshipSpec(rels, "proxies", True, Sdf.VariabilityUniform)
    r2.targetPathList.prependedItems = ["/World/Scalars", "/World/Arrays"]
    r2.targetPathList.appendedItems = ["/World/Rels"]
    r2.targetPathList.deletedItems = ["/World/Old"]
    Sdf.RelationshipSpec(rels, "empty", True)
    looks = Sdf.PrimSpec(world, "Looks", Sdf.SpecifierDef, "Scope")
    mat = Sdf.PrimSpec(looks, "M", Sdf.SpecifierDef, "Material")
    surf = attr(mat, "outputs:surface", T.Token)
    surf.connectionPathList.explicitItems = ["/World/Looks/M/S.outputs:surface"]
    shader = Sdf.PrimSpec(mat, "S", Sdf.SpecifierDef, "Shader")
    attr(shader, "info:id", T.Token, "UsdPreviewSurface", variability=Sdf.VariabilityUniform)
    attr(shader, "outputs:surface", T.Token)
    tex = attr(shader, "inputs:file", T.Asset, Sdf.AssetPath("@weird@.png"))
    tex.colorSpace = "sRGB"

    comp = Sdf.PrimSpec(world, "Composed", Sdf.SpecifierDef, "Xform")
    comp.referenceList.explicitItems = [Sdf.Reference("./a.usd", "/A", Sdf.LayerOffset(5, 0.5)), Sdf.Reference("", "/World/Looks")]
    comp2 = Sdf.PrimSpec(world, "Composed2", Sdf.SpecifierOver)
    comp2.referenceList.prependedItems = [Sdf.Reference("b.usda", "", Sdf.LayerOffset(-1, 1), {"note": "ref data"})]
    comp2.referenceList.appendedItems = [Sdf.Reference("c.usdc", "/C")]
    comp2.referenceList.deletedItems = [Sdf.Reference("d.usd")]
    if newest:
        comp2.payloadList.prependedItems = [Sdf.Payload("./payload.usdc", "/P", Sdf.LayerOffset(2, 3))]
        comp2.payloadList.appendedItems = [Sdf.Payload("./payload2.usdc")]
    comp2.inheritPathList.explicitItems = ["/_class_Thing"]
    comp2.specializesList.addedItems = ["/World/Scalars"]
    comp2.specializesList.orderedItems = ["/World/Scalars"]
    cls = Sdf.PrimSpec(layer, "_class_Thing", Sdf.SpecifierClass)
    cls.SetInfo("apiSchemas", Sdf.TokenListOp.CreateExplicit([]))
    clear = Sdf.PrimSpec(world, "Cleared", Sdf.SpecifierDef)
    clear.referenceList.ClearEditsAndMakeExplicit()

    v = Sdf.PrimSpec(world, "Variants", Sdf.SpecifierDef, "Xform")
    for set_name, choices in [("shape", ["box", "ball"]), ("lod", ["high", "low"])]:
        vs = Sdf.VariantSetSpec(v, set_name)
        for c in choices:
            var = Sdf.VariantSpec(vs, c)
            inner = Sdf.PrimSpec(var.primSpec, "Geom_" + c, Sdf.SpecifierDef, "Mesh")
            attr(inner, "size", T.Double, 2.0 if c == "box" else 1.0)
            attr(var.primSpec, "radius", T.Float, 0.5)
            nested = Sdf.VariantSetSpec(inner, "color")
            Sdf.PrimSpec(Sdf.VariantSpec(nested, "red").primSpec, "Red", Sdf.SpecifierOver)
        v.variantSetNameList.prependedItems = [set_name] if set_name == "shape" else []
    v.variantSetNameList.appendedItems = ["lod"]
    v.variantSelections["shape"] = "ball"
    v.variantSelections["lod"] = "low"
    v.SetInfo("clipSets", Sdf.StringListOp.CreateExplicit(["default"]))

    if newest:
        coll = Sdf.PrimSpec(world, "Collections", Sdf.SpecifierDef)
        attr(coll, "collection:c:membershipExpression", T.PathExpression, Sdf.PathExpression("/World/*"))
        layer.relocates = [(Sdf.Path("/World/A"), Sdf.Path("/World/B"))] if hasattr(layer, "relocates") else None


def extras(path):
    stage = Usd.Stage.CreateNew(path)
    prim = stage.DefinePrim("/P", "Xform")
    spline = Ts.Spline()
    for time, value in [(1, 2.0), (5, 4.0)]:
        knot = Ts.Knot()
        knot.SetTime(time)
        knot.SetValue(value)
        spline.SetKnot(knot)
    prim.CreateAttribute("spline", T.Double).SetSpline(spline)
    builder = Vt.IntArrayEditBuilder()
    builder.Write(7, 0)
    builder.Append(9)
    prim.CreateAttribute("edit", T.IntArray).Set(builder.FinalizeAndReset())
    prim.CreateAttribute("big", T.FloatArray).Set(Vt.FloatArray([float(i % 7) * 0.5 + (i // 7) * 1e-3 for i in range(400)]))
    prim.CreateAttribute("bigints", T.Int64Array).Set(Vt.Int64Array([(i * 2654435761) % 4294967311 - 2 ** 31 for i in range(400)]))
    stage.GetRootLayer().Save()


def package(out_dir):
    root = os.path.join(out_dir, "package_root.usdc")
    layer = Sdf.Layer.CreateNew(root)
    layer.defaultPrim = "Box"
    box = Sdf.PrimSpec(layer, "Box", Sdf.SpecifierDef, "Cube")
    attr(box, "size", T.Double, 2.0)
    box.referenceList.prependedItems = [Sdf.Reference("parts/part.usda", "/Part")]
    layer.Save()
    part = os.path.join(out_dir, "part.usda")
    with open(part, "w") as f:
        f.write('#usda 1.0\ndef Xform "Part"\n{\n    double3 xformOp:translate = (1, 2, 3)\n}\n')
    texture = os.path.join(out_dir, "texture.bin")
    with open(texture, "wb") as f:
        f.write(bytes(range(256)) * 4)
    writer = Sdf.ZipFileWriter.CreateNew(os.path.join(out_dir, "package.usdz"))
    writer.AddFile(root, "package_root.usdc")
    writer.AddFile(part, "parts/part.usda")
    writer.AddFile(texture, "textures/texture.bin")
    writer.Save()
    for p in (root, part, texture):
        os.remove(p)


def write(out_dir, name, version):
    path = os.path.join(out_dir, name + ".usdc")
    if name.startswith("extras"):
        extras(path)
        return
    layer = Sdf.Layer.CreateNew(path)
    features(layer, version not in LEGACY_VERSIONS)
    layer.Save()


def main():
    out_dir = os.path.abspath(sys.argv[1])
    if len(sys.argv) == 4:
        write(out_dir, sys.argv[2], sys.argv[3])
        return
    os.makedirs(out_dir, exist_ok=True)
    jobs = [("features_" + v, v) for v in LEGACY_VERSIONS + ["0.16.0"]] + [("extras_0.16.0", "0.16.0")]
    for name, version in jobs:
        path = os.path.join(out_dir, name + ".usdc")
        if os.path.exists(path):
            os.remove(path)
        subprocess.run([sys.executable, "-I", __file__, out_dir, name, version], check=True, stderr=subprocess.DEVNULL)
    package(out_dir)
    dumper = os.path.join(HERE, "dump_layer.py")
    dumps = {}
    for name, version in jobs:
        dump = subprocess.run([sys.executable, "-I", dumper, os.path.join(out_dir, name + ".usdc")], check=True,
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout
        dumps.setdefault("features_legacy" if version in LEGACY_VERSIONS and name.startswith("features") else name, set()).add(dump)
    for name, contents in dumps.items():
        assert len(contents) == 1, name
        with open(os.path.join(out_dir, name + ".dump"), "wb") as f:
            f.write(contents.pop())
    with open(os.path.join(out_dir, "package.dump"), "w") as f:
        subprocess.run([sys.executable, "-I", dumper, os.path.join(out_dir, "package.usdz"), "package_root.usdc"], check=True, stdout=f)


main()
