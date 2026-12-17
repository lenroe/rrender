"""Print an Sdf layer in the format of rrender's `Layer::dump()`.

usage: python -I dump_layer.py <layer file> [<entry inside a usdz>]
"""
import math
import sys

from pxr import Gf, Sdf, Vt

CHILD_FIELDS = {"primChildren", "properties", "variantChildren", "variantSetChildren", "targetChildren", "connectionChildren"}
STRING_FIELDS = {"documentation", "comment", "displayGroup", "displayName", "renderSettingsPrimPath", "owner", "sessionOwner"}
STRING_VECTOR_FIELDS = {"subLayers"}


def number(v):
    v = float(v)
    if v == 0:
        return "0"
    if math.isnan(v):
        return "nan"
    if math.isinf(v):
        return "inf" if v > 0 else "-inf"
    mantissa, exponent = ("%.5e" % v).split("e")
    return "%se%d" % (mantissa, int(exponent))


def wrap64(i):
    """Value::Int is an i64, so uint64 values above 2^63 keep their bits and read as negative."""
    return i - 2 ** 64 if i >= 2 ** 63 else i


def quoted(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'


def listing(items):
    return "[" + ", ".join(items) + "]"


def path_str(p):
    return "" if p is None or p.isEmpty else str(p)


def list_op(op, item):
    parts = []
    if op.isExplicit:
        parts.append("explicit " + listing(item(x) for x in op.explicitItems))
    for name, items in [("added", op.addedItems), ("prepended", op.prependedItems), ("appended", op.appendedItems),
                        ("deleted", op.deletedItems), ("ordered", op.orderedItems)]:
        if len(items):
            parts.append(name + " " + listing(item(x) for x in items))
    return "listop(" + "; ".join(parts) + ")"


def reference(r):
    return "@%s@<%s> (%s, %s)" % (r.assetPath, path_str(r.primPath), number(r.layerOffset.offset), number(r.layerOffset.scale))


QUAT_TYPES = (Gf.Quatd, Gf.Quatf, Gf.Quath)
MATRIX_TYPES = (Gf.Matrix2d, Gf.Matrix3d, Gf.Matrix4d)
VEC_TYPES = tuple(getattr(Gf, "Vec%d%s" % (n, s)) for n in (2, 3, 4) for s in "dfhi")


def quat(q):
    i = q.GetImaginary()
    return [i[0], i[1], i[2], q.GetReal()]


def matrix(m):
    n = len(m)
    return [m[r][c] for r in range(n) for c in range(n)]


def array(v, string_kind):
    name = type(v).__name__
    if name == "BoolArray":
        return listing("true" if x else "false" for x in v)
    if name in ("IntArray", "UIntArray", "Int64Array", "UInt64Array", "UCharArray", "ShortArray", "UShortArray"):
        return listing(str(wrap64(int(x))) for x in v)
    if name in ("FloatArray", "HalfArray", "DoubleArray", "TimeCodeArray"):
        return listing(number(float(x)) for x in v)
    if name.startswith("Vec") or name.startswith("Quat") or name.startswith("Matrix"):
        def element(x):
            if isinstance(x, QUAT_TYPES):
                return listing(number(c) for c in quat(x))
            if isinstance(x, MATRIX_TYPES):
                return listing(number(c) for c in matrix(x))
            return listing(number(c) for c in x)
        return listing(element(x) for x in v)
    if name in ("TokenArray", "StringArray"):
        return listing(quoted(x) for x in v)
    if name in ("AssetArray", "AssetPathArray"):
        return listing(quoted(x.path) for x in v)
    return "unsupported " + name


def value(v, string_kind="token", key=None):
    if v is None:
        return "None"
    if isinstance(v, Sdf.ValueBlock):
        return "None"
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(wrap64(v))
    if isinstance(v, float):
        return number(v)
    if isinstance(v, Sdf.TimeCode):
        return number(float(v))
    if isinstance(v, str):
        return "%s %s" % (string_kind, quoted(v))
    if isinstance(v, Sdf.AssetPath):
        return "asset " + quoted(v.path)
    if isinstance(v, QUAT_TYPES):
        return listing(number(c) for c in quat(v))
    if isinstance(v, MATRIX_TYPES):
        return listing(number(c) for c in matrix(v))
    if isinstance(v, VEC_TYPES):
        return listing(number(c) for c in v)
    if isinstance(v, Sdf.Specifier):
        return {Sdf.SpecifierDef: "Def", Sdf.SpecifierOver: "Over", Sdf.SpecifierClass: "Class"}[v]
    if isinstance(v, Sdf.Variability):
        return 'token "%s"' % ("varying" if v == Sdf.VariabilityVarying else "uniform")
    if isinstance(v, Sdf.Permission):
        return 'token "%s"' % ("public" if v == Sdf.PermissionPublic else "private")
    if isinstance(v, (Sdf.TokenListOp, Sdf.StringListOp)):
        return list_op(v, quoted)
    if isinstance(v, Sdf.PathListOp):
        return list_op(v, lambda p: quoted(path_str(p)))
    if isinstance(v, (Sdf.IntListOp, Sdf.Int64ListOp, Sdf.UIntListOp, Sdf.UInt64ListOp)):
        return list_op(v, str)
    if isinstance(v, (Sdf.ReferenceListOp, Sdf.PayloadListOp)):
        return list_op(v, reference)
    if isinstance(v, Sdf.Payload):
        return "listop(explicit [%s])" % reference(v)
    if isinstance(v, dict):
        if key == "timeSamples":
            return "{" + ", ".join("%s: %s" % (number(t), value(v[t], string_kind)) for t in sorted(v)) + "}"
        if key == "variantSelection":
            return listing("%s=%s" % (quoted(k), quoted(s)) for k, s in sorted(v.items()))
        return "{" + ", ".join("%s: %s" % (quoted(k), value(v[k], DICT_KINDS.get((k, v[k]) if isinstance(v[k], str) else None, "string")))
                               for k in sorted(v)) + "}"
    if isinstance(v, list):
        if all(isinstance(x, Sdf.LayerOffset) for x in v) and v:
            return listing("(%s, %s)" % (number(o.offset), number(o.scale)) for o in v)
        if all(isinstance(x, Sdf.Path) for x in v) and v:
            return listing(quoted(path_str(x)) for x in v)
        if all(isinstance(x, float) for x in v) and v:
            return listing(number(x) for x in v)
        return listing(quoted(str(x)) for x in v)
    if hasattr(v, "__len__") and type(v).__name__.endswith("Array"):
        return array(v, string_kind)
    return "unsupported " + type(v).__name__


DICT_KINDS = {}

# SdfLayer reports required fields that are not stored with their fallback value, while the crate file only holds authored
# ones; a stored field equal to the fallback cannot be told apart from Python, so both are dropped here.
SYNTHESIZED_REQUIRED_FIELDS = {"custom": False, "variability": Sdf.VariabilityVarying, "specifier": Sdf.SpecifierOver}


def collect_dict_kinds(layer):
    import re
    text = layer.ExportToString()
    for kind, name, val in re.findall(r'\b(token|string) ("[^"]*"|[\w:]+) = "((?:[^"\\]|\\.)*)"', text):
        name = name.strip('"')
        DICT_KINDS[(name, val.encode().decode("unicode_escape"))] = kind


def dump(layer):
    collect_dict_kinds(layer)
    paths = ["/"]
    layer.Traverse("/", lambda p: paths.append(str(p)))
    out = []
    for path in sorted(set(paths)):
        spec = layer.GetObjectAtPath(path)
        if spec is None:
            continue
        kind = {"PrimSpec": "Prim", "PseudoRootSpec": "PseudoRoot", "AttributeSpec": "Attribute", "RelationshipSpec": "Relationship",
                "VariantSetSpec": "VariantSet", "VariantSpec": "Variant"}[type(spec).__name__]
        if path == "/":
            kind = "PseudoRoot"
        out.append("%s %s" % (path, kind))
        keys = sorted(k for k in spec.ListInfoKeys() if k not in CHILD_FIELDS)
        type_name = spec.GetInfo("typeName") if "typeName" in keys else ""
        for key in keys:
            if key == "subLayerOffsets":
                v = list(layer.subLayerOffsets)
            elif key == "layerRelocates":
                out.append("  %s = unsupported Relocates" % key)
                continue
            else:
                v = spec.GetInfo(key)
            if key in SYNTHESIZED_REQUIRED_FIELDS and v == SYNTHESIZED_REQUIRED_FIELDS[key]:
                continue
            string_kind = "token"
            if key in STRING_FIELDS or (key in ("default", "timeSamples") and type_name == "string"):
                string_kind = "string"
            if key in ("default", "timeSamples") and type_name == "asset":
                string_kind = "asset"
            text = value(v, string_kind, key)
            if key in STRING_VECTOR_FIELDS and isinstance(v, list):
                text = listing(quoted(x) for x in v)
            out.append("  %s = %s" % (key, text))
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    path = sys.argv[1]
    if len(sys.argv) > 2:
        path = Sdf.Layer.CreateIdentifier("%s[%s]" % (path, sys.argv[2]), {}) if False else "%s[%s]" % (path, sys.argv[2])
    sys.stdout.write(dump(Sdf.Layer.FindOrOpen(path)))
