"""Load symbols from KiCad's stock libraries, flattened.

A schematic embeds a copy of every symbol it uses (lib_symbols), and KiCad
expects those copies flat: many stock parts (IRLZ44N, AMS1117-3.3, MMBT3904,
1N4007...) are `(extends "<parent>")` aliases that carry only properties, so
the parent's graphics and pins are merged in here.
"""
import copy
import os

from sexp import Q, find, first, parse

LIB_DIRS = [
    "/app/extensions/Library/symbols",              # flatpak KiCad
    "/usr/share/kicad/symbols",                     # distro KiCad
]
FP_DIRS = [
    "/app/extensions/Library/footprints",
    "/usr/share/kicad/footprints",
]

_cache = {}


def lib_dir(dirs):
    for d in dirs:
        if os.path.isdir(d):
            return d
    raise SystemExit("KiCad libraries not found in %s" % dirs)


def _lib(name):
    if name not in _cache:
        path = os.path.join(lib_dir(LIB_DIRS), name + ".kicad_sym")
        with open(path) as f:
            root = parse(f.read())
        _cache[name] = {s[1]: s for s in find(root, "symbol")}
    return _cache[name]


def symbol(lib_id):
    """Flattened copy of `Lib:Name`, renamed to the full lib_id as schematics expect."""
    lib, name = lib_id.split(":")
    syms = _lib(lib)
    sym = copy.deepcopy(syms[name])
    ext = first(sym, "extends")
    if ext:
        parent = symbol(lib + ":" + ext[1])
        pname = ext[1]
        props = {p[1]: p for p in find(sym, "property")}
        merged = [Q(lib_id)]
        for item in parent[2:]:
            if isinstance(item, list) and item[0] == "property" and item[1] in props:
                merged.append(props.pop(item[1]))
            elif isinstance(item, list) and item[0] == "symbol":
                sub = copy.deepcopy(item)
                sub[1] = Q(sub[1].replace(pname, name, 1))
                merged.append(sub)
            else:
                merged.append(item)
        # child-only properties go before the unit sub-symbols
        idx = next(i for i, x in enumerate(merged)
                   if isinstance(x, list) and x[0] == "symbol")
        merged[idx:idx] = list(props.values())
        sym = ["symbol"] + merged
        # the parent's lib_id prefix is already ours; sub-symbols use bare names
        for sub in find(sym, "symbol"):
            sub[1] = Q(sub[1].split(":")[-1])
        return sym
    sym[1] = Q(lib_id)
    for sub in find(sym, "symbol"):
        sub[1] = Q(sub[1].split(":")[-1])
    return sym


def pins(sym):
    """{number: (name, x, y, angle, type)} in symbol coordinates (y up)."""
    out = {}
    for sub in find(sym, "symbol"):
        for p in find(sub, "pin"):
            at = first(p, "at")
            name = first(p, "name")[1]
            num = first(p, "number")[1]
            out[str(num)] = (str(name), float(at[1]), float(at[2]),
                             float(at[3]) if len(at) > 3 else 0.0, p[1])
    return out


def prop(sym, key):
    for p in find(sym, "property"):
        if p[1] == key:
            return str(p[2])
    return None
