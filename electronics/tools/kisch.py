"""Tiny KiCad schematic writer: places library symbols and connects every pin with a short wire + net label.

Used by gen_robot.py. Output is the KiCad 8 file format (KiCad 9/10 open it and upgrade it on save).
Connections are made by net labels at the end of a 2.54 mm wire stub on each pin, so the drawing stays readable
without routing wires across the sheet; ERC treats same-named labels as one net.
"""
import os
import uuid as _uuid

KICAD_SYMBOLS = os.environ.get(
    "KICAD_SYMBOL_DIR", "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols")


# ---------- s-expressions
def tokenize(text):
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c in " \t\r\n":
            i += 1
        elif c in "()":
            yield c
            i += 1
        elif c == '"':
            j = i + 1
            buf = []
            while text[j] != '"':
                if text[j] == "\\":
                    buf.append(text[j:j + 2])
                    j += 2
                else:
                    buf.append(text[j])
                    j += 1
            yield ('"', "".join(buf))
            i = j + 1
        else:
            j = i
            while j < n and text[j] not in " \t\r\n()":
                j += 1
            yield text[i:j]
            i = j


def parse(text):
    stack = [[]]
    for tok in tokenize(text):
        if tok == "(":
            stack.append([])
        elif tok == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(tok)
    return stack[0][0]


def dump(node):
    if isinstance(node, list):
        return "(" + " ".join(dump(x) for x in node) + ")"
    if isinstance(node, tuple):
        return '"' + node[1] + '"'
    return node


def q(s):
    return ('"', str(s).replace('"', '\\"'))


def sval(node):
    return node[1] if isinstance(node, tuple) else node


def find(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]


def uid():
    return str(_uuid.uuid4())


# ---------- library access
_LIBS = {}


def _lib(libname):
    if libname not in _LIBS:
        path = os.path.join(KICAD_SYMBOLS, libname + ".kicad_sym")
        tree = parse(open(path, encoding="utf-8").read())
        _LIBS[libname] = {sval(s[1]): s for s in find(tree, "symbol")}
    return _LIBS[libname]


def _rename_units(sym, old, new):
    for sub in find(sym, "symbol"):
        name = sval(sub[1])
        if name.startswith(old + "_"):
            sub[1] = q(new + name[len(old):])


def load_symbol(lib_id):
    """Return a flattened deep copy of the symbol named lib_id ("Lib:Name"), top name set to lib_id."""
    import copy
    libname, name = lib_id.split(":", 1)
    lib = _lib(libname)
    sym = copy.deepcopy(lib[name])
    ext = find(sym, "extends")
    if ext:                                     # derived symbol: base graphics/pins + derived properties
        base = copy.deepcopy(lib[sval(ext[0][1])])
        base_name = sval(base[1])
        props = find(sym, "property")
        base = [x for x in base if not (isinstance(x, list) and x and x[0] == "property")]
        base[1] = q(name)
        _rename_units(base, base_name, name)
        insert_at = 2
        for p in props:
            base.insert(insert_at, p)
            insert_at += 1
        sym = base
    sym[1] = q(lib_id)
    return sym


def symbol_pins(sym):
    """[(number, name, x, y, rot, unit, etype)] in library coordinates (y up)."""
    pins = []
    top = sval(sym[1]).split(":", 1)[1]
    for sub in find(sym, "symbol"):
        sname = sval(sub[1])
        unit = int(sname[len(top) + 1:].split("_")[0]) if sname.startswith(top + "_") else 0
        for p in find(sub, "pin"):
            at = find(p, "at")[0]
            num = sval(find(p, "number")[0][1])
            nm = sval(find(p, "name")[0][1])
            pins.append((num, nm, float(at[1]), float(at[2]), int(float(at[3])) if len(at) > 3 else 0, unit, p[1]))
    return pins


# ---------- schematic
class Schematic:
    def __init__(self, project, title, paper="A1"):
        self.project, self.title, self.paper = project, title, paper
        self.root = uid()
        self.libsyms = {}
        self.items = []
        self.netpins = {}             # net -> [(ref, pin)]
        self.parts = []

    def text(self, s, x, y, size=2.0, bold=False):
        self.items.append(["text", q(s), ["exclude_from_sim", "no"], ["at", f"{x:.2f}", f"{y:.2f}", "0"],
                           ["effects", ["font", ["size", str(size), str(size)]] + ([["bold", "yes"]] if bold else []),
                            ["justify", "left", "bottom"]], ["uuid", q(uid())]])

    def place(self, lib_id, ref, value, x, y, nets, footprint="", on_board=False, unit=1, fields=None, nc_ok=()):
        """Place unit `unit` of lib_id at (x, y). nets: {pin number or pin name: net}. Every other pin of that unit
        gets a no-connect flag unless listed in nc_ok... (nc_ok is unused: unconnected pins are always flagged)."""
        if lib_id not in self.libsyms:
            self.libsyms[lib_id] = load_symbol(lib_id)
        sym = self.libsyms[lib_id]
        pins = [p for p in symbol_pins(sym) if p[5] in (0, unit)]
        x, y = round(x / 1.27) * 1.27, round(y / 1.27) * 1.27
        ymin = min([y - p[3] for p in pins] + [y])
        ymax = max([y - p[3] for p in pins] + [y])
        props = [("Reference", ref, ymin - 3.81), ("Value", value, ymax + 3.81), ("Footprint", footprint, None),
                 ("Datasheet", "~", None)] + [(k, v, None) for k, v in (fields or {}).items()]
        node = ["symbol", ["lib_id", q(lib_id)], ["at", f"{x:.2f}", f"{y:.2f}", "0"], ["unit", str(unit)],
                ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes" if on_board else "no"],
                ["dnp", "no"], ["uuid", q(uid())]]
        for k, v, py in props:
            eff = ["effects", ["font", ["size", "1.27", "1.27"]]]
            if py is None:
                eff.append(["hide", "yes"])
            node.append(["property", q(k), q(v), ["at", f"{x:.2f}", f"{(py if py is not None else y):.2f}", "0"], eff])
        seen = set()
        for num, nm, px, py, rot, u, etype in pins:
            if num in seen:
                continue
            seen.add(num)
            node.append(["pin", q(num), ["uuid", q(uid())]])
        node.append(["instances", ["project", q(self.project),
                                   ["path", q("/" + self.root), ["reference", q(ref)], ["unit", str(unit)]]]])
        self.items.append(node)
        used = set()
        for num, nm, px, py, rot, u, etype in pins:
            net = nets.get(num, nets.get(nm))
            sx, sy = x + px, y - py
            if net is None:
                if etype != "no_connect":
                    self.items.append(["no_connect", ["at", f"{sx:.2f}", f"{sy:.2f}"], ["uuid", q(uid())]])
                continue
            used.add(num if num in nets else nm)
            ox, oy, ang, just = {0: (-2.54, 0, 180, "right"), 180: (2.54, 0, 0, "left"),
                                 90: (0, 2.54, 270, "right"), 270: (0, -2.54, 90, "left")}[rot % 360]
            ex, ey = sx + ox, sy + oy
            self.items.append(["wire", ["pts", ["xy", f"{sx:.2f}", f"{sy:.2f}"], ["xy", f"{ex:.2f}", f"{ey:.2f}"]],
                               ["stroke", ["width", "0"], ["type", "default"]], ["uuid", q(uid())]])
            self.items.append(["label", q(net), ["at", f"{ex:.2f}", f"{ey:.2f}", str(ang)],
                               ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", just, "bottom"]],
                               ["uuid", q(uid())]])
            self.netpins.setdefault(net, []).append((ref, num))
        unknown = set(nets) - used
        if unknown:
            raise ValueError(f"{ref} ({lib_id}): no pins named {sorted(unknown)}; pins are "
                             f"{sorted({(p[0], p[1]) for p in pins})}")
        self.parts.append((ref, lib_id, value, footprint, on_board))
        return ymax - ymin

    def write(self, path):
        head = ["kicad_sch", ["version", "20231120"], ["generator", q("eeschema")], ["generator_version", q("8.0")],
                ["uuid", q(self.root)], ["paper", q(self.paper)],
                ["title_block", ["title", q(self.title)], ["date", q("2026-12-19")], ["rev", q("1")],
                 ["company", q("FEF-AI 4SD")]],
                ["lib_symbols"] + list(self.libsyms.values())]
        body = head + self.items + [["sheet_instances", ["path", q("/"), ["page", q("1")]]]]
        with open(path, "w", encoding="utf-8") as f:
            f.write(dump(body) + "\n")
