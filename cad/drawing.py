"""Draws the workshop sheet cad/octocopter.svg: the whole drone from above and from the front, and the printed motor mount.

Run: cad/.venv/bin/python cad/drawing.py
Lines and sizes both come from the CAD model, so they cannot disagree.
"""
from concurrent.futures import ProcessPoolExecutor
from math import cos, radians, sin
from pathlib import Path

import numpy as np
from build123d import Compound, GeomType, Pos

import octocopter as cad

WIDTH, HEIGHT = 1640, 1160
STYLE = """
.sheet{fill:#fff} text{font:15px 'DejaVu Sans',Arial,sans-serif;fill:#1b1f24} .mm{font-size:14px;paint-order:stroke;stroke:#fff;stroke-width:5px;stroke-linejoin:round} .head{font-size:17px;font-weight:bold}
.small{font-size:13px;fill:#444} path,line,rect.box{fill:none;stroke:#1b1f24} .edge{stroke-width:1.1;stroke-linejoin:round} .hidden{stroke-width:.7;stroke-dasharray:5 4;stroke:#777}
.thin{stroke-width:.6;stroke:#1f5fa8} .size{stroke-width:.8;stroke:#1f5fa8;marker-start:url(#a);marker-end:url(#a)} .arrow{stroke-width:.8;stroke:#1f5fa8;marker-end:url(#a)}
.middle{stroke-width:.6;stroke:#b03a2e;stroke-dasharray:14 4 3 4} .mm{fill:#1f5fa8}
"""


class View:
    """One view of the model: `project` picks the two directions on paper, `middle` the point at (x0, y0)."""

    def __init__(self, out, x0, y0, scale, middle=(0, 0)):
        self.out, self.x0, self.y0, self.scale, self.middle = out, x0, y0, scale, middle

    def at(self, x, y):
        return self.x0 + (x - self.middle[0]) * self.scale, self.y0 - (y - self.middle[1]) * self.scale

    def path(self, points, style):
        self.out.append(f'<path d="M{" L".join("%.1f,%.1f" % self.at(*p) for p in points)}" class="{style}"/>')

    def edges(self, shape, eye, up, hidden=False):
        seen, behind = shape.drawing_view(eye, up, (0, 0, 0))
        for group, style in ((behind if hidden else [], "hidden"), (seen, "edge")):
            for e in group:
                steps = 2 if e.geom_type == GeomType.LINE else max(6, min(60, int(e.length * self.scale / 4)))
                self.path([((e @ t).X, (e @ t).Y) for t in np.linspace(0, 1, steps)], style)

    def text(self, x, y, words, anchor="middle", turn=0, style="mm", lift=5):
        a, b = self.at(x, y)
        a, b = (a, b - lift) if not turn else (a - lift, b)
        self.out.append(f'<text x="{a:.1f}" y="{b:.1f}" text-anchor="{anchor}" class="{style}" transform="rotate({turn} {a:.1f} {b:.1f})">{words}</text>')

    def across(self, x1, x2, y, from_y, words=None):
        """A horizontal size drawn at height y, for edges that lie at height from_y."""
        for x in (x1, x2):
            self.path([(x, from_y), (x, y)], "thin")
        self.path([(x1, y), (x2, y)], "size")
        self.text((x1 + x2) / 2, y, words or f"{abs(x2 - x1):.4g}")

    def upright(self, y1, y2, x, from_x, words=None):
        for y in (y1, y2):
            self.path([(from_x, y), (x, y)], "thin")
        self.path([(x, y1), (x, y2)], "size")
        self.text(x, (y1 + y2) / 2, words or f"{abs(y2 - y1):.4g}", turn=-90)

    def pointer(self, target, where, words, anchor="start"):
        self.path([where, target], "arrow")
        self.text(*where, words, anchor)

    def cross(self, x, y, size):
        self.path([(x - size, y), (x + size, y)], "middle")
        self.path([(x, y - size), (x, y + size)], "middle")


def title(out, x, y, words, note=""):
    out.append(f'<text x="{x}" y="{y}" class="head">{words}</text><text x="{x}" y="{y + 20}" class="small">{note}</text>')


def from_above(out, pieces):
    everything = Compound(children=[p.shape for p in pieces])
    top = View(out, 500, 470, 0.56)
    title(out, 40, 44, "Top view", "Nose to the right. Sizes in millimetres.")
    # x forward points right on paper, y left points up
    top.edges(everything, (0, 0, 3000), (0, 1, 0))
    for i in range(cad.MOTORS):
        a = radians(cad.angle(i))
        x, y = cad.ARM * cos(a), cad.ARM * sin(a)
        circle = [(x + cad.ROTOR * cos(t), y + cad.ROTOR * sin(t)) for t in np.linspace(0, 2 * np.pi, 49)]
        top.path(circle, "middle")
        top.text(x * 1.42, y * 1.42, str(i + 1), style="head", lift=-6)
    a = radians(cad.angle(0))
    x, y = cad.ARM * cos(a), cad.ARM * sin(a)
    top.path([(-x, -y), (x, y)], "size")
    top.text(-0.30 * x, -0.30 * y - 6, f"{2 * cad.ARM:g} between opposite motors", turn=-22.5, lift=5)
    reach = x + cad.ROTOR
    top.across(-reach, reach, -770, -y, f"{2 * reach:.0f} over the propeller circles")
    x, y = -y, x                              # the next motor but one, at the top
    top.across(-x - cad.ROTOR, -x + cad.ROTOR, 705, y, f"&#8960; {2 * cad.ROTOR:g}")


def from_front(out, pieces):
    everything = Compound(children=[p.shape for p in pieces])
    reach = cad.ARM * cos(radians(cad.angle(0))) + cad.ROTOR
    front = View(out, 500, 1010, 0.56, (0, -60))
    title(out, 40, 900, "Front view")
    front.edges(everything, (3000, 0, 0), (0, 0, 1))
    up = cad.PLATE_TOP + max(cad.CHUTE[1], cad.DOME[1])
    front.upright(cad.GROUND, up, -720, 0, f"{up - cad.GROUND:.0f}")
    front.upright(cad.GROUND, cad.ROTOR_Z, 720, reach, f"{cad.ROTOR_Z - cad.GROUND:g}")
    front.across(-cad.SKID_Y, cad.SKID_Y, cad.GROUND - 40, cad.GROUND, f"{2 * cad.SKID_Y:g}")


def mount_sheet(out, _):
    part = Pos(-cad.ARM, 0, -cad.ARM_Z) * cad.motor_mount()
    long, wide = cad.MOUNT
    high, scale = cad.TUBE[0] + 10, 5.0
    hole = cad.TUBE[0] + 2 * cad.GAP
    title(out, 1040, 44, "Motor mount, 8 pieces, printed in ASA", "Dashed lines are hidden edges.")
    above = View(out, 1330, 210, scale)
    above.edges(part, (0, 0, 1000), (0, 1, 0), hidden=True)
    above.across(-long / 2, long / 2, wide / 2 + 6, wide / 2)
    above.upright(-wide / 2, wide / 2, -long / 2 - 7, -long / 2)
    above.across(-8, 8, -wide / 2 - 8, -8)
    above.pointer((8 + cad.BOLT / 2 * 0.7, 8 + cad.BOLT / 2 * 0.7), (long / 2 + 5, 14), f"4 &#215; &#8960; {cad.BOLT:g}")
    for x in (-8, 8):
        for y in (-8, 8):
            above.cross(x, y, 3)
    side = View(out, 1330, 500, scale)
    side.edges(part, (0, -1000, 0), (0, 0, 1), hidden=True)
    side.upright(-high / 2, high / 2, -long / 2 - 7, -long / 2)
    end = View(out, 1330, 760, scale)
    end.edges(part, (1000, 0, 0), (0, 0, 1))
    end.cross(0, 0, 14)
    end.pointer((hole / 2 * 0.71, hole / 2 * 0.71), (wide / 2 + 7, 14), f"&#8960; {hole:g} for the {cad.TUBE[0]:g} mm arm")
    for v, words in ((above, "from above"), (side, "from the side"), (end, "along the arm")):
        v.text(-long / 2 - 58 + 46, -high / 2 - 3, words, "end", style="small", lift=0)


def table(out, pieces):
    kg, _, inertia = cad.mass_properties(pieces)
    made = sum(p.weight for p in pieces if not p.kg)
    rows = [("Weight with parcel", f"{kg:.2f} kg"), ("of which parcel", f"{next(p.weight for p in pieces if p.name == 'Parcel'):.2f} kg"),
            ("Parts made for it", f"{made:.2f} kg"), ("Inertia x, y, z", " / ".join(f"{i:.3f}" for i in inertia) + " kg m&#178;"),
            ("Origin", "centre of mass"), ("Status", "concept, not built")]
    x, y = 1040, 912
    out.append(f'<rect class="box" x="{x}" y="{y}" width="560" height="{34 * len(rows) + 6}"/>')
    for i, (a, b) in enumerate(rows):
        out.append(f'<text x="{x + 14}" y="{y + 27 + 34 * i}">{a}</text><text x="{x + 546}" y="{y + 27 + 34 * i}" text-anchor="end">{b}</text>')


def draw(part_of_the_sheet):
    out = []
    part_of_the_sheet(out, cad.build())
    return out


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        out = sum(pool.map(draw, (from_above, from_front, mount_sheet, table)), [])
    marker = '<defs><marker id="a" viewBox="0 0 10 6" refX="10" refY="3" markerWidth="11" markerHeight="7" orient="auto-start-reverse"><path d="M0,0.4 L10,3 L0,5.6 z" style="fill:#1f5fa8;stroke:none"/></marker></defs>'
    page = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {HEIGHT}" width="{WIDTH}" height="{HEIGHT}"><style>{STYLE}</style>{marker}<rect class="sheet" width="{WIDTH}" height="{HEIGHT}"/>'
    target = Path(__file__).with_name("octocopter.svg")
    target.write_text(page + "\n".join(out) + "</svg>\n")
    print(target.name, f"{target.stat().st_size / 1000:.0f} kB")
