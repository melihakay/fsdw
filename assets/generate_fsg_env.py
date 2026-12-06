#!/usr/bin/env python3
"""Generate 100% MIT-licensed Formula Student Hockenheimring environment assets.

Produces Wavefront ``.obj`` + ``.mtl`` + UV-mapped ``.png`` textures (Z-up, meters,
origin at ground center ``(0, 0, 0)``) for CARLA 1.0 (UE 5.8) ``FsdwAssets 0.7.0``:
  - Stacked non-track cones (8 nested cones, blue/yellow/orange)
  - Timekeeping light-barrier tripod (replaces unrealistic overhead gantry)
  - Concrete Jersey pit wall + wall-mounted digital LED timing board
  - Red/white Tecpro/water barriers, wrapped safety hay/foam bales
  - See-through 3D galvanized Heras crowd/catch fence with lower motorsport banner
  - Concrete bleacher grandstand with canopy, shipping containers (blue/orange), floodlight mast
  - Flat tarmac markings (chalk limit lines, pink timing line, hollow keep-out box,
    twin rubber tire skid streaks, wavy bitumen tar seam, asphalt patch, legacy paint line,
    slotted cast-iron drainage grate).
"""

from __future__ import annotations

import math
import random
from pathlib import Path

OUT_DIR = Path(__file__).resolve().parent / "fsg_cones"


class _ObjBuilder:
    """Minimal multi-box/cylinder/ribbon Wavefront OBJ builder (Z-up, meters, outward normals)."""

    def __init__(self, name: str, tex_name: str, *, ks: float = 0.25, ns: float = 32.0) -> None:
        self.name = name
        self.tex_name = tex_name
        self.ks = ks
        self.ns = ns
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.faces: list[list[tuple[int, int]]] = []

    def add_v(self, x: float, y: float, z: float) -> int:
        self.verts.append((float(x), float(y), float(z)))
        return len(self.verts)

    def add_uv(self, u: float, v: float) -> int:
        self.uvs.append((float(u), float(v)))
        return len(self.uvs)

    def add_quad_uv(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        p2: tuple[float, float, float],
        p3: tuple[float, float, float],
        uv0: tuple[float, float],
        uv1: tuple[float, float],
        uv2: tuple[float, float],
        uv3: tuple[float, float],
    ) -> None:
        v0 = self.add_v(*p0)
        v1 = self.add_v(*p1)
        v2 = self.add_v(*p2)
        v3 = self.add_v(*p3)
        t0 = self.add_uv(*uv0)
        t1 = self.add_uv(*uv1)
        t2 = self.add_uv(*uv2)
        t3 = self.add_uv(*uv3)
        self.faces.append([(v0, t0), (v1, t1), (v2, t2), (v3, t3)])

    def add_box(
        self,
        cx: float,
        cy: float,
        z0: float,
        lx: float,
        wy: float,
        hz: float,
        uv_rect: tuple[float, float, float, float],
        *,
        yaw: float = 0.0,
    ) -> None:
        """Add an axis- or yaw-aligned box with bottom center (cx, cy, z0) and full extents."""
        u0, v0, u1, v1 = uv_rect
        hx, hy = 0.5 * lx, 0.5 * wy
        cyaw, syaw = math.cos(yaw), math.sin(yaw)

        def pt(dx: float, dy: float, dz: float) -> tuple[float, float, float]:
            return (cx + dx * cyaw - dy * syaw, cy + dx * syaw + dy * cyaw, z0 + dz)

        c000 = pt(-hx, -hy, 0.0)
        c100 = pt(+hx, -hy, 0.0)
        c110 = pt(+hx, +hy, 0.0)
        c010 = pt(-hx, +hy, 0.0)
        c001 = pt(-hx, -hy, hz)
        c101 = pt(+hx, -hy, hz)
        c111 = pt(+hx, +hy, hz)
        c011 = pt(-hx, +hy, hz)

        # Outward CCW faces
        self.add_quad_uv(c001, c101, c111, c011, (u0, v0), (u1, v0), (u1, v1), (u0, v1))  # +Z top
        self.add_quad_uv(c000, c010, c110, c100, (u0, v0), (u0, v1), (u1, v1), (u1, v0))  # -Z bottom
        self.add_quad_uv(c000, c100, c101, c001, (u0, v0), (u1, v0), (u1, v1), (u0, v1))  # -Y front
        self.add_quad_uv(c110, c010, c011, c111, (u0, v0), (u1, v0), (u1, v1), (u0, v1))  # +Y back
        self.add_quad_uv(c100, c110, c111, c101, (u0, v0), (u1, v0), (u1, v1), (u0, v1))  # +X right
        self.add_quad_uv(c010, c000, c001, c011, (u0, v0), (u1, v0), (u1, v1), (u0, v1))  # -X left

    def add_cylinder(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float,
        uv_rect: tuple[float, float, float, float],
        segments: int = 12,
    ) -> None:
        """Add a tapered tube from p0 to p1."""
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        dz = p1[2] - p0[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            return
        ax, ay, az = dx / length, dy / length, dz / length
        # Orthonormal basis (u_vec, v_vec) perpendicular to axis
        if abs(az) < 0.9:
            ux, uy, uz = -ay, ax, 0.0
        else:
            ux, uy, uz = 1.0, 0.0, 0.0
        ul = math.sqrt(ux * ux + uy * uy + uz * uz)
        ux, uy, uz = ux / ul, uy / ul, uz / ul
        vx = ay * uz - az * uy
        vy = az * ux - ax * uz
        vz = ax * uy - ay * ux

        u0, v0, u1, v1 = uv_rect
        ring0: list[int] = []
        ring1: list[int] = []
        t_ring0: list[int] = []
        t_ring1: list[int] = []
        for i in range(segments):
            ang = 2.0 * math.pi * i / segments
            ca, sa = math.cos(ang), math.sin(ang)
            nx = ca * ux + sa * vx
            ny = ca * uy + sa * vy
            nz = ca * uz + sa * vz
            ring0.append(self.add_v(p0[0] + r0 * nx, p0[1] + r0 * ny, p0[2] + r0 * nz))
            ring1.append(self.add_v(p1[0] + r1 * nx, p1[1] + r1 * ny, p1[2] + r1 * nz))
            u_tex = u0 + (u1 - u0) * (i / segments)
            t_ring0.append(self.add_uv(u_tex, v0))
            t_ring1.append(self.add_uv(u_tex, v1))

        for i in range(segments):
            j = (i + 1) % segments
            self.faces.append([(ring0[i], t_ring0[i]), (ring0[j], t_ring0[j]), (ring1[j], t_ring1[j]), (ring1[i], t_ring1[i])])
        # End caps
        c0 = self.add_v(*p0)
        c1 = self.add_v(*p1)
        tc = self.add_uv(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        for i in range(segments):
            j = (i + 1) % segments
            self.faces.append([(ring0[j], tc), (ring0[i], tc), (c0, tc)])
            self.faces.append([(ring1[i], tc), (ring1[j], tc), (c1, tc)])

    def add_extruded_profile_x(
        self,
        length_x: float,
        yz_profile: list[tuple[float, float]],
        uv_rect: tuple[float, float, float, float],
    ) -> None:
        """Extrude a closed CCW 2D profile in the (Y, Z) plane along X in [-length_x/2, +length_x/2]."""
        hx = 0.5 * length_x
        u0, v0, u1, v1 = uv_rect
        n = len(yz_profile)
        front = [self.add_v(-hx, y, z) for y, z in yz_profile]
        back = [self.add_v(+hx, y, z) for y, z in yz_profile]
        # Side faces (outward CCW for a CCW profile in the YZ plane extruded along +X)
        for i in range(n):
            j = (i + 1) % n
            va = v0 + (v1 - v0) * (i / n)
            vb = v0 + (v1 - v0) * ((i + 1) / n)
            ta0 = self.add_uv(u0, va)
            tb0 = self.add_uv(u1, va)
            tb1 = self.add_uv(u1, vb)
            ta1 = self.add_uv(u0, vb)
            self.faces.append([(front[i], ta0), (front[j], ta1), (back[j], tb1), (back[i], tb0)])
        # End caps (fan from centroid: -X face normal=-X, +X face normal=+X)
        cy = sum(p[0] for p in yz_profile) / n
        cz = sum(p[1] for p in yz_profile) / n
        cf = self.add_v(-hx, cy, cz)
        cb = self.add_v(+hx, cy, cz)
        tc = self.add_uv(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        for i in range(n):
            j = (i + 1) % n
            self.faces.append([(front[i], tc), (front[j], tc), (cf, tc)])
            self.faces.append([(back[j], tc), (back[i], tc), (cb, tc)])

    def write(self, out_dir: Path) -> None:
        lines = [
            f"# MIT-licensed FSDW Hockenheimring Environment Asset: {self.name}",
            "# Units: meters, Z-up, ground center at (0,0,0)",
            f"mtllib {self.name}.mtl",
            f"o {self.name}",
        ]
        for x, y, z in self.verts:
            lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")
        for u, v in self.uvs:
            lines.append(f"vt {u:.5f} {v:.5f}")
        lines.append(f"usemtl mat_{self.name}")
        for f in self.faces:
            lines.append("f " + " ".join(f"{vi}/{ti}" for vi, ti in f))
        (out_dir / f"{self.name}.obj").write_text("\n".join(lines) + "\n", encoding="utf-8")

        mtl = "\n".join(
            [
                f"# Material for {self.name}",
                f"newmtl mat_{self.name}",
                "Ka 0.15 0.15 0.15",
                "Kd 1.00 1.00 1.00",
                f"Ks {self.ks:.2f} {self.ks:.2f} {self.ks:.2f}",
                f"Ns {self.ns:.1f}",
                f"map_Kd {self.tex_name}",
                "",
            ]
        )
        (out_dir / f"{self.name}.mtl").write_text(mtl, encoding="utf-8")


def _generate_cone_stack(name: str, tex_name: str, out_dir: Path, count: int = 8) -> None:
    """Generate a realistic nested stack of 8 FSG small cones (total height ~0.85 m)."""
    b = _ObjBuilder(name, tex_name, ks=0.25, ns=32.0)
    base_w = 0.228
    base_h = 0.035
    cone_h = 0.325
    r_base = 0.082
    r_top = 0.024
    step_z = 0.075
    segs = 20

    for idx in range(count):
        z0 = idx * step_z
        # Slight realistic horizontal/yaw jitter inside the stack
        ox = 0.003 * math.sin(idx * 1.9)
        oy = 0.003 * math.cos(idx * 2.3)
        yaw = 0.04 * math.sin(idx * 1.3)
        # Rubber base collar
        b.add_box(ox, oy, z0, base_w, base_w, base_h, (0.45, 0.02, 0.55, 0.10), yaw=yaw)
        # Truncated frustum (bottom 7 cones truncated slightly below next base, top cone full)
        z_bot = z0 + base_h
        z_top = z0 + (cone_h if idx == count - 1 else min(cone_h, step_z + base_h + 0.045))
        frac_top = (z_top - z_bot) / (cone_h - base_h)
        r_hi = r_base + frac_top * (r_top - r_base)
        n_rings = 6 if idx == count - 1 else 3
        rings: list[list[int]] = []
        uv_rings: list[list[int]] = []
        for ri in range(n_rings + 1):
            f = (ri / n_rings) * frac_top
            zz = z_bot + f * (cone_h - base_h)
            rr = r_base + f * (r_top - r_base)
            v_tex = 0.15 + 0.84 * f
            rv: list[int] = []
            ruv: list[int] = []
            for si in range(segs):
                ang = 2.0 * math.pi * si / segs
                rv.append(b.add_v(ox + rr * math.cos(ang), oy + rr * math.sin(ang), zz))
                ruv.append(b.add_uv(si / segs, v_tex))
            rings.append(rv)
            uv_rings.append(ruv)
        for ri in range(n_rings):
            for si in range(segs):
                sn = (si + 1) % segs
                b.faces.append(
                    [
                        (rings[ri][si], uv_rings[ri][si]),
                        (rings[ri][sn], uv_rings[ri][sn]),
                        (rings[ri + 1][sn], uv_rings[ri + 1][sn]),
                        (rings[ri + 1][si], uv_rings[ri + 1][si]),
                    ]
                )
        if idx == count - 1:
            tc = b.add_v(ox, oy, z_top)
            tuv = b.add_uv(0.5, 0.99)
            for si in range(segs):
                sn = (si + 1) % segs
                b.faces.append([(rings[-1][si], uv_rings[-1][si]), (rings[-1][sn], uv_rings[-1][sn]), (tc, tuv)])
    b.write(out_dir)


def _write_env_atlas(path: Path) -> None:
    """Write a 512x512 multi-swatch weathered motorsport texture atlas for Hockenheimring props.

    UV layout (4x4 grid of 128x128 tiles; NOTE OBJ v=0 is bottom -> PIL y=512-1):
      Row v in [0.00, 0.25]: Concrete Jersey | Dark Asphalt/Rubber | Galvanized Steel | Matte Black Tripod
      Row v in [0.25, 0.50]: Tecpro Red      | Tecpro White        | Blue Bale Wrap   | Banner Dark Navy
      Row v in [0.50, 0.75]: Blue Container  | Orange Container    | Grandstand Blue  | Yellow Hi-Vis Accent
      Row v in [0.75, 1.00]: LED Board (full top strip u=0..0.5)   | Floodlight White | Drain Cast Iron
    """
    from PIL import Image, ImageDraw  # type: ignore[import-not-found]

    w, h = 512, 512
    im = Image.new("RGB", (w, h), (130, 130, 130))
    draw = ImageDraw.Draw(im)
    rng = random.Random(2026)

    def tile_box(col: int, row_from_bottom: int) -> tuple[int, int, int, int]:
        x0 = col * 128
        y0 = (3 - row_from_bottom) * 128
        return (x0, y0, x0 + 127, y0 + 127)

    def fill_noisy(col: int, row: int, base: tuple[int, int, int], amp: int, streaks: bool = False) -> None:
        x0, y0, x1, y1 = tile_box(col, row)
        px = im.load()
        for y in range(y0, y1 + 1):
            # Subtle vertical weathering gradient (darker near bottom of wall/prop)
            g_fac = (y - y0) / 128.0
            for x in range(x0, x1 + 1):
                n = rng.randint(-amp, amp)
                if streaks:
                    n += int(12 * math.sin((x - x0) * 0.45))
                dark = int(18 * g_fac) if row == 0 and col == 0 else 0
                px[x, y] = (
                    max(0, min(255, base[0] + n - dark)),
                    max(0, min(255, base[1] + n - dark)),
                    max(0, min(255, base[2] + n - dark)),
                )

    # Row 0 (bottom, v in [0.00, 0.25])
    fill_noisy(0, 0, (158, 158, 154), 10)  # Concrete Jersey pit wall
    fill_noisy(1, 0, (32, 33, 36), 6)  # Rubber / dark steel
    fill_noisy(2, 0, (168, 174, 180), 8)  # Galvanized steel
    fill_noisy(3, 0, (24, 26, 30), 4)  # Matte black tripod / photocell

    # Row 1 (v in [0.25, 0.50])
    fill_noisy(0, 1, (206, 36, 32), 7)  # Tecpro red
    fill_noisy(1, 1, (232, 232, 228), 6)  # Tecpro white
    fill_noisy(2, 1, (108, 158, 198), 11)  # Light-blue hay/foam bale wrap
    fill_noisy(3, 1, (24, 52, 108), 6)  # Banner navy blue + white stripe
    bx0, by0, bx1, by1 = tile_box(3, 1)
    draw.rectangle((bx0 + 6, by0 + 42, bx1 - 6, by0 + 82), fill=(238, 240, 244))
    draw.rectangle((bx0 + 18, by0 + 54, bx1 - 18, by0 + 70), fill=(208, 38, 34))

    # Row 2 (v in [0.50, 0.75])
    fill_noisy(0, 2, (26, 78, 154), 8, streaks=True)  # Corrugated blue container
    fill_noisy(1, 2, (218, 92, 24), 8, streaks=True)  # Corrugated orange container
    fill_noisy(2, 2, (58, 86, 128), 7)  # Grandstand blue seats
    fill_noisy(3, 2, (226, 212, 28), 6)  # Yellow warning / collar accent

    # Row 3 (top, v in [0.75, 1.00]): LED Timing Scoreboard across cols 0..1 (256x128)
    draw.rectangle((0, 0, 255, 127), fill=(18, 20, 22))
    draw.rectangle((6, 6, 249, 121), outline=(72, 76, 82), width=3)
    # Crisp amber LED pixel text blocks ("FSG TIMING / CAR 42 / LAP 01")
    amber = (248, 186, 28)
    green = (72, 232, 92)
    # Top header bar (amber dot matrix)
    for gx in range(22, 234, 8):
        if gx % 24 != 14:
            draw.rectangle((gx, 18, gx + 4, 28), fill=amber)
    # Middle line: "CAR 42" style LED bars
    for gx in range(26, 118, 10):
        draw.rectangle((gx, 46, gx + 6, 68), fill=amber)
    for gx in range(148, 228, 12):
        draw.rectangle((gx, 44, gx + 7, 70), fill=green)
    # Bottom line: "LAP 01  50.3"
    for gx in range(26, 224, 10):
        if gx not in (96, 146):
            draw.rectangle((gx, 84, gx + 6, 104), fill=amber)

    # Col 2, row 3: Floodlight bright lens
    fill_noisy(2, 3, (242, 244, 248), 4)
    # Col 3, row 3: Slotted cast-iron drainage grate
    dx0, dy0, dx1, dy1 = tile_box(3, 3)
    draw.rectangle((dx0, dy0, dx1, dy1), fill=(86, 90, 94))
    draw.rectangle((dx0 + 4, dy0 + 4, dx1 - 4, dy1 - 4), outline=(58, 62, 66), width=5)
    for sy in range(dy0 + 16, dy1 - 12, 16):
        draw.rectangle((dx0 + 14, sy, dx0 + 58, sy + 7), fill=(26, 28, 30))
        draw.rectangle((dx0 + 70, sy, dx1 - 14, sy + 7), fill=(26, 28, 30))

    im.save(path)


def _write_ground_marks_atlas(path: Path) -> None:
    """Write a 512x512 texture atlas for chalk lines and unrelated asphalt ground markings."""
    from PIL import Image  # type: ignore[import-not-found]

    w, h = 512, 512
    im = Image.new("RGB", (w, h), (54, 56, 60))
    px = im.load()
    rng = random.Random(777)

    # 4x2 tiles (128x256 each)
    # Row 0 (bottom, v in [0.0, 0.5]):
    #   col 0: Yellow-green FSG chalk spray (Technima Tempo T.P.)
    #   col 1: Fluorescent pink/red FSG timing/keepout chalk
    #   col 2: Faded weathered white/yellow legacy circuit/parking paint
    #   col 3: Glossy dark bitumen tar crack-sealing seam
    # Row 1 (top, v in [0.5, 1.0]):
    #   col 0: Dark rubber tire skid mark streak
    #   col 1: Fresh darker asphalt repair patch with tar border
    #   col 2: Cast-iron drainage grate
    #   col 3: Subtle grey concrete/chalk scuff
    specs = [
        (0, 0, (196, 224, 58), 18),   # Chalk limit yellow-green
        (1, 0, (238, 64, 134), 16),   # Chalk timing pink/magenta
        (2, 0, (164, 166, 158), 22),  # Faded legacy white/grey line
        (3, 0, (22, 23, 25), 5),      # Bitumen tar seam
        (0, 1, (26, 27, 30), 7),      # Tire rubber skid mark
        (1, 1, (38, 40, 44), 9),      # Darker asphalt repair patch
        (2, 1, (82, 86, 92), 8),      # Drain grate base
        (3, 1, (112, 114, 118), 14),  # Faded chalk scuff
    ]
    for col, row_bot, base, amp in specs:
        x0 = col * 128
        y0 = (1 - row_bot) * 256
        for y in range(y0, y0 + 256):
            for x in range(x0, x0 + 128):
                n = rng.randint(-amp, amp)
                # Slightly grainy asphalt bleed-through on chalk & legacy paint
                if row_bot == 0 and col in (0, 1, 2) and rng.random() < 0.14:
                    px[x, y] = (62 + rng.randint(-6, 6), 64 + rng.randint(-6, 6), 68 + rng.randint(-6, 6))
                else:
                    px[x, y] = (
                        max(0, min(255, base[0] + n)),
                        max(0, min(255, base[1] + n)),
                        max(0, min(255, base[2] + n)),
                    )

    # Add dark tarred edge border to asphalt repair patch (col 1, row 1 -> y in [0, 255], x in [128, 255])
    for y in range(0, 256):
        for x in range(128, 256):
            if x < 134 or x > 249 or y < 8 or y > 247:
                px[x, y] = (20, 21, 23)

    # Add crisp slots to drain grate (col 2, row 1 -> y in [0, 255], x in [256, 383])
    for sy in range(20, 236, 24):
        for y in range(sy, sy + 11):
            for x in range(270, 314):
                px[x, y] = (18, 20, 22)
            for x in range(326, 370):
                px[x, y] = (18, 20, 22)

    im.save(path)


def _tile_uv(col: int, row: int, cols: int = 4, rows: int = 4, pad: float = 0.015) -> tuple[float, float, float, float]:
    du = 1.0 / cols
    dv = 1.0 / rows
    return (col * du + pad, row * dv + pad, (col + 1) * du - pad, (row + 1) * dv - pad)


def generate_all_env_assets(out_dir: Path = OUT_DIR) -> list[str]:
    """Generate all MIT-licensed Hockenheimring environment OBJs, MTLs, and textures."""
    out_dir.mkdir(parents=True, exist_ok=True)
    env_tex = "tex_fsg_env_atlas.png"
    marks_tex = "tex_fsg_ground_marks.png"
    _write_env_atlas(out_dir / env_tex)
    _write_ground_marks_atlas(out_dir / marks_tex)

    created: list[str] = []

    # 1. Stacked cones (blue, yellow, orange)
    for cname, tname in (
        ("fsg_cone_stack_blue", "tex_fsg_cone_blue.png"),
        ("fsg_cone_stack_yellow", "tex_fsg_cone_yellow.png"),
        ("fsg_cone_stack_orange", "tex_fsg_cone_orange_small.png"),
    ):
        _generate_cone_stack(cname, tname, out_dir, count=8)
        created.append(cname)

    # UV tiles for env atlas
    uv_concrete = _tile_uv(0, 0)
    uv_rubber = _tile_uv(1, 0)
    uv_steel = _tile_uv(2, 0)
    uv_black = _tile_uv(3, 0)
    uv_red = _tile_uv(0, 1)
    uv_white = _tile_uv(1, 1)
    uv_bale = _tile_uv(2, 1)
    uv_banner = _tile_uv(3, 1)
    uv_cont_blue = _tile_uv(0, 2)
    uv_cont_orange = _tile_uv(1, 2)
    uv_seat_blue = _tile_uv(2, 2)
    uv_yellow_acc = _tile_uv(3, 2)
    uv_led = (0.01, 0.76, 0.49, 0.99)
    uv_lamp = _tile_uv(2, 3)

    # 2. Timekeeping light-barrier tripod (replaces overhead gantry)
    b = _ObjBuilder("fsg_timing_tripod", env_tex, ks=0.35, ns=48.0)
    hub = (0.0, 0.0, 0.52)
    for k in range(3):
        ang = math.radians(k * 120.0 + 30.0)
        foot = (0.28 * math.cos(ang), 0.28 * math.sin(ang), 0.0)
        b.add_cylinder(foot, hub, 0.015, 0.014, uv_black, segments=8)
        # Small yellow reflective safety collar on leg
        mid_a = (0.19 * math.cos(ang), 0.19 * math.sin(ang), 0.18)
        mid_b = (0.14 * math.cos(ang), 0.14 * math.sin(ang), 0.26)
        b.add_cylinder(mid_a, mid_b, 0.017, 0.017, uv_yellow_acc, segments=8)
    b.add_cylinder((0.0, 0.0, 0.46), (0.0, 0.0, 0.65), 0.018, 0.016, uv_steel, segments=10)
    b.add_box(0.0, 0.0, 0.63, 0.11, 0.09, 0.10, uv_black)
    # Photocell optical lens ring facing +Y / -Y
    b.add_cylinder((0.0, -0.055, 0.68), (0.0, 0.055, 0.68), 0.028, 0.028, uv_steel, segments=12)
    # Small ground battery / radio timing box next to tripod foot
    b.add_box(0.18, 0.0, 0.0, 0.18, 0.14, 0.11, uv_rubber)
    b.write(out_dir)
    created.append("fsg_timing_tripod")

    # 3. Concrete Jersey pit wall (4.0 m along X, 0.62 m base width, 1.10 m tall)
    b = _ObjBuilder("fsg_pit_wall", env_tex, ks=0.08, ns=12.0)
    jersey_yz = [
        (-0.31, 0.0),
        (0.31, 0.0),
        (0.31, 0.12),
        (0.18, 0.34),
        (0.12, 1.10),
        (-0.12, 1.10),
        (-0.18, 0.34),
        (-0.31, 0.12),
    ]
    b.add_extruded_profile_x(4.0, jersey_yz, uv_concrete)
    b.write(out_dir)
    created.append("fsg_pit_wall")

    # 4. Wall-mounted digital LED lap/timing board (2.6 m x 0.36 m x 1.45 m)
    b = _ObjBuilder("fsg_led_board", env_tex, ks=0.20, ns=32.0)
    b.add_box(0.0, 0.0, 0.0, 2.70, 0.42, 0.25, uv_concrete)  # Concrete plinth
    b.add_box(0.0, 0.0, 0.25, 2.56, 0.30, 1.20, uv_black)  # Frame housing
    # Glowing LED face on both -Y and +Y sides so visible from any trackside orientation
    b.add_quad_uv((-1.22, -0.155, 0.31), (1.22, -0.155, 0.31), (1.22, -0.155, 1.39), (-1.22, -0.155, 1.39),
                  (uv_led[0], uv_led[1]), (uv_led[2], uv_led[1]), (uv_led[2], uv_led[3]), (uv_led[0], uv_led[3]))
    b.add_quad_uv((1.22, 0.155, 0.31), (-1.22, 0.155, 0.31), (-1.22, 0.155, 1.39), (1.22, 0.155, 1.39),
                  (uv_led[0], uv_led[1]), (uv_led[2], uv_led[1]), (uv_led[2], uv_led[3]), (uv_led[0], uv_led[3]))
    b.write(out_dir)
    created.append("fsg_led_board")

    # 5. Red/white Tecpro / water-filled race barrier (4.0 m x 0.55 m x 0.90 m)
    b = _ObjBuilder("fsg_tecpro_barrier", env_tex, ks=0.30, ns=40.0)
    for i in range(4):
        cx = -1.5 + i * 1.0
        uv = uv_red if i % 2 == 0 else uv_white
        b.add_box(cx, 0.0, 0.0, 0.98, 0.54, 0.84, uv)
        b.add_box(cx, 0.0, 0.84, 0.92, 0.44, 0.06, uv)
    b.write(out_dir)
    created.append("fsg_tecpro_barrier")

    # 6. Galvanized Heras crowd/catch fence (3.5 m x 0.30 m x 2.05 m) — true 3D see-through mesh + lower banner
    b = _ObjBuilder("fsg_heras_fence", env_tex, ks=0.45, ns=64.0)
    # Weighted rubber/concrete feet
    b.add_box(-1.68, 0.0, 0.0, 0.24, 0.55, 0.14, uv_rubber)
    b.add_box(+1.68, 0.0, 0.0, 0.24, 0.55, 0.14, uv_rubber)
    # Outer perimeter tubular frame
    b.add_cylinder((-1.72, 0.0, 0.12), (-1.72, 0.0, 2.05), 0.025, 0.025, uv_steel, segments=8)
    b.add_cylinder((+1.72, 0.0, 0.12), (+1.72, 0.0, 2.05), 0.025, 0.025, uv_steel, segments=8)
    b.add_cylinder((-1.72, 0.0, 2.04), (+1.72, 0.0, 2.04), 0.022, 0.022, uv_steel, segments=8)
    b.add_cylinder((-1.72, 0.0, 1.02), (+1.72, 0.0, 1.02), 0.018, 0.018, uv_steel, segments=8)
    b.add_cylinder((-1.72, 0.0, 0.16), (+1.72, 0.0, 0.16), 0.018, 0.018, uv_steel, segments=8)
    # See-through vertical & horizontal galvanized wire bars on upper half
    for i in range(1, 14):
        vx = -1.72 + i * (3.44 / 14.0)
        b.add_box(vx, 0.0, 1.02, 0.014, 0.014, 1.02, uv_steel)
    for hz in (1.28, 1.54, 1.80):
        b.add_box(0.0, 0.0, hz, 3.44, 0.012, 0.012, uv_steel)
    # Lower motorsport sponsor/event banner panel (0.18..1.02 m)
    b.add_box(0.0, 0.0, 0.18, 3.38, 0.03, 0.84, uv_banner)
    b.write(out_dir)
    created.append("fsg_heras_fence")

    # 7. Wrapped hay / foam safety bale (1.8 m x 0.75 m x 0.65 m)
    b = _ObjBuilder("fsg_hay_bale", env_tex, ks=0.22, ns=20.0)
    bale_yz = [
        (-0.37, 0.0),
        (0.37, 0.0),
        (0.39, 0.20),
        (0.37, 0.55),
        (0.28, 0.65),
        (-0.28, 0.65),
        (-0.37, 0.55),
        (-0.39, 0.20),
    ]
    b.add_extruded_profile_x(1.80, bale_yz, uv_bale)
    b.write(out_dir)
    created.append("fsg_hay_bale")

    # 8. Concrete bleacher grandstand with canopy (18.0 m x 8.5 m x 6.8 m, facing -Y)
    b = _ObjBuilder("fsg_grandstand", env_tex, ks=0.12, ns=18.0)
    # Front concrete apron wall + railing
    b.add_box(0.0, -4.0, 0.0, 18.0, 0.35, 1.15, uv_concrete)
    b.add_box(0.0, -4.0, 1.15, 18.0, 0.08, 0.10, uv_steel)
    # 7 stepped concrete tiers with blue bench seats
    for t in range(7):
        ty = -3.2 + t * 1.05
        tz = 0.75 + t * 0.52
        b.add_box(0.0, ty, 0.0, 18.0, 1.08, tz, uv_concrete)
        b.add_box(0.0, ty + 0.15, tz, 17.4, 0.42, 0.12, uv_seat_blue)
    # Rear wall & canopy columns + cantilevered roof
    b.add_box(0.0, 4.05, 0.0, 18.0, 0.35, 6.2, uv_concrete)
    for cx in (-8.4, -2.8, 2.8, 8.4):
        b.add_box(cx, 3.8, 0.0, 0.32, 0.32, 6.6, uv_steel)
    # Sloped canopy roof slab
    b.add_box(0.0, 0.4, 6.45, 18.6, 8.2, 0.28, uv_steel)
    b.add_box(0.0, -3.65, 6.28, 18.6, 0.22, 0.45, uv_banner)
    b.write(out_dir)
    created.append("fsg_grandstand")

    # 9. ISO 20-ft Shipping containers (blue & orange — classic FSOCO color distractors!)
    for cname, uv in (("fsg_container_blue", uv_cont_blue), ("fsg_container_orange", uv_cont_orange)):
        b = _ObjBuilder(cname, env_tex, ks=0.30, ns=40.0)
        b.add_box(0.0, 0.0, 0.0, 6.00, 2.44, 2.59, uv)
        # Corner steel frame beams for crisp industrial silhouette
        for sx in (-2.95, 2.95):
            for sy in (-1.19, 1.19):
                b.add_box(sx, sy, 0.0, 0.12, 0.12, 2.61, uv_rubber)
        b.write(out_dir)
        created.append(cname)

    # 10. Stadium floodlight mast (16.0 m tall)
    b = _ObjBuilder("fsg_floodlight_mast", env_tex, ks=0.45, ns=64.0)
    b.add_box(0.0, 0.0, 0.0, 0.85, 0.85, 0.55, uv_concrete)
    b.add_cylinder((0.0, 0.0, 0.50), (0.0, 0.0, 15.6), 0.22, 0.11, uv_steel, segments=12)
    b.add_box(0.0, 0.0, 15.5, 2.8, 0.35, 0.25, uv_steel)
    b.add_box(0.0, -0.25, 15.2, 2.6, 0.45, 0.95, uv_black)
    b.add_box(0.0, -0.49, 15.28, 2.4, 0.05, 0.78, uv_lamp)
    b.write(out_dir)
    created.append("fsg_floodlight_mast")

    # 11. Flat tarmac markings (chalk lines + unrelated ground marks, z in [0.004, 0.009] m)
    uv_chalk_ylw = _tile_uv(0, 0, cols=4, rows=2)
    uv_chalk_pnk = _tile_uv(1, 0, cols=4, rows=2)
    uv_legacy = _tile_uv(2, 0, cols=4, rows=2)
    uv_tar = _tile_uv(3, 0, cols=4, rows=2)
    uv_skid = _tile_uv(0, 1, cols=4, rows=2)
    uv_patch = _tile_uv(1, 1, cols=4, rows=2)
    uv_grate = _tile_uv(2, 1, cols=4, rows=2)

    def write_flat_strip(name: str, lx: float, wy: float, uv: tuple[float, float, float, float], z_top: float = 0.006) -> None:
        m = _ObjBuilder(name, marks_tex, ks=0.05, ns=8.0)
        hx, hy = 0.5 * lx, 0.5 * wy
        m.add_quad_uv((-hx, -hy, z_top), (hx, -hy, z_top), (hx, hy, z_top), (-hx, hy, z_top),
                      (uv[0], uv[1]), (uv[2], uv[1]), (uv[2], uv[3]), (uv[0], uv[3]))
        m.write(out_dir)
        created.append(name)

    write_flat_strip("fsg_chalk_line_2m", 2.15, 0.08, uv_chalk_ylw, z_top=0.007)
    write_flat_strip("fsg_chalk_line_4m", 4.35, 0.08, uv_chalk_ylw, z_top=0.007)
    write_flat_strip("fsg_chalk_line_05m", 0.65, 0.08, uv_chalk_ylw, z_top=0.007)
    write_flat_strip("fsg_chalk_timing_4m", 4.40, 0.14, uv_chalk_pnk, z_top=0.008)
    write_flat_strip("fsg_mark_asphalt_patch", 4.00, 2.60, uv_patch, z_top=0.004)
    write_flat_strip("fsg_mark_legacy_line", 4.00, 0.13, uv_legacy, z_top=0.005)
    write_flat_strip("fsg_mark_drain_grate", 0.65, 0.65, uv_grate, z_top=0.006)

    # Hollow 1.2 m x 1.2 m fluorescent pink chalk keep-out box around timekeeping tripods
    b = _ObjBuilder("fsg_chalk_keepout_box", marks_tex, ks=0.05, ns=8.0)
    z_k = 0.008
    for cx, cy, lx, wy in (
        (0.0, -0.58, 1.24, 0.08),
        (0.0, +0.58, 1.24, 0.08),
        (-0.58, 0.0, 0.08, 1.08),
        (+0.58, 0.0, 0.08, 1.08),
    ):
        hx, hy = 0.5 * lx, 0.5 * wy
        b.add_quad_uv((cx - hx, cy - hy, z_k), (cx + hx, cy - hy, z_k), (cx + hx, cy + hy, z_k), (cx - hx, cy + hy, z_k),
                      (uv_chalk_pnk[0], uv_chalk_pnk[1]), (uv_chalk_pnk[2], uv_chalk_pnk[1]),
                      (uv_chalk_pnk[2], uv_chalk_pnk[3]), (uv_chalk_pnk[0], uv_chalk_pnk[3]))
    b.write(out_dir)
    created.append("fsg_chalk_keepout_box")

    # Dual tire rubber skid/braking streaks (1.22 m track spacing, 5.0 m long)
    b = _ObjBuilder("fsg_mark_skid", marks_tex, ks=0.08, ns=12.0)
    z_s = 0.005
    for sy in (-0.61, +0.61):
        # Slightly curved 5-segment streak
        pts = [(-2.5 + i * 1.0, sy + 0.09 * math.sin(i * 0.7)) for i in range(6)]
        for i in range(5):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            b.add_quad_uv((x0, y0 - 0.12, z_s), (x1, y1 - 0.12, z_s), (x1, y1 + 0.12, z_s), (x0, y0 + 0.12, z_s),
                          (uv_skid[0], uv_skid[1]), (uv_skid[2], uv_skid[1]), (uv_skid[2], uv_skid[3]), (uv_skid[0], uv_skid[3]))
    b.write(out_dir)
    created.append("fsg_mark_skid")

    # Wavy bitumen crack-sealing tar snake (4.8 m long)
    b = _ObjBuilder("fsg_mark_tar_seam", marks_tex, ks=0.45, ns=64.0)
    z_t = 0.0055
    pts = [(-2.4 + i * 0.8, 0.22 * math.sin(i * 1.25) + 0.07 * math.cos(i * 2.1)) for i in range(7)]
    for i in range(6):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dx, dy = x1 - x0, y1 - y0
        l = max(1e-6, math.hypot(dx, dy))
        nx, ny = -dy / l * 0.045, dx / l * 0.045
        b.add_quad_uv((x0 - nx, y0 - ny, z_t), (x1 - nx, y1 - ny, z_t), (x1 + nx, y1 + ny, z_t), (x0 + nx, y0 + ny, z_t),
                      (uv_tar[0], uv_tar[1]), (uv_tar[2], uv_tar[1]), (uv_tar[2], uv_tar[3]), (uv_tar[0], uv_tar[3]))
    b.write(out_dir)
    created.append("fsg_mark_tar_seam")

    return created


def main() -> None:
    created = generate_all_env_assets(OUT_DIR)
    print(f"Generated {len(created)} MIT Hockenheimring environment assets in {OUT_DIR}:")
    for name in created:
        print(f"  - {name}.obj")


if __name__ == "__main__":
    main()
