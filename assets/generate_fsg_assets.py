#!/usr/bin/env python3
"""Generate clean MIT-licensed FSG-2026 Formula Student cone & flat asphalt pad 3D assets.

Dimensions match FSG 2026 rules and FSDW's C++20 LiDAR cone frustums (`core/src/lidar.cpp`)
to the millimeter:
  - Small cones (blue, yellow, orange_small):
      * Square rubber base: 228 x 228 x 35 mm (centered at x=0, y=0, z in [0, 0.035])
      * Truncated cone frustum: h = 325 mm total, r_base = 82 mm, r_top = 24 mm
      * Center stripe: 32%..68% of height (white on blue/orange, black on yellow)
  - Large cone (orange_large, start/finish gate):
      * Square rubber base: 285 x 285 x 45 mm
      * Truncated cone frustum: h = 505 mm total, r_base = 100 mm, r_top = 30 mm
      * Double white reflective stripes: 25%..42% and 58%..75% of height
  - Flat asphalt pad (`fsg_asphalt_pad`):
      * 400 m x 400 m quad mesh at z = 0.0 with seamless tiled asphalt texture.

Outputs Wavefront `.obj` + `.mtl` + UV-mapped `.png` textures (Z-up, meters) ready for
UE 5.8 / CARLA 1.0 `FsdwAssets` content pack import, Blender, or Rerun 3D.
"""

from __future__ import annotations

import math
import random
from pathlib import Path

OUT_DIR = Path(__file__).resolve().parent / "fsg_cones"


def _write_cone_texture(
    path: Path,
    body_rgb: tuple[int, int, int],
    stripe_rgb: tuple[int, int, int],
    stripe_bands: list[tuple[float, float]],
    base_rgb: tuple[int, int, int] = (28, 30, 34),
    width: int = 256,
    height: int = 256,
) -> None:
    """Write a vertical UV-mapped cone texture (v=0..0.15 rubber base, v=0.15..1.0 frustum)."""
    from PIL import Image  # type: ignore[import-not-found]

    im = Image.new("RGB", (width, height), body_rgb)
    px = im.load()
    for y in range(height):
        # OBJ v=0 is bottom (y=height-1 in PIL), v=1 is top (y=0 in PIL)
        v = 1.0 - (y / max(1, height - 1))
        if v < 0.14:
            col = base_rgb
        else:
            frac = (v - 0.14) / 0.86
            col = body_rgb
            for lo, hi in stripe_bands:
                if lo <= frac <= hi:
                    col = stripe_rgb
                    break
        for x in range(width):
            px[x, y] = col
    im.save(path)


def _write_seamless_noise_texture(
    path: Path,
    base_rgb: tuple[int, int, int],
    macro_amp: tuple[int, int, int],
    micro_amp: tuple[int, int, int],
    size: int = 512,
    seed: int = 42,
) -> None:
    """Generate a tileable multi-scale procedural surface texture with zero visible grid seams."""
    from PIL import Image  # type: ignore[import-not-found]

    rng = random.Random(seed)
    # Coarse periodic grid (16x16) for smooth organic weathering patches
    g = 16
    coarse = [[rng.uniform(-1.0, 1.0) for _ in range(g)] for _ in range(g)]

    def _sample_coarse(u: float, v: float) -> float:
        x = u * g
        y = v * g
        ix = int(math.floor(x)) % g
        iy = int(math.floor(y)) % g
        fx = x - math.floor(x)
        fy = y - math.floor(y)
        # Smoothstep interpolation
        sx = fx * fx * (3.0 - 2.0 * fx)
        sy = fy * fy * (3.0 - 2.0 * fy)
        ix1 = (ix + 1) % g
        iy1 = (iy + 1) % g
        v00 = coarse[iy][ix]
        v10 = coarse[iy][ix1]
        v01 = coarse[iy1][ix]
        v11 = coarse[iy1][ix1]
        return (v00 * (1.0 - sx) + v10 * sx) * (1.0 - sy) + (v01 * (1.0 - sx) + v11 * sx) * sy

    im = Image.new("RGB", (size, size))
    px = im.load()
    br, bg, bb = base_rgb
    mr, mg, mb = macro_amp
    fr, fg, fb = micro_amp
    for y in range(size):
        v = y / size
        for x in range(size):
            u = x / size
            m = _sample_coarse(u, v) + 0.45 * _sample_coarse((u * 2.0) % 1.0, (v * 2.0) % 1.0)
            n = rng.uniform(-1.0, 1.0)
            r = max(0, min(255, int(br + mr * m + fr * n)))
            gr = max(0, min(255, int(bg + mg * m + fg * n)))
            b = max(0, min(255, int(bb + mb * m + fb * n)))
            px[x, y] = (r, gr, b)
    im.save(path)


def _write_asphalt_texture(path: Path, size: int = 512, seed: int = 42) -> None:
    """Generate a seamless dark-grey Formula Student airfield asphalt grain texture."""
    _write_seamless_noise_texture(
        path,
        base_rgb=(54, 56, 60),
        macro_amp=(8, 8, 8),
        micro_amp=(9, 9, 10),
        size=size,
        seed=seed,
    )


def _write_grass_texture(path: Path, size: int = 512, seed: int = 99) -> None:
    """Generate a seamless muted airfield grass apron texture."""
    _write_seamless_noise_texture(
        path,
        base_rgb=(64, 92, 52),
        macro_amp=(10, 14, 8),
        micro_amp=(7, 10, 6),
        size=size,
        seed=seed,
    )


def _generate_cone_obj(
    name: str,
    *,
    base_width_m: float,
    base_height_m: float,
    total_height_m: float,
    r_base_m: float,
    r_top_m: float,
    segments: int = 32,
    tex_name: str,
) -> tuple[str, str]:
    """Generate OBJ and MTL strings for an FSG cone (Z-up, meters, origin at ground center)."""
    verts: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    faces: list[list[tuple[int, int]]] = []

    def add_v(x: float, y: float, z: float) -> int:
        verts.append((x, y, z))
        return len(verts)

    def add_uv(u: float, v: float) -> int:
        uvs.append((u, v))
        return len(uvs)

    # 1. Square rubber base box: z in [0, base_height_m]
    hb = 0.5 * base_width_m
    uv_base = add_uv(0.5, 0.05)
    b0 = add_v(-hb, -hb, 0.0)
    b1 = add_v(hb, -hb, 0.0)
    b2 = add_v(hb, hb, 0.0)
    b3 = add_v(-hb, hb, 0.0)
    t0 = add_v(-hb, -hb, base_height_m)
    t1 = add_v(hb, -hb, base_height_m)
    t2 = add_v(hb, hb, base_height_m)
    t3 = add_v(-hb, hb, base_height_m)

    for quad in (
        (b0, b3, b2, b1),  # bottom
        (t0, t1, t2, t3),  # top
        (b0, b1, t1, t0),  # -Y
        (b1, b2, t2, t1),  # +X
        (b2, b3, t3, t2),  # +Y
        (b3, b0, t0, t3),  # -X
    ):
        faces.append([(v, uv_base) for v in quad])

    # 2. Multi-ring truncated frustum from z = base_height_m to total_height_m
    n_rings = 10
    ring_v: list[list[int]] = []
    ring_uv: list[list[int]] = []
    for ri in range(n_rings + 1):
        frac = ri / n_rings
        z = base_height_m + frac * (total_height_m - base_height_m)
        r = r_base_m + frac * (r_top_m - r_base_m)
        v_coord = 0.15 + 0.84 * frac
        rv: list[int] = []
        ruv: list[int] = []
        for si in range(segments):
            ang = (2.0 * math.pi * si) / segments
            rv.append(add_v(r * math.cos(ang), r * math.sin(ang), z))
            ruv.append(add_uv(si / segments, v_coord))
        ring_v.append(rv)
        ring_uv.append(ruv)

    for ri in range(n_rings):
        for si in range(segments):
            sn = (si + 1) % segments
            faces.append(
                [
                    (ring_v[ri][si], ring_uv[ri][si]),
                    (ring_v[ri][sn], ring_uv[ri][sn]),
                    (ring_v[ri + 1][sn], ring_uv[ri + 1][sn]),
                    (ring_v[ri + 1][si], ring_uv[ri + 1][si]),
                ]
            )

    # Top cap
    top_center = add_v(0.0, 0.0, total_height_m)
    uv_top = add_uv(0.5, 0.99)
    for si in range(segments):
        sn = (si + 1) % segments
        faces.append(
            [
                (ring_v[-1][si], ring_uv[-1][si]),
                (ring_v[-1][sn], ring_uv[-1][sn]),
                (top_center, uv_top),
            ]
        )

    lines = [
        f"# MIT-licensed FSG-2026 Formula Student Cone: {name}",
        f"# Units: meters, Z-up, base center at (0,0,0), total_height={total_height_m:.3f}m",
        f"mtllib {name}.mtl",
        f"o {name}",
    ]
    for x, y, z in verts:
        lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")
    for u, v in uvs:
        lines.append(f"vt {u:.5f} {v:.5f}")
    lines.append(f"usemtl mat_{name}")
    for f in faces:
        lines.append("f " + " ".join(f"{vi}/{ti}" for vi, ti in f))

    mtl = "\n".join(
        [
            f"# Material for {name}",
            f"newmtl mat_{name}",
            "Ka 0.15 0.15 0.15",
            "Kd 1.00 1.00 1.00",
            "Ks 0.25 0.25 0.25",
            "Ns 32.0",
            f"map_Kd {tex_name}",
            "",
        ]
    )
    return "\n".join(lines) + "\n", mtl


def _generate_ground_pad_obj(
    name: str,
    *,
    size_m: float = 400.0,
    tiles: float = 40.0,
    tex_name: str = "tex_asphalt.png",
) -> tuple[str, str]:
    hs = 0.5 * size_m
    obj = "\n".join(
        [
            f"# MIT-licensed FSG flat ground surface ({size_m:.0f}m x {size_m:.0f}m at z=0.0)",
            f"mtllib {name}.mtl",
            f"o {name}",
            f"v {-hs:.2f} {-hs:.2f} 0.00000",
            f"v {hs:.2f} {-hs:.2f} 0.00000",
            f"v {hs:.2f} {hs:.2f} 0.00000",
            f"v {-hs:.2f} {hs:.2f} 0.00000",
            "vt 0.0 0.0",
            f"vt {tiles:.1f} 0.0",
            f"vt {tiles:.1f} {tiles:.1f}",
            f"vt 0.0 {tiles:.1f}",
            "vn 0.0 0.0 1.0",
            f"usemtl mat_{name}",
            "f 1/1/1 2/2/1 3/3/1 4/4/1",
            "",
        ]
    )
    mtl = "\n".join(
        [
            f"newmtl mat_{name}",
            "Ka 0.12 0.12 0.12",
            "Kd 0.90 0.90 0.90",
            "Ks 0.05 0.05 0.05",
            "Ns 6.0",
            f"map_Kd {tex_name}",
            "",
        ]
    )
    return obj, mtl


def generate_all(out_dir: Path = OUT_DIR) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []

    cone_specs = [
        (
            "fsg_cone_blue",
            (22, 86, 214),
            (245, 248, 255),
            [(0.32, 0.68)],
            0.228,
            0.035,
            0.325,
            0.082,
            0.024,
        ),
        (
            "fsg_cone_yellow",
            (242, 206, 20),
            (20, 22, 26),
            [(0.32, 0.68)],
            0.228,
            0.035,
            0.325,
            0.082,
            0.024,
        ),
        (
            "fsg_cone_orange_small",
            (240, 96, 18),
            (248, 248, 250),
            [(0.32, 0.68)],
            0.228,
            0.035,
            0.325,
            0.082,
            0.024,
        ),
        (
            "fsg_cone_orange_large",
            (240, 88, 14),
            (248, 248, 250),
            [(0.25, 0.42), (0.58, 0.75)],
            0.285,
            0.045,
            0.505,
            0.100,
            0.030,
        ),
    ]

    for name, body_rgb, stripe_rgb, bands, bw, bh, th, rb, rt in cone_specs:
        tex_name = f"tex_{name}.png"
        tex_p = out_dir / tex_name
        _write_cone_texture(tex_p, body_rgb, stripe_rgb, bands)
        obj_s, mtl_s = _generate_cone_obj(
            name,
            base_width_m=bw,
            base_height_m=bh,
            total_height_m=th,
            r_base_m=rb,
            r_top_m=rt,
            tex_name=tex_name,
        )
        obj_p = out_dir / f"{name}.obj"
        mtl_p = out_dir / f"{name}.mtl"
        obj_p.write_text(obj_s, encoding="utf-8")
        mtl_p.write_text(mtl_s, encoding="utf-8")
        written.extend([obj_p, mtl_p, tex_p])

    asp_tex = out_dir / "tex_asphalt.png"
    _write_asphalt_texture(asp_tex)
    asp_obj, asp_mtl = _generate_ground_pad_obj("fsg_asphalt_pad", size_m=400.0, tiles=40.0, tex_name="tex_asphalt.png")
    (out_dir / "fsg_asphalt_pad.obj").write_text(asp_obj, encoding="utf-8")
    (out_dir / "fsg_asphalt_pad.mtl").write_text(asp_mtl, encoding="utf-8")
    written.extend([out_dir / "fsg_asphalt_pad.obj", out_dir / "fsg_asphalt_pad.mtl", asp_tex])

    grass_tex = out_dir / "tex_grass.png"
    _write_grass_texture(grass_tex)
    grass_obj, grass_mtl = _generate_ground_pad_obj("fsg_grass_apron", size_m=900.0, tiles=75.0, tex_name="tex_grass.png")
    (out_dir / "fsg_grass_apron.obj").write_text(grass_obj, encoding="utf-8")
    (out_dir / "fsg_grass_apron.mtl").write_text(grass_mtl, encoding="utf-8")
    written.extend([out_dir / "fsg_grass_apron.obj", out_dir / "fsg_grass_apron.mtl", grass_tex])

    # ── FsdwAssets 0.5.0: MIT-licensed purple/orange PBR FS car + trackside props ──
    from generate_fs_car import generate_formula_car

    written.extend(generate_formula_car(out_dir))
    written.extend(_generate_tire_barrier(out_dir))
    written.extend(_generate_timing_gantry(out_dir))
    written.extend(_generate_pit_tent(out_dir))
    return written


class _AtlasObjBuilder:
    """Helper for building clean single-material, 8-swatch UV-mapped OBJ meshes (Z-up, meters)."""

    def __init__(self, name: str, swatches: list[tuple[int, int, int]]) -> None:
        self.name = name
        self.swatches = swatches
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.faces: list[list[tuple[int, int]]] = []
        # Pre-register one UV coordinate centered in each horizontal swatch strip
        n = max(1, len(swatches))
        self.swatch_uv: list[int] = []
        for i in range(n):
            u = (i + 0.5) / n
            self.uvs.append((u, 0.5))
            self.swatch_uv.append(len(self.uvs))

    def _add_v(self, x: float, y: float, z: float) -> int:
        self.verts.append((x, y, z))
        return len(self.verts)

    def add_box(
        self,
        x0: float,
        x1: float,
        y0: float,
        y1: float,
        z0: float,
        z1: float,
        swatch_idx: int,
    ) -> None:
        uv = self.swatch_uv[swatch_idx]
        b0 = self._add_v(x0, y0, z0)
        b1 = self._add_v(x1, y0, z0)
        b2 = self._add_v(x1, y1, z0)
        b3 = self._add_v(x0, y1, z0)
        t0 = self._add_v(x0, y0, z1)
        t1 = self._add_v(x1, y0, z1)
        t2 = self._add_v(x1, y1, z1)
        t3 = self._add_v(x0, y1, z1)
        for q in (
            (b0, b3, b2, b1),  # -Z
            (t0, t1, t2, t3),  # +Z
            (b0, b1, t1, t0),  # -Y
            (b1, b2, t2, t1),  # +X
            (b2, b3, t3, t2),  # +Y
            (b3, b0, t0, t3),  # -X
        ):
            self.faces.append([(v, uv) for v in q])

    def add_tapered_prism_x(
        self,
        x0: float,
        x1: float,
        y0_half: float,
        y1_half: float,
        z0_lo: float,
        z0_hi: float,
        z1_lo: float,
        z1_hi: float,
        swatch_idx: int,
    ) -> None:
        """Frustum/nosecone tapering along +X from x0 to x1."""
        uv = self.swatch_uv[swatch_idx]
        a0 = self._add_v(x0, -y0_half, z0_lo)
        a1 = self._add_v(x0, +y0_half, z0_lo)
        a2 = self._add_v(x0, +y0_half, z0_hi)
        a3 = self._add_v(x0, -y0_half, z0_hi)
        b0 = self._add_v(x1, -y1_half, z1_lo)
        b1 = self._add_v(x1, +y1_half, z1_lo)
        b2 = self._add_v(x1, +y1_half, z1_hi)
        b3 = self._add_v(x1, -y1_half, z1_hi)
        for q in (
            (a0, a3, a2, a1),  # rear -X
            (b0, b1, b2, b3),  # front +X
            (a0, b0, b3, a3),  # -Y side
            (a1, a2, b2, b1),  # +Y side
            (a3, b3, b2, a2),  # top +Z
            (a0, a1, b1, b0),  # bottom -Z
        ):
            self.faces.append([(v, uv) for v in q])

    def add_cylinder_y(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        width_y: float,
        swatch_idx: int,
        segments: int = 20,
    ) -> None:
        """Wheel/cylinder aligned along the Y axis."""
        uv = self.swatch_uv[swatch_idx]
        y0 = cy - 0.5 * width_y
        y1 = cy + 0.5 * width_y
        r0: list[int] = []
        r1: list[int] = []
        for i in range(segments):
            ang = 2.0 * math.pi * i / segments
            vx = cx + radius * math.cos(ang)
            vz = cz + radius * math.sin(ang)
            r0.append(self._add_v(vx, y0, vz))
            r1.append(self._add_v(vx, y1, vz))
        c0 = self._add_v(cx, y0, cz)
        c1 = self._add_v(cx, y1, cz)
        for i in range(segments):
            j = (i + 1) % segments
            # Outward-facing tread + outward -Y and +Y endcaps
            self.faces.append([(r0[i], uv), (r1[i], uv), (r1[j], uv), (r0[j], uv)])
            self.faces.append([(c0, uv), (r0[i], uv), (r0[j], uv)])
            self.faces.append([(c1, uv), (r1[j], uv), (r1[i], uv)])

    def add_cylinder_z(
        self,
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        radius: float,
        swatch_idx: int,
        segments: int = 16,
    ) -> None:
        """Vertical cylinder aligned along Z (LiDAR puck, beacon, poles)."""
        uv = self.swatch_uv[swatch_idx]
        r0: list[int] = []
        r1: list[int] = []
        for i in range(segments):
            ang = 2.0 * math.pi * i / segments
            vx = cx + radius * math.cos(ang)
            vy = cy + radius * math.sin(ang)
            r0.append(self._add_v(vx, vy, z0))
            r1.append(self._add_v(vx, vy, z1))
        c0 = self._add_v(cx, cy, z0)
        c1 = self._add_v(cx, cy, z1)
        for i in range(segments):
            j = (i + 1) % segments
            # Outward-facing tread + outward -Y and +Y endcaps
            self.faces.append([(r0[i], uv), (r1[i], uv), (r1[j], uv), (r0[j], uv)])
            self.faces.append([(c0, uv), (r0[i], uv), (r0[j], uv)])
            self.faces.append([(c1, uv), (r1[j], uv), (r1[i], uv)])

    def write(self, out_dir: Path, comment: str) -> list[Path]:
        from PIL import Image  # type: ignore[import-not-found]

        tex_name = f"tex_{self.name}.png"
        tex_p = out_dir / tex_name
        n = max(1, len(self.swatches))
        cell = 32
        im = Image.new("RGB", (n * cell, cell))
        px = im.load()
        for i, rgb in enumerate(self.swatches):
            for x in range(i * cell, (i + 1) * cell):
                for y in range(cell):
                    px[x, y] = rgb
        im.save(tex_p)

        lines = [
            f"# {comment}",
            f"# Units: meters, Z-up, single UV-swatch material",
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

        mtl = "\n".join(
            [
                f"newmtl mat_{self.name}",
                "Ka 0.15 0.15 0.15",
                "Kd 1.00 1.00 1.00",
                "Ks 0.30 0.30 0.30",
                "Ns 48.0",
                f"map_Kd {tex_name}",
                "",
            ]
        )
        obj_p = out_dir / f"{self.name}.obj"
        mtl_p = out_dir / f"{self.name}.mtl"
        obj_p.write_text("\n".join(lines) + "\n", encoding="utf-8")
        mtl_p.write_text(mtl, encoding="utf-8")
        return [obj_p, mtl_p, tex_p]


def _generate_formula_car(out_dir: Path) -> list[Path]:
    """MIT Formula Student open-wheel electric driverless racecar (origin at rear axle z=0)."""
    # Swatches: 0=carbon, 1=team_blue, 2=accent_cyan, 3=tire_rubber, 4=wheel_alloy, 5=wing_white, 6=assi_yellow, 7=lidar_dark
    b = _AtlasObjBuilder(
        "fsg_formula_car",
        [
            (32, 36, 42),    # 0 carbon monocoque / floor
            (22, 92, 210),   # 1 Formula Student racing blue
            (34, 211, 238),  # 2 cyan aero accent
            (24, 24, 26),    # 3 slick tire rubber
            (185, 192, 202), # 4 alloy wheel hub / suspension
            (240, 244, 248), # 5 white aero endplates / stripe
            (250, 204, 21),  # 6 ASSI yellow beacon
            (16, 18, 22),    # 7 nose LiDAR housing
        ],
    )
    # Undertray / carbon floor (z = 0.05..0.09)
    b.add_box(-0.35, 1.55, -0.52, 0.52, 0.05, 0.09, 0)
    # Main monocoque tub & cockpit walls
    b.add_box(-0.28, 1.20, -0.28, 0.28, 0.09, 0.50, 1)
    # Dark recessed cockpit opening & driver headrest
    b.add_box(0.28, 0.96, -0.22, 0.22, 0.42, 0.53, 0)
    b.add_box(0.18, 0.34, -0.14, 0.14, 0.50, 0.72, 0)
    # Engine/accumulator cover behind main hoop tapering to rear
    b.add_tapered_prism_x(-0.32, 0.25, 0.22, 0.27, 0.12, 0.46, 0.10, 0.64, 1)
    # Tapered aerodynamic nosecone (x = 1.20 -> 2.26)
    b.add_tapered_prism_x(1.20, 2.26, 0.28, 0.10, 0.10, 0.50, 0.12, 0.26, 1)
    # Racing stripe down nosecone top
    b.add_tapered_prism_x(1.22, 2.24, 0.06, 0.035, 0.495, 0.515, 0.255, 0.272, 5)
    # Sidepods (left & right) with cyan top accents
    for sign in (-1.0, 1.0):
        y_in = sign * 0.28
        y_out = sign * 0.56
        y0, y1 = min(y_in, y_out), max(y_in, y_out)
        b.add_box(0.05, 1.02, y0, y1, 0.09, 0.40, 1)
        b.add_box(0.08, 0.98, y0 + 0.03, y1 - 0.03, 0.40, 0.43, 2)
        # Sidepod radiator intake recess
        b.add_box(1.00, 1.05, y0 + 0.03, y1 - 0.03, 0.13, 0.36, 0)

    # Front wing main plane, upper flap, pylons, and endplates (x = 2.02..2.36)
    b.add_box(2.04, 2.36, -0.68, 0.68, 0.06, 0.11, 0)
    b.add_box(2.00, 2.18, -0.64, 0.64, 0.11, 0.16, 2)
    for sign in (-1.0, 1.0):
        ye = sign * 0.68
        b.add_box(1.98, 2.38, min(ye, ye - sign * 0.03), max(ye, ye - sign * 0.03), 0.05, 0.24, 5)
        yp = sign * 0.12
        b.add_box(2.06, 2.20, min(yp, yp - sign * 0.02), max(yp, yp - sign * 0.02), 0.10, 0.22, 0)

    # Rear wing dual planes, swan-neck supports, and endplates (x = -0.55..-0.12)
    b.add_box(-0.52, -0.14, -0.60, 0.60, 0.84, 0.90, 0)
    b.add_box(-0.56, -0.32, -0.60, 0.60, 0.98, 1.04, 2)
    for sign in (-1.0, 1.0):
        ye = sign * 0.61
        b.add_box(-0.58, -0.10, min(ye, ye - sign * 0.03), max(ye, ye - sign * 0.03), 0.72, 1.15, 5)
        yp = sign * 0.18
        b.add_box(-0.34, -0.22, min(yp, yp - sign * 0.025), max(yp, yp - sign * 0.025), 0.42, 0.86, 0)

    # Main roll hoop (x = 0.35, top at z = 1.10) + rear braces + stereo bar mount
    for sign in (-1.0, 1.0):
        yr = sign * 0.22
        b.add_box(0.32, 0.38, min(yr, yr - sign * 0.04), max(yr, yr - sign * 0.04), 0.50, 1.08, 0)
        b.add_tapered_prism_x(-0.15, 0.34, abs(yr), abs(yr), 0.46, 0.50, 0.96, 1.00, 0)
    b.add_box(0.32, 0.38, -0.24, 0.24, 1.04, 1.10, 0)
    # ASSI beacon on roll hoop
    b.add_cylinder_z(0.35, 0.0, 1.10, 1.18, 0.035, 6, segments=12)

    # Nosecone LiDAR puck at exact extrinsics (x=1.65, y=0.0, z=0.35)
    b.add_cylinder_z(1.65, 0.0, 0.31, 0.41, 0.065, 7, segments=16)

    # 4 exposed Hoosier slick tires (r=0.203 m, ground z=0.0) + alloy rims + suspension arms
    for ax_x in (0.0, 1.55):
        for sign in (-1.0, 1.0):
            wy = sign * 0.61
            b.add_cylinder_y(ax_x, wy, 0.203, 0.203, 0.20, 3, segments=20)
            b.add_cylinder_y(ax_x, wy, 0.203, 0.115, 0.21, 4, segments=14)
            # Upper & lower suspension wishbone struts
            y_lo = min(sign * 0.24, sign * 0.54)
            y_hi = max(sign * 0.24, sign * 0.54)
            b.add_box(ax_x - 0.02, ax_x + 0.02, y_lo, y_hi, 0.14, 0.17, 4)
            b.add_box(ax_x - 0.02, ax_x + 0.02, y_lo, y_hi, 0.26, 0.29, 4)

    return b.write(out_dir, "MIT-licensed Formula Student open-wheel racecar (rear axle at 0,0,0)")


def _generate_tire_barrier(out_dir: Path) -> list[Path]:
    """Red/white TechPro Formula Student track safety barrier (2.0m x 0.5m x 0.85m)."""
    b = _AtlasObjBuilder(
        "fsg_tire_barrier",
        [(215, 36, 36), (242, 244, 248), (34, 36, 40)],
    )
    # 4 alternating red/white safety segments across 2.0 m width along Y (thickness 0.5 m along X)
    for i in range(4):
        y0 = -1.0 + i * 0.5
        y1 = y0 + 0.5
        b.add_box(-0.25, 0.25, y0, y1, 0.0, 0.85, i % 2)
    # Black rubber base lip
    b.add_box(-0.28, 0.28, -1.02, 1.02, 0.0, 0.08, 2)
    return b.write(out_dir, "MIT-licensed FSG TechPro red/white track safety barrier")


def _generate_timing_gantry(out_dir: Path) -> list[Path]:
    """Overhead FSG Start/Finish aluminum truss timing gantry (5.2m span, 2.3m clearance)."""
    b = _AtlasObjBuilder(
        "fsg_timing_gantry",
        [(188, 196, 206), (22, 26, 32), (245, 248, 252), (22, 92, 210)],
    )
    # Left & right vertical aluminum truss towers (clear corridor width = 4.8 m)
    for sign in (-1.0, 1.0):
        yc = sign * 2.55
        b.add_box(-0.18, 0.18, yc - 0.15, yc + 0.15, 0.0, 2.85, 0)
        b.add_box(-0.30, 0.30, yc - 0.28, yc + 0.28, 0.0, 0.12, 1)
    # Overhead banner beam (z = 2.30..2.85) with checkered/blue accents
    b.add_box(-0.18, 0.18, -2.70, 2.70, 2.30, 2.85, 3)
    for i in range(10):
        y0 = -2.40 + i * 0.48
        b.add_box(-0.19, 0.19, y0, y0 + 0.24, 2.40, 2.74, 2 if i % 2 == 0 else 1)
    return b.write(out_dir, "MIT-licensed FSG Start/Finish overhead timing gantry")


def _generate_pit_tent(out_dir: Path) -> list[Path]:
    """Trackside Formula Student 3m x 3m paddock/timing canopy tent."""
    b = _AtlasObjBuilder(
        "fsg_pit_tent",
        [(180, 186, 194), (242, 245, 250), (22, 92, 210)],
    )
    # 4 corner aluminum legs
    for sx in (-1.45, 1.45):
        for sy in (-1.45, 1.45):
            b.add_box(sx - 0.04, sx + 0.04, sy - 0.04, sy + 0.04, 0.0, 2.05, 0)
    # Valance skirt
    b.add_box(-1.50, 1.50, -1.50, 1.50, 1.95, 2.22, 2)
    # Stepped pitched canopy roof
    b.add_box(-1.35, 1.35, -1.35, 1.35, 2.22, 2.42, 1)
    b.add_box(-0.90, 0.90, -0.90, 0.90, 2.42, 2.58, 1)
    b.add_box(-0.35, 0.35, -0.35, 0.35, 2.58, 2.68, 2)
    return b.write(out_dir, "MIT-licensed FSG 3m x 3m paddock/timing canopy tent")


if __name__ == "__main__":
    files = generate_all()
    print(f"Generated {len(files)} MIT-licensed FSG-2026 asset files in {OUT_DIR}")
