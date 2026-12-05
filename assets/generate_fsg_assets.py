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


def _write_asphalt_texture(path: Path, size: int = 512, seed: int = 42) -> None:
    """Generate a subtle procedural dark-grey asphalt grain texture."""
    from PIL import Image  # type: ignore[import-not-found]

    rng = random.Random(seed)
    im = Image.new("RGB", (size, size))
    px = im.load()
    for y in range(size):
        for x in range(size):
            g = 58 + rng.randint(-12, 12)
            px[x, y] = (g, g + 1, g + 3)
    im.save(path)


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


def _generate_asphalt_pad_obj(size_m: float = 400.0, tiles: int = 80, tex_name: str = "tex_asphalt.png") -> tuple[str, str]:
    hs = 0.5 * size_m
    obj = "\n".join(
        [
            "# MIT-licensed FSG flat asphalt pad (400m x 400m at z=0.0)",
            "mtllib fsg_asphalt_pad.mtl",
            "o fsg_asphalt_pad",
            f"v {-hs:.2f} {-hs:.2f} 0.00000",
            f"v {hs:.2f} {-hs:.2f} 0.00000",
            f"v {hs:.2f} {hs:.2f} 0.00000",
            f"v {-hs:.2f} {hs:.2f} 0.00000",
            "vt 0.0 0.0",
            f"vt {tiles:.1f} 0.0",
            f"vt {tiles:.1f} {tiles:.1f}",
            f"vt 0.0 {tiles:.1f}",
            "vn 0.0 0.0 1.0",
            "usemtl mat_fsg_asphalt",
            "f 1/1/1 2/2/1 3/3/1 4/4/1",
            "",
        ]
    )
    mtl = "\n".join(
        [
            "newmtl mat_fsg_asphalt",
            "Ka 0.10 0.10 0.10",
            "Kd 0.85 0.85 0.85",
            "Ks 0.05 0.05 0.05",
            "Ns 8.0",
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
    asp_obj, asp_mtl = _generate_asphalt_pad_obj()
    (out_dir / "fsg_asphalt_pad.obj").write_text(asp_obj, encoding="utf-8")
    (out_dir / "fsg_asphalt_pad.mtl").write_text(asp_mtl, encoding="utf-8")
    written.extend([out_dir / "fsg_asphalt_pad.obj", out_dir / "fsg_asphalt_pad.mtl", asp_tex])
    return written


if __name__ == "__main__":
    files = generate_all()
    print(f"Generated {len(files)} MIT-licensed FSG-2026 asset files in {OUT_DIR}")
