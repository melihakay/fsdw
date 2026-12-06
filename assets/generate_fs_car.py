#!/usr/bin/env python3
"""Generate a high-detail MIT-licensed Formula Student Driverless 3D car + PBR texture suite.

Coordinate system:
  - Units: meters, Z-up, +X forward, +Y left/right symmetric.
  - Origin (0, 0, 0): rear axle centerline at ground contact (matches FSDW ``base_link``).
  - Wheelbase: 1.55 m (rear x=0.0, front x=1.55), track width: 1.22 m (y=+-0.61),
    tire outer radius: 0.203 m, overall envelope: ~2.96 m x 1.42 m x 1.18 m.
  - Nosecone LiDAR mount at exact extrinsics (x=1.65, y=0.0, z=0.35).
  - Main roll hoop stereo camera bar at x=0.35, z=1.14 (cameras mount at z=1.22).

Outputs (100% MIT, zero external 3D dependencies — pure Python + Pillow):
  - ``fsg_formula_car.obj`` & ``fsg_formula_car.mtl`` (explicit smooth/hard vertex normals)
  - ``tex_fsg_formula_car_albedo.png`` (1024x1024 purple/orange/carbon PBR base color atlas)
  - ``tex_fsg_formula_car_normal.png`` (1024x1024 tangent-space carbon-weave & micro-detail normal map)
  - ``tex_fsg_formula_car_orm.png``    (1024x1024 Occlusion/Roughness/Metallic packed PBR map)
"""

from __future__ import annotations

import math
from pathlib import Path

# 4x2 tile layout in 1024x1024 PBR atlas (each tile 256x256, with 4px inset padding to avoid mip bleeding)
TILE_PURPLE = 0
TILE_ORANGE = 1
TILE_CARBON = 2
TILE_TIRE = 3
TILE_ALLOY = 4
TILE_ROTOR = 5
TILE_GRILLE = 6
TILE_LIVERY = 7


def _vec_sub(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vec_add(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _vec_cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _vec_dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vec_norm(a: tuple[float, float, float]) -> tuple[float, float, float]:
    ln = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    if ln < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / ln, a[1] / ln, a[2] / ln)


def _tile_uv(tile: int, u: float, v: float) -> tuple[float, float]:
    """Map local tile UV in [0, 1]^2 into the 4x2 atlas with mip-safe margin."""
    col = tile % 4
    row = tile // 4  # row 0 = top half (v in [0.5, 1.0]), row 1 = bottom half (v in [0.0, 0.5])
    pad = 0.025
    uu = (col + pad + max(0.0, min(1.0, u)) * (1.0 - 2.0 * pad)) / 4.0
    vv = ((1 - row) + pad + max(0.0, min(1.0, v)) * (1.0 - 2.0 * pad)) / 2.0
    return (uu, vv)


class _PbrMeshBuilder:
    """Parametric mesh builder with guaranteed outward winding and explicit smooth/flat normals."""

    def __init__(self) -> None:
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.normals: list[tuple[float, float, float]] = []
        # Each face is a list of (v_idx_1based, uv_idx_1based, n_idx_1based)
        self.faces: list[list[tuple[int, int, int]]] = []

    def _add_v(self, p: tuple[float, float, float]) -> int:
        self.verts.append(p)
        return len(self.verts)

    def _add_uv(self, uv: tuple[float, float]) -> int:
        self.uvs.append(uv)
        return len(self.uvs)

    def _add_n(self, n: tuple[float, float, float]) -> int:
        self.normals.append(_vec_norm(n))
        return len(self.normals)

    def add_flat_quad(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        p2: tuple[float, float, float],
        p3: tuple[float, float, float],
        tile: int,
        outward_ref: tuple[float, float, float] | None = None,
        uvs_local: tuple[tuple[float, float], ...] = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)),
    ) -> None:
        pts = [p0, p1, p2, p3]
        uvl = list(uvs_local)
        n = _vec_cross(_vec_sub(pts[1], pts[0]), _vec_sub(pts[2], pts[0]))
        if outward_ref is not None and _vec_dot(n, outward_ref) < 0.0:
            pts[1], pts[3] = pts[3], pts[1]
            uvl[1], uvl[3] = uvl[3], uvl[1]
            n = (-n[0], -n[1], -n[2])
        ni = self._add_n(n)
        f = []
        for p, (u, v) in zip(pts, uvl):
            vi = self._add_v(p)
            ti = self._add_uv(_tile_uv(tile, u, v))
            f.append((vi, ti, ni))
        self.faces.append(f)

    def add_box(
        self,
        x0: float,
        x1: float,
        y0: float,
        y1: float,
        z0: float,
        z1: float,
        tile: int,
        top_tile: int | None = None,
    ) -> None:
        cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
        b00, b10, b11, b01 = (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)
        t00, t10, t11, t01 = (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)
        faces = [
            ((b00, b01, b11, b10), (0.0, 0.0, -1.0), tile),
            ((t00, t10, t11, t01), (0.0, 0.0, 1.0), top_tile if top_tile is not None else tile),
            ((b00, b10, t10, t00), (0.0, -1.0, 0.0), tile),
            ((b10, b11, t11, t10), (1.0, 0.0, 0.0), tile),
            ((b11, b01, t01, t11), (0.0, 1.0, 0.0), tile),
            ((b01, b00, t00, t01), (-1.0, 0.0, 0.0), tile),
        ]
        _ = (cx, cy, cz)
        for (p0, p1, p2, p3), ref, t in faces:
            self.add_flat_quad(p0, p1, p2, p3, t, outward_ref=ref)

    def add_loft(
        self,
        rings: list[list[tuple[float, float, float]]],
        tile: int,
        *,
        closed_ring: bool = True,
        cap_start: bool = True,
        cap_end: bool = True,
        invert_normals: bool = False,
        uv_per_ring: list[list[tuple[float, float]]] | None = None,
    ) -> None:
        """Loft a smooth surface through ordered cross-section rings with guaranteed outward normals."""
        nr = len(rings)
        ns = len(rings[0])
        assert nr >= 2 and ns >= 3

        # Test winding on the middle strip so bead overhangs at strip 0 (e.g. tire profiles) never invert the loft
        mid_r = (nr - 1) // 2
        cm0 = (
            sum(p[0] for p in rings[mid_r]) / ns,
            sum(p[1] for p in rings[mid_r]) / ns,
            sum(p[2] for p in rings[mid_r]) / ns,
        )
        cm1 = (
            sum(p[0] for p in rings[mid_r + 1]) / ns,
            sum(p[1] for p in rings[mid_r + 1]) / ns,
            sum(p[2] for p in rings[mid_r + 1]) / ns,
        )
        dot_sum = 0.0
        for s in range(ns):
            sn = (s + 1) % ns
            p00, p01 = rings[mid_r][s], rings[mid_r][sn]
            p10, p11 = rings[mid_r + 1][s], rings[mid_r + 1][sn]
            fn = _vec_cross(_vec_sub(p10, p00), _vec_sub(p01, p00))
            mid = (
                0.25 * (p00[0] + p01[0] + p10[0] + p11[0]),
                0.25 * (p00[1] + p01[1] + p10[1] + p11[1]),
                0.25 * (p00[2] + p01[2] + p10[2] + p11[2]),
            )
            cm = (0.5 * (cm0[0] + cm1[0]), 0.5 * (cm0[1] + cm1[1]), 0.5 * (cm0[2] + cm1[2]))
            dot_sum += _vec_dot(fn, _vec_sub(mid, cm))
        flip = dot_sum < 0.0
        if invert_normals:
            flip = not flip

        # Allocate vertices & smooth accumulated vertex normals
        v_grid: list[list[int]] = []
        uv_grid: list[list[int]] = []
        n_accum: list[list[list[float]]] = [[[0.0, 0.0, 0.0] for _ in range(ns)] for _ in range(nr)]

        for ri in range(nr):
            rv: list[int] = []
            ruv: list[int] = []
            v_frac = ri / max(1, nr - 1)
            for si in range(ns):
                rv.append(self._add_v(rings[ri][si]))
                if uv_per_ring is not None:
                    u, v = uv_per_ring[ri][si]
                else:
                    u = si / max(1, ns - 1)
                    v = v_frac
                ruv.append(self._add_uv(_tile_uv(tile, u, v)))
            v_grid.append(rv)
            uv_grid.append(ruv)

        seg_count = ns if closed_ring else (ns - 1)
        quad_indices: list[tuple[tuple[int, int], tuple[int, int], tuple[int, int], tuple[int, int]]] = []
        for ri in range(nr - 1):
            for si in range(seg_count):
                sn = (si + 1) % ns
                if not flip:
                    q = ((ri, si), (ri + 1, si), (ri + 1, sn), (ri, sn))
                else:
                    q = ((ri, si), (ri, sn), (ri + 1, sn), (ri + 1, si))
                quad_indices.append(q)
                p0 = rings[q[0][0]][q[0][1]]
                p1 = rings[q[1][0]][q[1][1]]
                p2 = rings[q[2][0]][q[2][1]]
                fn = _vec_norm(_vec_cross(_vec_sub(p1, p0), _vec_sub(p2, p0)))
                for rj, sj in q:
                    n_accum[rj][sj][0] += fn[0]
                    n_accum[rj][sj][1] += fn[1]
                    n_accum[rj][sj][2] += fn[2]

        n_grid: list[list[int]] = []
        for ri in range(nr):
            rn: list[int] = []
            for si in range(ns):
                rn.append(self._add_n((n_accum[ri][si][0], n_accum[ri][si][1], n_accum[ri][si][2])))
            n_grid.append(rn)

        for q in quad_indices:
            self.faces.append([(v_grid[r][s], uv_grid[r][s], n_grid[r][s]) for r, s in q])

        # Flat start/end caps
        if cap_start and closed_ring:
            cs = (
                sum(p[0] for p in rings[0]) / ns,
                sum(p[1] for p in rings[0]) / ns,
                sum(p[2] for p in rings[0]) / ns,
            )
            cs_next = (
                sum(p[0] for p in rings[1]) / ns,
                sum(p[1] for p in rings[1]) / ns,
                sum(p[2] for p in rings[1]) / ns,
            )
            axis_out = _vec_norm(_vec_sub(cs, cs_next))
            ni = self._add_n(axis_out)
            vc = self._add_v(cs)
            uvc = self._add_uv(_tile_uv(tile, 0.5, 0.5))
            for si in range(ns):
                sn = (si + 1) % ns
                p0, p1 = rings[0][si], rings[0][sn]
                fn = _vec_cross(_vec_sub(p0, cs), _vec_sub(p1, cs))
                v0 = self._add_v(p0)
                v1 = self._add_v(p1)
                t0 = self._add_uv(_tile_uv(tile, 0.5, 0.5))
                if _vec_dot(fn, axis_out) >= 0.0:
                    self.faces.append([(vc, uvc, ni), (v0, t0, ni), (v1, t0, ni)])
                else:
                    self.faces.append([(vc, uvc, ni), (v1, t0, ni), (v0, t0, ni)])

        if cap_end and closed_ring:
            cn_prev = (
                sum(p[0] for p in rings[-2]) / ns,
                sum(p[1] for p in rings[-2]) / ns,
                sum(p[2] for p in rings[-2]) / ns,
            )
            ce = (
                sum(p[0] for p in rings[-1]) / ns,
                sum(p[1] for p in rings[-1]) / ns,
                sum(p[2] for p in rings[-1]) / ns,
            )
            axis_out = _vec_norm(_vec_sub(ce, cn_prev))
            ni = self._add_n(axis_out)
            vc = self._add_v(ce)
            uvc = self._add_uv(_tile_uv(tile, 0.5, 0.5))
            for si in range(ns):
                sn = (si + 1) % ns
                p0, p1 = rings[-1][si], rings[-1][sn]
                fn = _vec_cross(_vec_sub(p0, ce), _vec_sub(p1, ce))
                v0 = self._add_v(p0)
                v1 = self._add_v(p1)
                t0 = self._add_uv(_tile_uv(tile, 0.5, 0.5))
                if _vec_dot(fn, axis_out) >= 0.0:
                    self.faces.append([(vc, uvc, ni), (v0, t0, ni), (v1, t0, ni)])
                else:
                    self.faces.append([(vc, uvc, ni), (v1, t0, ni), (v0, t0, ni)])

    def add_tube(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float,
        tile: int,
        segments: int = 10,
    ) -> None:
        """Cylindrical/tapered strut between any two 3D points (wishbones, roll hoop, braces)."""
        axis = _vec_sub(p1, p0)
        ln = math.sqrt(_vec_dot(axis, axis))
        if ln < 1e-6:
            return
        ax = (axis[0] / ln, axis[1] / ln, axis[2] / ln)
        ref = (0.0, 0.0, 1.0) if abs(ax[2]) < 0.9 else (1.0, 0.0, 0.0)
        u_dir = _vec_norm(_vec_cross(ref, ax))
        v_dir = _vec_norm(_vec_cross(ax, u_dir))
        ring0: list[tuple[float, float, float]] = []
        ring1: list[tuple[float, float, float]] = []
        for i in range(segments):
            ang = 2.0 * math.pi * i / segments
            ca, sa = math.cos(ang), math.sin(ang)
            off = (ca * u_dir[0] + sa * v_dir[0], ca * u_dir[1] + sa * v_dir[1], ca * u_dir[2] + sa * v_dir[2])
            ring0.append((p0[0] + r0 * off[0], p0[1] + r0 * off[1], p0[2] + r0 * off[2]))
            ring1.append((p1[0] + r1 * off[0], p1[1] + r1 * off[1], p1[2] + r1 * off[2]))
        self.add_loft([ring0, ring1], tile, cap_start=True, cap_end=True)

    def add_airfoil_wing(
        self,
        x_le: float,
        chord: float,
        y0: float,
        y1: float,
        z_le: float,
        *,
        thickness: float = 0.036,
        camber: float = 0.025,
        aoa_deg: float = 8.0,
        tile: int = TILE_CARBON,
    ) -> None:
        """Inverted Formula Student downforce airfoil wing spanning [y0, y1]."""
        aoa = math.radians(aoa_deg)
        ca, sa = math.cos(aoa), math.sin(aoa)
        # Closed airfoil contour in local (s in [0,1] from leading edge -> trailing edge)
        s_pts = [0.0, 0.06, 0.18, 0.35, 0.55, 0.78, 1.0]
        profile_xz: list[tuple[float, float]] = []
        # Upper surface (LE -> TE)
        for s in s_pts:
            yt = 0.5 * thickness * (2.969 * math.sqrt(max(0.0, s)) - 1.26 * s - 1.71 * s * s)
            yc = -camber * 4.0 * s * (1.0 - s)  # inverted camber for downforce
            lx = -s * chord  # LE at x=0, TE at x=-chord
            lz = yc + yt
            # Positive aoa raises trailing edge (+Z)
            rx = x_le + lx * ca - lz * sa
            rz = z_le - lx * sa + lz * ca
            profile_xz.append((rx, rz))
        # Lower surface (TE -> LE, excluding duplicate endpoints)
        for s in reversed(s_pts[1:-1]):
            yt = 0.5 * thickness * (2.969 * math.sqrt(max(0.0, s)) - 1.26 * s - 1.71 * s * s)
            yc = -camber * 4.0 * s * (1.0 - s)
            lx = -s * chord
            lz = yc - yt
            rx = x_le + lx * ca - lz * sa
            rz = z_le - lx * sa + lz * ca
            profile_xz.append((rx, rz))

        r0 = [(x, y0, z) for x, z in profile_xz]
        r1 = [(x, y1, z) for x, z in profile_xz]
        self.add_loft([r0, r1], tile, cap_start=True, cap_end=True)

    def add_slick_wheel(
        self,
        cx: float,
        cy: float,
        cz: float,
        *,
        r_outer: float = 0.203,
        r_rim: float = 0.125,
        width_y: float = 0.205,
        side_sign: float = 1.0,
        spoke_count: int = 10,
        include_caliper: bool = True,
    ) -> None:
        """Rounded-shoulder Formula Student slick tire + 10-spoke alloy wheel + rotor + orange caliper."""
        hw = 0.5 * width_y
        # Cross-section profile of tire around rim: (dy_from_center, radius, uv_v)
        # v in [0.05..0.35] = sidewall (with white racing ring at v=0.22), v in [0.45..0.95] = tread rubber
        prof = [
            (-hw * 0.90, r_rim, 0.05),
            (-hw * 1.02, r_rim + 0.032, 0.22),  # inner sidewall bulge + white ring
            (-hw * 0.97, r_outer - 0.014, 0.36),
            (-hw * 0.80, r_outer, 0.52),
            (0.0, r_outer + 0.002, 0.70),
            (hw * 0.80, r_outer, 0.52),
            (hw * 0.97, r_outer - 0.014, 0.36),
            (hw * 1.02, r_rim + 0.032, 0.22),   # outer sidewall bulge + white ring
            (hw * 0.90, r_rim, 0.05),
        ]
        circ = 28
        rings: list[list[tuple[float, float, float]]] = []
        uvs: list[list[tuple[float, float]]] = []
        for dy, rad, vv in prof:
            ring: list[tuple[float, float, float]] = []
            ruv: list[tuple[float, float]] = []
            for i in range(circ):
                ang = 2.0 * math.pi * i / circ
                ring.append((cx + rad * math.cos(ang), cy + dy, cz + rad * math.sin(ang)))
                ruv.append((i / circ, vv))
            rings.append(ring)
            uvs.append(ruv)
        self.add_loft(rings, TILE_TIRE, cap_start=False, cap_end=False, uv_per_ring=uvs)

        # Recessed wheel barrel & inner rim lip
        rim_rings = []
        for dy, rad in (
            (-hw * 0.88, r_rim),
            (-hw * 0.72, r_rim * 0.92),
            (hw * 0.72, r_rim * 0.92),
            (hw * 0.88, r_rim),
        ):
            rim_rings.append([(cx + rad * math.cos(2.0 * math.pi * i / 22), cy + dy, cz + rad * math.sin(2.0 * math.pi * i / 22)) for i in range(22)])
        self.add_loft(rim_rings, TILE_ALLOY, cap_start=False, cap_end=False, invert_normals=True)

        # Centerlock hub & nut on outer face
        y_face = cy + side_sign * (hw * 0.42)
        y_nut = cy + side_sign * (hw * 0.78)
        self.add_tube((cx, cy - side_sign * hw * 0.20, cz), (cx, y_face, cz), 0.044, 0.038, TILE_ALLOY, segments=14)
        self.add_tube((cx, y_face, cz), (cx, y_nut, cz), 0.028, 0.022, TILE_ORANGE, segments=8)

        # 10 sleek radial spokes linking hub to rim lip
        for k in range(spoke_count):
            ang = 2.0 * math.pi * k / spoke_count
            p_in = (cx + 0.036 * math.cos(ang), y_face, cz + 0.036 * math.sin(ang))
            p_out = (cx + (r_rim * 0.94) * math.cos(ang), cy + side_sign * (hw * 0.70), cz + (r_rim * 0.94) * math.sin(ang))
            self.add_tube(p_in, p_out, 0.011, 0.008, TILE_ALLOY, segments=6)

        # Metallic brake rotor + optional racing orange brake caliper inside wheel
        y_rotor = cy - side_sign * (hw * 0.12)
        self.add_tube((cx, y_rotor - 0.010, cz), (cx, y_rotor + 0.010, cz), r_rim * 0.78, r_rim * 0.78, TILE_ROTOR, segments=20)
        if include_caliper:
            cal_x = cx - 0.055
            self.add_box(cal_x - 0.035, cal_x + 0.035, y_rotor - 0.026, y_rotor + 0.026, cz - 0.048, cz + 0.048, TILE_ORANGE)


def _write_pbr_textures(out_dir: Path) -> list[Path]:
    """Generate 1024x1024 Albedo, Tangent-Space Normal, and ORM (AO/Roughness/Metallic) PBR maps."""
    from PIL import Image  # type: ignore[import-not-found]

    w, h = 1024, 512  # 4 columns x 2 rows of 256x256 tiles!
    albedo = Image.new("RGB", (w, h))
    normal = Image.new("RGB", (w, h), (128, 128, 255))
    orm = Image.new("RGB", (w, h), (255, 128, 0))  # R=AO, G=Roughness, B=Metallic

    ap = albedo.load()
    np_ = normal.load()
    op = orm.load()

    def _fill_tile(tile: int, fn) -> None:
        col = tile % 4
        row = tile // 4
        x0 = col * 256
        y0 = row * 256  # PIL y=0 is top (OBJ v=1.0) -> row 0 is top half!
        for ly in range(256):
            v = 1.0 - (ly / 255.0)
            for lx in range(256):
                u = lx / 255.0
                a_rgb, n_rgb, o_rgb = fn(lx, ly, u, v)
                ap[x0 + lx, y0 + ly] = a_rgb
                np_[x0 + lx, y0 + ly] = n_rgb
                op[x0 + lx, y0 + ly] = o_rgb

    # Tile 0: Royal Metallic Purple Paint (glossy clearcoat)
    def _purple(lx, ly, u, v):
        flake = ((lx * 37 + ly * 91) % 13) - 6
        return (
            (max(0, min(255, 96 + flake)), max(0, min(255, 34 + flake // 2)), max(0, min(255, 198 + flake))),
            (128, 128, 255),
            (255, 42, 95),  # AO=1.0, Rough=0.16, Metal=0.37
        )

    # Tile 1: Vibrant Electric Racing Orange Paint
    def _orange(lx, ly, u, v):
        flake = ((lx * 29 + ly * 53) % 9) - 4
        return (
            (max(0, min(255, 250 + flake)), max(0, min(255, 102 + flake)), max(0, min(255, 20 + flake // 2))),
            (128, 128, 255),
            (255, 46, 55),  # AO=1.0, Rough=0.18, Metal=0.22
        )

    # Tile 2: Real 2x2 Twill Woven Carbon Fiber (albedo + tangent normal + anisotropic roughness!)
    def _carbon(lx, ly, u, v):
        cell = 8
        gx = (lx // cell) % 4
        gy = (ly // cell) % 4
        phase = (gx + gy) % 4
        warp = phase < 2  # 2-over-2 twill weave
        fx = (lx % cell) / float(cell)
        fy = (ly % cell) / float(cell)
        if warp:
            shade = int(28 + 20 * math.sin(math.pi * fx))
            nx = int(128 + 26 * math.cos(math.pi * fx))
            ny = 128
            rough = 82
        else:
            shade = int(20 + 18 * math.sin(math.pi * fy))
            nx = 128
            ny = int(128 + 26 * math.cos(math.pi * fy))
            rough = 104
        return ((shade, shade + 2, shade + 6), (nx, ny, 248), (240, rough, 18))

    # Tile 3: Matte Slick Tire Rubber + crisp white Hoosier-style sidewall ring at v in [0.19, 0.25]
    def _tire(lx, ly, u, v):
        if 0.195 <= v <= 0.245:
            # Dashed white racing tire sidewall lettering band
            seg = int(u * 24) % 6
            if seg in (0, 1, 2):
                return ((232, 234, 238), (128, 128, 255), (255, 165, 0))
        grain = ((lx * 43 + ly * 71) % 7) - 3
        g = 24 + grain
        nx = 128 + ((lx * 19 + ly * 37) % 11) - 5
        ny = 128 + ((lx * 31 + ly * 17) % 11) - 5
        return ((g, g, g + 2), (nx, ny, 252), (245, 212, 0))

    # Tile 4: Satin Forged Magnesium / Alloy Wheel & Suspension
    def _alloy(lx, ly, u, v):
        g = 188 + (((lx * 13 + ly * 23) % 7) - 3)
        return ((g, g + 2, min(255, g + 6)), (128, 128, 255), (255, 68, 224))

    # Tile 5: Brushed Metallic Brake Rotor
    def _rotor(lx, ly, u, v):
        streak = int(10 * math.sin(v * 90.0))
        g = max(90, min(210, 152 + streak))
        return ((g, g, g + 4), (128, 128 + streak, 252), (250, 58, 240))

    # Tile 6: Dark Radiator Grille / Cockpit Suede
    def _grille(lx, ly, u, v):
        fin = (ly % 6) < 2
        g = 16 if fin else 36
        ny = 152 if fin else 112
        return ((g, g + 2, g + 4), (128, ny, 245), (185 if fin else 235, 185, 65))

    # Tile 7: Sculpted Monocoque & Nosecone Livery (Royal Purple + Electric Orange center stripe + white pinstripe!)
    # Cross-section rings map u=0.0 at top center, u=0.5 at bottom, u=1.0 back at top center!
    def _livery(lx, ly, u, v):
        dist_top = min(u, 1.0 - u)
        if dist_top < 0.045:
            # Vibrant orange center racing stripe down nosecone
            return _orange(lx, ly, u, v)
        if dist_top < 0.056:
            # Crisp white accent pinstripe flanking the orange center stripe
            return ((246, 248, 252), (128, 128, 255), (255, 42, 20))
        if 0.30 <= dist_top <= 0.35:
            # Lower side racing orange speed accent
            return _orange(lx, ly, u, v)
        if dist_top > 0.37:
            # Carbon underbelly / lower monocoque
            return _carbon(lx, ly, u, v)
        return _purple(lx, ly, u, v)

    _fill_tile(TILE_PURPLE, _purple)
    _fill_tile(TILE_ORANGE, _orange)
    _fill_tile(TILE_CARBON, _carbon)
    _fill_tile(TILE_TIRE, _tire)
    _fill_tile(TILE_ALLOY, _alloy)
    _fill_tile(TILE_ROTOR, _rotor)
    _fill_tile(TILE_GRILLE, _grille)
    _fill_tile(TILE_LIVERY, _livery)

    p_alb = out_dir / "tex_fsg_formula_car_albedo.png"
    p_nrm = out_dir / "tex_fsg_formula_car_normal.png"
    p_orm = out_dir / "tex_fsg_formula_car_orm.png"
    # Also keep legacy filename tex_fsg_formula_car.png pointing to albedo for OBJ viewers
    p_leg = out_dir / "tex_fsg_formula_car.png"
    albedo.save(p_alb)
    albedo.save(p_leg)
    normal.save(p_nrm)
    orm.save(p_orm)
    return [p_alb, p_nrm, p_orm, p_leg]


def _superellipse_ring(
    x: float,
    y_half: float,
    z_bot: float,
    z_top: float,
    *,
    n_pts: int = 20,
    exp_top: float = 2.2,
    exp_bot: float = 3.2,
    y_center: float = 0.0,
) -> list[tuple[float, float, float]]:
    """Smooth superellipse fuselage cross-section starting at top-center (u=0) going around."""
    zc = 0.5 * (z_bot + z_top)
    zh = 0.5 * (z_top - z_bot)
    pts: list[tuple[float, float, float]] = []
    for i in range(n_pts):
        # ang=0 at top (+Z), pi/2 at +Y, pi at bottom (-Z), 3pi/2 at -Y
        ang = 2.0 * math.pi * i / n_pts
        ca = math.cos(ang)  # Z component
        sa = math.sin(ang)  # Y component
        e = exp_top if ca >= 0.0 else exp_bot
        sy = math.copysign(abs(sa) ** (2.0 / e), sa)
        sz = math.copysign(abs(ca) ** (2.0 / e), ca)
        pts.append((x, y_center + y_half * sy, zc + zh * sz))
    return pts


def _write_obj_mesh(b: _PbrMeshBuilder, obj_path: Path, obj_name: str, comment: str) -> Path:
    lines = [
        f"# {comment}",
        "mtllib fsg_formula_car.mtl",
        f"o {obj_name}",
    ]
    for x, y, z in b.verts:
        lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")
    for u, v in b.uvs:
        lines.append(f"vt {u:.5f} {v:.5f}")
    for nx, ny, nz in b.normals:
        lines.append(f"vn {nx:.5f} {ny:.5f} {nz:.5f}")
    lines.append("usemtl mat_fsg_formula_car")
    for f in b.faces:
        lines.append("f " + " ".join(f"{vi}/{ti}/{ni}" for vi, ti, ni in f))
    obj_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return obj_path


def _add_formula_chassis_and_suspension(b: _PbrMeshBuilder, *, include_wheels: bool) -> None:
    """Populate a mesh builder with the sculpted FS chassis, aero, roll hoop, suspension, and optional wheels."""
    # ── 1. Sculpted Lofted Monocoque & Aerodynamic Nosecone (x = -0.34 -> +2.26) ──
    # Stations: (x, y_half, z_bot, z_top, exp_top, exp_bot)
    body_stations = [
        (-0.34, 0.14, 0.14, 0.42, 2.2, 3.0),  # rear gearbox/motor tail
        (-0.14, 0.23, 0.10, 0.56, 2.0, 3.4),  # engine cover rear
        (0.18, 0.28, 0.09, 0.68, 2.0, 3.6),   # main roll hoop cowling peak
        (0.38, 0.30, 0.09, 0.58, 2.6, 3.8),   # behind cockpit shoulders
        (0.75, 0.30, 0.09, 0.54, 2.8, 3.8),   # cockpit tub mid
        (1.12, 0.27, 0.10, 0.52, 2.4, 3.6),   # front bulkhead hoop
        (1.42, 0.22, 0.11, 0.44, 2.1, 3.2),   # upper nosecone taper
        (1.72, 0.17, 0.12, 0.36, 2.0, 2.8),   # nosecone mid (under LiDAR)
        (2.04, 0.12, 0.12, 0.27, 1.9, 2.4),   # front nosecone
        (2.26, 0.075, 0.13, 0.21, 1.8, 2.0),  # sculpted nose tip
    ]
    body_rings = [
        _superellipse_ring(x, yh, zb, zt, n_pts=24, exp_top=et, exp_bot=eb)
        for x, yh, zb, zt, et, eb in body_stations
    ]
    b.add_loft(body_rings, TILE_LIVERY, cap_start=True, cap_end=True)

    # Recessed cockpit interior, carbon bucket seat, and Formula steering wheel
    b.add_box(0.38, 0.98, -0.20, 0.20, 0.44, 0.55, TILE_GRILLE)
    b.add_box(0.34, 0.48, -0.17, 0.17, 0.46, 0.72, TILE_CARBON)  # headrest / seatback
    # Formula steering wheel (carbon grips + orange top marker)
    b.add_tube((0.92, 0.0, 0.48), (1.06, 0.0, 0.46), 0.016, 0.016, TILE_ALLOY, segments=8)
    b.add_box(0.89, 0.93, -0.12, 0.12, 0.45, 0.57, TILE_CARBON)
    b.add_box(0.885, 0.935, -0.025, 0.025, 0.545, 0.575, TILE_ORANGE)

    # Dorsal aero shark fin along engine cover
    b.add_box(-0.30, 0.28, -0.014, 0.014, 0.52, 0.78, TILE_CARBON, top_tile=TILE_ORANGE)

    # ── 2. Carbon Undertray Floor & Rear Venturi Diffuser ──
    b.add_box(-0.38, 1.48, -0.54, 0.54, 0.045, 0.085, TILE_CARBON)
    # Orange floor edge accent strips
    for s in (-1.0, 1.0):
        ye = s * 0.54
        b.add_box(-0.36, 1.10, min(ye, ye - s * 0.025), max(ye, ye - s * 0.025), 0.05, 0.095, TILE_ORANGE)
    # Rear diffuser ramp + 4 vertical carbon strakes
    for sy in (-0.42, -0.18, 0.18, 0.42):
        b.add_box(-0.50, -0.16, sy - 0.012, sy + 0.012, 0.05, 0.22, TILE_CARBON)

    # ── 3. Sculpted Undercut Sidepods (Left & Right) with Radiator Scoops ──
    for s in (-1.0, 1.0):
        sp_stations = [
            (-0.08, 0.07, 0.10, 0.26, s * 0.31),
            (0.18, 0.13, 0.09, 0.39, s * 0.41),
            (0.55, 0.15, 0.09, 0.44, s * 0.43),
            (0.92, 0.14, 0.10, 0.43, s * 0.43),
            (1.06, 0.12, 0.12, 0.40, s * 0.42),
        ]
        sp_rings = [
            _superellipse_ring(x, yh, zb, zt, n_pts=16, exp_top=2.2, exp_bot=2.6, y_center=yc)
            for x, yh, zb, zt, yc in sp_stations
        ]
        b.add_loft(sp_rings, TILE_PURPLE, cap_start=True, cap_end=True)
        # Orange aerodynamic brow & dark radiator grille at front intake
        y_in = min(s * 0.30, s * 0.53)
        y_out = max(s * 0.30, s * 0.53)
        b.add_box(1.03, 1.08, y_in + 0.02, y_out - 0.02, 0.14, 0.37, TILE_GRILLE)
        b.add_box(0.22, 1.04, y_in + 0.05, y_out - 0.05, 0.415, 0.440, TILE_ORANGE)

    # ── 4. Multi-Element Curved Airfoil Front Wing + Endplates + Swan Pylons ──
    b.add_airfoil_wing(2.38, 0.28, -0.68, 0.68, 0.075, thickness=0.032, camber=0.022, aoa_deg=6.0, tile=TILE_CARBON)
    b.add_airfoil_wing(2.14, 0.18, -0.66, -0.14, 0.140, thickness=0.026, camber=0.020, aoa_deg=18.0, tile=TILE_ORANGE)
    b.add_airfoil_wing(2.14, 0.18, 0.14, 0.66, 0.140, thickness=0.026, camber=0.020, aoa_deg=18.0, tile=TILE_ORANGE)
    for s in (-1.0, 1.0):
        ye = s * 0.685
        b.add_box(1.94, 2.40, min(ye, ye - s * 0.022), max(ye, ye - s * 0.022), 0.055, 0.255, TILE_PURPLE, top_tile=TILE_ORANGE)
        # Front wing pylons
        yp = s * 0.11
        b.add_box(2.06, 2.22, min(yp, yp - s * 0.018), max(yp, yp - s * 0.018), 0.08, 0.20, TILE_CARBON)

    # ── 5. Multi-Element Curved Airfoil Rear Wing + Swan-Neck Mounts + Endplates ──
    b.add_airfoil_wing(-0.14, 0.34, -0.60, 0.60, 0.84, thickness=0.040, camber=0.028, aoa_deg=10.0, tile=TILE_CARBON)
    b.add_airfoil_wing(-0.34, 0.22, -0.60, 0.60, 1.00, thickness=0.030, camber=0.024, aoa_deg=24.0, tile=TILE_ORANGE)
    for s in (-1.0, 1.0):
        ye = s * 0.61
        b.add_box(-0.58, -0.10, min(ye, ye - s * 0.024), max(ye, ye - s * 0.024), 0.72, 1.16, TILE_PURPLE, top_tile=TILE_ORANGE)
        # Swan-neck rear wing pillars
        b.add_tube((-0.24, s * 0.14, 0.44), (-0.28, s * 0.14, 0.86), 0.018, 0.016, TILE_CARBON, segments=8)
        b.add_tube((-0.28, s * 0.14, 0.86), (-0.20, s * 0.14, 0.90), 0.015, 0.015, TILE_CARBON, segments=8)

    # ── 6. Tubular Main Roll Hoop, Rear Braces, Front Hoop & Driverless Sensor Pod ──
    # Main roll hoop arch at x=0.35 (top at z=1.10)
    hoop_pts = [
        (0.35, -0.25, 0.50),
        (0.35, -0.22, 0.96),
        (0.35, -0.15, 1.08),
        (0.35, 0.00, 1.10),
        (0.35, 0.15, 1.08),
        (0.35, 0.22, 0.96),
        (0.35, 0.25, 0.50),
    ]
    for i in range(len(hoop_pts) - 1):
        b.add_tube(hoop_pts[i], hoop_pts[i + 1], 0.022, 0.022, TILE_CARBON, segments=10)
    # Rear diagonal roll-hoop braces
    for s in (-1.0, 1.0):
        b.add_tube((0.35, s * 0.19, 1.00), (-0.12, s * 0.21, 0.46), 0.018, 0.018, TILE_CARBON, segments=8)
        # Front bulkhead hoop arch at x=1.08
        b.add_tube((1.08, s * 0.22, 0.48), (1.08, s * 0.16, 0.62), 0.016, 0.016, TILE_CARBON, segments=8)
    b.add_tube((1.08, -0.16, 0.62), (1.08, 0.16, 0.62), 0.016, 0.016, TILE_CARBON, segments=8)

    # Stereo camera bar on roll hoop (z=1.12..1.16) + twin camera pods + ASSI yellow/orange beacon
    b.add_box(0.32, 0.40, -0.18, 0.18, 1.11, 1.15, TILE_CARBON)
    for s in (-1.0, 1.0):
        b.add_box(0.34, 0.42, s * 0.12 - 0.03, s * 0.12 + 0.03, 1.11, 1.16, TILE_ALLOY)
    b.add_tube((0.35, 0.0, 1.15), (0.35, 0.0, 1.18), 0.028, 0.024, TILE_ORANGE, segments=12)

    # Nosecone Hesai-style cylindrical LiDAR sensor at exact extrinsics (x=1.65, y=0.0, z=0.35)
    b.add_tube((1.65, 0.0, 0.31), (1.65, 0.0, 0.405), 0.062, 0.060, TILE_CARBON, segments=20)
    b.add_tube((1.65, 0.0, 0.34), (1.65, 0.0, 0.375), 0.063, 0.063, TILE_GRILLE, segments=20)  # optical window band
    b.add_tube((1.65, 0.0, 0.405), (1.65, 0.0, 0.415), 0.056, 0.052, TILE_ORANGE, segments=20)  # top trim ring

    # ── 7. Four Rounded Slick Wheels (10-Spoke Alloy + Rotors + Orange Calipers) & Double-Wishbone Suspension ──
    for ax_x in (0.0, 1.55):
        for s in (-1.0, 1.0):
            wy = s * 0.61
            if include_wheels:
                b.add_slick_wheel(ax_x, wy, 0.203, r_outer=0.203, r_rim=0.125, width_y=0.205, side_sign=s, spoke_count=10)
            # Double A-arm wishbones + diagonal pushrod
            y_in = s * (0.20 if ax_x > 1.0 else 0.22)
            y_hub = s * 0.51
            b.add_tube((ax_x - 0.14, y_in, 0.13), (ax_x, y_hub, 0.15), 0.011, 0.010, TILE_ALLOY, segments=8)
            b.add_tube((ax_x + 0.14, y_in, 0.13), (ax_x, y_hub, 0.15), 0.011, 0.010, TILE_ALLOY, segments=8)
            b.add_tube((ax_x - 0.12, y_in, 0.28), (ax_x, y_hub, 0.27), 0.010, 0.009, TILE_ALLOY, segments=8)
            b.add_tube((ax_x + 0.12, y_in, 0.28), (ax_x, y_hub, 0.27), 0.010, 0.009, TILE_ALLOY, segments=8)
            # Angled pushrod (in racing orange, tucked cleanly into monocoque/nose shoulders)
            z_top_push = 0.33 if ax_x > 1.0 else 0.40
            b.add_tube((ax_x, y_hub, 0.16), (ax_x - 0.04, y_in * 0.90, z_top_push), 0.009, 0.009, TILE_ORANGE, segments=8)


def generate_formula_car(out_dir: Path) -> list[Path]:
    """Build the high-detail purple/orange/carbon Formula Student Driverless car + articulated chassis/wheel meshes."""
    out_dir.mkdir(parents=True, exist_ok=True)
    written = _write_pbr_textures(out_dir)

    mtl = "\n".join(
        [
            "newmtl mat_fsg_formula_car",
            "Ka 0.12 0.12 0.12",
            "Kd 1.00 1.00 1.00",
            "Ks 0.45 0.45 0.45",
            "Ns 64.0",
            "map_Kd tex_fsg_formula_car_albedo.png",
            "bump tex_fsg_formula_car_normal.png",
            "",
        ]
    )
    mtl_p = out_dir / "fsg_formula_car.mtl"
    mtl_p.write_text(mtl, encoding="utf-8")
    written.append(mtl_p)

    # 1. Full static Formula Student car (for static displays & backward compatibility)
    b_full = _PbrMeshBuilder()
    _add_formula_chassis_and_suspension(b_full, include_wheels=True)
    written.append(
        _write_obj_mesh(
            b_full,
            out_dir / "fsg_formula_car.obj",
            "fsg_formula_car",
            "MIT-licensed High-Detail Formula Student Driverless Car (Purple & Orange + Carbon PBR); units: m, Z-up",
        )
    )

    # 2. Chassis-only mesh (no wheels) for articulated steering & spinning wheels in CARLA 1.0
    b_chassis = _PbrMeshBuilder()
    _add_formula_chassis_and_suspension(b_chassis, include_wheels=False)
    written.append(
        _write_obj_mesh(
            b_chassis,
            out_dir / "fsg_formula_chassis.obj",
            "fsg_formula_chassis",
            "MIT-licensed Formula Student Chassis (without wheels, for articulated wheel steering & spin); units: m",
        )
    )

    # 3. Left (-Y in UE5/CARLA) & Right (+Y in UE5/CARLA) articulated Hoosier slick wheels centered at hub (0,0,0)
    for fname, side_sign in (("fsg_formula_wheel_l.obj", -1.0), ("fsg_formula_wheel_r.obj", 1.0)):
        b_wheel = _PbrMeshBuilder()
        b_wheel.add_slick_wheel(
            0.0,
            0.0,
            0.0,
            r_outer=0.203,
            r_rim=0.125,
            width_y=0.205,
            side_sign=side_sign,
            spoke_count=10,
            include_caliper=False,
        )
        written.append(
            _write_obj_mesh(
                b_wheel,
                out_dir / fname,
                fname[:-4],
                f"MIT-licensed Formula Student Slick Wheel ({fname[:-4]}, hub origin (0,0,0)); units: m",
            )
        )

    return written


if __name__ == "__main__":
    out = Path(__file__).resolve().parent / "fsg_cones"
    files = generate_formula_car(out)
    print(f"Generated purple/orange PBR FS car ({len(files)} files) in {out}")
