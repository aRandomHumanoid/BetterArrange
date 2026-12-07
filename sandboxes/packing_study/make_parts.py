"""Writes a seeded assortment of test parts for the packing study (sandboxes/packing_study/README.md).

    python make_parts.py <output directory> [--seed N] [--count N]

Half the parts need support under the default settings: they have flat overhangs, spheres or
low-angle undersides. The other half never do: every cross-section lies inside the one below.
Each part is a binary STL, `part_<id>.stl`; `parts.tsv` lists its id, kind, whether it needs
support, and its bounding box size in mm.
"""
import argparse
import math
import os
import random
import struct

Tri = tuple


# ---------------------------------------------------------------------------------------------
# Meshes: lists of triangles wound counter-clockwise seen from outside.

def quad(out, a, b, c, d):
    out.append((a, b, c))
    out.append((a, c, d))


def ear_clip(poly):
    """Triangulates a simple counter-clockwise polygon, returning index triples."""
    idx = list(range(len(poly)))
    tris = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside(p, a, b, c):
        return cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(inside(poly[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            del idx[k]
            break
        else:
            raise ValueError("polygon is not simple")
    tris.append(tuple(idx))
    return tris


def signed_area(poly):
    return 0.5 * sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly)))


def ccw(poly):
    return poly if signed_area(poly) > 0 else poly[::-1]


def prism(poly, z0, z1):
    """Extrudes a simple polygon from z0 to z1."""
    poly = ccw(poly)
    out = []
    for a, b, c in ear_clip(poly):
        out.append(((*poly[a], z1), (*poly[b], z1), (*poly[c], z1)))
        out.append(((*poly[a], z0), (*poly[c], z0), (*poly[b], z0)))
    n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        quad(out, (*p, z0), (*q, z0), (*q, z1), (*p, z1))
    return out


def frustum(bottom, top, z0, z1):
    """Joins two convex polygons with as many vertices, at z0 and z1."""
    bottom, top = ccw(bottom), ccw(top)
    out = []
    n = len(bottom)
    for i in range(1, n - 1):
        out.append(((*top[0], z1), (*top[i], z1), (*top[i + 1], z1)))
        out.append(((*bottom[0], z0), (*bottom[i + 1], z0), (*bottom[i], z0)))
    for i in range(n):
        j = (i + 1) % n
        quad(out, (*bottom[i], z0), (*bottom[j], z0), (*top[j], z1), (*top[i], z1))
    return out


def ring(outer, inner, z0, z1):
    """Extrudes the area between two convex polygons with as many vertices, one inside the other."""
    outer, inner = ccw(outer), ccw(inner)
    out = []
    n = len(outer)
    for i in range(n):
        j = (i + 1) % n
        quad(out, (*outer[i], z1), (*outer[j], z1), (*inner[j], z1), (*inner[i], z1))
        quad(out, (*outer[i], z0), (*inner[i], z0), (*inner[j], z0), (*outer[j], z0))
        quad(out, (*outer[i], z0), (*outer[j], z0), (*outer[j], z1), (*outer[i], z1))
        quad(out, (*inner[j], z0), (*inner[i], z0), (*inner[i], z1), (*inner[j], z1))
    return out


def box(x0, y0, z0, x1, y1, z1):
    return prism([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1)


def circle(r, n=48, cx=0., cy=0., phase=0.):
    return [(cx + r * math.cos(phase + 2 * math.pi * i / n), cy + r * math.sin(phase + 2 * math.pi * i / n)) for i in range(n)]


def cylinder(r, z0, z1, cx=0., cy=0., n=48):
    return prism(circle(r, n, cx, cy), z0, z1)


def sphere(r, rings=24, segments=48):
    out = []
    pts = lambda i, j: (r * math.sin(math.pi * i / rings) * math.cos(2 * math.pi * j / segments),
                        r * math.sin(math.pi * i / rings) * math.sin(2 * math.pi * j / segments),
                        r - r * math.cos(math.pi * i / rings))
    for i in range(rings):
        for j in range(segments):
            a, b, c, d = pts(i, j), pts(i + 1, j), pts(i + 1, j + 1), pts(i, j + 1)
            if i == 0:
                out.append((a, b, c))
            elif i == rings - 1:
                out.append((a, b, d))
            else:
                quad(out, a, b, c, d)
    # Wound outward-in from the parametrisation above; flip.
    return [(a, c, b) for a, b, c in out]


def rotate_x90(tris):
    """Turns a mesh about X by 90 degrees, so Y becomes Z."""
    return [tuple((p[0], -p[2], p[1]) for p in t) for t in tris]


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for p in t:
                f.write(struct.pack("<3f", *p))
            f.write(b"\0\0")


def bbox(tris):
    xs = [p[0] for t in tris for p in t]
    ys = [p[1] for t in tris for p in t]
    zs = [p[2] for t in tris for p in t]
    return max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)


# ---------------------------------------------------------------------------------------------
# Part kinds. Each takes the random generator and a size scale in mm, and returns triangles.

def size(rng):
    """A footprint scale: mostly small and medium parts, some large."""
    r = rng.random()
    return rng.uniform(8, 25) if r < 0.4 else rng.uniform(25, 60) if r < 0.85 else rng.uniform(60, 110)


def u(rng, a, b):
    return rng.uniform(a, b)


# Parts that never need support.

def k_block(rng, s):
    return box(0, 0, 0, s, s * u(rng, 0.3, 1), u(rng, 3, 40))


def k_cylinder(rng, s):
    return cylinder(s / 2, 0, u(rng, 3, 50), n=rng.choice([24, 48, 64]))


def k_polygon(rng, s):
    n = rng.choice([3, 5, 6, 8])
    return prism(circle(s / 2, n, phase=u(rng, 0, math.pi)), 0, u(rng, 3, 30))


def k_right_triangle(rng, s):
    return prism([(0, 0), (s, 0), (0, s * u(rng, 0.4, 1))], 0, u(rng, 3, 25))


def k_L(rng, s):
    a, b = s, s * u(rng, 0.5, 1)
    t = s * u(rng, 0.15, 0.4)
    return prism([(0, 0), (a, 0), (a, t), (t, t), (t, b), (0, b)], 0, u(rng, 3, 30))


def k_U(rng, s):
    w, h = s, s * u(rng, 0.5, 1.2)
    t = s * u(rng, 0.12, 0.3)
    return prism([(0, 0), (w, 0), (w, h), (w - t, h), (w - t, t), (t, t), (t, h), (0, h)], 0, u(rng, 3, 30))


def k_T(rng, s):
    w, h = s, s * u(rng, 0.6, 1.2)
    t = s * u(rng, 0.15, 0.35)
    x0 = (w - t) / 2
    return prism([(0, h - t), (0, h), (w, h), (w, h - t), (x0 + t, h - t), (x0 + t, 0), (x0, 0), (x0, h - t)], 0, u(rng, 3, 25))


def k_cross(rng, s):
    t = s * u(rng, 0.2, 0.4)
    a, b = (s - t) / 2, (s + t) / 2
    return prism([(a, 0), (b, 0), (b, a), (s, a), (s, b), (b, b), (b, s), (a, s), (a, b), (0, b), (0, a), (a, a)], 0, u(rng, 3, 25))


def k_H(rng, s):
    t = s * u(rng, 0.15, 0.3)
    c = s * u(rng, 0.12, 0.25)
    m0, m1 = (s - c) / 2, (s + c) / 2
    return prism([(0, 0), (t, 0), (t, m0), (s - t, m0), (s - t, 0), (s, 0), (s, s), (s - t, s), (s - t, m1), (t, m1), (t, s), (0, s)],
                 0, u(rng, 3, 25))


def k_star(rng, s):
    n = rng.randint(4, 8)
    ri = s / 2 * u(rng, 0.3, 0.6)
    pts = []
    for i in range(2 * n):
        r = s / 2 if i % 2 == 0 else ri
        a = math.pi * i / n
        pts.append((r * math.cos(a), r * math.sin(a)))
    return prism(pts, 0, u(rng, 3, 20))


def k_gear(rng, s):
    teeth = rng.randint(8, 24)
    ro, ri = s / 2, s / 2 * u(rng, 0.8, 0.9)
    pts = []
    for i in range(teeth):
        a0 = 2 * math.pi * i / teeth
        da = 2 * math.pi / teeth
        for f, r in ((0, ri), (0.2, ro), (0.5, ro), (0.7, ri)):
            pts.append((r * math.cos(a0 + f * da), r * math.sin(a0 + f * da)))
    return prism(pts, 0, u(rng, 3, 20))


def k_ring(rng, s):
    n = 48
    return ring(circle(s / 2, n), circle(s / 2 * u(rng, 0.45, 0.85), n), 0, u(rng, 2, 25))


def k_frame(rng, s):
    w, h = s, s * u(rng, 0.6, 1)
    t = s * u(rng, 0.1, 0.25)
    return ring([(0, 0), (w, 0), (w, h), (0, h)], [(t, t), (w - t, t), (w - t, h - t), (t, h - t)], 0, u(rng, 2, 20))


def k_blob(rng, s):
    n = 40
    harm = [(rng.randint(2, 5), u(rng, 0, 0.25), u(rng, 0, 2 * math.pi)) for _ in range(3)]
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        r = s / 2 * (1 + sum(amp * math.sin(k * a + ph) for k, amp, ph in harm)) / 1.4
        pts.append((r * math.cos(a), r * math.sin(a)))
    return prism(pts, 0, u(rng, 3, 25))


def k_arc(rng, s):
    ro = s / 2
    ri = ro * u(rng, 0.5, 0.8)
    span = u(rng, math.pi * 0.6, math.pi * 1.5)
    n = 24
    outer = [(ro * math.cos(span * i / n), ro * math.sin(span * i / n)) for i in range(n + 1)]
    inner = [(ri * math.cos(span * i / n), ri * math.sin(span * i / n)) for i in range(n, -1, -1)]
    return prism(outer + inner, 0, u(rng, 3, 15))


def k_bar(rng, s):
    length = min(200., s * u(rng, 2, 4))
    return box(0, 0, 0, length, u(rng, 4, 12), u(rng, 2, 10))


def k_chevron(rng, s):
    t = s * u(rng, 0.2, 0.35)
    return prism([(0, 0), (s / 2, s / 2), (s, 0), (s, t), (s / 2, s / 2 + t), (0, t)], 0, u(rng, 3, 15))


def k_comb(rng, s):
    teeth = rng.randint(3, 7)
    w = s
    back = s * u(rng, 0.15, 0.3)
    tl = s * u(rng, 0.4, 0.9)
    tw = w / (2 * teeth - 1)
    top = back + tl
    # Teeth stand up from the back along +Y; the outline runs right to left along their tops.
    pts = [(0, 0), (w, 0)]
    for i in range(teeth - 1, -1, -1):
        pts += [((2 * i + 1) * tw, top), (2 * i * tw, top)]
        if i > 0:
            pts += [(2 * i * tw, back), ((2 * i - 1) * tw, back)]
    return prism(pts, 0, u(rng, 2, 10))


def k_pyramid(rng, s):
    n = rng.choice([4, 6, 48])
    h = u(rng, 5, 50)
    top = s / 2 * u(rng, 0, 0.7)
    return frustum(circle(s / 2, n), circle(max(top, 0.5), n), 0, h)


def k_steps(rng, s):
    out, z = [], 0.
    w = s
    for _ in range(rng.randint(2, 4)):
        h = u(rng, 3, 12)
        out += box(-w / 2, -w / 2, z, w / 2, w / 2, z + h)
        z += h
        w *= u(rng, 0.5, 0.8)
    return out


NO_SUPPORT = [k_block, k_cylinder, k_polygon, k_right_triangle, k_L, k_U, k_T, k_cross, k_H, k_star, k_gear, k_ring,
              k_frame, k_blob, k_arc, k_bar, k_chevron, k_comb, k_pyramid, k_steps]


# Parts that need support.

def k_mushroom(rng, s):
    stem = s * u(rng, 0.2, 0.5)
    h = u(rng, 5, 45)
    t = u(rng, 2, 8)
    if rng.random() < 0.5:
        return box(-stem / 2, -stem / 2, 0, stem / 2, stem / 2, h) + box(-s / 2, -s / 2, h, s / 2, s / 2, h + t)
    return cylinder(stem / 2, 0, h) + cylinder(s / 2, h, h + t)


def k_tee(rng, s):
    w = s * u(rng, 0.15, 0.3)
    d = u(rng, 6, 20)
    h = u(rng, 10, 50)
    t = u(rng, 3, 6)
    out = box(0, 0, 0, w, d, h)
    out += box(w, 0, h - t, w + s * u(rng, 0.4, 1), d, h)
    if rng.random() < 0.5:
        out += box(-s * u(rng, 0.4, 1), 0, h - t, 0, d, h)
    return out


def k_table(rng, s):
    w, d = s, s * u(rng, 0.6, 1)
    h = u(rng, 8, 50)
    t = u(rng, 2, 5)
    leg = max(3., s * u(rng, 0.08, 0.15))
    out = box(0, 0, h, w, d, h + t)
    for x, y in ((0, 0), (w - leg, 0), (0, d - leg), (w - leg, d - leg)):
        out += box(x, y, 0, x + leg, y + leg, h)
    return out


def k_bridge(rng, s):
    post = max(4., s * u(rng, 0.12, 0.25))
    d = u(rng, 6, 25)
    h = u(rng, 5, 40)
    t = u(rng, 3, 8)
    out = box(0, 0, 0, post, d, h) + box(s - post, 0, 0, s, d, h) + box(0, 0, h, s, d, h + t)
    return out


def k_ledge(rng, s):
    w = s * u(rng, 0.3, 0.6)
    d = s * u(rng, 0.3, 0.8)
    h = u(rng, 10, 50)
    out = box(0, 0, 0, w, d, h)
    z = u(rng, 3, h - 3)
    out += box(w, 0, z, w + s * u(rng, 0.3, 0.8), d, min(h, z + u(rng, 2, 6)))
    return out


def k_shelves(rng, s):
    w = s * u(rng, 0.25, 0.4)
    d = s * u(rng, 0.3, 0.7)
    h = u(rng, 20, 60)
    out = box(0, 0, 0, w, d, h)
    for k in range(rng.randint(2, 3)):
        z = h * (k + 1) / 4 + u(rng, -2, 2)
        side = rng.choice((-1, 1))
        reach = s * u(rng, 0.2, 0.5)
        x0, x1 = (w, w + reach) if side > 0 else (-reach, 0)
        out += box(x0, 0, z, x1, d, z + u(rng, 2, 4))
    return out


def k_bowl(rng, s):
    """A cone or pyramid standing on its tip: walls well under 30 degrees from horizontal."""
    n = rng.choice([4, 6, 48])
    bottom = s / 2 * u(rng, 0.15, 0.35)
    rise = (s / 2 - bottom) * u(rng, 0.15, 0.35)
    return frustum(circle(bottom, n), circle(s / 2, n), 0, rise) + prism(circle(s / 2, n), rise, rise + u(rng, 2, 10))


def k_sphere(rng, s):
    return sphere(s / 2)


def k_pipe(rng, s):
    """A cylinder lying on its side."""
    r = s / 2 * u(rng, 0.3, 0.6)
    length = s * u(rng, 1, 2.5)
    tris = rotate_x90(prism(circle(r, 48), 0, length))
    # Its axis now runs along -Y; lift it onto the bed.
    return [tuple((p[0], p[1], p[2] + r) for p in t) for t in tris]


def k_stairs(rng, s):
    out, x = [], 0.
    w = s * u(rng, 0.25, 0.4)
    d = u(rng, 8, 25)
    z = 0.
    for k in range(rng.randint(2, 4)):
        h = u(rng, 4, 12)
        out += box(x, 0, z, x + w, d, z + h)
        z += h
        x += w * u(rng, 0.5, 0.9)
    return out


def k_letter_F(rng, s):
    t = max(3., s * u(rng, 0.12, 0.2))
    d = u(rng, 4, 15)
    h = u(rng, 25, 70)
    out = box(0, 0, 0, t, d, h)
    out += box(t, 0, h - t, t + s * u(rng, 0.5, 0.9), d, h)
    z = h * u(rng, 0.4, 0.6)
    out += box(t, 0, z, t + s * u(rng, 0.3, 0.6), d, z + t)
    return out


def k_lid(rng, s):
    w = s * u(rng, 0.5, 0.8)
    d = s * u(rng, 0.5, 0.8)
    h = u(rng, 5, 35)
    out = box(0, 0, 0, w, d, h)
    out += box(-s * u(rng, 0.05, 0.2), -s * u(rng, 0, 0.15), h, w + s * u(rng, 0.05, 0.2), d + s * u(rng, 0.05, 0.2), h + u(rng, 2, 5))
    return out


SUPPORT = [k_mushroom, k_tee, k_table, k_bridge, k_ledge, k_shelves, k_bowl, k_sphere, k_pipe, k_stairs, k_letter_F, k_lid]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--count", type=int, default=200)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed)
    rows = []
    for i in range(args.count):
        needs = i % 2 == 1
        kinds = SUPPORT if needs else NO_SUPPORT
        kind = kinds[(i // 2) % len(kinds)] if i // 2 < 2 * len(kinds) else rng.choice(kinds)
        while True:
            tris = kind(rng, size(rng))
            sx, sy, sz = bbox(tris)
            if max(sx, sy) <= 200 and sz <= 120:
                break
        write_stl(os.path.join(args.out, f"part_{i:03d}.stl"), tris)
        rows.append(f"{i}\t{kind.__name__[2:]}\t{int(needs)}\t{sx:.1f}\t{sy:.1f}\t{sz:.1f}")
    with open(os.path.join(args.out, "parts.tsv"), "w", encoding="utf-8") as f:
        f.write("id\tkind\tneeds_support\tx\ty\tz\n" + "\n".join(rows) + "\n")
    print(f"wrote {args.count} parts to {args.out}")


if __name__ == "__main__":
    main()
