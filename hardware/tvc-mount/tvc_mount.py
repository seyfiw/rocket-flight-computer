"""
Parametric 2-axis TVC mount for a 29 mm motor and two MG90S servos.

Parts (all printed, PETG recommended):
  motor_mount.stl  - tube that holds the motor, pivots on the X axis inside the gimbal ring
  gimbal_ring.stl  - ring between motor mount and base, pivots on the Y axis
  base_plate.stl   - fixed plate glued in the body tube, with the pivot posts
  servo_bracket_yaw.stl / servo_bracket_pitch.stl - servo walls, screwed onto the plate

Hardware: 4x M2x8 screws as pivot pins, 4x M2x6 for the servo tabs, 4x M2x6 for the brackets, 2x 1.2 mm steel wire pushrods (Z-bend),
          2x MG90S servos with single-arm horns (10 mm hole radius).

Usage:  pip install manifold3d trimesh numpy matplotlib
        python tvc_mount.py            -> writes STL files + preview.png here
All dimensions in mm. Origin = pivot point, +Z = towards the rocket nose.
"""
import os
import numpy as np
from manifold3d import Manifold, set_circular_segments
import trimesh

set_circular_segments(96)
OUT = os.path.dirname(os.path.abspath(__file__))

# ---------------- Parameters ----------------
MOTOR_D      = 29.0    # motor diameter (Estes/AeroTech 29 mm)
FIT          = 0.4     # diametral clearance around the motor
WALL         = 2.0     # motor mount wall
MOUNT_BOT    = -25.0   # motor mount bottom (z)
MOUNT_TOP    = 12.0    # motor mount top (z); a lip here takes the thrust
LIP_R        = 12.5    # inner radius of the thrust lip

GAP          = 1.5     # radial gap between moving parts
RING_W       = 3.8     # gimbal ring radial width
RING_H       = 8.0     # gimbal ring height

BODY_ID      = 76.2    # body tube inner diameter (3")
BODY_FIT     = 0.4
PLATE_Z      = 18.0    # base plate bottom
PLATE_T      = 4.0
RIM_H        = 10.0    # glue rim below the plate
RIM_T        = 2.0

PIN_CLEAR_R  = 1.1     # M2 clearance hole
PIN_TAP_R    = 0.85    # M2 self-tapping hole
BOSS_R       = 3.0

ROD_R        = 0.8     # pushrod hole (1.2 mm wire)
LUG_Z        = -23.0   # pushrod attachment height on the motor mount
HORN_L       = 10.0    # servo horn hole radius
SHAFT_Z      = 29.0    # servo shaft height at neutral

# Pushrod attachment points (x, y). Slightly off-axis to clear the pivot posts.
ROD_PITCH = (-8.0, -26.0)   # rotates the motor about X
ROD_YAW   = (26.0,  4.0)    # rotates the motor about Y

# MG90S, local frame: u = long axis, v = thickness, w = shaft axis; origin = shaft axis on the tab plane
SV_BODY_U = (-6.0, 16.8)    # along the long axis, shaft at 0
SV_BODY_V = 6.1             # half thickness
SV_BODY_W = (-15.9, 6.6)    # along the shaft, tab plane at 0
SV_TAB_U  = (-10.7, 21.5)
SV_HOLE_U = (-8.5, 19.3)
SV_HORN_W = 10.0            # horn plane distance from tab plane

# ---------------- Derived ----------------
BORE_R   = (MOTOR_D + FIT) / 2
MOUNT_R  = BORE_R + WALL
RING_IR  = MOUNT_R + GAP
RING_OR  = RING_IR + RING_W
POST_IN  = RING_OR + 1.4 + 0.4   # just past the ring bosses
PLATE_R  = (BODY_ID - BODY_FIT) / 2


# ---------------- Helpers ----------------
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(r, z0, z1, x=0.0, y=0.0):
    return Manifold.cylinder(z1 - z0, r).translate([x, y, z0])


def cyl_axis(r, a0, a1, axis, at=(0, 0, 0)):
    """Cylinder along 'x' or 'y' from coordinate a0 to a1, passing through 'at'."""
    c = Manifold.cylinder(a1 - a0, r)
    if axis == "x":
        c = c.rotate([0, 90, 0]).translate([a0, at[1], at[2]])
    else:
        c = c.rotate([-90, 0, 0]).translate([at[0], a0, at[2]])
    return c


def tube(r_in, r_out, z0, z1):
    return cyl_z(r_out, z0, z1) - cyl_z(r_in, z0 - 1, z1 + 1)


def servo_frame(rod, d_w, d_u):
    """Place a servo so its horn hole sits above `rod` at SHAFT_Z.
    d_w: unit vector of the shaft direction (horizontal), d_u: long axis.
    Returns a function mapping local (u, v, w) -> world xyz."""
    d_w, d_u = np.array(d_w, float), np.array(d_u, float)
    p = np.array([rod[0], rod[1], 0.0])
    s = p - SV_HORN_W * d_w + HORN_L * d_u
    s[2] = SHAFT_Z
    d_v = np.array([0, 0, 1.0])
    return lambda u, v, w: s + u * d_u + v * d_v + w * d_w


def local_box(frame, u, v, w):
    pts = np.array([frame(a, b, c) for a in u for b in v for c in w])
    lo, hi = pts.min(0), pts.max(0)
    return box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])


def local_cyl_w(frame, r, u, w0, w1):
    """Cylinder along the servo's w axis (for screw holes through the wall)."""
    a, b = frame(u, 0, w0), frame(u, 0, w1)
    d = b - a
    c = Manifold.cylinder(float(np.linalg.norm(d)), r)
    if abs(d[0]) > abs(d[1]):
        c = c.rotate([0, 90 if d[0] > 0 else -90, 0])
    else:
        c = c.rotate([-90 if d[1] > 0 else 90, 0, 0])
    return c.translate(list(a))


SERVO_YAW   = servo_frame(ROD_YAW,   d_w=(0, -1, 0), d_u=(-1, 0, 0))
SERVO_PITCH = servo_frame(ROD_PITCH, d_w=(0, -1, 0), d_u=(1, 0, 0))
SERVOS = [SERVO_YAW, SERVO_PITCH]


# ---------------- Parts ----------------
def lug(pt):
    x, y = pt
    ang = np.arctan2(y, x)
    root = np.array([np.cos(ang), np.sin(ang)]) * (MOUNT_R - 1)
    a = cyl_z(3.0, LUG_Z - 2, LUG_Z + 2, root[0], root[1])
    b = cyl_z(2.6, LUG_Z - 2, LUG_Z + 2, x, y)
    return Manifold.batch_hull([a, b]) - cyl_z(ROD_R, LUG_Z - 5, LUG_Z + 5, x, y)


def motor_mount():
    body = tube(BORE_R, MOUNT_R, MOUNT_BOT, MOUNT_TOP)
    body += tube(LIP_R, MOUNT_R, MOUNT_TOP - 2, MOUNT_TOP)
    # X-axis pivot bosses
    for s in (1, -1):
        r0, r1 = MOUNT_R - 0.7, RING_IR - 0.2
        body += cyl_axis(BOSS_R, min(s * r0, s * r1), max(s * r0, s * r1), "x")
    for p in (ROD_PITCH, ROD_YAW):
        body += lug(p)
    # pin holes (self-tap) - stop before the bore
    for s in (1, -1):
        r0 = BORE_R + 0.6
        body -= cyl_axis(PIN_TAP_R, min(s * r0, s * 30), max(s * r0, s * 30), "x")
    for p in (ROD_PITCH, ROD_YAW):
        body -= cyl_z(ROD_R, LUG_Z - 5, LUG_Z + 5, *p)
    return body


def gimbal_ring():
    r = tube(RING_IR, RING_OR, -RING_H / 2, RING_H / 2)
    for s in (1, -1):  # Y-axis outer bosses
        r0, r1 = RING_OR - 0.7, RING_OR + 1.4
        r += cyl_axis(BOSS_R, min(s * r0, s * r1), max(s * r0, s * r1), "y")
    r -= cyl_axis(PIN_CLEAR_R, -40, 40, "x")     # screws go through into the motor mount
    for s in (1, -1):
        r0 = RING_IR + 0.8
        r -= cyl_axis(PIN_TAP_R, min(s * r0, s * 40), max(s * r0, s * 40), "y")
    return r


def servo_wall(frame):
    """Vertical wall the servo tabs screw onto."""
    w0, w1 = -5.5, -2.5                     # wall under the tabs
    wall = local_box(frame, (SV_TAB_U[0] - 2, SV_TAB_U[1] + 2), (-30, 13), (w0, w1))
    wall = wall ^ box(-60, 60, -60, 60, PLATE_Z + PLATE_T - 0.01, SHAFT_Z + SV_BODY_V + 4)
    wall -= local_box(frame, (SV_BODY_U[0] - 0.3, SV_BODY_U[1] + 0.3),
                      (-SV_BODY_V - 0.3, SV_BODY_V + 0.3), (w0 - 1, w1 + 1))
    for u in SV_HOLE_U:
        wall -= local_cyl_w(frame, PIN_TAP_R, u, w0 - 1, w1 + 1)
    return wall


FOOT_T = 2.5
def foot_holes(frame):
    """One M2 hole at each end of the bracket foot, kept inside the tube."""
    pts = []
    for end, step in ((SV_TAB_U[0] - 2.5, -1), (SV_TAB_U[1] + 2.5, 1)):
        best = None
        for du in np.arange(0, 6, 0.5):          # walk back towards the servo if needed
            for w in (-9.0, -11.0, -7.5):
                u = end - step * du
                p = frame(u, 0, w)
                if np.hypot(p[0], p[1]) < PLATE_R - 3.5:
                    best = (p[0], p[1])
                    break
            if best:
                break
        pts.append(best)
    return pts


def servo_bracket(frame):
    """Separate printed bracket: foot that sits on the plate + the servo wall."""
    z0 = PLATE_Z + PLATE_T
    foot = local_box(frame, (SV_TAB_U[0] - 5, SV_TAB_U[1] + 5), (-30, 0), (-13.0, 5.0))
    foot = foot ^ box(-60, 60, -60, 60, z0, z0 + FOOT_T)
    # keep the foot away from the servo body and horn
    foot -= local_box(frame, (SV_BODY_U[0] - 0.5, SV_BODY_U[1] + 0.5), (-SV_BODY_V - 0.5, 0),
                      (SV_BODY_W[0] - 1, SV_BODY_W[1] + 1))
    foot -= local_box(frame, (SV_TAB_U[0] - 3, SV_TAB_U[1] + 3), (-20, 0), (-2.5, 20))
    b = foot + servo_wall(frame).translate([0, 0, 0])
    for x, y in foot_holes(frame):
        b -= cyl_z(PIN_CLEAR_R, z0 - 1, z0 + FOOT_T + 1, x, y)
    b = b ^ cyl_z(PLATE_R - 0.3, -100, 100)
    return b


def base_plate():
    p = cyl_z(PLATE_R, PLATE_Z, PLATE_Z + PLATE_T)
    p += tube(PLATE_R - RIM_T, PLATE_R, PLATE_Z - RIM_H, PLATE_Z)
    post_w = 3.5
    for s in (1, -1):
        y0, y1 = sorted((s * POST_IN, s * (POST_IN + 6)))
        p += box(-post_w, post_w, y0, y1, -6, PLATE_Z + 0.01)
        p -= cyl_axis(PIN_CLEAR_R, y0 - 1, y1 + 1, "y")
    for f in SERVOS:
        for x, y in foot_holes(f):
            p -= cyl_z(PIN_TAP_R, PLATE_Z - 1, PLATE_Z + PLATE_T + 1, x, y)
    # pushrod pass-throughs + wire hole
    for x, y in (ROD_PITCH, ROD_YAW):
        p -= cyl_z(4.0, PLATE_Z - 1, PLATE_Z + PLATE_T + 1, x, y)
    p -= cyl_z(4.0, PLATE_Z - 1, PLATE_Z + PLATE_T + 1, -22, 14)
    return p


# ---------------- Reference geometry (not printed) ----------------
def servo_dummy(frame):
    b = local_box(frame, SV_BODY_U, (-SV_BODY_V, SV_BODY_V), SV_BODY_W)
    b += local_box(frame, SV_TAB_U, (-SV_BODY_V, SV_BODY_V), (-2.5, 0))
    horn = local_box(frame, (-HORN_L - 2.5, 3), (-3, 3), (SV_HORN_W - 1, SV_HORN_W + 1))
    return b, horn


def motor_dummy():
    return cyl_z(MOTOR_D / 2, -70 + MOUNT_TOP - 2, MOUNT_TOP - 2)


def rods():
    return [cyl_z(0.6, LUG_Z, SHAFT_Z, *p) for p in (ROD_PITCH, ROD_YAW)]


# ---------------- Checks ----------------
def tilt(m, ax, deg):
    return m.rotate([deg, 0, 0] if ax == "x" else [0, deg, 0])


def check(parts):
    mm, ring, plate = parts["motor_mount"], parts["gimbal_ring"], parts["base_plate"]
    bodies = [servo_dummy(f) for f in SERVOS]
    problems = []
    for a in (-10, 0, 10):
        for b in (-10, 0, 10):
            m = tilt(tilt(mm, "x", a), "y", b)
            r = tilt(ring, "y", b)
            for name, other in (("ring", r), ("plate", plate)):
                v = (m ^ other).volume()
                if v > 0.5:
                    problems.append(f"motor_mount vs {name} at pitch {a}, yaw {b}: {v:.1f} mm3")
            v = (r ^ plate).volume()
            if v > 0.5:
                problems.append(f"ring vs plate at yaw {b}: {v:.1f} mm3")
    for i, f in enumerate(SERVOS):
        h = bodies[i][1]
        for j, g in enumerate(SERVOS):
            v = (h ^ servo_bracket(g)).volume()
            if v > 0.1:
                problems.append(f"horn {i} vs bracket {j}: {v:.1f} mm3")
    v = (servo_bracket(SERVOS[0]) ^ servo_bracket(SERVOS[1])).volume()
    if v > 0.1:
        problems.append(f"brackets overlap: {v:.1f} mm3")
    (b1, h1), (b2, h2) = bodies
    for n, x, y in (("servo bodies", b1, b2), ("yaw horn vs pitch servo", h1, b2),
                    ("pitch horn vs yaw servo", h2, b1)):
        v = (x ^ y).volume()
        if v > 0.1:
            problems.append(f"{n}: {v:.1f} mm3")
    for i, (b, h) in enumerate(bodies):
        for n, m in (("body", b), ("horn", h)):
            out = (m - cyl_z(PLATE_R, -100, 100)).volume()
            if out > 0.1:
                problems.append(f"servo {i} {n} sticks out of the tube: {out:.1f} mm3")
        v = (b ^ (plate + servo_bracket(SERVOS[i]))).volume()
        if v > 0.1:
            problems.append(f"servo {i} body hits the plate: {v:.1f} mm3")
    return problems


# ---------------- Export ----------------
def to_trimesh(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts),
                           process=False)


def print_orient(name, m):
    """Rotate each part to a good print orientation and drop it on z=0."""
    if name == "base_plate":
        m = m.rotate([180, 0, 0])             # plate face on the bed, posts and rim up
    b = m.bounding_box()
    return m.translate([0, 0, -b[2]])


def render(parts, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    items = [(parts["base_plate"], "#9aa7b8", 0.55),
             (parts["servo_bracket_yaw"], "#7f8c9d", 0.9), (parts["servo_bracket_pitch"], "#7f8c9d", 0.9), (parts["gimbal_ring"], "#e0a030", 1),
             (parts["motor_mount"], "#3d7be0", 1), (motor_dummy(), "#555555", 0.35)]
    for f in SERVOS:
        b, h = servo_dummy(f)
        items += [(b, "#2b2b2b", 0.9), (h, "#ffffff", 1)]
    items += [(r, "#c0392b", 1) for r in rods()]

    fig = plt.figure(figsize=(12, 6), dpi=110)
    for k, (elev, azim, title) in enumerate(((22, -55, "Assembly"), (90, -90, "Top view"))):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        light = np.array([0.3, -0.4, 0.85]); light /= np.linalg.norm(light)
        for m, col, alpha in items:
            t = to_trimesh(m)
            tri = t.vertices[t.faces]
            shade = 0.45 + 0.55 * np.clip(t.face_normals @ light, 0, 1)
            rgb = np.array(matplotlib.colors.to_rgb(col))
            fc = np.clip(rgb[None, :] * shade[:, None], 0, 1)
            pc = Poly3DCollection(tri, facecolors=np.c_[fc, np.full(len(fc), alpha)], linewidths=0)
            ax.add_collection3d(pc)
        lim = 42
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-60, 45)
        ax.set_box_aspect((1, 1, 105 / 84))
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title); ax.set_axis_off()
    fig.tight_layout()
    fig.savefig(path, facecolor="white")


def render_parts(meshes, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    colors = {"motor_mount": "#3d7be0", "gimbal_ring": "#e0a030"}
    fig = plt.figure(figsize=(3 * len(meshes), 3.6), dpi=110)
    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    for i, (name, t) in enumerate(meshes.items()):
        ax = fig.add_subplot(1, len(meshes), i + 1, projection="3d")
        shade = 0.35 + 0.65 * np.clip(t.face_normals @ light, 0, 1)
        rgb = np.array(matplotlib.colors.to_rgb(colors.get(name, "#8794a6")))
        ax.add_collection3d(Poly3DCollection(t.vertices[t.faces],
                                             facecolors=np.clip(rgb * shade[:, None], 0, 1), linewidths=0))
        lo, hi = t.bounds; c = (lo + hi) / 2; r = (hi - lo).max() / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(28, -60); ax.set_axis_off()
        ax.set_title(f"{name}.stl\n(print orientation)", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, facecolor="white")


if __name__ == "__main__":
    parts = {"motor_mount": motor_mount(), "gimbal_ring": gimbal_ring(), "base_plate": base_plate(),
             "servo_bracket_yaw": servo_bracket(SERVO_YAW),
             "servo_bracket_pitch": servo_bracket(SERVO_PITCH)}
    issues = check(parts)
    print("Collision check:", "OK" if not issues else "")
    for i in issues:
        print("  -", i)
    meshes = {}
    for name, m in parts.items():
        t = meshes[name] = to_trimesh(print_orient(name, m))
        t.export(os.path.join(OUT, f"{name}.stl"))
        ext = t.bounds[1] - t.bounds[0]
        print(f"{name}.stl  watertight={t.is_watertight}  "
              f"size={ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm  vol={t.volume/1000:.1f} cm3")
    render(parts, os.path.join(OUT, "preview.png"))
    render_parts(meshes, os.path.join(OUT, "parts.png"))
    print("preview.png, parts.png written")
