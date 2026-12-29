# -*- coding: utf-8 -*-
"""
Created on Wed Feb 25 16:12:40 2026

@author: beauh
"""

# -*- coding: utf-8 -*-
"""
Rocket flight visualizer
CSV format: t, pitch, yaw, roll, x, y, z

- Uses intrinsic Yaw-Pitch-Roll order: Z-Y-X (Rotation.from_euler('ZYX', [yaw,pitch,roll]))
- Saves to a GIF (PillowWriter)
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from scipy.spatial.transform import Rotation


def load_flight_csv(csv_path: str, skip_header: bool = True, delimiter: str = ",", angles_in_degrees: bool = True):
    skip = 1 if skip_header else 0
    data = np.genfromtxt(csv_path, delimiter=delimiter, skip_header=skip)

    if data.ndim == 1:
        raise ValueError("CSV appears to contain only one row. Need multiple samples.")
    if data.shape[1] < 7:
        raise ValueError(f"CSV must have 7 columns: t,pitch,yaw,roll,x,y,z. Found {data.shape[1]}.")

    t = data[:, 0].astype(float)

    pitch = data[:, 1].astype(float)
    yaw   = data[:, 2].astype(float)
    roll  = data[:, 3].astype(float)

    x = data[:, 4].astype(float)
    y = data[:, 5].astype(float)
    z = data[:, 6].astype(float)

    if angles_in_degrees:
        pitch = np.deg2rad(pitch)
        yaw   = np.deg2rad(yaw)
        roll  = np.deg2rad(roll)

    # YPR order for 'ZYX'
    angles_rad_ypr = np.vstack((yaw, pitch, roll)).T
    positions = np.vstack((x, y, z)).T
    return t, angles_rad_ypr, positions


def get_rocket_wireframe(scale=1.0, n_theta=16, n_rings=7):
    """
    Replacement wireframe that shows a body-fixed vector triad (X, Y, Z).
    Keeps the same return shape as the previous function so it can be
    swapped in without changing call sites:

      tip:  (3,)                 -- small point near origin
      rings: (n_rings,n_theta,3) -- concentric small rings (visual base)
      fins: (4,3,3)              -- 4 triangles; first 3 are X,Y,Z arrowheads

    Visual intention:
      - X axis: arrow pointing +X (red)
      - Y axis: arrow pointing +Y (green)
      - Z axis: arrow pointing +Z (blue)
    The 'scale' argument scales the axes length and the ring sizes.
    """
    # Tip: small point slightly forward on +Z (acts like a nose marker)
    tip = np.array([0.0, 0.0, 0.06]) * scale

    # Rings: small concentric rings in the XY plane centered at origin.
    # Keep n_rings and n_theta to match calling code expectations.
    r_base = 0.04 * scale
    ring_spacings = np.linspace(0.0, 0.08 * scale, n_rings)  # small stack on Z to give depth
    theta = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)
    ct, st = np.cos(theta), np.sin(theta)

    rings = []
    for i, rz in enumerate(ring_spacings):
        r = (r_base * (0.5 + 0.5 * (i / max(1, n_rings - 1))))  # gradually larger rings
        ring = np.stack([r * ct, r * st, np.full_like(ct, -rz)], axis=1)  # put rings slightly below origin
        rings.append(ring)
    rings = np.stack(rings, axis=0)  # shape (n_rings, n_theta, 3)

    # Fins: use 4 small triangles as arrowheads.
    # We'll make first 3 correspond to +X, +Y, +Z axes; the 4th is a small marker.
    fins = []
    arrow_len = 1.5 * scale
    shaft_radius = 0.01 * scale
    head_width = 0.05 * scale
    # X axis arrow (points along +X)
    p0 = np.array([0.0, 0.0, 0.0])
    tip_x = np.array([arrow_len, 0.0, 0.0])
    fins.append(np.vstack([
        p0 + np.array([shaft_radius, -head_width/2, 0.0]),
        tip_x + np.array([0.0, 0.0, 0.0]),
        p0 + np.array([shaft_radius, head_width/2, 0.0])
    ]))
    # Y axis arrow (points along +Y)
    tip_y = np.array([0.0, arrow_len, 0.0])
    fins.append(np.vstack([
        p0 + np.array([-head_width/2, shaft_radius, 0.0]),
        tip_y + np.array([0.0, 0.0, 0.0]),
        p0 + np.array([ head_width/2, shaft_radius, 0.0])
    ]))
    # Z axis arrow (points along +Z)
    tip_z = np.array([0.0, 0.0, 2.0])
    fins.append(np.vstack([
        p0 + np.array([-head_width/2, 0.0, shaft_radius]),
        tip_z + np.array([0.0, 0.0, 0.0]),
        p0 + np.array([ head_width/2, 0.0, shaft_radius])
    ]))
    # 4th small triangle marker (tiny triangle near origin for visual balance)
    fins.append(np.vstack([
        np.array([0.0, -shaft_radius, -shaft_radius]),
        np.array([0.0,  shaft_radius, -shaft_radius]),
        np.array([shaft_radius, 0.0, -shaft_radius])
    ]))

    fins = np.stack(fins, axis=0)  # shape (4,3,3)

    return tip, rings, fins


def animate_from_csv(
    csv_path: str,
    out_gif: str = "rocket_flight.gif",
    data_hz: int = 200,
    playback_fps: int = 30,
    rocket_scale: float = 2.0,
    trail_length: int = 120,
    skip_header: bool = True,
    delimiter: str = ",",
    angles_in_degrees: bool = True,
):
    t, angles_rad_ypr, positions = load_flight_csv(
        csv_path, skip_header=skip_header, delimiter=delimiter, angles_in_degrees=angles_in_degrees
    )

    # Downsample 200 Hz -> playback_fps
    stride = max(1, int(round(data_hz / playback_fps)))
    t = t[::stride]
    angles_rad_ypr = angles_rad_ypr[::stride]
    positions = positions[::stride]

    if len(positions) < 2:
        raise ValueError("Not enough frames after downsampling. Lower playback_fps or check your CSV length.")

    fig = plt.figure(figsize=(10, 9), dpi=110)
    ax = fig.add_subplot(111, projection="3d")

    tip_b, rings_b, fins_b = get_rocket_wireframe(scale=rocket_scale, n_theta=16, n_rings=7)

    # Artists
    trail, = ax.plot([], [], [], lw=1.4, alpha=0.7)
    nose,  = ax.plot([], [], [], "o", ms=6, color="gold", zorder=10)

    ring_lines = [ax.plot([], [], [], lw=1.2)[0] for _ in range(rings_b.shape[0])]
    long_idx = [0, 4, 8, 12] if rings_b.shape[1] >= 16 else [0, rings_b.shape[1]//4, rings_b.shape[1]//2]
    long_lines = [ax.plot([], [], [], lw=1.0)[0] for _ in long_idx]
    fin_lines  = [ax.plot([], [], [], lw=1.0)[0] for _ in range(fins_b.shape[0])]
    centerline, = ax.plot([], [], [], lw=1.0, alpha=0.8)

    trail_x, trail_y, trail_z = [], [], []

    # Limits
    xyz = positions
    pad = 0.2
    mins = xyz.min(axis=0)
    maxs = xyz.max(axis=0)
    span = np.maximum(maxs - mins, 1e-6)
    ax.set_xlim(mins[0] - pad*span[0], maxs[0] + pad*span[0])
    ax.set_ylim(mins[1] - pad*span[1], maxs[1] + pad*span[1])
    ax.set_zlim(mins[2] - pad*span[2], maxs[2] + pad*span[2])

    try:
        ax.set_box_aspect([1, 1, 1])
    except Exception:
        pass

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("Rocket Flight Animation (Yaw-Pitch-Roll)")
    ax.view_init(elev=18, azim=135)

    def init():
        trail.set_data([], []); trail.set_3d_properties([])
        nose.set_data([], []);  nose.set_3d_properties([])
        for ln in ring_lines + long_lines + fin_lines:
            ln.set_data([], []); ln.set_3d_properties([])
        centerline.set_data([], []); centerline.set_3d_properties([])
        return [trail, nose, centerline, *ring_lines, *long_lines, *fin_lines]

    def update(frame):
        pos = positions[frame]
        yaw, pitch, roll = angles_rad_ypr[frame]

        rot = Rotation.from_euler("ZYX", [yaw, pitch, roll], degrees=False)

        tip_w = rot.apply(tip_b) + pos
        rings_w = rot.apply(rings_b.reshape(-1, 3)).reshape(rings_b.shape) + pos
        fins_w = rot.apply(fins_b.reshape(-1, 3)).reshape(fins_b.shape) + pos

        nose.set_data([tip_w[0]], [tip_w[1]])
        nose.set_3d_properties([tip_w[2]])

        for i, ln in enumerate(ring_lines):
            ring = rings_w[i]
            ring_closed = np.vstack([ring, ring[0]])
            ln.set_data(ring_closed[:, 0], ring_closed[:, 1])
            ln.set_3d_properties(ring_closed[:, 2])

        for ln, idx in zip(long_lines, long_idx):
            pts = rings_w[:, idx, :]
            ln.set_data(pts[:, 0], pts[:, 1])
            ln.set_3d_properties(pts[:, 2])

        for i, ln in enumerate(fin_lines):
            tri = fins_w[i]
            tri_closed = np.vstack([tri, tri[0]])
            ln.set_data(tri_closed[:, 0], tri_closed[:, 1])
            ln.set_3d_properties(tri_closed[:, 2])

        base_center = pos + rot.apply(np.array([0.0, 0.0, rings_b[-1, 0, 2]]))
        cl = np.vstack([tip_w, base_center])
        centerline.set_data(cl[:, 0], cl[:, 1])
        centerline.set_3d_properties(cl[:, 2])

        trail_x.append(pos[0]); trail_y.append(pos[1]); trail_z.append(pos[2])
        if len(trail_x) > trail_length:
            trail_x.pop(0); trail_y.pop(0); trail_z.pop(0)
        trail.set_data(trail_x, trail_y)
        trail.set_3d_properties(trail_z)

        # Helps PillowWriter reliably grab frames in some environments
        fig.canvas.draw_idle()

        return [trail, nose, centerline, *ring_lines, *long_lines, *fin_lines]

    anim = FuncAnimation(
        fig,
        update,
        frames=len(positions),
        init_func=init,
        interval=int(round(1000 / playback_fps)),
        blit=False,
    )

    anim.save(out_gif, writer=PillowWriter(fps=playback_fps))
    plt.show()
    
def animate_from_csv_with_waypoint(
    csv_path: str,
    waypoint: np.ndarray,  # <-- NEW PARAM (x, y, z)
    out_gif: str = "rocket_flight.gif",
    data_hz: int = 200,
    playback_fps: int = 30,
    rocket_scale: float = 2.0,
    trail_length: int = 120,
    skip_header: bool = True,
    delimiter: str = ",",
    angles_in_degrees: bool = True,
):
    t, angles_rad_ypr, positions = load_flight_csv(
        csv_path, skip_header=skip_header, delimiter=delimiter, angles_in_degrees=angles_in_degrees
    )

    stride = max(1, int(round(data_hz / playback_fps)))
    t = t[::stride]
    angles_rad_ypr = angles_rad_ypr[::stride]
    positions = positions[::stride]

    if len(positions) < 2:
        raise ValueError("Not enough frames after downsampling.")

    fig = plt.figure(figsize=(10, 9), dpi=110)
    ax = fig.add_subplot(111, projection="3d")

    tip_b, rings_b, fins_b = get_rocket_wireframe(scale=rocket_scale, n_theta=16, n_rings=7)

    # Artists
    trail, = ax.plot([], [], [], lw=1.4, alpha=0.7)
    nose,  = ax.plot([], [], [], "o", ms=6, color="gold", zorder=10)

    # 🔴 Waypoint marker (static)
    waypoint_plot, = ax.plot(
        [waypoint[0]], [waypoint[1]], [waypoint[2]],
        "ro", ms=8, label="Waypoint"
    )

    ring_lines = [ax.plot([], [], [], lw=1.2)[0] for _ in range(rings_b.shape[0])]
    long_idx = [0, 4, 8, 12] if rings_b.shape[1] >= 16 else [0, rings_b.shape[1]//4, rings_b.shape[1]//2]
    long_lines = [ax.plot([], [], [], lw=1.0)[0] for _ in long_idx]
    fin_lines  = [ax.plot([], [], [], lw=1.0)[0] for _ in range(fins_b.shape[0])]
    centerline, = ax.plot([], [], [], lw=1.0, alpha=0.8)

    trail_x, trail_y, trail_z = [], [], []

    # 🔴 Include waypoint in bounds
    xyz = np.vstack([positions, waypoint.reshape(1, 3)])
    pad = 0.2
    mins = xyz.min(axis=0)
    maxs = xyz.max(axis=0)
    span = np.maximum(maxs - mins, 1e-6)

    ax.set_xlim(mins[0] - pad*span[0], maxs[0] + pad*span[0])
    ax.set_ylim(mins[1] - pad*span[1], maxs[1] + pad*span[1])
    ax.set_zlim(mins[2] - pad*span[2], maxs[2] + pad*span[2])

    try:
        ax.set_box_aspect([1, 1, 1])
    except Exception:
        pass

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("Rocket Flight Animation (Yaw-Pitch-Roll)")
    ax.view_init(elev=18, azim=135)

    def init():
        trail.set_data([], []); trail.set_3d_properties([])
        nose.set_data([], []);  nose.set_3d_properties([])
        for ln in ring_lines + long_lines + fin_lines:
            ln.set_data([], []); ln.set_3d_properties([])
        centerline.set_data([], []); centerline.set_3d_properties([])
        return [trail, nose, centerline, waypoint_plot, *ring_lines, *long_lines, *fin_lines]

    def update(frame):
        pos = positions[frame]
        yaw, pitch, roll = angles_rad_ypr[frame]

        rot = Rotation.from_euler("ZYX", [yaw, pitch, roll], degrees=False)

        tip_w = rot.apply(tip_b) + pos
        rings_w = rot.apply(rings_b.reshape(-1, 3)).reshape(rings_b.shape) + pos
        fins_w = rot.apply(fins_b.reshape(-1, 3)).reshape(fins_b.shape) + pos

        nose.set_data([tip_w[0]], [tip_w[1]])
        nose.set_3d_properties([tip_w[2]])

        for i, ln in enumerate(ring_lines):
            ring = rings_w[i]
            ring_closed = np.vstack([ring, ring[0]])
            ln.set_data(ring_closed[:, 0], ring_closed[:, 1])
            ln.set_3d_properties(ring_closed[:, 2])

        for ln, idx in zip(long_lines, long_idx):
            pts = rings_w[:, idx, :]
            ln.set_data(pts[:, 0], pts[:, 1])
            ln.set_3d_properties(pts[:, 2])

        for i, ln in enumerate(fin_lines):
            tri = fins_w[i]
            tri_closed = np.vstack([tri, tri[0]])
            ln.set_data(tri_closed[:, 0], tri_closed[:, 1])
            ln.set_3d_properties(tri_closed[:, 2])

        base_center = pos + rot.apply(np.array([0.0, 0.0, rings_b[-1, 0, 2]]))
        cl = np.vstack([tip_w, base_center])
        centerline.set_data(cl[:, 0], cl[:, 1])
        centerline.set_3d_properties(cl[:, 2])

        trail_x.append(pos[0]); trail_y.append(pos[1]); trail_z.append(pos[2])
        if len(trail_x) > trail_length:
            trail_x.pop(0); trail_y.pop(0); trail_z.pop(0)
        trail.set_data(trail_x, trail_y)
        trail.set_3d_properties(trail_z)

        fig.canvas.draw_idle()

        return [trail, nose, centerline, waypoint_plot, *ring_lines, *long_lines, *fin_lines]

    anim = FuncAnimation(
        fig,
        update,
        frames=len(positions),
        init_func=init,
        interval=int(round(1000 / playback_fps)),
        blit=False,
    )

    anim.save(out_gif, writer=PillowWriter(fps=playback_fps))
    plt.legend()
    plt.show()    


def save_projection_gifs_with_triad(
    csv_path: str,
    out_xy: str = "flight_xy.gif",
    out_xz: str = "flight_xz.gif",
    out_yz: str = "flight_yz.gif",
    data_hz: int = 200,
    playback_fps: int = 30,
    trail_length: int = 300,
    triad_scale: float = 1.0,
    triad_stride: int = 5,              # draw triad every N frames (keeps gifs readable)
    skip_header: bool = True,
    delimiter: str = ",",
    angles_in_degrees: bool = True,
):
    """
    Saves 3 GIFs of the trajectory projected onto XY, XZ, YZ planes,
    and overlays the body triad projected into the same plane.

    Uses intrinsic yaw-pitch-roll: Rotation.from_euler('ZYX', [yaw,pitch,roll])
    Requires your get_rocket_wireframe(...) to return (tip, rings, fins) where
    fins[0:3] are the axis arrowhead triangles for X,Y,Z (as in your function).
    """

    # Load CSV: t, pitch, yaw, roll, x, y, z
    t, angles_rad_ypr, positions = load_flight_csv(
        csv_path,
        skip_header=skip_header,
        delimiter=delimiter,
        angles_in_degrees=angles_in_degrees,
    )

    # Downsample 200 Hz -> playback_fps for GIF sanity
    stride = max(1, int(round(data_hz / playback_fps)))
    t = t[::stride]
    angles_rad_ypr = angles_rad_ypr[::stride]
    positions = positions[::stride]

    if len(positions) < 2:
        raise ValueError("Not enough samples after downsampling. Lower playback_fps or check CSV length.")

    # Body triad geometry (body frame)
    tip_b, rings_b, fins_b = get_rocket_wireframe(scale=triad_scale, n_theta=16, n_rings=7)

    # Define the axis vectors in body frame (use same lengths as your triad intent)
    # We'll draw shafts as simple lines: origin -> axis tip.
    origin_b = np.array([0.0, 0.0, 0.0])
    x_tip_b = np.array([1.5 * triad_scale, 0.0, 0.0])
    y_tip_b = np.array([0.0, 1.5 * triad_scale, 0.0])
    z_tip_b = np.array([0.0, 0.0, 1.5 * triad_scale])

    # Helper: project 3D points into desired 2D plane
    def project(points_3d, plane: str):
        # points_3d: (...,3)
        if plane == "xy":
            return points_3d[..., 0], points_3d[..., 1]
        if plane == "xz":
            return points_3d[..., 0], points_3d[..., 2]
        if plane == "yz":
            return points_3d[..., 1], points_3d[..., 2]
        raise ValueError("plane must be one of: 'xy', 'xz', 'yz'")

    # Helper: build a 2D animation for a given plane
    def make_plane_gif(plane: str, out_path: str, xlabel: str, ylabel: str, title: str):
        fig, ax = plt.subplots(figsize=(8, 8), dpi=120)

        # Choose A,B for the path
        A, B = project(positions, plane)

        # Limits with padding
        pad = 0.10
        a_min, a_max = np.min(A), np.max(A)
        b_min, b_max = np.min(B), np.max(B)
        da = (a_max - a_min) if (a_max > a_min) else 1.0
        db = (b_max - b_min) if (b_max > b_min) else 1.0

        ax.set_xlim(a_min - pad*da, a_max + pad*da)
        ax.set_ylim(b_min - pad*db, b_max + pad*db)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.grid(True, alpha=0.3)

        # Path artists
        trail_line, = ax.plot([], [], lw=1.6, alpha=0.8)
        point, = ax.plot([], [], "o", ms=6)

        # Triad artists (shafts + arrowhead triangles)
        x_line, = ax.plot([], [], lw=2.0, color="red")
        y_line, = ax.plot([], [], lw=2.0, color="green")
        z_line, = ax.plot([], [], lw=2.0, color="blue")

        x_head, = ax.plot([], [], lw=1.5, color="red")
        y_head, = ax.plot([], [], lw=1.5, color="green")
        z_head, = ax.plot([], [], lw=1.5, color="blue")

        trail_a, trail_b = [], []

        def init():
            trail_line.set_data([], [])
            point.set_data([], [])
            for ln in (x_line, y_line, z_line, x_head, y_head, z_head):
                ln.set_data([], [])
            return trail_line, point, x_line, y_line, z_line, x_head, y_head, z_head

        def update(i):
            # Update trail + point
            trail_a.append(A[i])
            trail_b.append(B[i])
            if len(trail_a) > trail_length:
                trail_a.pop(0)
                trail_b.pop(0)

            trail_line.set_data(trail_a, trail_b)
            point.set_data([A[i]], [B[i]])

            # Update triad occasionally (less visual clutter)
            if (i % triad_stride) == 0 or i == len(positions) - 1:
                pos = positions[i]
                yaw, pitch, roll = angles_rad_ypr[i]
                rot = Rotation.from_euler("ZYX", [yaw, pitch, roll], degrees=False)

                # Shaft endpoints in world frame
                o_w  = pos + rot.apply(origin_b)
                x_w  = pos + rot.apply(x_tip_b)
                y_w  = pos + rot.apply(y_tip_b)
                z_w  = pos + rot.apply(z_tip_b)

                ox, oy = project(o_w, plane)
                xx, xy = project(x_w, plane)
                yx, yy = project(y_w, plane)
                zx, zy = project(z_w, plane)

                x_line.set_data([ox, xx], [oy, xy])
                y_line.set_data([ox, yx], [oy, yy])
                z_line.set_data([ox, zx], [oy, zy])

                # Arrowhead triangles from your wireframe function:
                # fins_b[0] = X head tri, fins_b[1] = Y head tri, fins_b[2] = Z head tri
                def set_head(line_obj, tri_b):
                    tri_w = pos + rot.apply(tri_b)  # (3,3)
                    tx, ty = project(tri_w, plane)
                    # close triangle
                    tx = np.append(tx, tx[0])
                    ty = np.append(ty, ty[0])
                    line_obj.set_data(tx, ty)

                if fins_b.shape[0] >= 3:
                    set_head(x_head, fins_b[0])
                    set_head(y_head, fins_b[1])
                    set_head(z_head, fins_b[2])

            return trail_line, point, x_line, y_line, z_line, x_head, y_head, z_head

        anim = FuncAnimation(
            fig,
            update,
            frames=len(positions),
            init_func=init,
            interval=int(round(1000 / playback_fps)),
            blit=True,
        )

        anim.save(out_path, writer=PillowWriter(fps=playback_fps))
        plt.close(fig)

    # Build all three
    make_plane_gif("xy", out_xy, "X (m)", "Y (m)", "Flight Path + Body Triad (XY Projection)")
    make_plane_gif("xz", out_xz, "X (m)", "Z (m)", "Flight Path + Body Triad (XZ Projection)")
    make_plane_gif("yz", out_yz, "Y (m)", "Z (m)", "Flight Path + Body Triad (YZ Projection)")

    print(f"Saved:\n  {out_xy}\n  {out_xz}\n  {out_yz}")

if __name__ == "__main__":
    #animate_from_csv(csv_path="dataforvis.csv", out_gif="rocket_flight.gif", data_hz=200, playback_fps=30, rocket_scale=2.0, trail_length=120, skip_header=True, delimiter=",", angles_in_degrees=True,)
    
    save_projection_gifs_with_triad(csv_path="dataforvis.csv", out_xy="flight_xy.gif", out_xz="flight_xz.gif", out_yz="flight_yz.gif", data_hz=200, playback_fps=30, trail_length=300, triad_scale=5.0, triad_stride=1, skip_header=True, delimiter=",", angles_in_degrees=True,)
    
    #targetPoint = np.array([20.0, 20.0, 200.0])

    # animate_from_csv_with_waypoint(
    #     csv_path="dataforvis.csv",
    #     waypoint=targetPoint,   # must match parameter name
    #     out_gif="rocket_flight.gif",
    #     data_hz=200,
    #     playback_fps=30,
    #     rocket_scale=2.0,
    #     trail_length=120,
    #     skip_header=True,
    #     delimiter=",",
    #     angles_in_degrees=True,
    # )