import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

# ============================================================
# USER SETTINGS
# ============================================================
CSV_PATH = "dataforvis.csv"
DELIMITER = ","
SKIP_HEADER = True
ANGLES_IN_DEGREES = True

SAVE_GIF = True
GIF_NAME = "flight4-ideal.gif"

# Playback speed:
# 1.0 = real time
# 2.0 = twice as fast
# 0.5 = half speed
PLAYBACK_SPEED = 0.8

# Maximum GIF fps to avoid huge files / long save times
MAX_GIF_FPS = 30

# Optional frame skipping override.
# Set to None to choose automatically.
FRAME_STEP = None

# Length of attitude/body-axis marker
BODY_AXIS_LENGTH = 10.0

# Trail length in displayed frames
TRAIL_LENGTH = 100

# Optional waypoint
SHOW_WAYPOINT = False
WAYPOINT = (17.0, 20.0, 200.0)

# ============================================================
# ROTATION HELPERS
# Assumes:
#   pitch = rotation about y
#   yaw   = rotation about z
#   roll  = rotation about x
# Applied in ZYX order:
#   R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
# ============================================================
def rot_x(phi):
    c, s = np.cos(phi), np.sin(phi)
    return np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s, c]
    ])

def rot_y(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])

def rot_z(psi):
    c, s = np.cos(psi), np.sin(psi)
    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])

def euler_to_rotation_matrix(pitch, yaw, roll):
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)

# ============================================================
# EQUAL AXIS SCALING
# ============================================================
def set_axes_equal(ax, x, y, z, waypoint=None):
    x_vals = np.asarray(x, dtype=float)
    y_vals = np.asarray(y, dtype=float)
    z_vals = np.asarray(z, dtype=float)

    if waypoint is not None:
        wx, wy, wz = waypoint
        x_vals = np.append(x_vals, wx)
        y_vals = np.append(y_vals, wy)
        z_vals = np.append(z_vals, wz)

    x_min, x_max = np.min(x_vals), np.max(x_vals)
    y_min, y_max = np.min(y_vals), np.max(y_vals)
    z_min, z_max = np.min(z_vals), np.max(z_vals)

    x_mid = 0.5 * (x_min + x_max)
    y_mid = 0.5 * (y_min + y_max)
    z_mid = 0.5 * (z_min + z_max)

    x_range = x_max - x_min
    y_range = y_max - y_min
    z_range = z_max - z_min

    max_range = max(x_range, y_range, z_range)
    if max_range <= 0:
        max_range = 1.0

    half = 0.5 * max_range

    ax.set_xlim(x_mid - half, x_mid + half)
    ax.set_ylim(y_mid - half, y_mid + half)
    ax.set_zlim(z_mid - half, z_mid + half)

# ============================================================
# LOAD DATA
# ============================================================
if SKIP_HEADER:
    df = pd.read_csv(CSV_PATH, delimiter=DELIMITER, header=None)
    df.columns = ["t", "pitch", "yaw", "roll", "x", "y", "z"]
else:
    df = pd.read_csv(CSV_PATH, delimiter=DELIMITER)
    df.columns = ["t", "pitch", "yaw", "roll", "x", "y", "z"]

t = df["t"].to_numpy(dtype=float)
pitch = df["pitch"].to_numpy(dtype=float)
yaw = df["yaw"].to_numpy(dtype=float)
roll = df["roll"].to_numpy(dtype=float)
x = df["x"].to_numpy(dtype=float)
y = df["y"].to_numpy(dtype=float)
z = df["z"].to_numpy(dtype=float)

if ANGLES_IN_DEGREES:
    pitch = np.deg2rad(pitch)
    yaw = np.deg2rad(yaw)
    roll = np.deg2rad(roll)

positions = np.column_stack((x, y, z))

# ============================================================
# TIME / FPS LOGIC
# ============================================================
if len(t) < 2:
    raise ValueError("CSV must contain at least two rows.")

dt = np.diff(t)
valid_dt = dt[dt > 0]
if len(valid_dt) == 0:
    raise ValueError("Time column must be strictly increasing for animation timing.")

median_dt = np.median(valid_dt)
data_fps = 1.0 / median_dt

if FRAME_STEP is None:
    target_fps = min(data_fps * PLAYBACK_SPEED, MAX_GIF_FPS)
    FRAME_STEP = max(1, int(np.round((data_fps * PLAYBACK_SPEED) / target_fps)))
else:
    FRAME_STEP = max(1, int(FRAME_STEP))

display_indices = np.arange(0, len(df), FRAME_STEP)

actual_fps = (data_fps * PLAYBACK_SPEED) / FRAME_STEP
actual_fps = min(actual_fps, MAX_GIF_FPS)
if actual_fps <= 0:
    actual_fps = 1

interval_ms = 1000.0 / actual_fps

print(f"Detected data rate: {data_fps:.2f} Hz")
print(f"Playback speed: {PLAYBACK_SPEED:.2f}x")
print(f"Frame step: {FRAME_STEP}")
print(f"Output FPS: {actual_fps:.2f}")
print(f"Displayed frames: {len(display_indices)} / {len(df)}")

# ============================================================
# FIGURE SETUP
# ============================================================
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")

ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Flight Path Animation")

waypoint_for_scaling = WAYPOINT if SHOW_WAYPOINT else None
set_axes_equal(ax, x, y, z, waypoint=waypoint_for_scaling)

# Full path
ax.plot(x, y, z, linewidth=1, alpha=0.3, label="Full Path")

# Optional waypoint
if SHOW_WAYPOINT:
    ax.scatter(
        [WAYPOINT[0]],
        [WAYPOINT[1]],
        [WAYPOINT[2]],
        s=60,
        marker="x",
        label="Waypoint"
    )

# Animated artists
trail_line, = ax.plot([], [], [], linewidth=2, label="Trail")
point, = ax.plot([], [], [], marker="o", markersize=6, linestyle="None", label="Vehicle")

body_x_line, = ax.plot([], [], [], linewidth=2, label="Body X")
body_y_line, = ax.plot([], [], [], linewidth=2, label="Body Y")
body_z_line, = ax.plot([], [], [], linewidth=2, label="Body Z")

time_text = ax.text2D(0.02, 0.95, "", transform=ax.transAxes)

ax.legend()

# ============================================================
# ANIMATION FUNCTIONS
# ============================================================
def init():
    trail_line.set_data([], [])
    trail_line.set_3d_properties([])

    point.set_data([], [])
    point.set_3d_properties([])

    for line in (body_x_line, body_y_line, body_z_line):
        line.set_data([], [])
        line.set_3d_properties([])

    time_text.set_text("")
    return trail_line, point, body_x_line, body_y_line, body_z_line, time_text

def update(frame_number):
    i = display_indices[frame_number]

    px, py, pz = positions[i]

    start_frame = max(0, frame_number - TRAIL_LENGTH)
    idx_trail = display_indices[start_frame:frame_number + 1]

    trail_line.set_data(x[idx_trail], y[idx_trail])
    trail_line.set_3d_properties(z[idx_trail])

    point.set_data([px], [py])
    point.set_3d_properties([pz])

    R = euler_to_rotation_matrix(pitch[i], yaw[i], roll[i])

    ex = R @ np.array([BODY_AXIS_LENGTH, 0, 0])
    ey = R @ np.array([0, BODY_AXIS_LENGTH, 0])
    ez = R @ np.array([0, 0, BODY_AXIS_LENGTH])

    body_x_line.set_data([px, px + ex[0]], [py, py + ex[1]])
    body_x_line.set_3d_properties([pz, pz + ex[2]])

    body_y_line.set_data([px, px + ey[0]], [py, py + ey[1]])
    body_y_line.set_3d_properties([pz, pz + ey[2]])

    body_z_line.set_data([px, px + ez[0]], [py, py + ez[1]])
    body_z_line.set_3d_properties([pz, pz + ez[2]])

    time_text.set_text(f"t = {t[i]:.3f} s")

    return trail_line, point, body_x_line, body_y_line, body_z_line, time_text

ani = FuncAnimation(
    fig,
    update,
    frames=len(display_indices),
    init_func=init,
    interval=interval_ms,
    blit=False
)

# ============================================================
# SAVE OR SHOW
# ============================================================
if SAVE_GIF:
    try:
        print("Saving GIF...")
        writer = PillowWriter(fps=actual_fps)
        ani.save(GIF_NAME, writer=writer)
        print(f"Saved GIF to {GIF_NAME}")
        plt.close(fig)
    except Exception as e:
        print(f"Could not save GIF: {e}")
else:
    plt.show()