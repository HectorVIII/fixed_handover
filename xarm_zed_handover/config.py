# config.py
import numpy as np

# ======== 小工具：把 [x,y,z,roll,pitch,yaw] 变成 dict ========
def pose_from_list(lst):
    return dict(
        x=lst[0],
        y=lst[1],
        z=lst[2],
        roll=lst[3],
        pitch=lst[4],
        yaw=lst[5],
    )

# ================= xArm Basic Parameters =================
ROBOT_IP = "192.168.1.225"

MOVE_SPEED = 240
MOVE_ACC = 6000
CLOSE_APPROACH_SPEED = 120  # slower speed for close approach
CLOSE_APPROACH_ACC = 4000
GRIPPER_SPEED = 1500
OPEN_POS = 850    # 85mm
CLOSE_POS = 50

# Poses (mm/deg) ------------------------------------------
# 来自 uFactory Studio 或你手动记录的姿态（[x, y, z, roll, pitch, yaw]）
P0_LIST = [366.1,-8.6,48.8,-179.8,1.4,-0.4]          # above tool, ready to grip, avoid shelf collision
P1_LIST = [366.1, -8.6, 21.7, -179.8, 1.4, -0.4]        # grip tool
P2_LIST = [7.5,520.3,287.3,-109.6,35.1,58.3]
P0 = pose_from_list(P0_LIST)
P1 = pose_from_list(P1_LIST)
P2 = pose_from_list(P2_LIST)

# P0 = dict(x=366.7, y=66.1, z=70.1, roll=178.6, pitch=-1.6, yaw=2)
# P1 = dict(x=366.7, y=66.1, z=24.2,  roll=178.6, pitch=-1.6, yaw=2)

#P2_ORI = dict(roll=177.0, pitch=-8.7, yaw=96.4)  # P2 is detected position by camera, orientation fixed

SAFE_Z_MIN, SAFE_Z_MAX = 0.0, 600.0
APPROACH_Z_UP = 50.0    # approach height before/after P2

# ================= Calibration Extrinsics (m) =================
R_cb = np.array([
    [-0.15403992, -0.35803142,  0.92091542],
    [ 0.98670485, -0.00685953,  0.16237758],
    [-0.05181922,  0.93368434,  0.35432798]
])

t_cb = np.array([1.01636897, 0.73143413, 0.40464918])
# RMSE = 306.59 mm

"""
# Old extrinsics (kept as comment for record)
R_cb = np.array([
    [ 0.00671984, -0.36547256,  0.93079786],
    [ 0.99966612, -0.02076919, -0.01537194],
    [ 0.02494994,  0.93059037,  0.36521097]
])  # Rotation from camera to base

t_cb = np.array([1.44587977, 0.37286003, 0.32676220])   # Translation from camera to base
"""

# ================= Left Hand Detection Parameters =================
CONF_THR = 0.60          # Confidence threshold
EMA_ALPHA = 0.7          # Smoothing factor
POS_TOL = 0.012          # Stability threshold (meter)
STABLE_FRAMES_REQUIRED = 120  # Consecutive stable frames

# ================= Pull-and-Release Detection Parameters  =================
FT_FORCE_RELEASE_N = 7.0     # N: Force threshold to trigger release
CHECK_PERIOD = 0.03          # seconds
DEBOUNCE_COUNT = 4           # number of consecutive triggers to confirm
ALLOW_TRIGGER_AFTER = 0.5    # seconds to wait before allowing trigger

