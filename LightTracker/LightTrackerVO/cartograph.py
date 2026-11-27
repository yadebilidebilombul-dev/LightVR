import cv2
import numpy as np
import socket
import json
import threading
import time
import math


# ============================================================
# CONFIG
# ============================================================

CAMERA_ID = 0

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 60

# Physical ArUco marker size
MARKER_SIZE_M = 0.180

# Only these marker IDs are used
VALID_IDS = {0, 1, 2, 3}

# Android IMU UDP
IMU_IP = "0.0.0.0"
IMU_PORT = 5055

# Camera calibration
CALIB_FILE = "camera_params_FHD.npz"

# ArUco dictionary
ARUCO_DICT = cv2.aruco.DICT_4X4_50

# Marker distance limits
MIN_DISTANCE_M = 0.15
MAX_DISTANCE_M = 10.0

# Map smoothing
MAP_ALPHA = 0.08


# ============================================================
# GLOBAL IMU STATE
# ============================================================

imu_lock = threading.Lock()

latest_rot = None
latest_imu_time = 0.0

# Absolute continuously-unwrapped angle
camera_yaw = 0.0

# Previous raw yaw
previous_yaw = None

# Initial raw yaw
yaw_zero = None


# ============================================================
# GLOBAL MAP
# ============================================================

map_lock = threading.Lock()

# {
#     marker_id: {
#         "position": np.array([x, z]),
#         "samples": int
#     }
# }
marker_map = {}


# ============================================================
# LOAD CAMERA CALIBRATION
# ============================================================

print("[INFO] Loading camera calibration:", CALIB_FILE)

calib = np.load(CALIB_FILE)

camera_matrix = calib["camera_matrix"]
dist_coeffs = calib["dist_coeffs"]

print("[INFO] Camera matrix:")
print(camera_matrix)

print("[INFO] Distortion:")
print(dist_coeffs)


# ============================================================
# ARUCO SETUP
# ============================================================

aruco_dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)

try:
    aruco_parameters = cv2.aruco.DetectorParameters()

    aruco_detector = cv2.aruco.ArucoDetector(
        aruco_dictionary,
        aruco_parameters
    )

    USE_NEW_ARUCO = True

except AttributeError:

    aruco_parameters = cv2.aruco.DetectorParameters_create()

    aruco_detector = None

    USE_NEW_ARUCO = False


# ============================================================
# ARUCO 3D POINTS
# ============================================================

half = MARKER_SIZE_M / 2.0

marker_object_points = np.array(
    [
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0]
    ],
    dtype=np.float32
)


# ============================================================
# QUATERNION -> ROTATION MATRIX
# ============================================================

def quaternion_to_rotation_matrix(q):
    """
    Android rotation vector.

    Usually:
        [x, y, z, w]

    Android may also send only:
        [x, y, z]

    In the latter case w is reconstructed.
    """

    if q is None or len(q) < 3:
        return None

    x = float(q[0])
    y = float(q[1])
    z = float(q[2])

    if len(q) >= 4:
        w = float(q[3])
    else:
        w_squared = 1.0 - x * x - y * y - z * z
        w = math.sqrt(max(0.0, w_squared))

    norm = math.sqrt(
        x * x +
        y * y +
        z * z +
        w * w
    )

    if norm < 1e-8:
        return None

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    R = np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w)
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w)
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y)
            ]
        ],
        dtype=np.float64
    )

    return R


# ============================================================
# ANDROID ROTATION VECTOR -> HEADING
# ============================================================

def rotation_matrix_to_yaw(R):
    """
    Convert Android TYPE_GAME_ROTATION_VECTOR orientation
    into horizontal heading.

    The phone is rigidly attached to the headset.

    Android device:
        +X = right
        +Y = top of screen
        +Z = out of screen

    We use the device horizontal forward direction.

    NOTE:
    The constant below defines which Android horizontal axis
    corresponds to the optical forward direction of the headset.
    """

    # --------------------------------------------------------
    # DEVICE FORWARD
    #
    # For Android phone orientation this is normally -Z.
    # Since the phone is mounted horizontally, its orientation
    # relative to the physical camera is represented by the
    # rotation matrix.
    # --------------------------------------------------------

    forward = R @ np.array(
        [0.0, 0.0, -1.0],
        dtype=np.float64
    )

    # Horizontal projection.
    #
    # Android world:
    # X = horizontal
    # Y = horizontal
    # Z = vertical
    #
    # Therefore heading is calculated from X/Y.
    horizontal_x = forward[0]
    horizontal_y = forward[1]

    length = math.hypot(
        horizontal_x,
        horizontal_y
    )

    if length < 1e-8:
        return 0.0

    horizontal_x /= length
    horizontal_y /= length

    yaw = math.atan2(
        horizontal_x,
        horizontal_y
    )

    return yaw


# ============================================================
# ANGLE UNWRAPPING
# ============================================================

def unwrap_angle(angle, previous):
    """
    Prevent jumps at +180/-180 degrees.
    """

    if previous is None:
        return angle

    delta = angle - previous

    while delta > math.pi:
        delta -= 2.0 * math.pi

    while delta < -math.pi:
        delta += 2.0 * math.pi

    return previous + delta


# ============================================================
# IMU RECEIVER
# ============================================================

def imu_receiver():

    global latest_rot
    global latest_imu_time

    global previous_yaw
    global camera_yaw
    global yaw_zero

    sock = socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM
    )

    sock.setsockopt(
        socket.SOL_SOCKET,
        socket.SO_RCVBUF,
        1024 * 1024
    )

    sock.bind(
        (IMU_IP, IMU_PORT)
    )

    print()
    print("[IMU] Listening on UDP", IMU_PORT)

    while True:

        try:

            data, addr = sock.recvfrom(65535)

            packet = json.loads(
                data.decode("utf-8")
            )

            if "rot" not in packet:
                continue

            rot = packet["rot"]

            if len(rot) < 3:
                continue

            R = quaternion_to_rotation_matrix(rot)

            if R is None:
                continue

            yaw = rotation_matrix_to_yaw(R)

            with imu_lock:

                latest_rot = rot
                latest_imu_time = time.time()

                # First packet
                if previous_yaw is None:

                    previous_yaw = yaw
                    yaw_zero = yaw
                    camera_yaw = 0.0

                    print(
                        "[IMU] Initial yaw: %.3f deg"
                        % math.degrees(yaw)
                    )

                else:

                    yaw_unwrapped = unwrap_angle(
                        yaw,
                        previous_yaw
                    )

                    delta = (
                        yaw_unwrapped -
                        previous_yaw
                    )

                    camera_yaw += delta

                    previous_yaw = yaw_unwrapped

        except Exception as e:

            print("[IMU] Error:", e)


# ============================================================
# GET IMU STATE
# ============================================================

def get_camera_yaw():

    with imu_lock:

        yaw = camera_yaw

        age = (
            time.time() -
            latest_imu_time
        )

    return yaw, age


# ============================================================
# RESET ROTATION
# ============================================================

def reset_rotation():

    global previous_yaw
    global yaw_zero
    global camera_yaw

    with imu_lock:

        if latest_rot is None:
            previous_yaw = None
            yaw_zero = None
            camera_yaw = 0.0
            return

        R = quaternion_to_rotation_matrix(
            latest_rot
        )

        if R is None:
            previous_yaw = None
            yaw_zero = None
            camera_yaw = 0.0
            return

        yaw = rotation_matrix_to_yaw(R)

        previous_yaw = yaw
        yaw_zero = yaw
        camera_yaw = 0.0

    print("[IMU] Rotation reset")


# ============================================================
# PNP
# ============================================================

def estimate_marker_pose(corners):

    image_points = np.asarray(
        corners,
        dtype=np.float32
    ).reshape(4, 2)

    try:

        success, rvec, tvec = cv2.solvePnP(
            marker_object_points,
            image_points,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

    except cv2.error:

        return None

    if not success:
        return None

    tvec = tvec.reshape(3)

    distance = float(
        np.linalg.norm(tvec)
    )

    if distance < MIN_DISTANCE_M:
        return None

    if distance > MAX_DISTANCE_M:
        return None

    return rvec, tvec, distance


# ============================================================
# CAMERA -> ROOM
# ============================================================

def camera_to_room(tvec, yaw):
    """
    Camera is at room origin.

    OpenCV camera coordinates:

        X = right
        Y = down
        Z = forward

    We only map the horizontal plane.

    x/z is rotated around the vertical axis according
    to the accumulated Android heading.
    """

    x_camera = float(tvec[0])
    z_camera = float(tvec[2])

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    x_room = (
        cos_yaw * x_camera +
        sin_yaw * z_camera
    )

    z_room = (
        -sin_yaw * x_camera +
        cos_yaw * z_camera
    )

    return np.array(
        [x_room, z_room],
        dtype=np.float64
    )


# ============================================================
# UPDATE MAP
# ============================================================

def update_marker_map(marker_id, position):

    with map_lock:

        if marker_id not in marker_map:

            marker_map[marker_id] = {
                "position": position.copy(),
                "samples": 1
            }

        else:

            old_position = marker_map[
                marker_id
            ]["position"]

            new_position = (
                old_position * (1.0 - MAP_ALPHA)
                +
                position * MAP_ALPHA
            )

            marker_map[
                marker_id
            ]["position"] = new_position

            marker_map[
                marker_id
            ]["samples"] += 1


# ============================================================
# SAVE MAP
# ============================================================

def save_map(
    filename="aruco_room_map.json"
):

    output = {
        "marker_size_m": MARKER_SIZE_M,

        "coordinate_system": {
            "origin": "PS3_Eye_center",
            "x": "room_right",
            "z": "room_forward"
        },

        "markers": {}
    }

    with map_lock:

        for marker_id in sorted(marker_map):

            data = marker_map[
                marker_id
            ]

            x = float(
                data["position"][0]
            )

            z = float(
                data["position"][1]
            )

            output["markers"][
                str(marker_id)
            ] = {
                "x": x,
                "z": z,
                "samples": int(
                    data["samples"]
                )
            }

    try:

        with open(
            filename,
            "w",
            encoding="utf-8"
        ) as f:

            json.dump(
                output,
                f,
                indent=4
            )

        print()
        print("[MAP] Saved:", filename)

    except Exception as e:

        print(
            "[MAP] Save error:",
            e
        )


# ============================================================
# PRINT MAP
# ============================================================

def print_map():

    print()
    print("=" * 65)
    print("CURRENT ARUCO MAP")
    print("=" * 65)

    with map_lock:

        if not marker_map:

            print("No markers detected.")

        else:

            for marker_id in sorted(
                marker_map
            ):

                data = marker_map[
                    marker_id
                ]

                x = data[
                    "position"
                ][0]

                z = data[
                    "position"
                ][1]

                samples = data[
                    "samples"
                ]

                print(
                    f"ID {marker_id}: "
                    f"X={x:+.3f} m   "
                    f"Z={z:+.3f} m   "
                    f"samples={samples}"
                )

    print("=" * 65)


# ============================================================
# DRAW ROOM MAP
# ============================================================

def draw_map():

    width = 700
    height = 700

    image = np.zeros(
        (height, width, 3),
        dtype=np.uint8
    )

    center_x = width // 2
    center_z = height // 2

    # --------------------------------------------------------
    # Grid
    # --------------------------------------------------------

    pixels_per_meter = 100

    for meter in range(-3, 4):

        px = (
            center_x +
            meter * pixels_per_meter
        )

        pz = (
            center_z +
            meter * pixels_per_meter
        )

        if 0 <= px < width:

            cv2.line(
                image,
                (px, 0),
                (px, height),
                (40, 40, 40),
                1
            )

        if 0 <= pz < height:

            cv2.line(
                image,
                (0, pz),
                (width, pz),
                (40, 40, 40),
                1
            )

    # --------------------------------------------------------
    # Room center / camera
    # --------------------------------------------------------

    cv2.circle(
        image,
        (center_x, center_z),
        7,
        (255, 255, 255),
        -1
    )

    cv2.putText(
        image,
        "CAM",
        (
            center_x + 12,
            center_z - 10
        ),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (255, 255, 255),
        1
    )

    # --------------------------------------------------------
    # Markers
    # --------------------------------------------------------

    with map_lock:

        for marker_id in sorted(
            marker_map
        ):

            x = marker_map[
                marker_id
            ]["position"][0]

            z = marker_map[
                marker_id
            ]["position"][1]

            px = int(
                center_x +
                x * pixels_per_meter
            )

            pz = int(
                center_z +
                z * pixels_per_meter
            )

            if not (
                0 <= px < width and
                0 <= pz < height
            ):
                continue

            cv2.circle(
                image,
                (px, pz),
                12,
                (0, 255, 0),
                -1
            )

            cv2.putText(
                image,
                f"{marker_id}",
                (
                    px + 15,
                    pz + 5
                ),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 255),
                2
            )

            cv2.putText(
                image,
                f"{x:+.2f},{z:+.2f}",
                (
                    px + 15,
                    pz + 25
                ),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (200, 200, 200),
                1
            )

    return image


# ============================================================
# DRAW CAMERA FORWARD DIRECTION ON MAP
# ============================================================

def draw_camera_direction(
    image,
    yaw
):

    height, width = image.shape[:2]

    cx = width // 2
    cy = height // 2

    length = 70

    # Camera forward in map
    end_x = int(
        cx + math.sin(yaw) * length
    )

    end_y = int(
        cy - math.cos(yaw) * length
    )

    cv2.arrowedLine(
        image,
        (cx, cy),
        (end_x, end_y),
        (255, 255, 255),
        3,
        tipLength=0.20
    )


# ============================================================
# MAIN
# ============================================================

def main():

    global camera_yaw

    print()
    print("==============================================")
    print("           ArUco Room Mapper")
    print("==============================================")
    print(
        f"Marker size: {MARKER_SIZE_M} m"
    )
    print(
        f"Marker IDs: {sorted(VALID_IDS)}"
    )
    print(
        f"Camera: {CAMERA_WIDTH} x {CAMERA_HEIGHT}"
    )
    print()
    print("Controls:")
    print("  R - reset rotation")
    print("  S - save map")
    print("  P - print map")
    print("  C - clear map")
    print("  Q - quit")
    print()

    # --------------------------------------------------------
    # IMU THREAD
    # --------------------------------------------------------

    imu_thread = threading.Thread(
        target=imu_receiver,
        daemon=True
    )

    imu_thread.start()

    # --------------------------------------------------------
    # CAMERA
    # --------------------------------------------------------

    cap = cv2.VideoCapture(
        CAMERA_ID,
        cv2.CAP_DSHOW
    )

    cap.set(
        cv2.CAP_PROP_FRAME_WIDTH,
        CAMERA_WIDTH
    )

    cap.set(
        cv2.CAP_PROP_FRAME_HEIGHT,
        CAMERA_HEIGHT
    )

    cap.set(
        cv2.CAP_PROP_FPS,
        CAMERA_FPS
    )

    # Reduce latency where supported
    cap.set(
        cv2.CAP_PROP_BUFFERSIZE,
        1
    )

    if not cap.isOpened():

        print(
            "[ERROR] Cannot open PS3 Eye."
        )

        return

    print("[CAM] Camera opened")

    # --------------------------------------------------------
    # FPS
    # --------------------------------------------------------

    fps_counter = 0
    fps_start = time.time()
    fps = 0.0

    # --------------------------------------------------------
    # MAIN LOOP
    # --------------------------------------------------------

    while True:

        ret, frame = cap.read()

        if not ret:

            print(
                "[CAM] Frame capture failed"
            )

            continue

        # ----------------------------------------------------
        # IMU
        # ----------------------------------------------------

        yaw, imu_age = get_camera_yaw()

        # ----------------------------------------------------
        # ARUCO
        # ----------------------------------------------------

        gray = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2GRAY
        )

        if USE_NEW_ARUCO:

            corners, ids, rejected = (
                aruco_detector.detectMarkers(gray)
            )

        else:

            corners, ids, rejected = (
                cv2.aruco.detectMarkers(
                    gray,
                    aruco_dictionary,
                    parameters=aruco_parameters
                )
            )

        visible_ids = []

        # ----------------------------------------------------
        # MARKER PROCESSING
        # ----------------------------------------------------

        if ids is not None:

            ids_flat = ids.flatten()

            for i, marker_id in enumerate(
                ids_flat
            ):

                marker_id = int(
                    marker_id
                )

                if marker_id not in VALID_IDS:
                    continue

                pose = estimate_marker_pose(
                    corners[i]
                )

                if pose is None:
                    continue

                rvec, tvec, distance = pose

                visible_ids.append(
                    marker_id
                )

                # --------------------------------------------
                # Camera -> room
                # --------------------------------------------

                position = camera_to_room(
                    tvec,
                    yaw
                )

                update_marker_map(
                    marker_id,
                    position
                )

                # --------------------------------------------
                # Normalize corners
                # --------------------------------------------

                corner = np.asarray(
                    corners[i]
                ).reshape(4, 2)

                text_x = int(
                    corner[0][0]
                )

                text_y = int(
                    corner[0][1]
                )

                # --------------------------------------------
                # Draw marker
                # --------------------------------------------

                cv2.aruco.drawDetectedMarkers(
                    frame,
                    [corners[i]],
                    np.array(
                        [[marker_id]],
                        dtype=np.int32
                    )
                )

                # --------------------------------------------
                # Draw 3D axis
                # --------------------------------------------

                cv2.drawFrameAxes(
                    frame,
                    camera_matrix,
                    dist_coeffs,
                    rvec,
                    tvec,
                    MARKER_SIZE_M * 0.5
                )

                # --------------------------------------------
                # Text
                # --------------------------------------------

                x = position[0]
                z = position[1]

                cv2.putText(
                    frame,
                    f"ID {marker_id}  "
                    f"{distance:.2f}m",
                    (
                        text_x,
                        text_y - 10
                    ),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f"MAP "
                    f"X:{x:+.2f} "
                    f"Z:{z:+.2f}",
                    (
                        text_x,
                        text_y + 20
                    ),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1
                )

        # ----------------------------------------------------
        # FPS
        # ----------------------------------------------------

        fps_counter += 1

        now = time.time()

        elapsed = (
            now -
            fps_start
        )

        if elapsed >= 1.0:

            fps = (
                fps_counter /
                elapsed
            )

            fps_counter = 0
            fps_start = now

        # ----------------------------------------------------
        # CAMERA VIEW STATUS
        # ----------------------------------------------------

        yaw_deg = math.degrees(
            yaw
        )

        turn_deg = math.degrees(
            camera_yaw
        )

        cv2.putText(
            frame,
            f"FPS: {fps:.1f}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2
        )

        cv2.putText(
            frame,
            f"Heading: {yaw_deg:+.1f} deg",
            (10, 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2
        )

        cv2.putText(
            frame,
            f"Turn: {turn_deg:+.1f} deg",
            (10, 75),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2
        )

        cv2.putText(
            frame,
            f"IMU age: {imu_age * 1000:.0f} ms",
            (10, 100),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1
        )

        cv2.putText(
            frame,
            "Visible: " + str(
                visible_ids
            ),
            (10, 125),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1
        )

        # ----------------------------------------------------
        # MAP
        # ----------------------------------------------------

        map_image = draw_map()

        draw_camera_direction(
            map_image,
            yaw
        )

        cv2.imshow(
            "PS3 Eye - ArUco Mapper",
            frame
        )

        cv2.imshow(
            "Room Map",
            map_image
        )

        # ----------------------------------------------------
        # KEYS
        # ----------------------------------------------------

        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break

        elif key == ord("r"):

            reset_rotation()

        elif key == ord("s"):

            save_map()
            print_map()

        elif key == ord("p"):

            print_map()

        elif key == ord("c"):

            with map_lock:
                marker_map.clear()

            print("[MAP] Cleared")

    # --------------------------------------------------------
    # EXIT
    # --------------------------------------------------------

    cap.release()

    cv2.destroyAllWindows()

    save_map()

    print_map()

    print()
    print("[INFO] Finished.")


# ============================================================
# ENTRY
# ============================================================

if __name__ == "__main__":

    main()