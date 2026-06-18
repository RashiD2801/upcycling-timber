import os
import csv
from pathlib import Path
import cv2
import numpy as np
from inference_sdk import InferenceHTTPClient

# ----------------------------
# Workspace
# ----------------------------
ARUCO_DICT = cv2.aruco.DICT_4X4_50
WORKSPACE_WIDTH_MM = 770.0
WORKSPACE_HEIGHT_MM = 540.0

# ----------------------------
# Reusability thresholds
# ----------------------------
MIN_LENGTH_MM = 120.0
MIN_WIDTH_MM = 15.0
Z_HEIGHT_MM = 26.0

# ----------------------------
# Robot frame origin (robot 0,0 in workspace coordinates)
# ----------------------------
ROBOT_ORIGIN_X = -392.1
ROBOT_ORIGIN_Y = 468.6

# ----------------------------
# Roboflow config
# ----------------------------
MODEL_ID = "wooden-planks-nprq6/5"
API_KEY = os.getenv("ROBOFLOW_API_KEY", "").strip()

DATA_DIR = Path(__file__).parent.parent / "data"


# --------------------------------------------------
# ArUco Warp
# --------------------------------------------------
def detect_aruco_and_warp(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    parameters = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None or len(ids) < 4:
        return None

    ids = ids.flatten()
    marker_dict = {ids[i]: corners[i][0] for i in range(len(ids))}

    required_ids = [0, 1, 2, 3]
    if not all(mid in marker_dict for mid in required_ids):
        return None

    image_points = np.array([
        marker_dict[0][0],
        marker_dict[1][1],
        marker_dict[2][2],
        marker_dict[3][3]
    ], dtype=np.float32)

    world_points = np.array([
        [0, 0],
        [WORKSPACE_WIDTH_MM, 0],
        [WORKSPACE_WIDTH_MM, WORKSPACE_HEIGHT_MM],
        [0, WORKSPACE_HEIGHT_MM]
    ], dtype=np.float32)


    H, _ = cv2.findHomography(image_points, world_points)

    warped = cv2.warpPerspective(
        frame,
        H,
        (int(WORKSPACE_WIDTH_MM), int(WORKSPACE_HEIGHT_MM))
    )

    return warped


# --------------------------------------------------
# Accurate Measurement + Angle Normalization
# --------------------------------------------------
def measure_plank(warped, pred):

    x, y = pred["x"], pred["y"]
    w, h = pred["width"], pred["height"]

    x1 = max(int(x - w / 2), 0)
    y1 = max(int(y - h / 2), 0)
    x2 = min(int(x + w / 2), warped.shape[1])
    y2 = min(int(y + h / 2), warped.shape[0])

    roi = warped[y1:y2, x1:x2]
    if roi.size == 0:
        return None

    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, thresh = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    cnt = max(contours, key=cv2.contourArea)

    # Shift contour back to full warped coordinates
    cnt[:, 0, 0] += x1
    cnt[:, 0, 1] += y1

    rect = cv2.minAreaRect(cnt)
    (cx, cy), (rw, rh), angle = rect

    if rw <= 2 or rh <= 2:
        return None

    length = max(rw, rh)
    width = min(rw, rh)

    # --- Normalize angle for robot ---
    # Make length always the long side
    if rw < rh:
        angle = angle + 90

    if angle < 0:
        angle = angle + 180


    return length, width, cx, cy, angle


# --------------------------------------------------
# CSV Export
# --------------------------------------------------
def export_csv(data):
    DATA_DIR.mkdir(exist_ok=True)
    with open(DATA_DIR / "reusable_planks.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["ID", "Robot_X_mm", "Robot_Y_mm",
                         "Z_mm", "Length_mm", "Width_mm", "Angle_deg"])
        writer.writerows(data)

def workspace_to_robot_homography():
    # Workspace coordinates (after warp)
    workspace_pts = np.array([
        [0, 0],                                   # top-left
        [WORKSPACE_WIDTH_MM, 0],                   # top-right
        [0, WORKSPACE_HEIGHT_MM],                  # bottom-left
        [WORKSPACE_WIDTH_MM, WORKSPACE_HEIGHT_MM]  # bottom-right
    ], dtype=np.float32)

    # Corresponding robot coordinates (measured real values)
    robot_pts = np.array([
        [468.6, -392.1],   # top-left
        [481.4, 393.9],    # top-right
        [1013.5, -401],    # bottom-left
        [1026.4, 385]      # bottom-right
    ], dtype=np.float32)

    H_wr, _ = cv2.findHomography(workspace_pts, robot_pts)
    return H_wr

# --------------------------------------------------
# Main
# --------------------------------------------------
def main():
    if not API_KEY:
        raise RuntimeError("Set ROBOFLOW_API_KEY first")

    client = InferenceHTTPClient(
        api_url="https://detect.roboflow.com",
        api_key=API_KEY
    )

    H_workspace_robot = workspace_to_robot_homography()

    cap = cv2.VideoCapture(1)
    if not cap.isOpened():
        raise RuntimeError("Could not open webcam")

    captured_frame = None

    print("Press C = Capture | R = Reset | Q = Quit")

    while True:

        if captured_frame is None:
            ok, frame = cap.read()
            if not ok:
                break

            cv2.putText(frame, "Press C to Capture",
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                        1, (0, 255, 0), 2)
            
            cv2.imshow("Live Camera", frame)

        else:
            cv2.imshow("Captured Workspace", captured_frame)

        key = cv2.waitKey(1) & 0xFF

        # -------- CAPTURE --------
        if key == ord("c") and captured_frame is None:

            ok, frame = cap.read()
            if not ok:
                continue

            warped = detect_aruco_and_warp(frame)
            if warped is None:
                print("Aruco markers not detected")
                continue

            result = client.infer(warped, model_id=MODEL_ID)
            predictions = result.get("predictions", [])

            reusable = []
            plank_id = 1

            for pred in predictions:

                measurement = measure_plank(warped, pred)
                if measurement is None:
                    continue

                length, width, cx, cy, angle = measurement

                if length >= MIN_LENGTH_MM and width >= MIN_WIDTH_MM:
                    # Convert workspace centroid → robot coordinates using homography
                    pt_workspace = np.array([[[cx, cy]]], dtype=np.float32)
                    pt_robot = cv2.perspectiveTransform(pt_workspace, H_workspace_robot)

                    robot_x = pt_robot[0][0][0]
                    robot_y = pt_robot[0][0][1]

                
                    reusable.append([
                        plank_id,
                        round(robot_x, 2),
                        round(robot_y, 2),
                        Z_HEIGHT_MM,
                        round(length, 2),
                        round(width, 2),
                        round(angle, 2)
                    ])
                    plank_id += 1

            export_csv(reusable)
            print(f"{len(reusable)} reusable planks saved")

            captured_frame = warped.copy()

        # -------- RESET --------
        if key == ord("r"):
            captured_frame = None
            print("Camera reset")

        # -------- QUIT --------
        if key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
