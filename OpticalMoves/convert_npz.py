import numpy as np
import cv2

data = np.load("ps3eye_wide.npz")
fs = cv2.FileStorage("calibration.yml", cv2.FILE_STORAGE_WRITE)
fs.write("camera_matrix", data["camera_matrix"].astype(np.float64))
fs.write("dist_coeffs", data["dist_coeffs"].astype(np.float64))
fs.release()