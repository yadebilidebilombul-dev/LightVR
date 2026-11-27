import numpy as np

# Загружаем калибровочные данные
calib = np.load('camera_params_FHD.npz')
print("Keys in calibration file:", calib.files)
for key in calib.files:
    print(f"{key}: shape={calib[key].shape}, dtype={calib[key].dtype}")
    print(f"{key}:\n{calib[key]}")
    print()
