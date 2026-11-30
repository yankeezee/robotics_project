# Sensor integration diagnostics

These two 4.032 s runs are calibration probes, excluded from navigation outcome statistics. `lidar_sensor_smoke` had an incorrect sensor mounting/point-coordinate convention and is INVALID. `lidar_sensor_calibration` uses the corrected native R2025b ENU axes and passed raw-scan/encoder replay and independent measured-motion checks. Both stop at an intentionally short diagnostic timeout. Full trials are in the separate sensor pilot datasets.
