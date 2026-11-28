# Localization mode managed by isaacbot_amr_indoor_nav_manager (latched: transient-local, depth 1).
# The manager picks it from the lidar: a working lidar localizes with AMCL on the selected map,
# or maps with SLAM when none is selected; without one it dead-reckons.

uint8 UNAVAILABLE = 0       # No localization running
uint8 MAPPING = 1           # slam_toolbox is building a new map
uint8 LOCALIZATION = 2      # map_server + AMCL on a saved map
uint8 SWITCHING = 3         # Stopping one and starting the other
uint8 ODOMETRY = 4          # No lidar: map -> odom held, dead-reckoning on odometry

# scan_source: the scan SLAM/AMCL read on localization/scan
uint8 SCAN_NONE = 0
uint8 SCAN_LIDAR = 1
# 2 was SCAN_CAMERA (the RealSense, removed); not reused

std_msgs/Header header
uint8 mode
string map_name             # Map in use (LOCALIZATION, ODOMETRY) or being built (MAPPING, may be empty)
string message
uint8 scan_source
