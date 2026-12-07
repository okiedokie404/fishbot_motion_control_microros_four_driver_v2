---
title: FishBot micro-ROS /odom & /odom_raw No Messages Troubleshooting
date: 2026-12-07
tags:
  - ros2
  - micro-ros
  - fishbot
  - platformio
  - troubleshooting
---

# FishBot micro-ROS `/odom` & `/odom_raw` Missing Messages (While `/imu` Works)

## Symptom

- `ros2 topic list` shows `/odom`, `/odom_raw`, and `/imu`.
- `ros2 topic echo /imu` receives IMU data normally.
- `ros2 topic echo /odom_raw` and `ros2 topic echo /odom` receive **no messages**.

---

## Root Cause

`nav_msgs/msg/Odometry` messages silently fail inside `rcl_publish()` on the ESP32 because the serialized `Odometry` payload exceeds the compiled **512-byte** micro-ROS custom transport MTU on a **`best_effort`** stream, while `sensor_msgs/msg/Imu` is small enough to fit.

### 1. `platformio.ini` does not reference `.config/microros/colcon.meta`

- `.config/microros/colcon.meta` defines:
  ```json
  "-DUCLIENT_CUSTOM_TRANSPORT_MTU=1024"
  ```
- However, `platformio.ini` is missing `board_microros_user_meta = .config/microros/colcon.meta`.
- In `micro_ros_platformio/extra_script.py`, `global_env.BoardConfig().get("microros_user_meta", "")` defaults to empty when omitted, so `.config/microros/colcon.meta` is ignored during `colcon build`.
- As a result, `libmicroros.a` is compiled with the default **`UCLIENT_CUSTOM_TRANSPORT_MTU=512`** (`UXR_CONFIG_CUSTOM_TRANSPORT_MTU = 512` in `uxr/client/config.h` and `CMakeCache.txt`).

### 2. `odom_publisher` uses `best_effort`, which cannot fragment messages > MTU

- In `src/fishbot.cpp`, both `odom_publisher` (default topic `odom_raw` in `include/fishbot_config.h`) and `imu_publisher` (`imu`) are initialized with `rclc_publisher_init_best_effort(...)`, binding them to `UXR_BEST_EFFORT_STREAM` in `rmw_create_publisher()`.
- **Payload sizes:**
  - `sensor_msgs/msg/Imu` (~312 bytes CDR payload) fits inside the 512-byte MTU, so `rcl_publish(&imu_publisher, &imu_msg, NULL)` succeeds.
  - `nav_msgs/msg/Odometry` (>700 bytes CDR payload due to two `float64[36]` covariance matrices = 576 bytes plus header, pose, and twist) exceeds 512 bytes.
- In `rmw_publish()` (`rmw_publish.c`):
  1. `uxr_prepare_output_stream(...)` fails because the `Odometry` submessage exceeds the 512-byte best-effort buffer.
  2. It falls back to `uxr_prepare_output_stream_fragmented(...)`, which immediately returns `UXR_INVALID_REQUEST_ID` when `stream_id.type == UXR_BEST_EFFORT_STREAM` (`write_access.c`).
- Because publisher entity creation still succeeds, `/odom_raw` appears in `ros2 topic list` (and any downstream node fusing `/odom_raw` + `/imu` into `/odom` advertises `/odom` too), but every `rcl_publish(&odom_publisher, &odom_msg, NULL)` call fails (`Failed status on line 628: 1. Continuing.` in serial debug logs under UDP mode).

---

## Solution

### Step 1: Enable `board_microros_user_meta` in `platformio.ini`

Add `board_microros_user_meta = .config/microros/colcon.meta` under `[env:fishbot_motion_control_four_driver_v2]`:

```ini
board_microros_transport = custom
board_microros_distro = humble
board_microros_user_meta = .config/microros/colcon.meta
```

### Step 2: Fix the trailing comma in `.config/microros/colcon.meta`

Remove the trailing comma after `"-DUCLIENT_CUSTOM_TRANSPORT_MTU=1024"` so the file is valid JSON as well as YAML:

```json
{
    "names": {
        "rmw_microxrcedds": {
            "cmake-args": [
                "-DRMW_UXRCE_MAX_NODES=1",
                "-DRMW_UXRCE_MAX_PUBLISHERS=10",
                "-DRMW_UXRCE_MAX_SUBSCRIPTIONS=5",
                "-DRMW_UXRCE_MAX_SERVICES=1",
                "-DRMW_UXRCE_MAX_CLIENTS=1",
                "-DRMW_UXRCE_MAX_HISTORY=4",
                "-DRMW_UXRCE_TRANSPORT=custom"
            ]
        },
        "microxrcedds_client": {
            "cmake-args": [
                "-DUCLIENT_CUSTOM_TRANSPORT_MTU=1024"
            ]
        }
    }
}
```

### Step 3: Clean `libmicroros`, rebuild, and re-flash

`micro_ros_platformio` skips rebuilding if `libmicroros/libmicroros.a` already exists, so you must clean it first:

```bash
pio run -t clean_microros
pio run
```

After building, verify `UXR_CONFIG_CUSTOM_TRANSPORT_MTU` is `1024` in `.pio/libdeps/fishbot_motion_control_four_driver_v2/micro_ros_platformio/libmicroros/include/uxr/client/config.h`, then upload the firmware to the ESP32.

---

## Alternative Workaround (Without Rebuilding `libmicroros`)

If rebuilding `libmicroros` is temporarily unavailable, switch `odom_publisher` in `src/fishbot.cpp` from `rclc_publisher_init_best_effort` to `rclc_publisher_init_default` (`RELIABLE` QoS), which enables multi-packet fragmentation via `uxr_prepare_output_stream_fragmented()`. Increasing the MTU to `1024` is preferred because it avoids reliable ACK overhead on high-rate odometry.
