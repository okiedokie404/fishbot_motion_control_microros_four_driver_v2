# FishBot 4-Driver V2 — Code Audit & Verification Report

**Target Project:** `fishbot_motion_control_microros_four_driver_v2` (ESP32-S3 / PlatformIO / micro-ROS Humble)  
**Scope:** Full manual verification of all source files in `src/`, `include/`, `lib/`, `boards/`, `.config/`, and `extra_packages/`.

> Every issue listed below has been **directly verified** in the current source files. Where an issue is conditional or has a subtle runtime nuance, that context is noted explicitly.

---

## Summary Matrix

| # | Severity | Issue | Location | Verification Status |
|---|----------|-------|----------|---------------------|
| 1 | Critical | Serial micro-ROS mode steals its own UART bytes | `src/fishbot.cpp` | Confirmed (Fixed — Pass 1) |
| 2 | Critical | No `cmd_vel` watchdog / timeout safety stop | `src/fishbot.cpp` | Confirmed (Fixed — Pass 1) |
| 3 | Critical | Config key typo `"mspeed_facotr"` breaks runtime calibration | `src/fishbot_config.cpp` | Confirmed (Fixed — Pass 1) |
| 4 | High | First boot defaults to `differential` instead of `mecanum` | `src/fishbot_config.cpp` | Confirmed (Fixed — Pass 2) |
| 5 | High | `/fishbot_config` service only updates 2 of 4 PIDs & corrupts response | `src/fishbot.cpp` | Confirmed (Fixed — Pass 2) |
| 6 | High | Integer truncation in odometry `dt_s` and wheel speed calculation | `lib/Kinematics/Kinematics.cpp` | Confirmed (Fixed — Pass 2) |
| 7 | High | Wrong rotation sign in `odom_.x` for mecanum Y-axis strafing | `lib/Kinematics/Kinematics.cpp` | Confirmed (Fixed — Pass 2) |
| 8 | Medium | Missing Y-axis odometry calibration in mecanum mode | `lib/Kinematics/Kinematics.cpp` | Confirmed (Fixed — Pass 2) |
| 9 | High | PID derivative term has inverted sign & integral is not cleared on stop | `lib/PidController/PidController.cpp`, `src/fishbot.cpp` | Confirmed (Fixed — Pass 2) |
| 10 | High | `imu` topic publishes raw deg/s and g instead of rad/s and m/s² | `lib/Imu/ImuDriver.cpp` | Confirmed (Fixed — Pass 3) |
| 11 | Medium | I2C bus initialized twice, resetting OLED/IMU clock from 400 kHz to 100 kHz | `lib/Displays/fishbot_display.cpp`, `lib/Imu/ImuDriver.cpp` | Confirmed (Fixed — Pass 3) |
| 12 | Low | `GPIO 2` toggled without `pinMode(2, OUTPUT)` | `src/fishbot.cpp` | Confirmed (Fixed — Pass 3) |
| 13 | High | `imu_publisher` leaked on micro-ROS disconnect/reconnect | `src/fishbot.cpp` | Confirmed (Fixed — Pass 3) |
| 14 | High | Unsynchronized cross-core access between Core 0 and Core 1 | `src/main.cpp`, `src/fishbot.cpp`, `lib/Displays/fishbot_display.cpp` | Confirmed (Fixed — Pass 3) |
| 15 | Medium | Unbounded UART config parser buffers & `\r\n` trailing carriage return | `src/fishbot_config.cpp` | Confirmed (Fixed — Pass 3) |
| 16 | Low | Half-wired / dead config, UI, and utility code | Multiple files | Confirmed |

---

## 1. Critical Functional Bugs

### 1.1 Serial micro-ROS Mode Steals Its Own UART Bytes
* **Files:** `src/fishbot.cpp#L269-L275`, `src/fishbot.cpp#L407-L423`
* **Verified Code:**
  * `setup_fishbot_transport()` configures `Serial` as the micro-ROS transport via `microros_setup_transport_serial_(Serial)`.
  * In `loop_fishbot_transport()`, lines `407-423` unconditionally run:
    ```cpp
    while (Serial.available())
    {
        int c = Serial.read();
        config_result = config.loop_config_uart(c, result);
        ...
    }
    ```
* **Impact:** When `microros_mode` is `"serial"`, the transport task drains incoming XRCE-DDS binary packets from `Serial` into the `$key=value` config parser before `rmw_uros_ping_agent()` or `rclc_executor_spin_some()` can read them, breaking serial micro-ROS communication.
* **Fix Direction:** Skip the UART config-reading loop when `config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_SERIAL` (or route micro-ROS serial to a separate UART port such as `Serial2` using `microros_serial_id()`).

### 1.2 No `cmd_vel` Watchdog / Timeout Safety Stop
* **Files:** `src/fishbot.cpp#L364-L400`, `src/fishbot.cpp#L488-L491`, `src/fishbot.cpp#L623-L633`
* **Verified Code:**
  * `callback_twist_subscription_()` sets `pid_controller[0..3].update_target(...)` whenever a `Twist` message arrives.
  * Neither `loop_fishbot_control()` nor the `AGENT_DISCONNECTED` state zeroes `pid_controller[0..3].target_`.
* **Impact:** If the ROS 2 host crashes, stops publishing `cmd_vel`, or Wi-Fi drops while the chassis is moving, the motors continue spinning at the last commanded velocity indefinitely.
* **Fix Direction:** Record `last_cmd_vel_time = millis()` in `callback_twist_subscription_()` and zero all 4 targets in `loop_fishbot_control()` if `millis() - last_cmd_vel_time > CMD_VEL_TIMEOUT_MS` (e.g., 500 ms) or when `state != AGENT_CONNECTED`.

### 1.3 Config Key Typo `"mspeed_facotr"` Breaks Runtime Speed Calibration
* **Files:** `src/fishbot_config.cpp#L45`, `src/fishbot_config.cpp#L116`, `src/fishbot_config.cpp#L255`
* **Verified Code:**
  * `init()` writes `"mspeed_facotr"` (`L45`), and `motor_param_mspeed_factor()` reads `"mspeed_facotr"` (`L255`).
  * `config_str()` prints `$mspeed_factor=` (`L116`).
* **Nuance & Impact:** On first boot, the default value (`76.159`) still loads because both `init()` and the getter share the typo. However, any user who sees `$mspeed_factor=` in `read_config` and sends `$mspeed_factor=<value>` (or sets it via `/fishbot_config`) writes to `"mspeed_factor"` in NVS, which `motor_param_mspeed_factor()` never reads.
* **Fix Direction:** Fix both `"mspeed_facotr"` occurrences to `"mspeed_factor"` (and optionally fall back to `"mspeed_facotr"` on read for backward compatibility with existing NVS).

---

## 2. Configuration & ROS 2 Service Bugs

### 2.1 First Boot Defaults to `differential` Instead of `mecanum`
* **Files:** `src/fishbot_config.cpp#L24`, `src/fishbot_config.cpp#L291`
* **Verified Code:**
  * `FishBotConfig::init()` stores `CONFIG_MOTION_MODE_DIFFERENTIAL` under `"motion"`.
  * `FishBotConfig::motion_mode()` falls back to `CONFIG_MOTION_MODE_DIFFERENTIAL`.
* **Nuance & Impact:** Because this firmware supports both 4WD differential and mecanum (`longPressClick()` toggles between them), out-of-the-box firmware on a mecanum chassis ignores `cmd_vel.linear.y` until the user switches mode via long-pressing GPIO 0 or sending `$motion=mecanum`.

### 2.2 `/fishbot_config` Service Only Updates 2 of 4 PIDs and Corrupts Response
* **Files:** `src/fishbot.cpp#L635-L664` (also see `deal_command()` at `src/fishbot.cpp#L219-L250`)
* **Verified Code:**
  * Lines `644-650`:
    ```cpp
    if (recv_key.startsWith("pid_"))
    {
        pid_controller[0].update_pid(...);
        pid_controller[1].update_pid(...);
        pid_controller[0].out_limit(...);
        pid_controller[1].out_limit(...);
    }
    ```
    Motors 2 and 3 (`pid_controller[2]`, `pid_controller[3]`) are never updated.
  * Lines `662-663`:
    ```cpp
    sprintf(res_in->key.data, "%s", req_in->key.data);
    sprintf(res_in->value.data, "%s", req_in->key.data);
    ```
    `res_in->value.data` receives `req_in->key.data` instead of the value/status, `res_in->key.size` and `res_in->value.size` are never updated (required by `rosidl_runtime_c__String` for micro-ROS serialization), and `sprintf` lacks bounds checking against `keyvalue_capacity` (`100`).
  * **Additional finding in `deal_command()` (`L219-L250`):** Updating `pid_outlimit` over serial saves to NVS but is not applied to `pid_controller[0..3].out_limit(...)` until reboot.

---

## 3. Kinematics, Odometry & PID Math Errors

### 3.1 Integer Truncation in Odometry `dt_s` and Wheel Speed Calculation
* **Files:** `lib/Kinematics/Kinematics.cpp#L63`, `lib/Kinematics/Kinematics.cpp#L78`, `lib/Kinematics/Kinematics.cpp#L90`, `lib/Kinematics/Kinematics.h#L47`
* **Verified Code:**
  * Line `90`: `float dt_s = (float)(dt / 1000) / 1000;` — `dt` (`uint32_t`, microseconds) is integer-divided by `1000` before casting to `float`. At a ~`10.8 ms` loop period (`10800 us`), `dt / 1000` truncates to `10`, introducing a ~7–9% systematic under-integration of pose and yaw.
  * Line `78`: `motor_param_[index].motor_speed = dticks[index] * (motor_param_[index].speed_factor / dt);`
    1. `speed_factor / dt` (`uint32_t / uint32_t`, e.g., `76159 / 10000 = 7`) truncates the fractional part, causing ~8–14% quantization error at 100 Hz.
    2. No guard against `dt == 0` (division by zero).
    3. Multiplying signed `int32_t dticks` by unsigned `uint32_t` triggers implicit signed-to-unsigned conversion (works only via 16-bit two's complement truncation if magnitude fits in `int16_t`).
* **Fix Direction:** Compute `float dt_s = dt * 1e-6f;` and `motor_speed = (int16_t)lroundf((float)dticks[index] * (float)motor_param_[index].speed_factor / (float)dt);` with `if (dt == 0) return;`.

### 3.2 Wrong Rotation Sign in `odom_.x` for Mecanum Strafing
* **Files:** `lib/Kinematics/Kinematics.cpp#L113-L114`
* **Verified Code:**
  ```cpp
  odom_.x += odom_.linear_x_speed * cos(odom_.yaw) * dt_s + odom_.linear_y_speed * sin(odom_.yaw) * dt_s;
  odom_.y += odom_.linear_y_speed * cos(odom_.yaw) * dt_s + odom_.linear_x_speed * sin(odom_.yaw) * dt_s;
  ```
* **Impact:** In the standard ROS right-handed frame (+X forward, +Y left, +Z up / CCW yaw), transforming body velocity $(v_x, v_y)$ into world frame $(v_X, v_Y)$ requires:
  $$v_X = v_x \cos\psi - v_y \sin\psi, \quad v_Y = v_x \sin\psi + v_y \cos\psi$$
  Using `+` on `linear_y_speed * sin(odom_.yaw)` integrates X in the opposite direction when strafing while rotated.

### 3.3 Missing Y-Axis Odometry Calibration in Mecanum Mode
* **Files:** `lib/Kinematics/Kinematics.cpp#L102-L106`
* **Verified Code:**
  ```cpp
  if (motion_motion_ == MOTION_OMNIDIRECTIONAL)
  {
      odom_.linear_x_speed *= calib_mx_;
      odom_.angular_speed *= calib_myaw_;
  }
  ```
* **Impact:** `linear_x_speed` and `angular_speed` have calibration multipliers, while `linear_y_speed` has none—even though mecanum roller slip is typically highest during lateral strafing.

### 3.4 PID Derivative Term Inverted Sign & Integral Not Cleared on Stop
* **Files:** `lib/PidController/PidController.cpp#L14`, `lib/PidController/PidController.cpp#L32`, `lib/PidController/PidController.h#L6-L22`, `src/fishbot.cpp#L373-L376`
* **Verified Code:**
  * `PidController::update()` computes `derror_ = error_last_ - error;` (which is $-\Delta e$) and adds `+ kd_ * derror_` to `output`.
  * In `loop_fishbot_control()`, when `pid_controller[index].target_ == 0`, `update()` is bypassed (`out_motor_speed[index] = 0;`) without resetting `error_sum_` or `error_last_`.
* **Nuance & Impact:**
  * Because default `kd` is `0.0`, the inverted derivative sign is latent until `kd > 0` is tuned, at which point it destabilizes rather than damps.
  * Skipping `update()` when stopped leaves stale `error_sum_` in the integrator, causing a sudden kick/overshoot when the next non-zero command arrives. (Note: `PidController::reset()` zeroes `kp_`, `ki_`, `kd_`, and `out_limit` too, so add a dedicated `reset_state()` helper that only clears `error_sum_`, `derror_`, `error_last_`.)

---

## 4. IMU & Hardware Issues

### 4.1 `imu` Topic Publishes Raw `deg/s` and `g` Instead of `rad/s` and `m/s²`
* **Files:** `lib/Imu/ImuDriver.cpp#L85-L98`
* **Verified Code:**
  * Lines `87-93` copy `mpu_->getGyroX/Y/Z()` and `mpu_->getAccX/Y/Z()` directly into `imu.angular_velocity` and `imu.linear_acceleration`.
  * Lines `95-97` explicitly convert `mpu_->getAngleX/Y/Z()` using `/ RAD_2_DEG`.
* **Impact:** `MPU6050_light` returns angular velocity in **deg/s** (`getGyro*`) and acceleration in **g** (`getAcc*`), whereas ROS 2 `sensor_msgs/msg/Imu` requires **rad/s** and **m/s²**. Downstream consumers (e.g., `robot_localization` / EKF) will receive gyroscope readings ~57.3× too large and acceleration ~9.81× too small.

### 4.2 I2C Bus Initialized Twice (Clock Speed Reset to 100 kHz)
* **Files:** `src/fishbot.cpp#L154`, `src/fishbot.cpp#L164`, `lib/Displays/fishbot_display.cpp#L15`, `lib/Imu/ImuDriver.cpp#L23`
* **Verified Code:**
  * `display.init()` calls `Wire.begin(12, 13, 400000UL);`.
  * `imu.begin(12, 13)` immediately follows and calls `Wire.begin(sda, scl);` with no clock frequency argument.
* **Impact:** Re-calling `Wire.begin(12, 13)` resets the I2C bus frequency back to the default `100 kHz`, slowing down OLED and MPU6050 transactions. (Also, `ImuDriver.h#L48-L49` doc comments still mention old pins `18, 19`.)

### 4.3 `GPIO 2` Toggled Without `pinMode(2, OUTPUT)`
* **Files:** `src/fishbot.cpp#L433`, `src/fishbot.cpp#L151`
* **Verified Code:**
  * `setup_fishbot()` configures `pinMode(48, OUTPUT)` (`L151`) and `pinMode(14, INPUT)` (`L188`), but never configures `GPIO 2`.
  * `WAITING_AGENT` (`L433`) calls `digitalWrite(2, !digitalRead(2));`.
* **Impact:** On ESP32-S3, `GPIO 2` remains without output driver enabled, so the waiting-for-agent LED blink does not work.

---

## 5. Concurrency, Resource Leaks & Buffer Safety

### 5.1 `imu_publisher` Leaked on micro-ROS Disconnect/Reconnect
* **Files:** `src/fishbot.cpp#L309-L362`, `.config/microros/colcon.meta#L6`
* **Verified Code:**
  * `create_fishbot_transport()` initializes `odom_publisher` and `imu_publisher` (`L304-L313`).
  * `destory_fishbot_transport()` finalizes `odom_publisher`, `twist_subscriber`, `config_service`, `timer`, `executor`, `node`, and `support`, omitting `rcl_publisher_fini(&imu_publisher, &node)`.
* **Impact:** Each agent disconnect/reconnect cycle leaks an rmw publisher handle until `RMW_UXRCE_MAX_PUBLISHERS` (configured as `10`) is exhausted.

### 5.2 Unsynchronized Cross-Core Access Between Core 0 and Core 1
* **Files:** `src/main.cpp#L26-L32`, `src/fishbot.cpp`
* **Verified Code:**
  * `fishbot_loop_transport_task` runs on **Core 0**; Arduino `loop()` runs on **Core 1**.
  * Shared objects mutated/read across cores without mutexes, atomics, or critical sections:
    * `pid_controller[4]`: targets and PID gains written on Core 0 (`callback_twist_subscription_`, `callback_config_service_`, `deal_command`), read/updated on Core 1 (`loop_fishbot_control`).
    * `kinematics` (`odom_`): updated on Core 1 (`update_motor_ticks`), read on Core 0 (`callback_sensor_publisher_timer_`).
    * `imu` (`mpu_` floats): updated on Core 1 (`imu.update()`), read on Core 0 (`imu.getImuDriverData()`).
    * `display` (`String` members): mutated from Core 0, Core 1, and `WiFiEventCB` (ESP32 Wi-Fi event task), while Core 1 reads them inside `display.updateDisplay()`.
* **Impact:** Risk of torn `odom_`/`imu` structs and heap corruption / crashes from concurrent Arduino `String` reallocations across cores.

### 5.3 Unbounded UART Config Parser Buffers & `\r\n` Handling
* **Files:** `src/fishbot_config.cpp#L299-L348`
* **Verified Code:**
  * `loop_config_uart()` writes `line[index++] = c` with no check against `sizeof(line)` (`512`).
  * `split_str()` writes `result[count][temp_index++]` with no check against `10` rows or `32` characters per field.
  * `\r` (ASCII `13`) passes `c > 0 && c < 127`, so Windows `\r\n` serial terminals leave a trailing `\r` in `value`.

---

## 6. Half-Wired / Dead Config, UI & Utility Code (Minor Issues)

* **Unused `ros2_domainid` and `microros_serial_id`:** Stored in NVS (`src/fishbot_config.cpp#L197-L214`), but `ros2_domainid()` is never passed to `rcl_init_options` and `microros_serial_id()` is never used (`Serial` is hardcoded).
* **Unused `display_mode_`:** `oneClick()` increments `display_mode_` (`src/fishbot.cpp#L136-L140`), but `FishBotDisplay::updateDisplay()` (`lib/Displays/fishbot_display.cpp#L33-L103`) never checks `display_mode_`.
* **Battery check ignores motors 2 & 3:** `src/fishbot.cpp#L387` checks `if (out_motor_speed[0] == 0 && out_motor_speed[1] == 0)` instead of checking all 4 motors.
* **Missing newline in `config_str()`:** `src/fishbot_config.cpp#L143` appends `"$first_startup="` without a leading `\n`, merging it onto the `$pid_outlimit=` line.
* **Inconsistent `child_frame_id` in serial setup:** `microros_setup_transport_serial_()` (`src/fishbot.cpp#L544`) sets `odom_msg.child_frame_id` to `odom_frameid_str` instead of `odom_child_frameid_str` (harmless at runtime because `create_fishbot_transport()` overwrites it at `L292`).
* **Fragile `TransAngleInPI()`:** `lib/Kinematics/Kinematics.cpp#L17-L27` uses `if` instead of `while` (so angles outside `[-3π, 3π]` don't fully wrap) and does not initialize `out_angle = angle` if distinct variables are passed.
* **Unused `FishBotDisplay::current_time` & `PidController::error_pre_`:** `updateCurrentTime()` (`lib/Displays/fishbot_display.cpp#L150`) stores `current_time`, which is never read (`updateDisplay()` uses `TimeLib` `hour()/minute()/second()` instead). `PidController::error_pre_` (`lib/PidController/PidController.h#L20`) is unused, and the default constructor leaves PID state members uninitialized unless globally allocated.
* **Legacy `SYSTEM_EVENT_*` Wi-Fi enum names:** `WiFiEventCB()` (`src/fishbot.cpp#L68-L96`) uses `SYSTEM_EVENT_STA_*`, which are deprecated in newer Arduino-ESP32 cores (replaced by `ARDUINO_EVENT_WIFI_STA_*`).

---

## 7. Applied Fixes Log

### First Fix Pass (Issues #1–#3)
1. **Serial micro-ROS UART Stealing (`src/fishbot.cpp`):** Added `is_serial_transport` set in `setup_fishbot_transport()`, and gated the UART `$key=value` reader loop in `loop_fishbot_transport()` with `if (!is_serial_transport)` so micro-ROS retains exclusive access to `Serial` in `"serial"` mode.
2. **`cmd_vel` Watchdog & Disconnect Stop (`include/fishbot_config.h`, `src/fishbot.cpp`):** Added `CONFIG_DEFAULT_ROS2_CMD_VEL_TIMEOUT_MS` (user-adjusted to `2000` ms), `cmd_vel_mux` spinlock around cross-core target updates, `reset_motor_targets()` on `AGENT_DISCONNECTED`, and automatic timeout zeroing in `loop_fishbot_control()`.
3. **`mspeed_factor` Typo (`src/fishbot_config.cpp`):** Fixed `"mspeed_facotr"` → `"mspeed_factor"` in `FishBotConfig::init()` and updated `motor_param_mspeed_factor()` to read `"mspeed_factor"` first with fallback to legacy `"mspeed_facotr"`.

### Second Fix Pass (Issues #4–#9)
4. **Default Motion Mode Set to `mecanum` (`src/fishbot_config.cpp`):** Updated `FishBotConfig::init()` and `FishBotConfig::motion_mode()` fallback from `CONFIG_MOTION_MODE_DIFFERENTIAL` to `CONFIG_MOTION_MODE_MECANUM` (note: boards with existing NVS where `first_startup=false` retain their stored mode until changed via button/UART/service or NVS erase).
5. **4-Wheel `/fishbot_config` PID Update & Safe Service Response (`src/fishbot.cpp`):** Updated `callback_config_service_()` to apply `pid_*` gains and `out_limit` across all 4 `pid_controller[0..3]` instances, copy `req_in->value.data` (instead of `req_in->key.data`) into `res_in->value.data` using `snprintf(..., capacity, ...)`, and update `res_in->key.size` and `res_in->value.size`.
6. **Odometry & Wheel Speed Precision + `dt == 0` Guard (`lib/Kinematics/Kinematics.cpp`):** Added a `dt_us == 0` early return in `update_motor_ticks()`, switched wheel speed calculation to floating point with `roundf()` before casting to `int16_t`, and changed `dt_s` in `update_bot_odom_()` to `(float)dt * 1e-6f`.
7. **Mecanum Strafing Rotation Sign (`lib/Kinematics/Kinematics.cpp`):** Fixed `odom_.x` integration in `update_bot_odom_()` to use `vx * cos(yaw) - vy * sin(yaw)` (and `odom_.y` to `vx * sin(yaw) + vy * cos(yaw)`).
8. **Mecanum Y-Axis Odometry Calibration (`include/fishbot_config.h`, `src/fishbot_config.cpp`, `lib/Kinematics/Kinematics.h`, `lib/Kinematics/Kinematics.cpp`, `src/fishbot.cpp`):** Added `CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MY` (`"1.0"`), NVS key `"calib_my"`, `kinematics_calib_my()`, `$calib_my=` in `config_str()`, optional `calib_my = 1.0f` parameter on `Kinematics::set_kinematic_calib()`, and applied `calib_my_` to `odom_.linear_y_speed` in `MOTION_OMNIDIRECTIONAL` mode.
9. **PID Derivative Sign & Integral Reset on Stop (`lib/PidController/PidController.h`, `lib/PidController/PidController.cpp`, `src/fishbot.cpp`):** Fixed `derror_ = error - error_last_`, initialized `PidController` member defaults, added `PidController::reset_state()` (clearing `error_sum_`, `derror_`, `error_last_`, `last_output_` without wiping gains/limits), and called `pid_controller[index].reset_state()` in `loop_fishbot_control()` when `target_ == 0`.

### Third Fix Pass (Issues #10–#15)
10. **IMU Units Converted to `rad/s` and `m/s²` (`lib/Imu/ImuDriver.cpp`):** Updated `ImuDriver::getImuDriverData()` to divide `mpu_->getGyroX/Y/Z()` by `RAD_2_DEG` (`deg/s` → `rad/s`) and multiply `mpu_->getAccX/Y/Z()` by `9.80665f` (`g` → `m/s²`).
11. **Single 400 kHz I2C Initialization (`lib/Displays/fishbot_display.cpp`, `lib/Imu/ImuDriver.h`, `lib/Imu/ImuDriver.cpp`, `src/fishbot.cpp`):** Configured `Adafruit_SSD1306` with `clkDuring = 400000UL`, `clkAfter = 400000UL`, and `periphBegin = false` so `Adafruit_SSD1306` does not re-call `Wire.begin()` or reset the bus back to 100 kHz after OLED refreshes; updated `ImuDriver::begin()` to default to `sda = -1, scl = -1, frequency = 400000UL` and skip `Wire.begin()` when called as `imu.begin()` in `setup_fishbot()`.
12. **`GPIO 2` Configured as Output (`src/fishbot.cpp`):** Added `pinMode(2, OUTPUT)` in `setup_fishbot()` so the `WAITING_AGENT` LED toggle works on ESP32-S3.
13. **`imu_publisher` Finalized on Disconnect (`src/fishbot.cpp`):** Added `RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node))` in `destory_fishbot_transport()` so reconnect cycles do not leak `rmw_microxrcedds` publisher handles.
14. **Cross-Core Synchronization (`src/fishbot.cpp`, `lib/Displays/fishbot_display.h`, `lib/Displays/fishbot_display.cpp`):** Protected `pid_controller[4]` (including `deal_command()` and `callback_config_service_()` gain/limit updates) under `cmd_vel_mux`; protected `kinematics` across Core 0 and Core 1 with `kinematics_mutex`; switched IMU sharing to a Core 1 snapshot (`imu.update()` + `getImuDriverData()` on Core 1, copied under `imu_mux` for Core 0 publishing); made `wifi_status` `std::atomic`; and added `FishBotDisplay::mutex_` with snapshot-then-render in `updateDisplay()` / `updateStartupInfo()` so `String` members are never mutated concurrently with OLED rendering.
15. **Bounded UART Config Parser (`src/fishbot_config.cpp`):** Added `line_overflow` tracking in `loop_config_uart()` (rejecting oversized lines as `CONFIG_PARSE_ERROR` on `\n` instead of parsing truncated commands) alongside `\r` skipping, and enforced `count < 1` (single `=`), `temp_index < 31`, and non-empty key checks in `split_str()` to prevent out-of-bounds writes into `result[][32]`.
