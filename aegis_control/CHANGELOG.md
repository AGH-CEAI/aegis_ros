# Changelog

All notable changes to the `aegis_control` package will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

* [PR-145](https://github.com/AGH-CEAI/aegis_ros/pull/145) - Admittance control chain `admittance_jtc` -> `admittance_controller` (config `admittance.yaml`).
* [PR-149](https://github.com/AGH-CEAI/aegis_ros/pull/149) - Added tool payload setter via YAML config.
* [PR-147](https://github.com/AGH-CEAI/aegis_ros/pull/147) - `ft_mock_injector` controller (mock hardware only) for injecting test wrenches into the mock F/T sensor.
* [PR-129](https://github.com/AGH-CEAI/aegis_ros/pull/129) - Added `wled_service.launch.py` launch description
* [PR-129](https://github.com/AGH-CEAI/aegis_ros/pull/129) - Added `scenes.yaml` to `config/wled` folder
* [PR-127](https://github.com/AGH-CEAI/aegis_ros/pull/127) - Added launch file for starting only the camera drivers.
* [PR-120](https://github.com/AGH-CEAI/aegis_ros/pull/120) - Added script for automatic Pylon cameras white balance setup.

### Changed

* [PR-153](https://github.com/AGH-CEAI/aegis_ros/pull/153) - Explicitly set `best_effort` publisher QoS override on `image_color` and `image_mono` for both Basler `image_proc::DebayerNode` components in `pylon_cameras_driver.launch.py`.
* [PR-152](https://github.com/AGH-CEAI/aegis_ros/pull/152) - Switched Basler tool cameras (`cam_tool_left`, `cam_tool_right`) in `pylon_cameras.yaml` from continuous auto white balance and continuous auto brightness (`white_balance_auto: 2`, `brightness_continuous: true`) to one-shot startup calibration (`white_balance_auto: 1`, `brightness_continuous: false`).
* [PR-130](https://github.com/AGH-CEAI/aegis_ros/pull/130) - New ruff formatting.
* [PR-127](https://github.com/AGH-CEAI/aegis_ros/pull/127) - Camera drivers can now be skipped in `start_drivers.launch.py` via the `disable_cameras` argument.

### Deprecated
### Removed

### Fixed

* [PR-157](https://github.com/AGH-CEAI/aegis_ros/pull/157) - Basler tool cameras: `cam_tool_left` and `cam_tool_right` were swapped with respect to the URDF (and the simulation). Swapped the default `device_user_id_left` / `device_user_id_right` and the ROI offsets, which belong to the physical cameras.
* Basler tool cameras: `brightness_continuous: false` takes effect. The driver kept the auto exposure and gain running anyway; `pylon_exposure_freezer.py` fixes them once they settle after the start.
* [PR-152](https://github.com/AGH-CEAI/aegis_ros/pull/152) - Fixed `pylon_white_balance_setter.py` ignoring `white_balance_auto` from `pylon_cameras.yaml` (missing `ros__parameters` nesting lookup) and always falling back to `CONTINUOUS (2)`.
* [PR-136](https://github.com/AGH-CEAI/aegis_ros/pull/136) - Renamed the F/T sensor broadcaster back to `axia_fts_sensor` (was clashing with the UR driver's built-in `tcp_fts_sensor`) so both sensors work side by side, and pointed its frame at `tool_mount_link`, where the force is actually sensed.
* [PR-137](https://github.com/AGH-CEAI/aegis_ros/pull/137) - New UR dashboard client (2.14.0) workaround.
* [PR-126](https://github.com/AGH-CEAI/aegis_ros/pull/126) - Fixed frame drops on the DepthAI rectified image by enabling intra-process comms and a multithreaded component container.

### Security

## [v202603091730]

### Added

* [PR-106](https://github.com/AGH-CEAI/aegis_ros/pull/106) - Added script for automatic Pylon cameras ROI setup.
* [PR-65](https://github.com/AGH-CEAI/aegis_ros/pull/65) - Added static transformation nodes for cameras from calibration.
* [PR-63](https://github.com/AGH-CEAI/aegis_ros/pull/63) - Automatic call of the "Play" service of the `ur_dashboard` node.

### Changed

* [PR-115](https://github.com/AGH-CEAI/aegis_ros/pull/115) - Setup scene camera setup.
* [PR-114](https://github.com/AGH-CEAI/aegis_ros/pull/114) - Updated docs before release.
* [PR-112](https://github.com/AGH-CEAI/aegis_ros/pull/112) - Cropped scene camera image output.
* [PR-108](https://github.com/AGH-CEAI/aegis_ros/pull/108) - Reduced DepthAI pipeline for scene camera to RGB-only.
* [PR-106](https://github.com/AGH-CEAI/aegis_ros/pull/106) - Pylon cameras: Fixed exposure time, enabled automatic gain adjustment for fixed brightness value.
* [PR-106](https://github.com/AGH-CEAI/aegis_ros/pull/106) - Pylon cameras: Enabled automatic white balance.
* [PR-68](https://github.com/AGH-CEAI/aegis_ros/pull/68) - Changed gripper_action_controller's action monitor rate from `20` to `10` Hz.
* [PR-60](https://github.com/AGH-CEAI/aegis_ros/pull/60) - Enabled all UR driver controllers.

## [v202509011041]

### Fixed

* [PR-58](https://github.com/AGH-CEAI/aegis_ros/pull/58) - Fixed changelogs.

## [v202508271325]

### Added

* [PR-54](https://github.com/AGH-CEAI/aegis_ros/pull/54) - Process tool cameras' images (Basler).
* [PR-44](https://github.com/AGH-CEAI/aegis_ros/pull/44) - Integration with Luxonis tool camera.
* [PR-43](https://github.com/AGH-CEAI/aegis_ros/pull/43) - Integration with Balser tool cameras.
* [PR-25](https://github.com/AGH-CEAI/aegis_ros/pull/25) - Integration with `robotiq_hande_driver` package.
* [PR-30](https://github.com/AGH-CEAI/aegis_ros/pull/30) - Implemented YOLOv5 model for spatial detection.
* [PR-24](https://github.com/AGH-CEAI/aegis_ros/pull/24) - Implemented point cloud support.
* [PR-21](https://github.com/AGH-CEAI/aegis_ros/pull/21) - Initial version of the DepthAI driver with support for the OAK-D Pro camera.
* [PR-9](https://github.com/AGH-CEAI/aegis_ros/pull/9) - Initial version of the `aegis_control` package.

### Changed

* [PR-53](https://github.com/AGH-CEAI/aegis_ros/pull/53) - Renamed `cam_tool` to `cam_tool_front`.
* [PR-49](https://github.com/AGH-CEAI/aegis_ros/pull/27) - Disabled the tool communication in the `ur_driver` in favor of `robotiq_hande_driver`'s `SocatManager`.
* [PR-27](https://github.com/AGH-CEAI/aegis_ros/pull/27) - DepthAI nodes can be disabled with `mock_hardware` flag.
* [PR-20] (https://github.com/AGH-CEAI/aegis_ros/pull/20) - Automatic initialization of the virtual serial port.
* [PR-17](https://github.com/AGH-CEAI/aegis_ros/pull/17) - Added launch file for the ros2_net_ft_driver.
* [PR-16](https://github.com/AGH-CEAI/aegis_ros/pull/16) - Smoother controller_manager node config composition.
