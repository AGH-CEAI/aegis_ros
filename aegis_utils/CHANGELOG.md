# Changelog

All notable changes to the `aegis_utils` package will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

* [PR-154](https://github.com/AGH-CEAI/aegis_ros/pull/154) - `tee_goal_hologram`: the goal of the `PushTEnv` drawn on the scene camera image and in RViz, with the measured correction of the red marker for the operator; optionally the start pose of the T.
* `target_box_hologram`: the requested pose of the `ReacherEnv` target box drawn on the scene camera image and in RViz, with the measured correction for the operator.
* [PR-146](https://github.com/AGH-CEAI/aegis_ros/pull/146) - Tee form T-Pusher ArUco scripts.
* [PR-146](https://github.com/AGH-CEAI/aegis_ros/pull/146) - Admittance calibration scripts.

### Changed

* [PR-130](https://github.com/AGH-CEAI/aegis_ros/pull/130) - New ruff formatting.

### Deprecated
### Removed
### Fixed
### Security

## [v202603091730]

### Added

* [PR-79](https://github.com/AGH-CEAI/aegis_ros/pull/79) - Added method to check scene camera transformation
* [PR-66](https://github.com/AGH-CEAI/aegis_ros/pull/66) - Added calibration positions for data collection.
* [PR-61](https://github.com/AGH-CEAI/aegis_ros/pull/61) - Added intrinsic and extrinsic calibration results.
* [PR-57](https://github.com/AGH-CEAI/aegis_ros/pull/57) - Added calibration positions for data collection.

### Changed

* [PR-115](https://github.com/AGH-CEAI/aegis_ros/pull/115) - Updated cam scene intrinsics and extrinsics.
* [PR-114](https://github.com/AGH-CEAI/aegis_ros/pull/114) - Updated docs before release.
* [PR-99](https://github.com/AGH-CEAI/aegis_ros/pull/99) - T_base2cam was measured and set experimentally.
* [PR-64](https://github.com/AGH-CEAI/aegis_ros/pull/64) - Switched calibration configuration from JSON to YAML and updated formatting style.

### Fixed

* [PR-59](https://github.com/AGH-CEAI/aegis_ros/pull/59) - Fixed handling of scene camera in calibration of camera extrinsics program.

## [v202509011041]

### Fixed

* [PR-58](https://github.com/AGH-CEAI/aegis_ros/pull/58) - Fixed changelogs.

## [v202508271325]

### Added

* [PR-51](https://github.com/AGH-CEAI/aegis_ros/pull/51) - Added calibration of camera extrinsics program.
* [PR-50](https://github.com/AGH-CEAI/aegis_ros/pull/50) - Added calibration of camera intrinsics program.
* [PR-47](https://github.com/AGH-CEAI/aegis_ros/pull/47) - Initial version of the `aegis_utils` package. Added calibration data collection program and calibration positions for data collection.

### Changed

* [PR-53](https://github.com/AGH-CEAI/aegis_ros/pull/53) - Change calibration data paths.
