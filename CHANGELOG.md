# Changelog

## [Unreleased]

### Added
- Optional `safe_speed_wheel_limit` parameter (m/s). When it is greater than zero, safe mode
  caps the fastest wheel at this speed and keeps the commanded curvature, instead of scaling
  every velocity command by `safe_speed_scale`.

### Compatibility
- Without `safe_speed_wheel_limit` (or with a value <= 0) safe mode behaves as before.

## [v1.4.0] - 2026-11-16

### Changed
- Cache `safe_speed` and `safe_speed_scale` parameter reads in the velocity callback.
- Add the `safe_speed_param` launch argument and parameter-name remapping.

### Compatibility
- The default safe-speed parameter name and fallback scale remain unchanged.
