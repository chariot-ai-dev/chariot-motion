# wc

The chair's driving logic without Theia: `TrajGen` (canned paths), `WcControl` (tracking), `Arbiter` (who drives),
`wc_grid` (the stop before an obstacle of the perception grid).

The box that must stay free around the chair is read from a file (`safety_limits.hh`); the chariot master generates the
chair's from chariot-device. The tests use a fixture with other numbers. To run them in the master with the chair's own:

```sh
bazel test --@chariot_motion//wc:safety_limits=//:config/geometry/limits/safety_limits.json @chariot_motion//wc/...
```
