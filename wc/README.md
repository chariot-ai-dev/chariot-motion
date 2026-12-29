# wc

The chair's driving logic without Theia: `TrajGen` (canned paths), `WcControl` (tracking), `Arbiter` (who drives),
`wc_grid` (the stop before an obstacle of the perception grid).

The box that must stay free around the chair is read from a file (`safety_limits.hh`). The chariot master generates it from
chariot-device and sets the flag `//wc:safety_limits`; tests of this repository alone use a fixture with other numbers.
