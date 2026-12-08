# Changelog

## 0.1.0 (unreleased)

The first release.

- The `hardware` test suite: ping, read, write, held writes with COMMIT, status chains, profiles, the management plane, the writes that draw no reply, rescue, clock trim, turnaround and the zero-gap hot loop, at the four bus rates. `BENCH_ID` and `BENCH_BAUD` select the servo and the rate.
- The `budgets` test, ignored by default. It reads the kernel and bus timing probes of a bench image with `wlink` and checks them against `osc_servo_core::budget`. The test runs one window for each drive state and one for each traffic type.
- The `usb_session` test suite: the adapter's USB session boundary, the adapter's panic record, SET_CONFIGURATION 0 then 1, its descriptors, and, ignored by default, the controller and receiver turn-on checks.
- The `tool-*` programs: `tool-ping`, `tool-read`, `tool-write` and `tool-profile` for turnaround, `tool-burst` and `tool-fleet` for the hot loop and status chains, `tool-flood` for a write flood, `tool-baud` for a baud change, and `tool-snoop`, which records the bus. `tool-smoke`, `tool-provision`, `tool-cycle-soak` and `tool-mute` drive the fleet through the osc-client calls. They are a smoke test, the provisioning steps, a soak of the cyclic step and the silent time after a bus rate change.
- The library: `wire` for the adapter's wire instrument, `edges` for the edge capture decode, `osc` for frames on the wire and their timing, `probe` for the bench image's probe records, and the shared CLI parts of the tools.
