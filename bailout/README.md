# Bailout standby

**Not for diving.** See the notice on the [front page](../.github/README.md).

- `PROMPT.md`: the agreed behaviour and order of work. This is the specification.
- `firmware_test/`: PC tests for the firmware change. They need the `bailout-standby` branch.
  From that folder: `sh build.sh ../../Firmware test.exe`, then `./test.exe`
- `prototype/`: earlier PC simulation. Its 0.19 trigger has been replaced.
- `divecan_handset/`, `test/`, `WIRING.md`: ESP32 + MCP2515 bench handset. Check the wiring
  notes against your own board before use.

## State of the `bailout-standby` branch

It holds an older behaviour than `PROMPT.md`: the "Bailout" row is not saved, sleeps at any
handset setpoint, turns itself Off on waking and cannot be re-armed underwater.

The PC tests do not cover `divecan_rx.c`, `uds.c`, `uds_state_did.c` or
`consensus_subscriber.c`.

## Known gaps

- There is no confirmed way for the head to raise an alarm on a Shearwater.
- It is unknown how a Shearwater reacts to the head reporting a different setpoint.
- In simulation, MK15 mode and depth-compensated PID can add too little O2 with a low-flow
  solenoid. The simulated solenoid flows and breathing rates are assumptions.
- DiveO2 pressure is assumed to follow loop pressure.
