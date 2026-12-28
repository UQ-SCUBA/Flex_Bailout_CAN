# Task: bailout standby for TECME

Add a "bailout standby" mode to the TECME variant of the DiveCANHead rebreather firmware,
for a DiveCAN Jr board. This is life-support code: prefer simple logic, test every
transition, and say plainly what has not been verified.

## Repository rules

- This repository is UQ-SCUBA/Flex_Bailout_CAN (`origin`), and it is **public**. The local
  folder is `C:\UQ-SCUBAFlex_Bailout_CAN`.
- **Never touch Aren's work.** The `aren` remote (QuickRecon/DiveCANHead) is fetch only.
  Never push there, open an issue or pull request, or comment there. Do not remove the push
  block or the pre-push hook. A new clone needs both set up again.
- Work on the `bailout-standby` branch. `main` keeps v0.0.4 (38f9dba) unchanged, plus
  `bailout/` and `.github/README.md`.
- **The owner's email stays private.** Keep the repository's own git identity, a GitHub
  noreply address. Never commit personal names, emails, local user paths or board backups.
- Ask before each push, and list what it contains.
- Read `CLAUDE.md` and `Firmware/CLAUDE.md` for code style and builds. The CI, SonarCloud
  and HIL checks they require run on Aren's machines and are not available here, so report
  them as not done.

## Hardware

TECME: 3 DiveO2 digital cells, one O2 solenoid, no diluent flush solenoid, no buzzer or
HUD. The handset is a Shearwater running JJ-CCR software.

## Required behaviour

Bus Devices menu rows, both saved to flash:

- "Bailout" Off/On, default Off
- "Dil O2" percent, default 21 (already on the branch)

**Bailout Off:** exactly like stock firmware, including at 0.50 and 0.19.

**Bailout On:**

- **Asleep** only when the handset setpoint is exactly 0.50. The diver sets low SP to 0.50
  and selects it. Hold the controller at 0.19 while asleep.
- **Any other handset setpoint:** normal control to that setpoint, including 0.19.
- **Automatic wake** when consensus PPO2 stays for 3 s below the higher of:
  - 80% of (Dil O2 fraction x ambient pressure in bar)
  - a floor: 0.19 below 1.10 bar ambient, 0.21 below 1.61 bar, 0.25 deeper

  Then control to 0.70, although the handset still says 0.50.
- **Stay awake** after an automatic wake. Repeated 0.50 frames must not put it back to
  sleep. To re-arm, the handset must go to another setpoint and then back to 0.50 (the
  diver switches to high, then low).
- **Re-arming** resets the 3 s timer and faults. The reference is always Dil O2. Do not use
  the current PPO2 as the reference: after a wake the loop is enriched to about 0.70, and
  ADV diluent on descent would cause another false wake. Log the PPO2 only.
- **Switching to high while asleep** starts normal control immediately.
- **Handset lost** (existing 10 s failsafe): wake at 0.70, and stay awake when it returns at
  0.50 until re-armed.
- **Bailout turned Off while asleep:** control to the handset setpoint.
- **Calibration** parks the setpoint at 0.19: no wake, no state change, and restore correctly
  afterwards.
- **No valid PPO2:** stay asleep and raise a fault. **No fresh pressure:** use the 0.19 floor
  only and raise a fault.
- **After a restart** Bailout stays On:
  - at the surface with the handset at 0.50, go to sleep
  - at depth (above about 1.2 bar), come up awake at 0.70 until re-armed, so that a
    brown-out from the solenoid firing cannot put it to sleep on a breathing diver
  - until a valid pressure and handset setpoint arrive, use a short bounded wait, then
    default to awake

## Changes needed from the branch as it stands

There, Bailout is RAM only, sleeps at any handset setpoint, turns itself Off on waking,
wakes to the handset setpoint, and cannot be re-armed underwater. Replace all of that. Keep
the pressure voting, stale-data checks, Dil O2 row, diagnostic DID 0xF206 and the
`CONFIG_BAILOUT_STANDBY` gate (on for TECME only). `chan_setpoint_cmd` must stay the
diver's own choice.

## Facts found so far

- JJ DiveCAN manual (2018, v2.00 rev 07): both setpoints allow 0.4 to 1.5. Switch Setpoint
  works underwater. Switching CC to BO selects the low setpoint, so here it means sleep.
  Bus Devices is not in the dive-mode menu. 0.19 is surface only.
- Auto SP Switch must be off on this handset.
- The Shearwater shows a low PPO2 alert below 0.40 by default, so expect it while asleep.
- The firmware sends no alarm frame, and none is confirmed to work on a Shearwater.
- Simulated with the real control maths and a 6 L/min solenoid, depth-compensated PID added
  too little O2 when sinking to 40 m, and MK15 mode was worse. Stay on PID. Report this; do
  not change the controllers without asking.

## Order of work

1. Read the code. List anything contradictory or unsafe in this specification before coding.
2. Implement. Extend `bailout/firmware_test` to cover every behaviour above, including
   repeated frames, re-arming, handset loss, calibration, and restarts at the surface and at
   depth.
3. Update the existing tests (`test_menu_paging.py` expects 12 settings and 3 pages) and docs
   (`UDS.md`, `docs/DATA_IDENTIFIERS.md`, `DiveCAN_bt` constants), in this repository only.
4. Ask before downloading Zephyr 4.4.1 and its SDK, and say how big they are. Then build
   TECME here and report flash and RAM use.
5. Ask before flashing anything. The first flash is by ST-Link, with no oxygen connected. The
   ESP32 has to be put into bootloader mode by hand, so give warning before each upload.
6. Write a bench test plan covering: how the Shearwater reacts to the head reporting 0.19
   while it shows 0.50; the setpoint after CC to BO to CC; restart behaviour; whether DiveO2
   pressure follows loop pressure; and measured solenoid flow.

Still unknown, so ask the owner: the target unit's battery type, its solenoid flow rate, and
whether it has three DiveO2 cells. The original firmware's author should review this before
any dive.
