# Bailout standby: prototype

**Simulated on a PC only. Not reviewed, not built into any firmware, not for diving.**

Selecting the 0.19 setpoint puts an idle unit to sleep. It wakes to 0.70 when loop
PPO2 stays, for 3 seconds, below the higher of:

- 80% of the reference PPO2 at the current pressure (the Liberty uses diluent PPO2)
- a floor that depends on depth: 0.25 bar below about 6 m, 0.21 bar from 1 m to 6 m, and
  0.19 bar at the surface, where air is itself 0.21

The 0.19 handset setpoint only selects standby. The floor is a separate number.

The diluent FO2 is not sent by the DiveCAN handset. Ways to get a reference:

- `bs_init()`: stored in the head. No flush needed, even with an O2-rich loop.
- `bs_init_learn(s, false)`: learned from the loop once at about 6 m, then latched.
- `bs_init_learn(s, true)`: relearned at each new maximum depth. No flush needed, but
  breathing the unit while sinking delays waking (12 minutes in the worst run), so the
  floor is then the main protection.

Learning cancels cell error in the 80% rule, but not in the floor. If it is learned only
once, flush the loop with diluent first, otherwise the unit can wake on descent.

- `bailout_standby.h`, `bailout_standby.c`: the logic, plain C with no Zephyr calls
- `simulate.cpp`: logic checks and simulated dives

## Build and run

    gcc -std=c11 -O2 -c bailout_standby.c
    g++ -std=c++17 -O2 simulate.cpp bailout_standby.o -static -o simulate
    ./simulate

## Simulation assumptions (guesses, not measurements)

- 4 L idle loop, plus 2 L of lungs once breathed, perfectly mixed
- ADV adds diluent when the loop falls below 90% full; excess gas vents
- Cells lag with a 1 s time constant (user figure, not measured); both cells share the same error
- Oxygen solenoid delivers 6 L/min, simple on/off control
- Ignores humidity, CO2, temperature, workload changes and gas in the lungs at the switch

## Needed before it could go in firmware

- Handset loss and restart both force 0.70 today: decide what standby should do
- Keep the low-PPO2 alarm active in standby, and alarm on every fault flag
- Confirm the DiveO2 pressure reading follows loop pressure at depth
- Add the diluent FO2 setting and a way to check it before a dive
- Hardware tests, then review by the firmware's author

