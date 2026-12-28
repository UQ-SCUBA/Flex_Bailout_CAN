/**
 * @file bailout_standby.h
 * @brief Bailout-standby decision logic for an idle (secondary) rebreather.
 *
 * PROTOTYPE. Simulated on a PC only. Not reviewed, not fitted to any head.
 *
 * Selecting the 0.19 bar setpoint puts the unit in standby: no O2 is added.
 * It wakes to 0.70 bar if loop PPO2 stays below
 *
 *     max(0.80 * diluent FO2 * ambient pressure, floor)
 *
 * That is the Divesoft Liberty rule (20 % below diluent PPO2 at the current
 * depth) plus a fixed floor. It keeps no baseline, so an O2-rich loop being
 * diluted on descent does not wake it, and a missed sample cannot corrupt it.
 *
 * It is a safety net only. The diver must select a real setpoint and check
 * PPO2 before breathing the unit.
 *
 * No kernel dependencies: time is passed in, as in handset_failsafe.h.
 */
#ifndef BAILOUT_STANDBY_H
#define BAILOUT_STANDBY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BS_SETPOINT_CB   19U    /* handset setpoint that selects standby */
#define BS_WAKE_CB       70U    /* setpoint applied on waking */
#define BS_FLOOR_BAR     0.25f  /* floor from about 6 m down */
#define BS_FLOOR_MID_BAR 0.21f  /* floor from about 1 m to 6 m */
#define BS_DEEP_PRESSURE 1.61f  /* absolute bar, about 6 m */
#define BS_FLOOR_TOP_BAR 0.19f  /* floor at the surface, where air itself is 0.21 */
#define BS_TOP_PRESSURE  1.10f  /* absolute bar: shallower than this is "the surface" */
#define BS_RATIO         0.80f  /* wake below this fraction of diluent PPO2 */
#define BS_HOLD_MS       3000U  /* must stay below for this long */
#define BS_LEARN_BAR     1.61f  /* absolute bar at which learning starts, about 6 m */
#define BS_RELEARN_BAR   0.02f  /* relearn each time the maximum depth grows this much */
#define BS_STALE_MS      10000U /* no good reading for this long = fault */

typedef enum { BS_INACTIVE = 0, BS_STANDBY, BS_AWAKE } BsState;
typedef enum { BS_WAKE_NONE = 0, BS_WAKE_DILUENT, BS_WAKE_FLOOR } BsReason;

enum {
    BS_FAULT_PPO2     = 1U << 0, /* no usable PPO2: cannot detect breathing */
    BS_FAULT_PRESSURE = 1U << 1, /* no usable pressure: using the last one */
    BS_FAULT_DILUENT  = 1U << 2, /* no diluent reference: floor only */
};

typedef struct {
    float ratio, floor_bar;
    uint32_t hold_ms;
    float fo2_dil;             /* 0 = not set */
    bool learn;                /* take the reference from the loop, once */
    float learn_bar;           /* absolute pressure at which learning starts */
    bool follow;               /* relearn at every new maximum depth */
    float deepest_bar;         /* pressure at the last learned reference */
    BsState state;
    BsReason reason;
    uint32_t faults;           /* the caller must alarm on any fault */
    uint8_t setpoint_cb;       /* effective setpoint for the control loop */
    float pressure_bar;        /* last good pressure, 0 = never had one */
    bool below;
    uint32_t below_since_ms, ppo2_ms, pressure_ms;
} BailoutStandby;

void bs_init(BailoutStandby *s, float fo2_diluent);

/** Learn the reference from the loop at about 6 m, or at once if standby is
 *  selected deeper. With follow set it is relearned at each new maximum depth,
 *  otherwise only once. Either way it is kept when coming back up. Until then only the
 *  floor protects. The loop should be flushed with diluent beforehand: a rich
 *  loop gives a high reference and, without follow, can wake the unit further
 *  down. With follow, breathing the unit while sinking delays waking. */
void bs_init_learn(BailoutStandby *s, bool follow);

/** Handset setpoint frame, already clamped. Safe to call on every repeat. */
void bs_command(BailoutStandby *s, uint8_t setpoint_cb, uint32_t now_ms);

/** Call at the cell rate. Pass <= 0 for a reading that is not usable. */
void bs_step(BailoutStandby *s, float ppo2_bar, float pressure_bar,
             uint32_t now_ms);

/** Current wake threshold in bar. */
float bs_threshold(const BailoutStandby *s);

/** Combine pressure sources: median of 3 or more, highest of 2 (wakes early).
 *  Implausible values are ignored. Returns 0 if none is usable. */
float bs_pick_pressure(const float *bar, size_t n);

#ifdef __cplusplus
}
#endif
#endif
