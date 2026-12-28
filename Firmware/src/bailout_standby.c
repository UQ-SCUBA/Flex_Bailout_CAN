/**
 * @file bailout_standby.c
 * @brief Bailout standby decision logic (see bailout_standby.h).
 */
#include "bailout_standby.h"

/** Floor for the current depth. Before any pressure reading the depth is
 *  unknown, so pressure_bar is 0 and the shallowest floor applies. */
static float zone_floor(const BailoutStandby_t *s)
{
    float result = BS_FLOOR_BAR;

    if (s->pressure_bar < BS_TOP_PRESSURE) {
        result = BS_FLOOR_TOP_BAR;
    } else if (s->pressure_bar < BS_DEEP_PRESSURE) {
        result = BS_FLOOR_MID_BAR;
    } else {
        /* Deep floor already selected. */
    }
    return result;
}

float bs_threshold(const BailoutStandby_t *s)
{
    float result = BS_RATIO * s->fo2_dil * s->pressure_bar;
    float floor_bar = zone_floor(s);

    if (result < floor_bar) {
        result = floor_bar;
    }
    return result;
}

static bool pressure_plausible(float bar)
{
    return (bar >= BS_PRESSURE_MIN_BAR) && (bar <= BS_PRESSURE_MAX_BAR);
}

static void enter_standby(BailoutStandby_t *s, const BsInputs_t *in)
{
    *s = (BailoutStandby_t){
        .state = BS_STANDBY,
        .entry_cb = in->commanded_cb,
        .ppo2_ms = in->now_ms,
        .pressure_ms = in->now_ms,
    };
}

static void wake(BailoutStandby_t *s, BsReason_t reason)
{
    s->state = BS_AWAKE;
    s->reason = reason;
}

static void check_loop(BailoutStandby_t *s, const BsInputs_t *in)
{
    s->fo2_dil = in->fo2_dil;
    if (pressure_plausible(in->pressure_bar)) {
        s->pressure_bar = in->pressure_bar;
        s->pressure_ms = in->now_ms;
    }

    if (in->ppo2_bar > 0.0f) { /* false for NaN too */
        s->ppo2_ms = in->now_ms;
        if (in->ppo2_bar >= bs_threshold(s)) {
            s->below = false;
        } else if (!s->below) {
            s->below = true;
            s->below_since_ms = in->now_ms;
        } else if ((in->now_ms - s->below_since_ms) >= BS_HOLD_MS) {
            BsReason_t reason = BS_WAKE_DILUENT;

            if (in->ppo2_bar < zone_floor(s)) {
                reason = BS_WAKE_FLOOR;
            }
            wake(s, reason);
        } else {
            /* Below the threshold, still timing. */
        }
    }

    s->faults = 0U;
    if ((in->now_ms - s->ppo2_ms) > BS_STALE_MS) {
        s->faults |= (uint8_t)BS_FAULT_PPO2;
    }
    if ((in->now_ms - s->pressure_ms) > BS_STALE_MS) {
        s->faults |= (uint8_t)BS_FAULT_PRESSURE;
    }
}

/** Setpoint to run at once awake. */
static uint8_t awake_setpoint(const BailoutStandby_t *s, uint8_t commanded_cb)
{
    uint8_t result = commanded_cb;

    if ((commanded_cb == BS_SLEEP_CB) && (s->entry_cb == BS_SLEEP_CB)) {
        result = BS_WAKE_CB;
    }
    return result;
}

static uint8_t start_standby(BailoutStandby_t *s, const BsInputs_t *in)
{
    uint8_t result = 0U;

    enter_standby(s, in);
    if (in->active_cb != BS_SLEEP_CB) {
        result = BS_SLEEP_CB;
    }
    return result;
}

static void watch(BailoutStandby_t *s, const BsInputs_t *in)
{
    if (!in->enabled) {
        *s = (BailoutStandby_t){ .state = BS_INACTIVE, .entry_cb = s->entry_cb };
    } else if (in->commanded_cb != s->entry_cb) {
        wake(s, BS_WAKE_SETPOINT);
    } else if (in->active_cb != BS_SLEEP_CB) {
        /* Handset-loss failsafe or similar has already raised it. */
        wake(s, BS_WAKE_OVERRIDE);
    } else {
        check_loop(s, in);
    }
}

uint8_t bs_service(BailoutStandby_t *s, const BsInputs_t *in)
{
    uint8_t result = 0U;

    if (in->calibrating) {
        /* Calibration parks the setpoint at 0.19 bar and restores it later. */
    } else if (s->state == BS_STANDBY) {
        watch(s, in);
        if ((s->state != BS_STANDBY) && (in->active_cb == BS_SLEEP_CB)) {
            result = awake_setpoint(s, in->commanded_cb);
        }
    } else if (in->enabled) {
        result = start_standby(s, in);
    } else if (s->state == BS_AWAKE) {
        if (in->commanded_cb != s->entry_cb) {
            /* A new setpoint has been chosen: back to normal operation. */
            *s = (BailoutStandby_t){ .state = BS_INACTIVE };
        }
        if (in->active_cb == BS_SLEEP_CB) {
            /* For example, a calibration that began while asleep. */
            uint8_t wanted = awake_setpoint(s, in->commanded_cb);

            if (wanted != BS_SLEEP_CB) {
                result = wanted;
            }
        }
    } else {
        /* Normal operation. */
    }
    return result;
}

float bs_pick_pressure(const float *bar, size_t n)
{
    float sorted[BS_PRESSURE_SOURCES] = {0.0f};
    size_t count = 0U;
    float result = 0.0f;

    for (size_t i = 0U; (i < n) && (count < BS_PRESSURE_SOURCES); ++i) {
        if (pressure_plausible(bar[i])) {
            size_t j = count;

            while ((j > 0U) && (sorted[j - 1U] > bar[i])) {
                sorted[j] = sorted[j - 1U];
                --j;
            }
            sorted[j] = bar[i];
            ++count;
        }
    }
    if (count > 0U) {
        result = sorted[count / 2U];
    }
    return result;
}
