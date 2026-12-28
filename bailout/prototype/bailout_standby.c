#include "bailout_standby.h"

#define P_MIN_BAR 0.5f
#define P_MAX_BAR 40.0f
#define P_MAX_SOURCES 8U

void bs_init(BailoutStandby *s, float fo2_diluent)
{
    *s = (BailoutStandby){
        .ratio = BS_RATIO, .floor_bar = BS_FLOOR_BAR, .hold_ms = BS_HOLD_MS,
        .setpoint_cb = BS_WAKE_CB,
        .fo2_dil = ((fo2_diluent > 0.0f) && (fo2_diluent <= 1.0f))
                       ? fo2_diluent : 0.0f,
    };
}

void bs_init_learn(BailoutStandby *s, bool follow)
{
    bs_init(s, 0.0f);
    s->learn = true;
    s->learn_bar = BS_LEARN_BAR;
    s->follow = follow;
}

void bs_command(BailoutStandby *s, uint8_t setpoint_cb, uint32_t now_ms)
{
    if (setpoint_cb != BS_SETPOINT_CB) {
        s->state = BS_INACTIVE;
        s->reason = BS_WAKE_NONE;
        s->faults = 0U;
        s->setpoint_cb = setpoint_cb;
    } else if (s->state == BS_INACTIVE) {
        s->state = BS_STANDBY;
        s->reason = BS_WAKE_NONE;
        s->setpoint_cb = BS_SETPOINT_CB;
        s->below = false;
        s->ppo2_ms = now_ms;
        s->pressure_ms = now_ms;
        s->pressure_bar = 0.0f;
        if (s->learn) {
            s->fo2_dil = 0.0f;
            s->deepest_bar = 0.0f;
        }
    } else {
        /* Repeated 0.19 frame. Once awake it must not go back to sleep: the
         * diver has to choose another setpoint first. */
    }
}

/* floor_bar is the deep floor; shallower zones cap it. With no pressure reading
 * yet the depth is unknown, so the shallowest floor applies. */
static float zone_floor(const BailoutStandby *s)
{
    float cap = s->floor_bar;

    if (s->pressure_bar < BS_TOP_PRESSURE) {
        cap = BS_FLOOR_TOP_BAR;
    } else if (s->pressure_bar < BS_DEEP_PRESSURE) {
        cap = BS_FLOOR_MID_BAR;
    } else {
        /* Deep: no cap. */
    }
    return (s->floor_bar < cap) ? s->floor_bar : cap;
}

float bs_threshold(const BailoutStandby *s)
{
    float t = s->ratio * s->fo2_dil * s->pressure_bar;
    float floor = zone_floor(s);

    return (t > floor) ? t : floor;
}

void bs_step(BailoutStandby *s, float ppo2_bar, float pressure_bar,
             uint32_t now_ms)
{
    if (s->state != BS_STANDBY) {
        return;
    }
    if ((pressure_bar >= P_MIN_BAR) && (pressure_bar <= P_MAX_BAR)) {
        s->pressure_bar = pressure_bar;
        s->pressure_ms = now_ms;
        bool due = (s->fo2_dil <= 0.0f) ||
                   (s->follow && (pressure_bar > (s->deepest_bar + BS_RELEARN_BAR)));
        if (s->learn && due && (ppo2_bar > 0.0f) &&
            (pressure_bar >= s->learn_bar)) {
            s->fo2_dil = ppo2_bar / pressure_bar;
            s->deepest_bar = pressure_bar;
        }
    }
    bool ppo2_ok = ppo2_bar > 0.0f; /* false for NaN too */
    if (ppo2_ok) {
        s->ppo2_ms = now_ms;
        if (ppo2_bar >= bs_threshold(s)) {
            s->below = false;
        } else if (!s->below) {
            s->below = true;
            s->below_since_ms = now_ms;
        } else if ((now_ms - s->below_since_ms) >= s->hold_ms) {
            s->reason = (ppo2_bar < zone_floor(s)) ? BS_WAKE_FLOOR
                                                  : BS_WAKE_DILUENT;
            s->state = BS_AWAKE;
            s->setpoint_cb = BS_WAKE_CB;
        } else {
            /* Below, still timing. */
        }
    }
    s->faults = ((now_ms - s->ppo2_ms) > BS_STALE_MS ? BS_FAULT_PPO2 : 0U) |
                ((now_ms - s->pressure_ms) > BS_STALE_MS ? BS_FAULT_PRESSURE : 0U) |
                (s->fo2_dil <= 0.0f ? BS_FAULT_DILUENT : 0U);
}

float bs_pick_pressure(const float *bar, size_t n)
{
    float v[P_MAX_SOURCES];
    size_t k = 0U;
    for (size_t i = 0U; (i < n) && (k < P_MAX_SOURCES); i++) {
        if ((bar[i] >= P_MIN_BAR) && (bar[i] <= P_MAX_BAR)) {
            size_t j = k++;
            while ((j > 0U) && (v[j - 1U] > bar[i])) {
                v[j] = v[j - 1U];
                j--;
            }
            v[j] = bar[i];
        }
    }
    return (k == 0U) ? 0.0f : v[k / 2U];
}
