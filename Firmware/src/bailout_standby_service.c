/**
 * @file bailout_standby_service.c
 * @brief Connects the bailout standby logic to the zbus channels.
 *
 * bailout_standby_run() is called by the consensus thread straight after each
 * vote, so the decision always uses the newest PPO2. That thread is the only
 * writer of the state; other threads use the atomic flag and the snapshot.
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/zbus/zbus.h>

#include "bailout_standby.h"
#include "bailout_standby_service.h"
#include "calibration.h"
#include "divecan_channels.h"
#include "errors.h"
#include "runtime_settings.h"

LOG_MODULE_REGISTER(bailout_standby, LOG_LEVEL_INF);

#define BS_CHAN_TIMEOUT_MS 10
/* The voter keeps the last status of a cell that has gone silent, so check the
 * age of its reading here. */
#define BS_CELL_STALE_MS 2000

static const float UBAR_PER_BAR = 1000000.0f;
static const float MBAR_PER_BAR = 1000.0f;
static const float PERCENT = 100.0f;

static atomic_t bs_enabled = ATOMIC_INIT(0);
/* What the filter needs, packed so that it is always read as one value:
 * state in bits 8-15, entry_cb in bits 0-7. */
static atomic_t bs_filter = ATOMIC_INIT(0);
#define BS_FILTER_STATE_SHIFT 8U
#define BS_FILTER_CB_MASK     0xFFU
static struct k_spinlock bs_snapshot_lock;

static BsSnapshot_t *get_snapshot(void)
{
    static BsSnapshot_t snapshot;
    return &snapshot;
}

void bailout_standby_set_enabled(bool on)
{
    (void)atomic_set(&bs_enabled, on ? 1 : 0);
}

bool bailout_standby_is_enabled(void)
{
    return 0 != atomic_get(&bs_enabled);
}

uint8_t bailout_standby_filter(uint8_t requested_cb)
{
    uint32_t packed = (uint32_t)atomic_get(&bs_filter);
    uint32_t state = packed >> BS_FILTER_STATE_SHIFT;
    uint8_t result = requested_cb;

    if (requested_cb == (uint8_t)(packed & BS_FILTER_CB_MASK)) {
        if ((uint32_t)BS_STANDBY == state) {
            result = BS_SLEEP_CB;
        } else if (((uint32_t)BS_AWAKE == state) &&
                   (requested_cb == BS_SLEEP_CB)) {
            result = BS_WAKE_CB;
        } else {
            /* Normal operation, or awake at the handset's own setpoint. */
        }
    }
    return result;
}

void bailout_standby_get_snapshot(BsSnapshot_t *out)
{
    k_spinlock_key_t key = k_spin_lock(&bs_snapshot_lock);
    *out = *get_snapshot();
    k_spin_unlock(&bs_snapshot_lock, key);
}

/** Ambient pressure from the DiveO2 cells and the handset, 0 if none. */
static float read_pressure_bar(const OxygenCellMsg_t *cells)
{
    const int64_t now = k_uptime_ticks();
    const int64_t max_age = k_ms_to_ticks_ceil64(BS_CELL_STALE_MS);
    float bar[BS_PRESSURE_SOURCES] = {0.0f};
    uint16_t handset_mbar = 0U;

    for (size_t i = 0U; i < CELL_MAX_COUNT; ++i) {
        if ((cells[i].status == CELL_OK) &&
            ((now - cells[i].timestamp_ticks) <= max_age)) {
            bar[i] = (float)cells[i].ambient_pressure_ubar / UBAR_PER_BAR;
        }
    }
    (void)zbus_chan_read(&chan_atmos_pressure, &handset_mbar,
                         K_MSEC(BS_CHAN_TIMEOUT_MS));
    bar[CELL_MAX_COUNT] = (float)handset_mbar / MBAR_PER_BAR;
    return bs_pick_pressure(bar, BS_PRESSURE_SOURCES);
}

static void store_snapshot(const BailoutStandby_t *s, uint8_t dil_fo2_pct)
{
    BsSnapshot_t snapshot = {
        .state = (uint8_t)s->state,
        .reason = (uint8_t)s->reason,
        .faults = s->faults,
        .dil_fo2_pct = dil_fo2_pct,
        .pressure_mbar = (uint16_t)(s->pressure_bar * MBAR_PER_BAR),
    };

    if (s->state == BS_STANDBY) {
        snapshot.threshold_mbar = (uint16_t)(bs_threshold(s) * MBAR_PER_BAR);
    }
    k_spinlock_key_t key = k_spin_lock(&bs_snapshot_lock);
    *get_snapshot() = snapshot;
    k_spin_unlock(&bs_snapshot_lock, key);
}

void bailout_standby_run(const OxygenCellMsg_t *cells,
                         const ConsensusMsg_t *consensus)
{
    static BailoutStandby_t standby;
    PPO2_t commanded = BS_WAKE_CB;
    PPO2_t active = BS_WAKE_CB;

    /* If either channel is busy skip this pass; the next one is 100 ms away. */
    if ((0 == zbus_chan_read(&chan_setpoint_cmd, &commanded,
                             K_MSEC(BS_CHAN_TIMEOUT_MS))) &&
        (0 == zbus_chan_read(&chan_setpoint, &active,
                             K_MSEC(BS_CHAN_TIMEOUT_MS)))) {
        BsState_t before = standby.state;
        uint8_t dil_fo2_pct = runtime_settings_get_dil_fo2_pct();
        BsInputs_t in = {
            .enabled = bailout_standby_is_enabled(),
            .commanded_cb = commanded,
            .active_cb = active,
            .calibrating = calibration_is_running(),
            .pressure_bar = read_pressure_bar(cells),
            .fo2_dil = (float)dil_fo2_pct / PERCENT,
            .now_ms = k_uptime_get_32(),
        };

        if (PPO2_FAIL != consensus->consensus_ppo2) {
            in.ppo2_bar = (float)consensus->precision_consensus;
        }

        PPO2_t apply = bs_service(&standby, &in);

        if ((before != BS_AWAKE) && (standby.state == BS_AWAKE)) {
            bailout_standby_set_enabled(false); /* the menu row shows Off again */
        }
        /* Update the filter before publishing, so that a repeated handset
         * frame arriving in between is already handled. */
        (void)atomic_set(&bs_filter,
                         (long)(((uint32_t)standby.state << BS_FILTER_STATE_SHIFT) |
                                standby.entry_cb));
        if (0U != apply) {
            /* chan_setpoint only: chan_setpoint_cmd stays as the diver left it
             * and no setpoint-change flush is triggered. */
            zbus_pub_checked(&chan_setpoint, &apply, K_MSEC(BS_CHAN_TIMEOUT_MS));
        }
        if (before != standby.state) {
            LOG_WRN("standby %d -> %d, reason %d", (int)before,
                    (int)standby.state, (int)standby.reason);
        }
        store_snapshot(&standby, dil_fo2_pct);
    }
}
