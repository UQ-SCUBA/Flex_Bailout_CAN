/**
 * @file bailout_standby.h
 * @brief Bailout standby: keep an idle unit's solenoid quiet until its loop is
 *        being breathed.
 *
 * The handset menu row "Bailout" puts the unit in standby. The controller is then
 * held at 0.19 bar whatever setpoint the handset shows. It wakes, to the
 * handset's setpoint, when:
 *  - loop PPO2 stays below the higher of 80% of the diluent PPO2 at the current
 *    ambient pressure and a depth-dependent floor;
 *  - the handset's setpoint is changed; or
 *  - the handset is lost, or the menu row is set to Off.
 * Waking sets the row back to Off, and so does a restart.
 *
 * Pure logic: no kernel, zbus or logging calls. bailout_standby_service.c
 * connects it to the channels.
 */
#ifndef BAILOUT_STANDBY_H
#define BAILOUT_STANDBY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BS_SLEEP_CB      19U    /**< Setpoint the controller is held at while asleep */
#define BS_WAKE_CB       70U    /**< Used on waking if the handset itself is at 0.19 */
#define BS_RATIO         0.80f  /**< Wake at this fraction of diluent PPO2 */
#define BS_HOLD_MS       3000U  /**< PPO2 must stay below the threshold this long */
#define BS_STALE_MS      10000U /**< Input missing this long raises a fault */

#define BS_TOP_PRESSURE  1.10f  /**< Absolute bar, about 1 m */
#define BS_DEEP_PRESSURE 1.61f  /**< Absolute bar, about 6 m */
#define BS_FLOOR_TOP_BAR 0.19f  /**< Floor above about 1 m, where air is itself 0.21 */
#define BS_FLOOR_MID_BAR 0.21f  /**< Floor from about 1 m to 6 m */
#define BS_FLOOR_BAR     0.25f  /**< Floor below about 6 m */

#define BS_PRESSURE_MIN_BAR 0.5f
#define BS_PRESSURE_MAX_BAR 31.0f
#define BS_PRESSURE_SOURCES 4U  /**< Three cells plus the handset */

typedef enum {
    BS_INACTIVE = 0, /**< Normal operation */
    BS_STANDBY,      /**< Asleep, watching the loop */
    BS_AWAKE,        /**< Woken by itself; cleared by the next setpoint change */
} BsState_t;

typedef enum {
    BS_WAKE_NONE = 0,
    BS_WAKE_DILUENT,  /**< PPO2 fell below 80% of diluent PPO2 */
    BS_WAKE_FLOOR,    /**< PPO2 fell below the floor */
    BS_WAKE_SETPOINT, /**< The diver changed the setpoint */
    BS_WAKE_OVERRIDE, /**< Something else raised it, e.g. handset loss */
} BsReason_t;

enum {
    BS_FAULT_PPO2 = 1U << 0,     /**< No valid PPO2 */
    BS_FAULT_PRESSURE = 1U << 1, /**< No valid ambient pressure */
};

typedef struct {
    BsState_t state;
    BsReason_t reason;
    uint8_t entry_cb; /**< Handset setpoint when standby was switched on */
    uint8_t faults;
    bool below;
    uint32_t below_since_ms;
    uint32_t ppo2_ms;
    uint32_t pressure_ms;
    float pressure_bar;
    float fo2_dil;
} BailoutStandby_t;

/** @brief One service pass worth of inputs. */
typedef struct {
    bool enabled;         /**< Menu row is On */
    uint8_t commanded_cb; /**< Last setpoint chosen by the diver */
    uint8_t active_cb;    /**< Setpoint the controller is using now */
    bool calibrating;     /**< Calibration owns the setpoint; do nothing */
    float ppo2_bar;       /**< Consensus PPO2, 0 if invalid */
    float pressure_bar;   /**< Ambient pressure, 0 if invalid */
    float fo2_dil;        /**< Diluent O2 fraction */
    uint32_t now_ms;
} BsInputs_t;

/** @brief Wake threshold in bar at the last known pressure. */
float bs_threshold(const BailoutStandby_t *s);

/**
 * @brief Run one pass.
 * @return Setpoint to apply now in centibar, or 0 to leave it alone.
 */
uint8_t bs_service(BailoutStandby_t *s, const BsInputs_t *in);

/**
 * @brief Upper median of the plausible readings; 0 if there are none.
 *
 * With an even count the higher middle value is used, which wakes sooner.
 */
float bs_pick_pressure(const float *bar, size_t n);

/* ---- Firmware glue (bailout_standby_service.c) ---- */

/** @brief Diagnostic copy of the standby state. */
typedef struct {
    uint8_t state;
    uint8_t reason;
    uint8_t faults;
    uint8_t dil_fo2_pct;
    uint16_t threshold_mbar;
    uint16_t pressure_mbar;
} BsSnapshot_t;

/** @brief Switch standby on or off from the handset menu. Not saved to flash. */
void bailout_standby_set_enabled(bool on);

/** @brief True while standby is switched on; false again once it has woken. */
bool bailout_standby_is_enabled(void);

/**
 * @brief Setpoint to publish for a handset or UDS request.
 *
 * The handset may repeat its setpoint frame. While asleep, a repeat of the
 * setpoint that was already selected must not start the controller. After
 * waking from a handset setpoint of 0.19, a repeat must not stop it.
 */
uint8_t bailout_standby_filter(uint8_t requested_cb);

void bailout_standby_get_snapshot(BsSnapshot_t *out);

#endif /* BAILOUT_STANDBY_H */
