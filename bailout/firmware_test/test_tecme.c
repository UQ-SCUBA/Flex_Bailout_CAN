/* Runs the real TECME source files on a PC: standby logic and glue, saved
 * settings, handset menu, and dives through the real PID maths. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "bailout_standby.h"
#include "bailout_standby_service.h"
#include "divecan_channels.h"
#include "ppo2_control_math.h"
#include "runtime_settings.h"
#include "uds_settings.h"
#include "errors.h"
#include <zephyr/settings/settings.h>

uint32_t host_now_ms;
static PPO2_t sp = 70, cmd = 70; static uint16_t atmos; static bool cal;
const struct zbus_channel chan_setpoint = {&sp, 1}, chan_setpoint_cmd = {&cmd, 1}, chan_atmos_pressure = {&atmos, 2};
void zbus_pub_checked(const struct zbus_channel *c, const void *m, k_timeout_t t) { zbus_chan_pub(c, m, t); }
bool calibration_is_running(void) { return cal; }
void op_error_publish(OpError_t c, uint32_t d) { (void)c; (void)d; }
int settings_subsys_init(void) { return 0; }

/* ---- fake flash ---- */
static struct { char k[16]; uint8_t v[16]; size_t n; } nv[32]; static int nnv;
extern int (*host_settings_set)(const char *, size_t, settings_read_cb, void *);
Status_t ext_flash_settings_save_one(const char *k, const void *v, size_t n) { int i = 0; while (i < nnv && strcmp(nv[i].k, k)) i++; if (i == nnv) { nnv++; strcpy(nv[i].k, k); } memcpy(nv[i].v, v, n); nv[i].n = n; return 0; }
static ssize_t rd(void *a, void *d, size_t n) { int i = *(int *)a; memcpy(d, nv[i].v, MIN(n, nv[i].n)); return (ssize_t)MIN(n, nv[i].n); }
Status_t ext_flash_settings_load_subtree(const char *s) { (void)s; for (int i = 0; i < nnv; i++) host_settings_set(nv[i].k + 3, nv[i].n, rd, &i); return 0; }

static int bad; static void check(bool ok, const char *w) { printf("  [%s] %s\n", ok ? "PASS" : "FAIL", w); bad += !ok; }
/* What RespSetpoint() in divecan_rx.c does with a handset frame. */
static void handset(uint8_t v) { PPO2_t s = clamp_setpoint_cb(v), a = bailout_standby_filter(s); sp = a; cmd = s; }
static BsSnapshot_t snap(void) { BsSnapshot_t s; bailout_standby_get_snapshot(&s); return s; }
static void pass(float ppo2, float bar, bool cells_ok) {
  OxygenCellMsg_t c[3] = {0}; ConsensusMsg_t m = {0};
  for (int i = 0; i < 3; i++) { c[i].status = CELL_OK; c[i].timestamp_ticks = cells_ok ? (int64_t)host_now_ms : (int64_t)host_now_ms - 5000; c[i].ambient_pressure_ubar = (int32_t)(bar * 1e6f); }
  m.precision_consensus = ppo2; m.consensus_ppo2 = ppo2 > 0 ? (PPO2_t)(ppo2 * 100) : PPO2_FAIL;
  bailout_standby_run(c, &m); host_now_ms += 100; }
static void hold(float p, float bar, int ms) { for (int t = 0; t < ms; t += 100) pass(p, bar, true); }
static void reset(void) { cal = false; bailout_standby_set_enabled(false); pass(.7f, 1, true); handset(100); pass(.7f, 1, true); handset(70); pass(.7f, 1, true); }
static void sleep_now(void) { UDS_MenuSaveSettingValue(1, 1); pass(.7f, 1, true); pass(.7f, 1, true); }

typedef struct { double wake, wakePp, lo, lo16; bool woke; } R;
/* Dive with TECME's PID, 5 s solenoid cycle and default gains. */
static R dive(double dil, double depth, double sink, double up, double vo2, double flow, double t0, bool mk15, bool breathe) {
  reset(); atmos = 1013; PIDState_t pid; pid_state_init(&pid, PID_DEFAULT_KP, PID_DEFAULT_KI, PID_DEFAULT_KD);
  double P = 1.013, n = 4 * P, o2 = n * dil, meas = dil * P, onUntil = -1, cycleEnd = 0; bool lung = false; float duty = 0; R r = {-1, 0, 9, 0, false};
  bailout_standby_set_enabled(true);
  for (double t = 0; t < 900; t += .1) {
    double z = t < t0 ? fmin(depth, t / 3) : sink > 0 ? fmin(40, depth + (t - t0) / 60 * sink) : fmax(0, depth - (t - t0) / 60 * up);
    P = 1.013 + z * .1005; bool br = breathe && t >= t0;
    if (br && !lung) { lung = true; double f = o2 / n; n += 2 * P; o2 += 2 * P * f; }
    if (br) { double u = fmin(o2, vo2 * .1 / 60); o2 -= u; n -= u; }
    if (t < onUntil) { o2 += flow * .1 / 60; n += flow * .1 / 60; }
    double full = (lung ? 6 : 4) * P; if (n < .9 * full) { double a = .9 * full - n; n += a; o2 += a * dil; } if (n > full) { o2 *= full / n; n = full; }
    double pp = o2 / n * P; meas += (pp - meas) * .1; atmos = (uint16_t)(P * 1000);
    if (fmod(t, 10) < .05) handset(70);
    pass((float)meas, (float)P, true);
    duty = pid_update(sp / 100.f, (float)meas, &pid); if (meas > sp / 100.) duty = 0;
    if (t >= cycleEnd) { if (mk15) { bool f = sp / 100. > meas; onUntil = f ? t + 1.5 : -1; cycleEnd = t + (f ? 7.5 : 6); }
      else { FireTiming_t ft = pid_compute_fire_timing(duty, atmos, true, 5000, 100, 4900); onUntil = ft.should_fire ? t + ft.on_duration_us / 1e6 : -1; cycleEnd = t + 5; } }
    if (!r.woke && snap().state == BS_AWAKE) { r.woke = true; r.wake = t - t0; r.wakePp = pp; }
    if (br) { r.lo = fmin(r.lo, pp); if (pp < .16) r.lo16 += .1; }
  }
  return r; }

int main(void) {
  RuntimeSettings_t rs;
  puts("== Menu and saved setting");
  runtime_settings_load(&rs);
  check(runtime_settings_get_dil_fo2_pct() == 21, "Dil O2 defaults to 21");
  check(UDS_GetSettingCount() == 14 && UDS_MenuGetSettingCount() == 5, "14 settings, five rows on page 1");
  check(!strcmp(UDS_MenuGetSettingInfo(0)->label, "Page") && UDS_MenuGetSettingInfo(0)->option_count == 4, "Page row offers four pages");
  check(!strcmp(UDS_MenuGetSettingInfo(1)->label, "Bailout") && !strcmp(UDS_MenuGetSettingInfo(2)->label, "Dil O2"), "Bailout then Dil O2 lead page 1");
  bool ok = true; for (uint8_t i = 0; i < 8; i++) ok &= UDS_MenuSetSettingValue(2, i) && runtime_settings_get_dil_fo2_pct() == atoi(UDS_MenuGetSettingOptionLabel(2, i)) && UDS_MenuGetSettingValue(2) == i;
  check(ok, "every option sets the percentage it shows");
  check(!UDS_MenuSetSettingValue(2, 8) && runtime_settings_get_dil_fo2_pct() == 10, "a ninth option is refused");
  check(UDS_MenuSaveSettingValue(2, 3) && runtime_settings_get_dil_fo2_pct() == 32, "saving 32% works");
  { int i = 0; while (i < nnv && strcmp(nv[i].k, "rt/dil")) i++; uint8_t v = 99; check(i < nnv && nv[i].v[0] == 32, "32 is stored under rt/dil");
    host_settings_set("dil", 1, rd, &i); nv[i].v[0] = v; host_settings_set("dil", 1, rd, &i); check(runtime_settings_get_dil_fo2_pct() == 32, "a corrupt stored value is ignored"); }
  ok = true; for (uint8_t p = 0; p < 4; p++) { UDS_MenuSetSettingValue(0, p); for (uint8_t i = 1; i < UDS_MenuGetSettingCount(); i++) ok &= UDS_MenuGetSettingInfo(i) != NULL; } UDS_MenuSetSettingValue(0, 0);
  check(ok, "all four pages open"); UDS_MenuSaveSettingValue(2, 0);

  check(UDS_MenuGetSettingValue(1) == 0 && UDS_MenuSaveSettingValue(1, 1) && UDS_MenuGetSettingValue(1) == 1, "Bailout starts Off and can be saved On");
  { int i = 0; while (i < nnv && strncmp(nv[i].k, "rt/ba", 5)) i++; check(i == nnv, "Bailout is not stored, so a restart clears it"); } UDS_MenuSaveSettingValue(1, 0);
  puts("== 0.19 is an ordinary setpoint again");
  reset(); handset(19); hold(.1f, 3, 20000); check(sp == 19 && snap().state == BS_INACTIVE, "0.19 with Bailout Off never wakes or changes");
  puts("== Standby, wake-up and what can interrupt it");
  reset(); sleep_now(); check(sp == 19 && cmd == 70 && snap().state == BS_STANDBY, "Bailout On sleeps with the handset still at 0.70");
  handset(70); hold(.60f, 3, 5000); check(sp == 19 && snap().state == BS_STANDBY, "a repeated 0.70 frame does not wake it"); check(snap().threshold_mbar == 504, "threshold is 80% of 21% at 3 bar (0.504)");
  hold(.45f, 3, 2900); check(sp == 19, "not yet awake after 2.9 s below"); hold(.45f, 3, 400); check(sp == 70 && snap().state == BS_AWAKE && snap().reason == BS_WAKE_DILUENT, "awake at the handset's 0.70 after 3 s below");
  check(UDS_MenuGetSettingValue(1) == 0, "the menu row shows Off after waking"); handset(70); hold(.45f, 3, 500); check(sp == 70, "a repeated frame leaves it awake");
  reset(); handset(130); sleep_now(); hold(.1f, 3, 4000); check(sp == 130, "wakes to 1.30 if that is the handset's setpoint");
  reset(); sleep_now(); handset(130); check(sp == 130, "changing setpoint starts control at once"); pass(.6f, 3, true); check(sp == 130 && snap().state == BS_AWAKE && snap().reason == BS_WAKE_SETPOINT && !UDS_MenuGetSettingValue(1), "and ends standby"); hold(.6f, 3, 200); handset(70); hold(.6f, 3, 300); check(sp == 70 && snap().state == BS_INACTIVE, "later setpoints work normally");
  reset(); sleep_now(); handset(19); hold(.6f, 3, 300); check(sp == 19 && snap().state != BS_STANDBY, "changing to 0.19 ends standby and stays at 0.19");
  reset(); handset(19); sleep_now(); hold(.1f, 3, 4000); check(sp == 70 && snap().state == BS_AWAKE, "handset at 0.19: wakes to 0.70"); handset(19); check(sp == 70, "and a repeated 0.19 does not stop it"); handset(100); pass(.6f, 3, true); handset(19); hold(.6f, 3, 300); check(sp == 19, "choosing 0.19 afresh still works");
  reset(); sleep_now(); UDS_MenuSaveSettingValue(1, 0); hold(.6f, 3, 300); check(sp == 70 && snap().state == BS_INACTIVE, "Bailout Off restores the handset's setpoint");
  reset(); sleep_now(); hold(.1f, 3, 4000); sleep_now(); check(sp == 19 && snap().state == BS_STANDBY, "it can be put back to sleep after waking"); 
  reset(); sleep_now(); sp = 70; hold(.6f, 3, 300); check(snap().state == BS_AWAKE && snap().reason == BS_WAKE_OVERRIDE && sp == 70, "handset loss wakes it"); handset(70); hold(.6f, 3, 500); check(sp == 70, "and it stays awake when the handset returns");
  reset(); sleep_now(); cal = true; hold(.1f, 3, 8000); check(sp == 19 && snap().state == BS_STANDBY, "calibration does not trigger a wake"); cal = false; hold(.6f, 3, 500); check(snap().state == BS_STANDBY && sp == 19, "and standby carries on afterwards");
  reset(); sleep_now(); cal = true; handset(130); sp = 19; cal = false; hold(.6f, 3, 300); check(sp == 130, "a setpoint chosen during calibration is not lost");
  reset(); sleep_now(); hold(.1f, 3, 4000); cal = true; sp = 19; hold(.1f, 3, 500); check(sp == 19, "while awake, calibration may hold 0.19"); cal = false; hold(.1f, 3, 200); check(sp == 70, "0.70 comes back if calibration leaves 0.19 behind");
  reset(); sleep_now(); hold(0, 3, 12000); check(snap().state == BS_STANDBY && (snap().faults & BS_FAULT_PPO2), "no PPO2: stays asleep and raises a fault"); hold(.6f, 3, 200); check(!snap().faults, "the fault clears");
  reset(); atmos = 0; UDS_MenuSaveSettingValue(1, 1); for (int i = 0; i < 120; i++) pass(.6f, 3, false); check((snap().faults & BS_FAULT_PRESSURE) && snap().threshold_mbar == 190, "no fresh pressure: 0.19 floor only, fault raised");
  reset(); atmos = 3000; UDS_MenuSaveSettingValue(1, 1); for (int i = 0; i < 20; i++) pass(.6f, 1, false); check(snap().pressure_mbar == 3000, "silent cells: the handset's pressure is used, not old cell data");
  UDS_MenuSaveSettingValue(2, 3); reset(); sleep_now(); hold(.9f, 3, 300); check(snap().dil_fo2_pct == 32 && abs(snap().threshold_mbar - 768) < 2, "changing Dil O2 to 32 moves the threshold"); UDS_MenuSaveSettingValue(2, 0);

  puts("== Dives through the real PID (air diluent, Dil O2 at 21, 1 s cells)");
  puts("   lowest PPO2 breathed / seconds below 0.16, worst over 0.5, 1, 1.5 and 2 L/min");
  static const struct { const char *n; double d, s, u; } k[] = {{"staying at 3 m", 3, 0, 0}, {"staying at 6.5 m", 6.5, 0, 0}, {"staying at 20 m", 20, 0, 0}, {"sinking 5 m/min from 6 m", 6.2, 5, 0}, {"20 m to surface, 9 m/min", 20, 0, 9}, {"20 m to surface, 18 m/min", 20, 0, 18}};
  printf("   %-28s", ""); for (int c = 0; c < 2; c++) for (int f = 0; f < 3; f++) printf("%s %2d L/min  ", c ? "MK15" : "PID ", (int[]){6, 10, 15}[f]); puts("");
  for (int i = 0; i < 6; i++) { printf("   %-28s", k[i].n); for (int c = 0; c < 2; c++) for (int f = 0; f < 3; f++) { double lo = 9, u = 0; for (double v = .5; v < 2.1; v += .5) { R r = dive(.21, k[i].d, k[i].s, k[i].u, v, (double[]){6, 10, 15}[f], 100, c, true); lo = fmin(lo, r.lo); u = fmax(u, r.lo16); } printf(" %.2f / %3.0f s  ", lo, u); } puts(""); }
  bool idle = true; for (double d = 10; d <= 60; d += 10) for (double u = 6; u <= 18; u += 6) idle &= !dive(.21, d, 0, u, 0, 10, 300, false, false).woke;
  check(idle, "idle air loop: no wake on 18 dives to 10-60 m and back");
  printf("\n%s\n", bad ? "FAILED" : "All checks passed"); return bad != 0; }
