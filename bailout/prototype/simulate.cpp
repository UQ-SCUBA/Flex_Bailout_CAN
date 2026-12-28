// Bailout-standby simulation. Simplified physics: see README.md.
#include "bailout_standby.h"
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>
#include <algorithm>

static const double DT = 0.1, BAR_M = 0.1005, SURF = 1.013;
struct Cfg {
  double dil = .21, set = -1, start = -1;   // real mix, mix set in head, starting loop FO2
  double cal = 1, tau = 1, hold = BS_HOLD_MS / 1000., noise = .002, solenoid = 6, vo2 = 1;
  double ratio = .8, floor = BS_FLOOR_BAR;
  std::function<double(double)> depth, breathing = [](double) { return 0.; };
  double T = 600;
  bool leak = false, learn = false, follow = false; double learnBar = BS_LEARN_BAR;
  std::function<void(double, double &, double &)> fault = [](double, double &, double &) {};
};
struct Res { double wake = -1, wakePpo2 = 0, wakeDepth = 0, minBreathed = 9, below16 = 0; BsReason why = BS_WAKE_NONE; uint32_t faults = 0; BailoutStandby s; };

static Res run(const Cfg &c, unsigned seed = 1) {
  std::mt19937 g(seed); std::normal_distribution<double> N(0, 1);
  Res r; bs_init(&r.s, float(c.set < 0 ? c.dil : c.set)); if (c.learn) { bs_init_learn(&r.s, c.follow); r.s.learn_bar = c.learnBar; } r.s.ratio = c.ratio; r.s.floor_bar = c.floor; r.s.hold_ms = uint32_t(c.hold * 1000);
  double f = c.start < 0 ? c.dil : c.start, P = SURF + c.depth(0) * BAR_M;
  const double IDLE = 4, LUNG = 2;           // litres
  double n = IDLE * P, o2 = n * f, meas = f * P; bool on = false; double nextS = 0;
  bs_command(&r.s, 19, 0);
  for (double t = 0; t < c.T; t += DT) {
    P = SURF + c.depth(t) * BAR_M;
    double br = c.breathing(t);
    if (br > 0 && !on) { on = true; n += LUNG * P; o2 += LUNG * P * o2 / (n - LUNG * P); }
    if (br > 0) { double u = std::min(o2, br * c.vo2 * DT / 60); o2 -= u; n -= u; }
    if (r.s.state == BS_AWAKE && meas < .70) { double a = c.solenoid * DT / 60; o2 += a; n += a; }
    if (c.leak) { double a = .5 * P * DT / 60; o2 -= a * o2 / n; n -= a; }  // gas lost, ADV replaces it
    double full = (IDLE + (on ? LUNG : 0)) * P;
    if (n < .9 * full) { double a = .9 * full - n; n += a; o2 += a * c.dil; } // ADV
    if (n > full) { o2 *= full / n; n = full; }                               // over-pressure valve
    double pp = o2 / n * P;
    meas += (pp - meas) * DT / c.tau;
    if (br > 0) { r.minBreathed = std::min(r.minBreathed, pp); if (pp < .16) r.below16 += DT; }
    if (t >= nextS) {
      nextS += .5; double m = meas * c.cal * (1 + c.noise * N(g)), pr = P; c.fault(t, m, pr);
      BsState was = r.s.state; uint32_t ms = uint32_t(t * 1000);
      if (std::fmod(t, 10) < .5) bs_command(&r.s, 19, ms);  // handset repeats 0.19
      bs_step(&r.s, float(m), float(pr), ms); r.faults |= r.s.faults;
      if (was == BS_STANDBY && r.s.state == BS_AWAKE) { r.wake = t; r.wakePpo2 = pp; r.wakeDepth = c.depth(t); r.why = r.s.reason; }
    }
  }
  return r;
}
static std::function<double(double)> dive(double max, double down, double bottom, double up) {
  return [=](double t) { double a = max / down * 60, b = a + bottom; return t < a ? t / 60 * down : t < b ? max : std::max(0., max - (t - b) / 60 * up); };
}
static int bad = 0;
static void check(bool ok, const char *what) { printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what); bad += !ok; }

int main() {
  puts("== 1. Logic checks");
  { BailoutStandby s; bs_init(&s, .21f); check(s.setpoint_cb == 70, "starts at 0.70, not in standby");
    bs_command(&s, 19, 0); check(s.state == BS_STANDBY && s.setpoint_cb == 19, "0.19 selects standby");
    for (uint32_t t = 0; t <= 60000; t += 500) bs_step(&s, 1.05f, 5, t);
    check(s.state == BS_STANDBY, "stays asleep on diluent at 40 m");
    bs_step(&s, .80f, 5, 60500); bs_step(&s, 1.0f, 5, 62500); bs_step(&s, .80f, 5, 63000); bs_step(&s, .80f, 5, 65500); check(s.state == BS_STANDBY, "short dips do not wake it");
    bs_step(&s, .80f, 5, 66000); check(s.state == BS_AWAKE && s.setpoint_cb == 70 && s.reason == BS_WAKE_DILUENT, "3 s below 80% wakes it to 0.70");
    bs_command(&s, 19, 67000); check(s.state == BS_AWAKE, "repeated 0.19 frames do not put it back to sleep");
    bs_command(&s, 130, 68000); check(s.setpoint_cb == 130 && s.state == BS_INACTIVE, "the diver's setpoint takes over");
    bs_command(&s, 19, 69000); check(s.state == BS_STANDBY, "standby can be selected again"); 
    bs_init(&s, 0); bs_command(&s, 19, 0); bs_step(&s, .3f, 1, 0); check(s.faults & BS_FAULT_DILUENT, "missing diluent setting raises a fault");
    bs_init(&s, .21f); bs_command(&s, 19, 4294960000u); bs_step(&s, .1f, 1, 4294966000u); bs_step(&s, .1f, 1, 1704u); check(s.state == BS_AWAKE, "timer rollover is handled");
    bs_init(&s, .21f); bs_command(&s, 19, 0); for (uint32_t t = 0; t <= 12000; t += 500) bs_step(&s, NAN, 5, t);
    check(s.state == BS_STANDBY && (s.faults & BS_FAULT_PPO2), "lost PPO2 raises a fault");
    float a[] = {5, 5.02f, 0}, b[] = {5, 9, 5.01f}; check(bs_pick_pressure(a, 3) == 5.02f && bs_pick_pressure(b, 3) == 5.01f && bs_pick_pressure(a + 2, 1) == 0, "pressure sources combine correctly"); }

  puts("\n== 2. Idle unit: false wakes (2000 random dives each, 6 m or deeper, not being breathed)");
  puts("   cell error   wake at -10%   wake at -20%");
  for (double e : {0., .03, .05, .10, .15}) {
    int w[2] = {0, 0};
    for (int k = 0; k < 2; k++) for (int i = 0; i < 2000; i++) {
      std::mt19937 g(i * 7 + 1); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; c.dil = U(.21, .32); c.start = U(c.dil, .9); c.cal = 1 + U(-e, e); c.ratio = k ? .8 : .9;
      double m = U(10, 60); auto d = dive(m, U(10, 30), 300, 9); c.depth = [d](double t) { return 6 + std::max(0., d(t) - 6); }; c.T = 900;
      w[k] += run(c, i).wake >= 0; }
    printf("   up to %2.0f%%    %5.1f%%         %5.1f%%\n", e * 100, w[0] / 20., w[1] / 20.);
  }

  puts("\n== 3. Diver breathes the sleeping unit (starts at 30 s, loop full of diluent)");
  puts("   diluent depth  O2 use | wakes after  PPO2 then  lowest breathed  time <0.16");
  for (double dil : {.21, .18, .10}) for (double z : {3., 6., 10., 20., 40., 60.}) for (double v : {.5, 1.5}) {
    if ((dil == .10 && z < 10) || (dil == .21 && z > 40)) continue;
    Cfg c; c.dil = dil; c.depth = [z](double) { return z; }; c.vo2 = v; c.breathing = [](double t) { return t > 30 ? 1. : 0.; }; c.T = 900; Res r = run(c);
    printf("   %3.0f%%   %3.0f m   %.1f   | %6.0f s     %.2f       %.2f             %.0f s\n", dil * 100, z, v, r.wake < 0 ? -1 : r.wake - 30, r.wakePpo2, r.minBreathed, r.below16);
  }

  puts("\n== 4. Special cases");
  auto show = [](const char *n, const Res &r) { printf("   %-62s %s", n, r.wake < 0 ? "stays asleep" : "WAKES"); if (r.wake >= 0) printf(" at %.0f s, %.0f m, PPO2 %.2f (%s)", r.wake, r.wakeDepth, r.wakePpo2, r.why == BS_WAKE_FLOOR ? "floor" : "20% rule"); if (r.minBreathed < 9) printf(", lowest breathed %.2f, %.0f s under 0.16", r.minBreathed, r.below16); if (r.faults) printf(" [fault %u]", r.faults); puts(""); };
  { Cfg c; c.depth = dive(40, 20, 300, 9); c.T = 900; show("Air diluent, idle, 40 m and back to the surface", run(c));
    c.dil = .10; c.depth = dive(60, 20, 300, 9); show("10% O2 trimix, idle, from the surface", run(c));
    Cfg d; d.start = .7; d.depth = dive(40, 20, 300, 9); d.T = 700; show("O2-rich loop (70%), idle descent to 40 m", run(d));
    Cfg l; l.leak = true; l.depth = [](double) { return 30.; }; show("Loop leaking, ADV replacing with diluent, 30 m", run(l));
    Cfg b; b.start = .7; b.depth = [](double) { return 3.; }; b.breathing = [](double t) { return t > 30 ? 1. : 0.; }; b.T = 1500; show("O2-rich loop breathed at 3 m", run(b));
    Cfg a; a.vo2 = 1.5; a.depth = [](double t) { return t < 60 ? 20 : std::max(0., 20 - (t - 60) / 60 * 18); }; a.breathing = [](double t) { return t > 60 ? 1. : 0.; }; show("Breathed during an 18 m/min ascent from 20 m, air", run(a));
    a.dil = .18; show("Same ascent, 18% diluent", run(a));
    Cfg h; h.depth = [](double) { return 40.; }; h.breathing = [](double t) { return t > 30 ? 1. : 0.; }; h.cal = 1.15; show("Cells reading 15% high, breathed at 40 m", run(h));
    h.cal = 1; h.set = .10; show("Diluent set to 10% but really 21%, breathed at 40 m", run(h));
    h.set = -1; h.solenoid = 0; h.T = 600; show("Oxygen cylinder shut, breathed at 40 m", run(h)); h.solenoid = 6; h.T = 600;
    h.fault = [](double t, double &, double &p) { if (t > 20) p = 0; }; show("Pressure lost at 20 s, then breathed at 40 m", run(h));
    h.fault = [](double t, double &m, double &) { if (t > 20) m = 0; }; show("All PPO2 lost at 20 s, then breathed at 40 m", run(h)); }
  puts("\n== 5. Shallow limits: hard-working diver (1.5 L/min) breathes the sleeping unit");
  puts("   diluent depth  cells read | wakes after  lowest breathed  time <0.16");
  for (double dil : {.21, .18, .10}) for (double z : {0., 3., 9., 12.}) for (double e : {1., 1.1, 1.2}) {
    if (dil == .10 ? z < 9 : z > 3) continue;
    Cfg c; c.dil = dil; c.depth = [z](double) { return z; }; c.vo2 = 1.5; c.cal = e; c.breathing = [](double t) { return t > 30 ? 1. : 0.; }; c.T = 400; Res r = run(c);
    if (r.wake >= 0 && r.wake < 30) printf("   %3.0f%%   %3.0f m   %+3.0f%%      | already awake before breathing starts\n", dil * 100, z, (e - 1) * 100);
    else printf("   %3.0f%%   %3.0f m   %+3.0f%%      | %6.0f s      %.2f            %.0f s\n", dil * 100, z, (e - 1) * 100, r.wake - 30, r.minBreathed, r.below16);
  }
  puts("\n== 6. Idle at the surface or shallow: does the floor wake it?");
  for (double dil : {.21, .18, .10}) for (double z : {0., 3., 6., 9.}) {
    int w = 0; for (int i = 0; i < 500; i++) { std::mt19937 g(i); Cfg c; c.dil = dil; c.depth = [z](double) { return z; }; c.cal = std::uniform_real_distribution<double>(.95, 1.05)(g); c.T = 120; w += run(c, i).wake >= 0; }
    printf("   %3.0f%% diluent at %.0f m, cells within 5%%: wakes in %.0f%% of runs\n", dil * 100, z, w / 5.);
  }
  puts("\n== 7. Learned reference: where to take it (air diluent)");
  struct M { const char *n; bool learn, follow; double bar; };
  const std::vector<M> modes = {{"1 m", true, false, 1.11}, {"6 m", true, false, 1.61}, {"10 m", true, false, 2.01}, {"follow down", true, true, 1.61}, {"stored", false, false, 0}};
  auto use = [](Cfg &c, const M &m) { c.learn = m.learn; c.follow = m.follow; c.learnBar = m.bar; };
  for (double z : {20., 40., 60.}) {
    printf("   Idle descent to %.0f m at 20 m/min: richest starting loop that stays asleep\n     ", z);
    for (auto &m : modes) { int best = 0; for (int f = 21; f <= 95; f++) { Cfg c; use(c, m); c.start = f / 100.; c.depth = dive(z, 20, 300, 9); c.T = z * 3 + 200; if (run(c).wake >= 0) break; best = f; } printf(" %s: %d%% ", m.n, best); }
    puts("");
  }
  puts("   Loop held at PPO2 0.70 until 6 m, then idle to 40 m");
  { Cfg c; use(c, modes[1]); c.start = .43; auto d = dive(34, 20, 300, 9); c.depth = [d](double t) { return t < 5 ? 5. : 6 + d(t - 5); }; c.T = 400; Res r = run(c); printf("     6 m: %s\n", r.wake < 0 ? "asleep" : "FALSE WAKE"); }
  puts("   Flushed loop, breathed at 1.5 L/min from 200 s: seconds to wake");
  for (double z : {10., 20., 40.}) { printf("     %2.0f m: ", z); for (auto &m : modes) { Cfg c; use(c, m); c.depth = dive(z, 20, 900, 9); c.vo2 = 1.5; c.T = 800; c.breathing = [](double t) { return t > 200 ? 1. : 0.; }; Res r = run(c); printf(" %s %.0f ", m.n, r.wake < 0 ? -1 : r.wake - 200); } puts(""); }
  puts("   Breathed at 0.5 L/min while sinking from 10 m at 5 m/min to 40 m, starting 60 s in");
  for (auto &m : modes) { Cfg c; use(c, m); c.vo2 = .5; c.depth = [](double t) { return t < 60 ? std::min(10., t / 3) : std::min(40., 10 + (t - 60) / 12); }; c.breathing = [](double t) { return t > 60 ? 1. : 0.; }; c.T = 1500; Res r = run(c); printf("     %-12s wakes after %.0f s at %.0f m, PPO2 %.2f\n", m.n, r.wake - 60, r.wakeDepth, r.wakePpo2); }
  puts("   Latch: learned at 6 m, down to 30 m, up to 3 m, then breathed hard");
  { Cfg c; use(c, modes[1]); c.vo2 = 1.5; c.T = 1200; c.depth = [](double t) { return t < 90 ? t / 3 : std::max(3., 30 - (t - 90) * .15); }; c.breathing = [](double t) { return t > 400 ? 1. : 0.; }; Res r = run(c);
    if (r.wake < 400) printf("     false wake at %.0f s\n", r.wake); else printf("     still asleep at 3 m; wakes %.0f s after breathing starts, lowest breathed %.2f\n", r.wake - 400, r.minBreathed); }
  { int w = 0; for (int i = 0; i < 2000; i++) { std::mt19937 g(i); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; use(c, modes[1]); c.dil = U(.21, .32); c.start = c.dil + U(0, .1); c.cal = U(.95, 1.05); auto d = dive(U(10, 60), U(10, 30), 300, 9); c.depth = d; c.T = 1000; w += run(c, i).wake >= 0; }
    printf("   2000 random idle dives to the surface and back, loop up to 10 points rich: %.1f%% false wakes\n", w / 20.); }
  puts("\n== 8. Continuous learning: breathing the unit while sinking (0.25 row = 0.25 below 6 m, 0.21 above, 0.19 at the surface)");
  puts("   Worst case over sink rates 0.5 to 20 m/min and work rates 0.5 to 2 L/min, 6 to 40 m");
  puts("   floor  diluent  cells | slowest wake  lowest breathed  time <0.16");
  for (double fl : {.19, .21, .25}) for (double dil : {.21, .10}) for (double e : {1., 1.1, 1.2}) {
    double lo = 9, u16 = 0, slow = 0; bool never = false;
    for (double rate : {.5, 1., 2., 3., 5., 10., 20.}) for (double v : {.5, 1., 1.5, 2.}) {
      Cfg c; use(c, modes[3]); c.floor = fl; c.dil = dil; c.cal = e; c.vo2 = v; const double z0 = dil < .2 ? 16 : 6; c.depth = [=](double t) { return std::min(40., t < 60 ? z0 : z0 + (t - 60) / 60 * rate); };
      c.breathing = [](double t) { return t > 60 ? 1. : 0.; }; c.T = 4500; Res r = run(c);
      if (r.wake < 0) never = true; else slow = std::max(slow, r.wake - 60); lo = std::min(lo, r.minBreathed); u16 = std::max(u16, r.below16); }
    printf("   %.2f   %3.0f%%    %+3.0f%%   | %6.0f s%s      %.2f            %.0f s\n", fl, dil * 100, (e - 1) * 100, slow, never ? "*" : " ", lo, u16);
  }
  puts("   Idle false wakes, 2000 random dives from the surface and back, loop 21-90% O2 at the start");
  for (double fl : {.19, .21, .25}) { int w = 0, sh = 0; for (int i = 0; i < 2000; i++) { std::mt19937 g(i); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; use(c, modes[3]); c.floor = fl; c.dil = .21; c.start = i % 2 ? .21 : U(.21, .9); c.cal = U(.95, 1.05); c.depth = dive(U(10, 60), U(10, 30), 300, 9); c.T = 1000; Res r = run(c, i); w += r.wake >= 0; sh += r.wake >= 0 && r.wakeDepth < 3; }
    printf("     floor %.2f: %.1f%% (%.1f%% of dives woke shallower than 3 m)\n", fl, w / 20., sh / 20.); }
  puts("   Breathed at a constant 20 m, 1 L/min, cells accurate, stepped floor");
  { Cfg c; use(c, modes[3]); c.depth = dive(20, 20, 3000, 9); c.T = 900; c.breathing = [](double t) { return t > 200 ? 1. : 0.; }; Res r = run(c); printf("     wakes after %.0f s at PPO2 %.2f\n", r.wake - 200, r.wakePpo2); }
  puts("\n== 9. Stepped floor (0.25 / 0.21 / 0.19) with continuous learning");
  puts("   Idle false wakes, 2000 random dives each, surface to 10-60 m and back, loop 21-90% O2 at the start");
  for (double e : {.05, .10, .15, .20}) { int w = 0, sh = 0; for (int i = 0; i < 2000; i++) { std::mt19937 g(i + 5); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; use(c, modes[3]); c.start = i % 2 ? .21 : U(.21, .9); c.cal = U(1 - e, 1 + e); c.depth = dive(U(10, 60), U(10, 30), 300, 9); c.T = 1000; Res r = run(c, i); w += r.wake >= 0; sh += r.wake >= 0 && r.wakeDepth < 1.2; }
    printf("     air, cells within %2.0f%%: %.1f%% woke, %.1f%% of them at the surface\n", e * 100, w / 20., w ? 100. * sh / w : 0.); }
  puts("   Shallowest depth where an idle, flushed unit stays asleep for 5 minutes");
  for (double dil : {.21, .18, .15, .12, .10}) { printf("     %2.0f%% diluent:", dil * 100); for (double e : {1., .9}) { double z = 0; for (; z < 40; z += .5) { Cfg c; use(c, modes[3]); c.dil = dil; c.cal = e; c.depth = [z](double) { return z; }; c.T = 300; bool ok = true; for (int s = 1; s < 6; s++) ok &= run(c, s).wake < 0; if (ok) break; } printf("  cells %+.0f%%: %.1f m", (e - 1) * 100, z); } puts(""); }
  puts("   Breathed at a fixed depth or on an ascent, air: worst over 0.5 to 2 L/min");
  for (double e : {1., 1.1, 1.2}) for (int k = 0; k < 6; k++) { static const char *nm[] = {"at 3 m", "at 6.5 m", "at 10 m", "at 20 m", "ascending 20 m to 0 at 9 m/min", "ascending 20 m to 0 at 18 m/min"}; static const double zz[] = {3, 6.5, 10, 20, 20, 20};
    double lo = 9, u = 0, sl = 0; for (double v : {.5, 1., 1.5, 2.}) { Cfg c; use(c, modes[3]); c.cal = e; c.vo2 = v; c.T = 900; double z = zz[k], up = k == 4 ? 9 : k == 5 ? 18 : 0; c.depth = [=](double t) { return t < 100 ? std::min(z, t / 3) : std::max(0., z - (t - 100) / 60 * up); }; c.breathing = [](double t) { return t > 100 ? 1. : 0.; }; Res r = run(c); sl = std::max(sl, r.wake < 0 ? 9999 : r.wake - 100); lo = std::min(lo, r.minBreathed); u = std::max(u, r.below16); }
    printf("     cells %+3.0f%%  %-32s slowest wake %4.0f s  lowest breathed %.2f  %.0f s <0.16\n", (e - 1) * 100, nm[k], sl, lo, u); }
  { BailoutStandby s; bs_init_learn(&s, true); bs_command(&s, 19, 0); s.floor_bar = BS_FLOOR_BAR; float p[] = {1.f, 1.3f, 1.7f, 1.3f, 1.f}, want[] = {.19f, .21f, .25f, .21f, .19f}; bool ok = true; for (int i = 0; i < 5; i++) { s.pressure_bar = p[i]; ok &= std::fabs(bs_threshold(&s) - want[i]) < 1e-6; } check(ok, "floor steps at 1 m and 6 m, both ways"); }
  puts("\n== 10. Cell lag and wake delay: stepped floor, continuous learning, air, cells accurate");
  puts("   lag  delay | lowest PPO2 breathed:  3 m   6.5 m  sinking  up 9 m/min  up 18 m/min | idle false wakes (cells within 5%)");
  for (double tau : {4., 1.}) for (double hold : {3., 2., 1., 0.5}) {
    double lo[5] = {9, 9, 9, 9, 9};
    for (int k = 0; k < 5; k++) for (double v : {.5, 1., 1.5, 2.}) for (double rate : {.5, 1., 3., 5., 20.}) {
      if (k != 2 && rate > .5) continue;
      Cfg c; use(c, modes[3]); c.tau = tau; c.hold = hold; c.vo2 = v; c.T = k == 2 ? 4500 : 900;
      if (k == 2) { c.depth = [=](double t) { return std::min(40., t < 60 ? 6. : 6 + (t - 60) / 60 * rate); }; c.breathing = [](double t) { return t > 60 ? 1. : 0.; }; }
      else { double z = k == 0 ? 3 : k == 1 ? 6.5 : 20, up = k == 3 ? 9 : k == 4 ? 18 : 0; c.depth = [=](double t) { return t < 100 ? std::min(z, t / 3) : std::max(0., z - (t - 100) / 60 * up); }; c.breathing = [](double t) { return t > 100 ? 1. : 0.; }; }
      lo[k] = std::min(lo[k], run(c).minBreathed); }
    int w = 0; for (int i = 0; i < 2000; i++) { std::mt19937 g(i + 5); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; use(c, modes[3]); c.tau = tau; c.hold = hold; c.start = i % 2 ? .21 : U(.21, .9); c.cal = U(.95, 1.05); c.depth = dive(U(10, 60), U(10, 30), 300, 9); c.T = 1000; w += run(c, i).wake >= 0; }
    printf("   %.0f s  %.1f s |                       %.3f  %.3f  %.3f    %.3f       %.3f      | %.1f%%\n", tau, hold, lo[0], lo[1], lo[2], lo[3], lo[4], w / 20.);
  }
  puts("\n== 11. Head set to 21%, a different diluent plugged in (stepped floor)");
  puts("   Idle false wakes, 2000 random dives each to 10-60 m: percent of dives, split by where it woke");
  puts("   diluent  cells  start             | total | shallower than 6 m | deeper, floor | deeper, 80% rule");
  for (int st = 0; st < 2; st++) for (double dil : {.18, .19, .20, .21, .32}) for (double e : {.02, .05, .10}) {
    int w = 0, sh = 0, fl = 0, ru = 0;
    for (int i = 0; i < 2000; i++) { std::mt19937 g(i + 9); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
      Cfg c; c.set = .21; c.dil = dil; c.cal = U(1 - e, 1 + e); double z = U(10, 60), up = U(5, 12);
      if (st == 0) { c.depth = dive(z, U(10, 30), 300, up); c.T = 1200; }
      else { double dn = U(10, 30), z0 = 6.5; c.depth = [=](double t) { double a = (z - z0) / dn * 60, b = a + 300; return t < a ? z0 + t / 60 * dn : t < b ? z : std::max(z0, z - (t - b) / 60 * up); }; c.T = 1200; }
      Res r = run(c, i); if (r.wake < 0) continue; w++; if (r.wakeDepth < 6) sh++; else if (r.why == BS_WAKE_FLOOR) fl++; else ru++; }
    printf("   %3.0f%%     %2.0f%%    %-17s | %5.1f | %5.1f              | %5.1f         | %5.1f\n", dil * 100, e * 100, st ? "stays below 6 m" : "surface, flushed", w / 20., sh / 20., fl / 20., ru / 20.);
  }
  puts("   Breathed at a fixed depth, worst over 0.5 to 2 L/min, cells accurate: slowest wake / PPO2 at wake / lowest breathed");
  for (double z : {3., 10., 20., 40.}) { printf("     %2.0f m:", z); for (double dil : {.18, .21, .32}) for (int m = 0; m < 2; m++) { double sl = 0, lo = 9, pw = 9; bool early = false;
      for (double v : {.5, 1., 1.5, 2.}) { Cfg c; c.set = .21; c.dil = dil; if (m) use(c, modes[3]); c.vo2 = v; c.T = 1500; c.depth = [z](double t) { return std::min(z, t / 3); }; c.start = dil; if (z < 5) c.depth = [z](double) { return z; }; c.breathing = [](double t) { return t > 200 ? 1. : 0.; }; Res r = run(c); if (r.wake >= 0 && r.wake < 200) early = true; sl = std::max(sl, r.wake < 0 ? 9999 : r.wake - 200); lo = std::min(lo, r.minBreathed); pw = std::min(pw, r.wakePpo2); }
      if (early) printf("  %2.0f%% %s: awake early", dil * 100, m ? "learn" : "set21"); else printf("  %2.0f%% %s: %.0fs/%.2f/%.2f", dil * 100, m ? "learn" : "set21", sl, pw, lo); } puts(""); }
  puts("   Breathed while sinking 6 to 40 m (0.5 to 20 m/min, 0.5 to 2 L/min), cells accurate");
  for (double dil : {.18, .21, .32}) for (int m = 0; m < 2; m++) { double sl = 0, lo = 9; for (double rate : {.5, 1., 3., 5., 10., 20.}) for (double v : {.5, 1., 1.5, 2.}) { Cfg c; c.set = .21; c.dil = dil; if (m) use(c, modes[3]); c.vo2 = v; c.T = 4500; c.depth = [=](double t) { return std::min(40., t < 60 ? 6.2 : 6.2 + (t - 60) / 60 * rate); }; c.breathing = [](double t) { return t > 60 ? 1. : 0.; }; Res r = run(c); sl = std::max(sl, r.wake < 0 ? 9999 : r.wake - 60); lo = std::min(lo, r.minBreathed); }
    printf("     %2.0f%% %-11s slowest wake %4.0f s, lowest breathed %.2f\n", dil * 100, m ? "continuous" : "set to 21%", sl, lo); }
  printf("\n%s\n", bad ? "LOGIC CHECKS FAILED" : "All logic checks passed"); return bad != 0;
}
