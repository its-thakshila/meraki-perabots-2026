// Virtual electronics core. See vhw.h. One process = one ESP32 boot.
// Exit codes: 0 Webots closed, 3 esp_restart(), 4 brownout reset, 5 boot failed, 6 fuse blown.
#include "vhw.h"

#include <fcntl.h>
#include <io.h>

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <queue>
#include <random>
#include <set>
#include <sstream>

#include "Arduino.h"
#include "Preferences.h"
#include "Wire.h"

void setup();
void loop();

namespace vhw {

uint64_t now_ns = 0, interval_t0 = 0;
static uint64_t next_boundary = 0;
static uint32_t tick_no = 0;
SFrame S_prev{}, S_next{};
std::map<std::string, double> rail_v;
std::map<std::string, std::unique_ptr<Device>> devices;
static std::mt19937_64 rng(1);
static bool in_isr = false;

// ---------------------------------------------------------------- params
std::string Params::str(const std::string& k, const std::string& d) const {
  auto it = find(k);
  return it == end() ? d : it->second;
}
double Params::num(const std::string& k, double d) const {
  auto it = find(k);
  return it == end() || it->second.empty() ? d : atof(it->second.c_str());
}
double Device::rail_v() const {
  auto r = p.str("rail");
  if (r.empty()) return 3.3;
  auto it = vhw::rail_v.find(r);
  return it == vhw::rail_v.end() ? 0 : it->second;
}
bool Device::powered() const {
  auto r = p.str("rail");
  if (r.empty()) return true;
  double v = rail_v();
  return r == "3V3" ? v > 2.7 : (r == "5V" ? v > 4.0 : v > 4.0);
}

double frac() { return std::min(1.0, std::max(0.0, double(now_ns - interval_t0) / double(TICK_NS))); }
float lerp_f(float a, float b) { return float(a + (b - a) * frac()); }
double lerp_d(double a, double b) { return a + (b - a) * frac(); }
double rng_uniform() { return std::uniform_real_distribution<double>(0, 1)(rng); }
double rng_gauss(double s) { return std::normal_distribution<double>(0, s)(rng); }

// ---------------------------------------------------------------- reporting
void report(const char* level, const char* fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  fprintf(stderr, "VHW %.3f %s %s\n", now_ns / 1e9, level, buf);
  fflush(stderr);
}
void report_once(const std::string& key, const char* level, const char* fmt, ...) {
  static std::set<std::string> seen;
  if (!seen.insert(key).second) return;
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  report(level, "%s", buf);
}

// ---------------------------------------------------------------- events
struct Ev {
  uint64_t t, seq;
  std::function<void()> fn;
  bool operator>(const Ev& o) const { return t != o.t ? t > o.t : seq > o.seq; }
};
static std::priority_queue<Ev, std::vector<Ev>, std::greater<Ev>> evq;
static uint64_t ev_seq = 0;
void schedule(uint64_t t, std::function<void()> fn) { evq.push({std::max(t, now_ns), ev_seq++, std::move(fn)}); }

static void boundary();
void advance(uint64_t dt) {
  uint64_t target = now_ns + dt;
  for (;;) {
    uint64_t te = evq.empty() ? UINT64_MAX : evq.top().t;
    uint64_t t = std::min(te, next_boundary);
    if (t > target) break;
    now_ns = t;
    if (next_boundary <= te) {
      boundary();
      next_boundary += TICK_NS;
    } else {
      auto ev = evq.top();
      evq.pop();
      ev.fn();
    }
  }
  now_ns = target;
}

// ---------------------------------------------------------------- netlist: GPIO side
struct Conn { Device* dev; std::string pin; };
struct Gpio {
  bool exists = false;
  int mode = 0;           // 0 = never configured (input, floating)
  int out = 0;
  std::vector<Conn> conns;
  bool i2c = false;
  double div_ratio = 1.0;
  double ext_pullup = 0;
  std::string pullup_rail;
  int ledc = -1;
  void (*isr)() = nullptr;
  int isr_mode = 0;
  int level = -1;          // last computed input level
};
static Gpio gpio[40];
static std::map<std::string, std::vector<int>> devpin_gpio;   // "dev.pin" -> gpios
static std::map<std::string, int> devpin_pcf;                 // "dev.pin" -> PCF bit
static Device* pcf_dev = nullptr;
static int i2c_sda = -1, i2c_scl = -1;
uint8_t pcf_latch_cache = 0xFF;

bool has_connection(Device* d, const std::string& pin) {
  std::string key = d->name + "." + pin;
  return devpin_gpio.count(key) || devpin_pcf.count(key);
}
// level on a PCF8574 pin whose latch is 1 (weak pull-up): whatever the wired device drives
int pcf_external(int bit) {
  for (auto& [key, b] : devpin_pcf) {
    if (b != bit) continue;
    auto dot = key.find('.');
    auto it = devices.find(key.substr(0, dot));
    if (it == devices.end()) continue;
    int l;
    double v;
    if (it->second->drives(key.substr(dot + 1), l, v)) return l;
  }
  return 1;
}
void pcf_latch_changed(uint8_t o, uint8_t n) {
  for (auto& [key, b] : devpin_pcf) {
    if (((o ^ n) >> b & 1) == 0) continue;
    auto dot = key.find('.');
    auto it = devices.find(key.substr(0, dot));
    if (it != devices.end()) it->second->on_input(key.substr(dot + 1), (n >> b) & 1);
  }
}

static bool input_only(int p) { return p >= 34 && p <= 39; }

static int compute_level(int g, double* volts_out = nullptr) {
  Gpio& G = gpio[g];
  if (G.mode == OUTPUT || G.ledc >= 0) return G.out;
  int lvl = -1;
  double v = 0;
  for (auto& c : G.conns) {
    int l;
    double vv = 0;
    if (c.dev->drives(c.pin, l, vv)) {
      double at_pin = vv * G.div_ratio;
      if (at_pin > 3.6)
        report_once("ov" + std::to_string(g), "ERROR",
                    "GPIO%d sees %.2f V from %s.%s (abs max 3.6 V) - this would damage the ESP32 input", g, at_pin,
                    c.dev->name.c_str(), c.pin.c_str());
      if (lvl >= 0 && lvl != l)
        report_once("cont" + std::to_string(g), "ERROR", "GPIO%d is driven high and low by two devices", g);
      lvl = l;
      v = at_pin;
    }
  }
  if (lvl < 0) {
    bool pu = (G.mode & PULLUP) && !input_only(g);
    bool pd = (G.mode & PULLDOWN) && !input_only(g);
    if (G.ext_pullup > 0) {
      auto it = rail_v.find(G.pullup_rail);
      pu = pu || (it != rail_v.end() && it->second > 2.0);
    }
    if (pu) lvl = 1, v = 3.3;
    else if (pd) lvl = 0;
    else lvl = rng_uniform() < 0.5 ? 0 : 1;   // floating input
  }
  if (volts_out) *volts_out = v;
  return lvl;
}

static void gpio_refresh(int g) {
  Gpio& G = gpio[g];
  if (G.mode == OUTPUT) return;
  int l = compute_level(g);
  int old = G.level;
  G.level = l;
  if (old < 0 || old == l || !G.isr) return;
  bool fire = (G.isr_mode == CHANGE) || (G.isr_mode == RISING && l == 1) || (G.isr_mode == FALLING && l == 0);
  if (fire) {
    in_isr = true;
    G.isr();
    in_isr = false;
  }
}

void device_output_changed(Device* d, const std::string& pin) {
  auto it = devpin_gpio.find(d->name + "." + pin);
  if (it != devpin_gpio.end())
    for (int g : it->second) gpio_refresh(g);
}

int input_level(Device* d, const std::string& pin) {
  std::string key = d->name + "." + pin;
  auto it = devpin_gpio.find(key);
  if (it != devpin_gpio.end() && !it->second.empty()) {
    Gpio& G = gpio[it->second[0]];
    if (G.ledc >= 0) return G.out;
    if (G.mode == OUTPUT) return G.out;
    return 0;  // floating CMOS input: modules (TB6612, servo) treat as low
  }
  auto ip = devpin_pcf.find(key);
  if (ip != devpin_pcf.end()) return (pcf_latch_cache >> ip->second) & 1;   // quasi-bidirectional: 1 = weak high
  std::string tie = d->p.str(pin);                                         // e.g. stby=3V3
  if (!tie.empty()) {
    if (tie == "GND") return 0;
    auto r = rail_v.find(tie);
    return r != rail_v.end() && r->second > 2.0;
  }
  return 0;
}

static struct Ledc { double freq = 0; int res = 0; uint32_t duty = 0; } ledc[16];

double input_pwm(Device* d, const std::string& pin, double* freq) {
  auto it = devpin_gpio.find(d->name + "." + pin);
  if (freq) *freq = 0;
  if (it == devpin_gpio.end() || it->second.empty()) return input_level(d, pin);
  Gpio& G = gpio[it->second[0]];
  if (G.ledc >= 0) {
    Ledc& L = ledc[G.ledc];
    if (freq) *freq = L.freq;
    if (L.res <= 0) return 0;
    return std::min(1.0, double(L.duty) / double(1u << L.res));
  }
  return (G.mode == OUTPUT && G.out) ? 1.0 : 0.0;
}

// ---------------------------------------------------------------- netlist loading
static std::map<std::string, double> batt;
static std::map<std::string, Params> rails;

static Params kv(std::istringstream& is) {
  Params p;
  std::string tok;
  while (is >> tok) {
    auto eq = tok.find('=');
    if (eq != std::string::npos) p[tok.substr(0, eq)] = tok.substr(eq + 1);
  }
  return p;
}

static void load_netlist(const char* path) {
  std::ifstream f(path);
  if (!f) { fprintf(stderr, "VHW 0 FATAL cannot open netlist %s\n", path); exit(2); }
  std::string line;
  std::vector<std::pair<int, std::string>> gp;
  std::vector<std::pair<std::string, std::string>> pc;
  while (std::getline(f, line)) {
    std::istringstream is(line);
    std::string kind;
    if (!(is >> kind)) continue;
    if (kind == "battery") {
      for (auto& [k, v] : kv(is)) batt[k] = atof(v.c_str());
    } else if (kind == "rail") {
      std::string name;
      is >> name;
      rails[name] = kv(is);
    } else if (kind == "dev") {
      std::string name;
      is >> name;
      Params p = kv(is);
      auto d = make_device(p.str("type"));
      if (!d) { report("ERROR", "unknown device type '%s' for %s", p.str("type").c_str(), name.c_str()); continue; }
      d->name = name;
      d->type = p.str("type");
      d->p = p;
      if (d->type == "pcf8574") pcf_dev = d.get();
      devices[name] = std::move(d);
    } else if (kind == "gpio") {
      int g;
      std::string c;
      is >> g;
      while (is >> c) gp.push_back({g, c});
    } else if (kind == "gpiopart") {
      int g;
      is >> g;
      Params p = kv(is);
      if (p.count("divider")) {
        double a = 0, b = 0;
        sscanf(p["divider"].c_str(), "%lf,%lf", &a, &b);
        gpio[g].div_ratio = b / (a + b);
      }
      if (p.count("pullup")) { gpio[g].ext_pullup = p.num("pullup"); gpio[g].pullup_rail = p.str("pullrail", "3V3"); }
    } else if (kind == "pcf") {
      std::string pn, c;
      is >> pn >> c;
      pc.push_back({pn, c});
    }
  }
  for (auto& [g, c] : gp) {
    auto dot = c.find('.');
    std::string dn = c.substr(0, dot), pin = c.substr(dot + 1);
    gpio[g].exists = true;
    if (dn == "i2c") {
      gpio[g].i2c = true;
      if (pin == "SDA") i2c_sda = g; else i2c_scl = g;
      continue;
    }
    auto it = devices.find(dn);
    if (it == devices.end()) { report("ERROR", "netlist: GPIO%d -> unknown device %s", g, dn.c_str()); continue; }
    gpio[g].conns.push_back({it->second.get(), pin});
    devpin_gpio[c].push_back(g);
  }
  for (auto& [pn, c] : pc) devpin_pcf[c] = atoi(pn.c_str() + 1);
}

// ---------------------------------------------------------------- power
static double soc = 0.9, fuse_heat = 0, i_batt_last = 0;
static bool fuse_blown = false;

static double cell_ocv(double s) {
  static const double S[] = {0.0, 0.1, 0.3, 0.5, 0.7, 0.9, 1.0};
  static const double V[] = {3.00, 3.55, 3.70, 3.80, 3.92, 4.08, 4.20};
  s = std::min(1.0, std::max(0.0, s));
  for (int i = 0; i < 6; i++)
    if (s <= S[i + 1]) return V[i] + (V[i + 1] - V[i]) * (s - S[i]) / (S[i + 1] - S[i]);
  return 4.2;
}

static double load_on(const std::string& rail) {
  double sum = 0;
  for (auto& [n, d] : devices) sum += d->current(rail);
  return sum;
}

static void solve_static() {          // steady state: initial condition for the transient solver
  double cells = batt.count("cells") ? batt["cells"] : 2;
  double rint = batt.count("rint") ? batt["rint"] : 0.17;
  double ocv = fuse_blown ? 0 : cells * cell_ocv(soc);
  double ib = i_batt_last;
  for (int it = 0; it < 6; it++) {
    rail_v["VBAT"] = std::max(0.0, ocv - ib * rint);
    for (int pass = 0; pass < 2; pass++)
      for (auto& [name, rp] : rails) {
        double vin = rail_v.count(rp.str("vin")) ? rail_v[rp.str("vin")] : 0;
        double v = std::max(0.0, std::min(rp.num("set_V"), vin - rp.num("dropout_V")));
        if (rp.str("type") == "buck" && vin < 4.5) v = 0;
        rail_v[name] = v;
      }
    double total = load_on("VBAT");
    for (auto& [name, rp] : rails)
      if (rp.str("vin") == "VBAT" && rail_v["VBAT"] > 0.5)
        total += rail_v[name] * load_on(name) / rp.num("eff", 1.0) / rail_v["VBAT"];
    ib = total;
  }
  i_batt_last = ib;
}

// ---------------------------------------------------------------- transient power (capacitors)
// Every 16 ms tick is split into 2 us steps. Each rail is a capacitor bank (the capacitor WE add,
// cap_uF with esr_ohm, plus the capacitors already on the module, module_cap_uF) fed by its
// regulator. A regulator cannot follow a load step instantly: it reacts within response_ms and
// never above imax_A; until then the capacitors carry the load and the rail dips. The battery
// (internal resistance + wiring) feeds VBAT, where the 470 uF sits. Load currents come from the
// device models (constant within a tick) plus the servo's start surge (servo_spike_A).
double servo_spike_t0 = -1, servo_spike_amp = 0;          // set by the servo model
static double servo_spike_A(double t) {
  if (servo_spike_t0 < 0 || t < servo_spike_t0) return 0;
  return servo_spike_amp * std::exp(-(t - servo_spike_t0) / 0.003);   // stall surge, ~3 ms
}
struct RailState { double vc = 0, ireg = 0, vterm = 0, vmin = 99; bool init = false; };
static std::map<std::string, RailState> rs;
std::map<std::string, double> rail_min;                   // lowest terminal voltage in the last tick
static std::map<std::string, double> win_min;             // lowest since the last POWER summary
static double next_power_report = 10.0;

static void solve_power(double dt_tick) {
  double cells = batt.count("cells") ? batt["cells"] : 2;
  double rb = (batt.count("rint") ? batt["rint"] : 0.17) + (batt.count("wiring_ohm") ? batt["wiring_ohm"] : 0.05);
  double ocv = fuse_blown ? 0 : cells * cell_ocv(soc);
  if (!rs["VBAT"].init) {
    solve_static();
    rs["VBAT"].vc = rs["VBAT"].vterm = rail_v["VBAT"];
    for (auto& [name, rp] : rails) {
      rs[name].vc = rs[name].vterm = rail_v[name];
      rs[name].ireg = load_on(name);
    }
    rs["VBAT"].init = true;
  }
  // flatten the rails into arrays once per tick (the 2 us loop must not touch std::map)
  struct RP { std::string name; int src; bool buck, ldo; double set, drop, imax, eff, c, esr, tau, base; };
  static std::vector<RP> rp_v;
  if (rp_v.empty()) {
    std::vector<std::string> names;
    for (auto& [name, rp] : rails) names.push_back(name);
    for (auto& [name, rp] : rails) {
      RP r;
      r.name = name;
      std::string vin = rp.str("vin");
      r.src = -1;                                          // -1 = VBAT
      for (size_t i = 0; i < names.size(); i++) if (names[i] == vin) r.src = int(i);
      r.buck = rp.str("type") == "buck";
      r.ldo = rp.str("type") == "ldo";
      r.set = rp.num("set_V"); r.drop = rp.num("dropout_V"); r.imax = rp.num("imax_A", 99); r.eff = rp.num("eff", 1.0);
      r.c = std::max(1e-6, (rp.num("cap_uF", 0) + rp.num("module_cap_uF", 10)) * 1e-6);
      r.esr = rp.num("cap_uF", 0) > 0 ? rp.num("esr_ohm", 0.1) : 0.01;
      r.tau = rp.num("response_ms", 0.1) * 1e-3;
      rp_v.push_back(r);
    }
  }
  const int NR = int(rp_v.size());
  int servo_i = -1;
  std::vector<RailState*> st(NR);
  for (int i = 0; i < NR; i++) {
    rp_v[i].base = load_on(rp_v[i].name);
    st[i] = &rs[rp_v[i].name];
    if (rp_v[i].name == "SERVO") servo_i = i;
  }
  double base_vbat = load_on("VBAT");
  const double cb = std::max(1e-6, ((batt.count("vbat_cap_uF") ? batt["vbat_cap_uF"] : 0) +
                                    (batt.count("vbat_module_cap_uF") ? batt["vbat_module_cap_uF"] : 30)) * 1e-6);
  const double esr_b = (batt.count("vbat_cap_uF") && batt["vbat_cap_uF"] > 0) ? batt["vbat_esr_ohm"] : 0.02;
  const double h = 4e-6;
  int n = std::max(1, int(dt_tick / h + 0.5));
  double t0 = now_ns / 1e9, ib_sum = 0;
  for (auto& [k, r] : rs) r.vmin = 99;
  RailState& B = rs["VBAT"];
  std::vector<double> il(NR);
  for (int k = 0; k < n; k++) {
    double t = t0 + k * h;
    for (int i = 0; i < NR; i++) il[i] = rp_v[i].base;
    if (servo_i >= 0) il[servo_i] += servo_spike_A(t);
    for (int i = 0; i < NR; i++)
      if (rp_v[i].ldo && rp_v[i].src >= 0) il[rp_v[i].src] += st[i]->ireg + 0.005;
    double i_vb = base_vbat;
    for (int i = 0; i < NR; i++)
      if (rp_v[i].src < 0 && B.vterm > 0.5) i_vb += st[i]->vterm * st[i]->ireg / rp_v[i].eff / B.vterm;
    double vt = (B.vc + esr_b * (ocv / rb - i_vb)) / (1 + esr_b / rb);
    double ib = std::max(0.0, (ocv - vt) / rb);
    B.vc = std::max(0.0, B.vc + h * (ib - i_vb) / cb);
    B.vterm = std::max(0.0, vt);
    B.vmin = std::min(B.vmin, B.vterm);
    ib_sum += ib;
    for (int i = 0; i < NR; i++) {
      const RP& r = rp_v[i];
      RailState& R = *st[i];
      double vin = r.src < 0 ? B.vterm : st[r.src]->vterm;
      double target = std::max(0.0, std::min(r.set, vin - r.drop));
      bool on = !(r.buck && vin < 4.5);                    // under-voltage lock-out
      double tau = std::max(4 * h, r.tau);
      double want = on ? il[i] + r.c * (target - R.vc) / (3 * tau) : 0;
      want = std::max(0.0, std::min(want, r.imax));
      R.ireg += (want - R.ireg) * std::min(1.0, h / tau);
      R.vc = std::max(0.0, R.vc + h * (R.ireg - il[i]) / r.c);
      R.vterm = std::max(0.0, R.vc + r.esr * (R.ireg - il[i]));
      R.vmin = std::min(R.vmin, R.vterm);
    }
  }
  std::map<std::string, double> base;
  for (int i = 0; i < NR; i++) base[rp_v[i].name] = rp_v[i].base;
  for (auto& [k, r] : rs) {
    rail_v[k] = r.vterm;
    rail_min[k] = r.vmin;
    win_min[k] = win_min.count(k) ? std::min(win_min[k], r.vmin) : r.vmin;
  }
  for (auto& [name, rp] : rails)
    if (base[name] > rp.num("imax_A", 99))
      report_once("ovl" + name, "WARN", "%s rail (%s) asked for %.2f A, above its %.1f A rating", name.c_str(),
                  rp.str("part").c_str(), base[name], rp.num("imax_A", 99));
  static std::map<std::string, double> last_warn;
  auto dip = [&](const char* rail, double lim, const char* what) {
    if (rail_min.count(rail) && rail_min[rail] < lim && (!last_warn.count(rail) || t0 - last_warn[rail] > 1.0)) {
      last_warn[rail] = t0;
      report("WARN", "DIP: %s rail fell to %.2f V for a moment (< %.1f V: %s)", rail, rail_min[rail], lim, what);
    }
  };
  dip("5V", 4.5, "HC-SR04 / sensor boards below their 4.5 V minimum");
  dip("SERVO", 4.0, "MG90S may twitch or reset");
  dip("3V3", 3.0, "below the I2C sensors' comfortable range; ESP32 brownout at ~2.6 V");
  if (t0 >= next_power_report) {
    next_power_report = t0 + 10.0;
    report("INFO", "POWER lowest in the last 10 s: VBAT %.2f V, 5V %.2f V, 3V3 %.2f V, SERVO %.2f V (battery %.2f A now)",
           win_min["VBAT"], win_min["5V"], win_min["3V3"], win_min["SERVO"], ib_sum / n);
    win_min.clear();
  }
  i_batt_last = ib_sum / n;
  double cap = (batt.count("mah") ? batt["mah"] : 2500) / 1000.0 * 3600.0;
  soc -= i_batt_last * dt_tick / cap;
  double fuse = batt.count("fuse") ? batt["fuse"] : 3.0;
  fuse_heat = std::max(0.0, fuse_heat + (i_batt_last * i_batt_last - fuse * fuse) * dt_tick);
  if (!fuse_blown && fuse_heat > fuse * fuse * 1.5) {
    fuse_blown = true;
    report("ERROR", "FUSE BLOWN: battery current %.2f A for too long (T%.0fA slow-blow)", i_batt_last, fuse);
  }
}

// ---------------------------------------------------------------- Webots exchange
static void write_frame(const AFrame& a) {
  if (fwrite(&a, sizeof a, 1, stdout) != 1) exit(0);
  fflush(stdout);
}
static bool read_frame(SFrame& s) {
  if (fread(&s, sizeof s, 1, stdin) != 1) return false;
  if (s.magic != MAGIC_S) { fprintf(stderr, "VHW 0 FATAL bad frame from Webots\n"); exit(2); }
  return true;
}

static void boundary() {
  solve_power(TICK_NS / 1e9);
  AFrame a{};
  a.magic = MAGIC_A;
  a.tick = tick_no++;
  for (auto& [n, d] : devices) d->output(a);
  a.rails[0] = float(rail_v["VBAT"]);
  a.rails[1] = float(rail_v["5V"]);
  a.rails[2] = float(rail_v["3V3"]);
  a.rails[3] = float(rail_v["SERVO"]);
  a.i_batt = float(i_batt_last);
  a.soc = float(soc);
  int code = 0;
  if (fuse_blown) a.status |= 2, code = 6;
  else if (rail_min["3V3"] < 2.6 && now_ns > 0) {     // the lowest point inside the tick counts
    a.status |= 1, code = 4;
    report("ERROR", "BROWNOUT: 3V3 rail fell to %.2f V (VBAT %.2f V, 5V %.2f V) - ESP32 resets and forgets RAM",
           rail_min["3V3"], rail_min["VBAT"], rail_min["5V"]);
  }
  write_frame(a);
  if (code) exit(code);
  SFrame s;
  if (!read_frame(s)) exit(0);
  S_prev = S_next;
  S_next = s;
  interval_t0 = now_ns;
  for (auto& [n, d] : devices) d->interval_start();
  for (int g = 0; g < 40; g++)
    if (gpio[g].exists && gpio[g].mode != OUTPUT && gpio[g].isr) gpio_refresh(g);
}

static void boot_checks() {
  // GPIO12 (MTDI) selects the flash voltage at reset: HIGH -> 1.8 V flash -> the module does not boot
  Gpio& g12 = gpio[12];
  int l12 = compute_level(12);
  // A button or switch only ever pulls to GND, and at reset the ESP32 holds MTDI low with its own pull-down: an
  // open contact reads 0, not a random floating level (that made ~half the seeds "fail to boot", 2026-12-05).
  const std::string t12 = g12.conns.empty() ? "" : g12.conns[0].dev->type;
  if (g12.ext_pullup > 0 || (g12.exists && l12 == 1 && !g12.conns.empty() && t12 != "button" && t12 != "switch")) {
    report("ERROR", "BOOT FAILED: GPIO12 (MTDI strapping pin) is HIGH at reset -> flash set to 1.8 V");
    AFrame a{};
    a.magic = MAGIC_A;
    a.status = 4;
    write_frame(a);
    exit(5);
  }
  if (i2c_sda < 0 || i2c_scl < 0) report("WARN", "netlist has no I2C SDA/SCL GPIO");
}

}  // namespace vhw

using namespace vhw;

// ================================================================= Arduino API
HardwareSerial Serial;
TwoWire Wire;

void pinMode(uint8_t pin, uint8_t mode) {
  if (pin >= 40) return;
  if (mode == OUTPUT && input_only(pin))
    report_once("io" + std::to_string(pin), "ERROR", "pinMode(%d, OUTPUT): GPIO34-39 are input-only", pin);
  if ((mode & (PULLUP | PULLDOWN)) && input_only(pin))
    report_once("pu" + std::to_string(pin), "WARN", "GPIO%d has no internal pull-up/down (input-only pin)", pin);
  gpio[pin].mode = mode;
  gpio[pin].level = -1;
  if (mode != OUTPUT) gpio_refresh(pin);
}

void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin >= 40) return;
  Gpio& G = gpio[pin];
  int v = val ? 1 : 0;
  bool changed = G.out != v;
  G.out = v;
  if (G.mode == OUTPUT && changed)
    for (auto& c : G.conns) c.dev->on_input(c.pin, v);
}

int digitalRead(uint8_t pin) {
  if (!in_isr) advance(100);
  if (pin >= 40) return 0;
  if (gpio[pin].mode == OUTPUT) return gpio[pin].out;
  return compute_level(pin);
}

static double pin_volts(uint8_t pin) {
  Gpio& G = gpio[pin];
  for (auto& c : G.conns) {
    int l;
    double v;
    if (c.dev->drives(c.pin, l, v)) return v * G.div_ratio;
  }
  return 0;
}
uint32_t analogReadMilliVolts(uint8_t pin) {
  advance(20000);
  double mv = pin_volts(pin) * 1000.0 + rng_gauss(12);
  return uint32_t(std::max(0.0, std::min(3100.0, mv)));
}
uint16_t analogRead(uint8_t pin) { return uint16_t(analogReadMilliVolts(pin) * 4095 / 3100); }
void analogSetPinAttenuation(uint8_t, adc_attenuation_t) {}

double ledcSetup(uint8_t ch, double freq, uint8_t bits) {
  if (ch >= 16) return 0;
  int mate = ch ^ 1;   // channels 2k and 2k+1 share one timer
  if (ledc[mate].freq > 0 && (ledc[mate].freq != freq || ledc[mate].res != bits))
    report_once("ledc" + std::to_string(ch), "WARN",
                "ledcSetup(%d): channel %d shares its timer and is re-clocked from %.0f Hz to %.0f Hz", ch, mate,
                ledc[mate].freq, freq);
  ledc[ch].freq = freq;
  ledc[ch].res = bits;
  if (ledc[mate].freq > 0) ledc[mate].freq = freq, ledc[mate].res = bits;
  return freq;
}
void ledcAttachPin(uint8_t pin, uint8_t ch) {
  if (pin >= 40 || ch >= 16) return;
  if (input_only(pin)) report_once("lio" + std::to_string(pin), "ERROR", "ledcAttachPin(%d): input-only pin", pin);
  gpio[pin].ledc = ch;
  gpio[pin].mode = OUTPUT;
}
void ledcWrite(uint8_t ch, uint32_t duty) {
  if (ch >= 16) return;
  ledc[ch].duty = duty;
  for (int g = 0; g < 40; g++)
    if (gpio[g].ledc == ch) {
      gpio[g].out = duty > 0;
      for (auto& c : gpio[g].conns) c.dev->on_input(c.pin, duty > 0);
    }
}

void attachInterrupt(uint8_t pin, void (*isr)(), int mode) {
  if (pin >= 40) return;
  gpio[pin].isr = isr;
  gpio[pin].isr_mode = mode;
  gpio[pin].level = compute_level(pin);
}
void detachInterrupt(uint8_t pin) {
  if (pin < 40) gpio[pin].isr = nullptr;
}

unsigned long micros() {
  if (!in_isr) advance(200);
  return (unsigned long)(now_ns / 1000ULL);
}
unsigned long millis() {
  if (!in_isr) advance(200);
  return (unsigned long)(now_ns / 1000000ULL);
}
void delay(uint32_t ms) { advance(uint64_t(ms) * 1000000ULL); }
void delayMicroseconds(uint32_t us) { advance(uint64_t(us) * 1000ULL); }
void yield() { advance(1000); }
void esp_restart() {
  report("INFO", "esp_restart()");
  fflush(stderr);
  exit(3);
}
static std::mt19937 arduino_rng(7);
long random(long howbig) { return howbig <= 0 ? 0 : long(arduino_rng() % howbig); }
long random(long lo, long hi) { return hi <= lo ? lo : lo + random(hi - lo); }
void randomSeed(unsigned long s) { arduino_rng.seed(s); }

// ---------------------------------------------------------------- Serial
static std::string ser_line;
size_t HardwareSerial::write(uint8_t c) {
  if (c == '\n') {
    fprintf(stderr, "SER %.3f %s\n", now_ns / 1e9, ser_line.c_str());
    fflush(stderr);
    ser_line.clear();
  } else if (c != '\r') {
    ser_line.push_back(char(c));
  }
  return 1;
}
void HardwareSerial::flush() {}
size_t HardwareSerial::print(const char* s) { size_t n = 0; while (*s) n += write(uint8_t(*s++)); return n; }
size_t HardwareSerial::print(char c) { return write(uint8_t(c)); }
static size_t print_num(HardwareSerial& s, long long v, int base, bool uns) {
  char b[40];
  if (base == 16) snprintf(b, sizeof b, "%llX", (unsigned long long)v);
  else snprintf(b, sizeof b, uns ? "%llu" : "%lld", v);
  return s.print(b);
}
size_t HardwareSerial::print(int v, int base) { return print_num(*this, v, base, false); }
size_t HardwareSerial::print(unsigned v, int base) { return print_num(*this, v, base, true); }
size_t HardwareSerial::print(long v, int base) { return print_num(*this, v, base, false); }
size_t HardwareSerial::print(unsigned long v, int base) { return print_num(*this, v, base, true); }
size_t HardwareSerial::print(double v, int d) { char b[48]; snprintf(b, sizeof b, "%.*f", d, v); return print(b); }
size_t HardwareSerial::println() { return write('\n'); }
size_t HardwareSerial::printf(const char* fmt, ...) {
  char b[512];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  print(b);
  return n;
}

// ---------------------------------------------------------------- Wire
static double i2c_hz = 100000;
static bool i2c_ok = false;
bool TwoWire::begin(int sda, int scl, uint32_t f) {
  if (sda < 0) sda = 21;
  if (scl < 0) scl = 22;
  i2c_ok = (sda == i2c_sda && scl == i2c_scl);
  if (!i2c_ok)
    report("ERROR", "Wire.begin(SDA=%d, SCL=%d) but the I2C bus is wired to GPIO%d/GPIO%d - every transfer will fail",
           sda, scl, i2c_sda, i2c_scl);
  if (f) i2c_hz = f;
  return true;
}
void TwoWire::setClock(uint32_t f) { i2c_hz = f; }
void TwoWire::beginTransmission(uint8_t a) { tx_addr_ = a; tx_len_ = 0; }
size_t TwoWire::write(uint8_t d) { if (tx_len_ < sizeof tx_buf_) tx_buf_[tx_len_++] = d; return 1; }
size_t TwoWire::write(const uint8_t* d, size_t n) { for (size_t i = 0; i < n; i++) write(d[i]); return n; }

static std::vector<Device*> responders(uint8_t addr, bool reading) {
  std::vector<Device*> r;
  if (!i2c_ok || rail_v["3V3"] < 2.7) return r;
  for (auto& [n, d] : devices)
    if (d->powered() && d->i2c_acks(addr)) r.push_back(d.get());
  if (r.size() > 1) {
    std::string names;
    for (auto* d : r) names += " " + d->name;
    if (reading)
      report_once("clashr" + std::to_string(addr) + names, "ERROR",
                  "I2C address clash at 0x%02X:%s answer a READ together - the data is corrupted", addr, names.c_str());
    else
      report_once("clashw" + std::to_string(addr) + names, "INFO",
                  "I2C write to 0x%02X reaches%s together (fine for an address change only)", addr, names.c_str());
  }
  return r;
}
uint8_t TwoWire::endTransmission(bool) {
  advance(uint64_t((tx_len_ + 1) * 9 / i2c_hz * 1e9) + 20000);
  auto r = responders(tx_addr_, tx_len_ <= 1);
  if (r.empty()) return 2;  // address NACK
  for (auto* d : r) d->i2c_write(tx_buf_, tx_len_);
  return 0;
}
uint8_t TwoWire::requestFrom(uint8_t a, uint8_t n, bool) {
  n = std::min<uint8_t>(n, sizeof rx_buf_);
  advance(uint64_t((n + 1) * 9 / i2c_hz * 1e9) + 20000);
  rx_len_ = rx_pos_ = 0;
  auto r = responders(a, true);
  if (r.empty()) return 0;
  memset(rx_buf_, 0xFF, n);
  for (auto* d : r) {   // open-drain bus: several talkers -> wired AND
    uint8_t tmp[64];
    d->i2c_read(tmp, n);
    for (int i = 0; i < n; i++) rx_buf_[i] &= tmp[i];
  }
  rx_len_ = n;
  return n;
}
int TwoWire::available() { return int(rx_len_ - rx_pos_); }
int TwoWire::read() { return rx_pos_ < rx_len_ ? rx_buf_[rx_pos_++] : -1; }

// ---------------------------------------------------------------- Preferences (NVS file)
static std::string nvs_path = "nvs.txt";
static std::map<std::string, std::string> nvs;
static bool nvs_loaded = false;
static void nvs_load() {
  if (nvs_loaded) return;
  nvs_loaded = true;
  std::ifstream f(nvs_path);
  std::string k, v;
  while (f >> k >> v) nvs[k] = v;
}
static void nvs_save() {
  std::ofstream f(nvs_path);
  for (auto& [k, v] : nvs) f << k << " " << v << "\n";
}
bool Preferences::begin(const char* name, bool) { nvs_load(); snprintf(ns_, sizeof ns_, "%s", name); return true; }
bool Preferences::clear() {
  std::string pre = std::string(ns_) + "/";
  for (auto it = nvs.begin(); it != nvs.end();) it = it->first.rfind(pre, 0) == 0 ? nvs.erase(it) : std::next(it);
  nvs_save();
  return true;
}
bool Preferences::isKey(const char* key) { return nvs.count(std::string(ns_) + "/" + key) > 0; }
size_t Preferences::putBytes(const char* key, const void* v, size_t n) {
  static const char* hx = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; i++) { uint8_t b = ((const uint8_t*)v)[i]; s += hx[b >> 4]; s += hx[b & 15]; }
  nvs[std::string(ns_) + "/" + key] = s;
  nvs_save();
  return n;
}
size_t Preferences::getBytes(const char* key, void* buf, size_t max) {
  auto it = nvs.find(std::string(ns_) + "/" + key);
  if (it == nvs.end()) return 0;
  size_t n = std::min(max, it->second.size() / 2);
  for (size_t i = 0; i < n; i++) ((uint8_t*)buf)[i] = uint8_t(strtol(it->second.substr(2 * i, 2).c_str(), nullptr, 16));
  return n;
}

// ================================================================= entry point
int main(int argc, char** argv) {
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
  const char* net = "netlist.txt";
  unsigned seed = 1;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string k = argv[i];
    if (k == "--netlist") net = argv[i + 1];
    else if (k == "--nvs") nvs_path = argv[i + 1];
    else if (k == "--seed") seed = unsigned(atoi(argv[i + 1]));
    else if (k == "--soc") soc = atof(argv[i + 1]);
  }
  rng.seed(seed);
  load_netlist(net);
  if (batt.count("soc") && soc == 0.9) soc = batt["soc"];
  for (auto& [n, d] : devices) d->boot();
  SFrame s0;
  if (!read_frame(s0)) return 0;
  S_prev = S_next = s0;
  solve_power(0);
  boot_checks();
  advance(0);                      // first exchange at t = 0
  advance(300000000ULL);           // ROM bootloader + app start, ~300 ms
  setup();
  for (;;) {
    loop();
    advance(5000);                 // loop() overhead
  }
}
