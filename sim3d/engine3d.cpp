// RW-Template 3D simulator engine. The same cooperative scheduler and hooks as the 2D simulator
// (sim/sim-engine.cpp, whose runner sim/sim-main.cpp it shares), with MuJoCo for the physics: the robot,
// the field's goals and walls, and every Cup and Pin as solid 3D bodies.
//
// What it simulates (sim3d/README.md has the whole story, and every ESTIMATE):
//   - The drive: each side's motors turn its wheels (V5 motor model: torque falls with speed, current limit);
//     the wheels grip the tiles up to GRIP x their share of the weight forward and SIDE_GRIP sideways (omni
//     rollers), and slip beyond that. MuJoCo carries the robot on four frictionless balls and works out
//     everything it bumps into: walls, goals, pieces.
//   - The lift: its motors drive the claw's carriage straight up, LIFT_IN_PER_DEG inches per motor degree.
//   - The roller claw, by rule: with the rollers pulling in, a piece standing in front of them within reach
//     is pulled back against the backstop and held (a MuJoCo weld), and the motor stalls and draws its stall
//     current (which is how claw.cpp knows it has a grip). Turning the other way opens the claw and lets go.
//     What it lets go of falls where physics takes it.
//   - The distance sensors: rays into the 3D field (goals, walls, pieces, and a piece in the claw).
//   - The IMU: the robot's turn, with the 2D simulator's error and drift.
// What it doesn't: the toggle's flaps (flipToggle() just waits, as in the 2D simulator), and the claw's
// rollers as real wheels.
#include "sim-hooks.h"
#include "sim-engine.h"
#include "config.hpp"  // the robot's motor ports and lift heights

#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace rwsim {
namespace {

const double PI = 3.14159265358979323846;

double envOr(const char* name, double fallback) {
  const char* value = std::getenv(name);
  return value && *value ? std::atof(value) : fallback;
}
double clampTo(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ============================================================================
// ESTIMATES (sim3d/README.md says where each comes from and how to measure it)
// ============================================================================
// Lift: inches the claw rises per degree the lift motors turn. V4 CAD: the motors turn the winch shaft
// directly, its string winds on 0.5 in spacers, and the lift has three moving stages in cascade:
// 0.5 * pi / 360 * 3 = 0.0131. The string's own thickness makes the real number a little bigger.
double LIFT_IN_PER_DEG = 0.0131;
// Wheel grip on the tiles: forward, the pull test's pull / weight (TODO.md); sideways, an omni wheel's rollers.
double GRIP = 0.9;
// Sideways, an omni wheel rolls on its rollers: what holds it back is their bearings' and the foam's drag, about
// the same at any speed (SIDE_GRIP x its share of the weight). In a turn the front wheels roll sideways one way
// and the back ones the other, so their drag cancels and the robot slides outward until its middle moves
// sideways faster than the wheels swing (half the wheelbase x the turn rate). The drive's encoders can't see it.
// SIM3D_SIDE_MODEL=2d instead pushes back in proportion to the sideways speed, the 2D simulator's skid
// (lateral_skid 0.012 in sim/drive-model.h): to compare the two simulators, or if the robot turns out to drift
// that little.
double SIDE_GRIP = 0.2;
bool side_model_2d = false;
// The lift with 0 V on its motors. lift.cpp sends lift.move(0) once the lift is where it should be, and PROS's
// docs say a voltage command doesn't use the motor's brake mode (HOLD): so here the motors only brake, the way a
// motor's windings drag when shorted, and the lift sinks under its own weight. SIM3D_LIFT_IDLE=hold instead holds
// it, as lift.brake() would (or if the lift's friction holds it on the robot).
bool lift_idle_hold = false;
double lift_sag_most = 0, lift_sag_at = 0;
const double SKID_2D = 0.012;
const double SLIP_SPEED = 1.0;          // in/s of slip over which the grip builds up (smooths the friction)
const double SIDE_INERTIA = 0.4;        // kg in^2: each side's two wheels, gears and motors, at the wheels
const double DRIVE_FRICTION_V = 0.4;    // volts of the motor's push lost to friction (the 2D simulator's kS)
const double WHEEL_RADIUS = 1.375;      // 2.75 in omni wheels
// V5 motors. 11W: 2.1 N m stall torque with the 100 rpm cartridge, 2.5 A current limit. 5.5W: about half.
const double NM = 1550.0031;            // kg in^2 / s^2 per N m (this simulator works in inches)
const double STALL_11W_100RPM = 2.1 * NM;
const double STALL_55W_200RPM = 0.5 * NM;  // ESTIMATE
const double HOLD_FULL_DEG = 5;         // motor HOLD: full torque this far off the held angle (ESTIMATE)
// The claw (a 5.5W motor). Its rollers pull a piece in at their rim speed, about 40 in/s.
const double CLAW_PULL_SPEED = 40;
const double CLAW_HOLD_Y = 6.25;        // where a held piece's centre ends up: CLAW_REACH, in front of the centre
const double CLAW_CATCH_HALF = 2.0;     // the rollers take a piece this far either side of the middle
const double CLAW_CATCH_AHEAD = 2.6;    // ...and meet it this far past where it is held
const double CLAW_ROLLER_LOW = 1.19, CLAW_ROLLER_HIGH = 4.01;  // the rollers' heights, lift down (CAD)
const double CLAW_OPEN_TRAVEL_DEG = 180;  // motor degrees from shut to fully open
const double CLAW_LET_GO = 0.5;           // ...and how far open it lets go of the piece
const double CLAW_INERTIA = 0.5;          // kg in^2 at the motor: spins up in about 30 ms
// Distance sensors' heights (rw-config.cpp: front 3.70, left and right 4.20, back 7.95 in), by facing
double sensorHeight(double angle_deg) {
  int a = ((int)std::lround(angle_deg) % 360 + 360) % 360;
  return a == 0 ? 3.70 : (a == 180 ? 7.95 : 4.20);
}

// ============================================================================
// SCHEDULER STATE (as in sim/sim-engine.cpp)
// ============================================================================
struct SimThread {
  int32_t id = 0;
  double wake = 0;
  long ticket = 0;
  bool finished = false, interrupted = false;
  std::condition_variable cv;
  std::function<void()> body;
};
struct Interrupted {};

std::mutex sched_lock;
std::vector<SimThread*>& threadList() { static std::vector<SimThread*> list; return list; }
SimThread* current = nullptr;
double now_ms = 0;
long next_ticket = 0;
int32_t next_thread_id = 1;
std::atomic<long> progress{0};

// ============================================================================
// ROBOT STATE
// ============================================================================
struct MotorState {
  double free_rpm = 200;
  int mode = 0;               // 0 = stopped, 1 = voltage, 2 = percent velocity
  double command = 0;         // Volts or percent
  double velocity_setting = 50;
  int stopping = 0;           // Default brake mode for stop(): 0 coast, 1 brake, 2 hold
  int stop_mode = 0;          // Brake mode of the last stop
  double hold_deg = 0;        // Where HOLD holds it
  double rpm = 0;
  double raw_deg = 0, zero_deg = 0;
  double current_ma = 0;
};
std::map<int32_t, MotorState>& motors() { static std::map<int32_t, MotorState> m; return m; }

struct ImuState { double zero_true_deg = 0, offset = 0, drift = 0, calibrate_until = -1; };
std::map<int32_t, ImuState>& imus() { static std::map<int32_t, ImuState> m; return m; }

struct TrackerState { double deg = 0, rpm = 0; };
std::map<int32_t, TrackerState>& trackers() { static std::map<int32_t, TrackerState> m; return m; }

struct Reading { double ready_ms, mm; uint32_t stamp; };
struct DistanceState { DistanceMount mount{}; bool mounted = false; double mm = 9999; uint32_t stamp = 0; double next_sample = 0; std::deque<Reading> queue; };
std::map<int32_t, DistanceState>& distances() { static std::map<int32_t, DistanceState> m; return m; }

RobotSetup robot;
WorldSetup world;
BeliefSource belief;

double true_x = 0, true_y = 0, true_heading = 0;  // inches, radians clockwise from +y (unwrapped)
double turn_rate = 0;                              // rad/s, clockwise
double imu_scale_error = 1.0, imu_drift_dps = 0;
bool comp_enabled = false, comp_auton = false;

std::mt19937 rng(1);
double gauss(double sigma) { std::normal_distribution<double> d(0, sigma); return sigma > 0 ? d(rng) : 0; }

// ============================================================================
// MUJOCO WORLD
// ============================================================================
mjModel* m = nullptr;
mjData* d = nullptr;
int robot_body = -1, carriage_body = -1, lift_qpos = -1, lift_dof = -1, robot_qpos = -1;
int wheel_geom[4];                       // left front, left back, right front, right back
double wheel_load[4];                    // newtons... in kg in/s^2: each wheel's share of the weight, last step
std::string model_dir = "sim3d/model";

struct Piece {
  std::string name, kind, colour[2];     // colour[0]: the half on the body's -z side
  int body = -1, weld = -1;
  double half_length = 3.3;              // from the middle to either end
  std::vector<double> last_rec;          // pose when last recorded
};
std::vector<Piece> pieces;
int preload_index = -1;

// Goals (from the field model's goal_top bodies)
struct Goal { std::string name; double x, y, top; };
std::vector<Goal> goals;

// The drive: two sides, each one spinning rotor for its wheels and motors
struct Side { std::vector<int32_t> ports; double w = 0, angle = 0; int wheels[2]; };
Side sides[2];
double gear = 0.75;                      // wheel turns per motor turn

// The claw
struct Claw {
  double w = 0;                          // motor, rad/s (+ = intake)
  double angle = 0;                      // motor degrees, for its encoder
  double open = 0;                       // 0 shut, 1 fully open
  int held = -1;                         // piece index
  std::vector<int> riding;               // pieces resting in or on the held one
  bool pulled_in = false;
  double grab_ms = 0;
} claw;
int32_t claw_port = -1, ratchet_port = -1;
std::vector<int32_t> lift_ports;

// Events for the report
std::vector<std::string> events;
int toggle_flips = 0;

// ---- small helpers ----
void bodyAxis(int body, double out[3]) { const mjtNum* R = d->xmat + 9 * body; out[0] = R[2]; out[1] = R[5]; out[2] = R[8]; }
void toRobot(const mjtNum p[3], double out[3]) {
  // A world point in the robot's frame (x right, y forward, z up)
  const mjtNum* R = d->xmat + 9 * robot_body;
  mjtNum diff[3] = {p[0] - d->xpos[3 * robot_body], p[1] - d->xpos[3 * robot_body + 1], p[2] - d->xpos[3 * robot_body + 2]};
  for (int i = 0; i < 3; i++) out[i] = R[i] * diff[0] + R[3 + i] * diff[1] + R[6 + i] * diff[2];
}
double liftHeight() { return d->qpos[lift_qpos]; }
// A piece's lowest and highest points (along its axis, as if standing)
void pieceEnds(const Piece& p, double& bottom, double& top) {
  double a[3];
  bodyAxis(p.body, a);
  double c = d->xpos[3 * p.body + 2], reach = p.half_length * std::fabs(a[2]) + 1.6 * std::sqrt(std::max(0.0, 1 - a[2] * a[2]));
  bottom = c - reach;
  top = c + reach;
}
double pieceTilt(const Piece& p) { double a[3]; bodyAxis(p.body, a); return std::acos(clampTo(std::fabs(a[2]), 0, 1)) * 180 / PI; }
void setHeldBits(const Piece& p, bool held) {
  // Collision bits (sim3d/model/field.xml): a piece the claw holds doesn't touch the robot
  for (int g = m->body_geomadr[p.body]; g < m->body_geomadr[p.body] + m->body_geomnum[p.body]; g++) {
    m->geom_contype[g] = held ? 8 : 4;
    m->geom_conaffinity[g] = held ? 21 : 31;
  }
}
std::string describe(const Piece& p) {
  if (p.kind == "cup") return "cup " + p.name;
  return (p.colour[0] == p.colour[1] ? p.colour[0] : p.colour[0] + "-" + p.colour[1]) + " pin " + p.name;
}
std::string fmt(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.2f", value); return buf; }
std::string fmt3(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.3f", value); return buf; }
std::string at() { char buf[32]; std::snprintf(buf, sizeof(buf), "%5.2f s", now_ms / 1000.0); return buf; }

// The goal under a point, if any (within `reach` of its axis)
int goalUnder(double x, double y, double reach) {
  int best = -1;
  double best_d = reach;
  for (size_t k = 0; k < goals.size(); k++) {
    double dist = std::hypot(goals[k].x - x, goals[k].y - y);
    if (dist < best_d) { best_d = dist; best = (int)k; }
  }
  return best;
}
// The top of whatever is on a goal: its own top, or the highest piece standing on it (not counting `skip`)
double goalStackTop(int k, const std::vector<int>& skip) {
  double top = goals[k].top;
  for (size_t i = 0; i < pieces.size(); i++) {
    if (std::find(skip.begin(), skip.end(), (int)i) != skip.end()) continue;
    const Piece& p = pieces[i];
    if (std::hypot(d->xpos[3 * p.body] - goals[k].x, d->xpos[3 * p.body + 1] - goals[k].y) > 1.5) continue;
    double bottom, ptop;
    pieceEnds(p, bottom, ptop);
    if (bottom < goals[k].top + 0.5 && ptop > goals[k].top - 4 && ptop > top) top = ptop;
  }
  return top;
}

// ============================================================================
// MOTORS
// ============================================================================
// Torque at the motor's output (kg in^2/s^2) for its command, turning at w (rad/s) and at angle_deg.
// Sets the motor's current. `stall` is its stall torque, free its free speed (rad/s).
// dtdw: how the torque changes with speed (for the drive's implicit step).
double motorTorque(MotorState& s, double stall, double w, double angle_deg, double& dtdw, double stall_ma = 2500) {
  double free = s.free_rpm * 2 * PI / 60;
  double volts = 0;
  dtdw = 0;
  if (s.mode == 1) {
    volts = s.command;
  } else if (s.mode == 2) {
    // Velocity: the motor's own controller sets the voltage that holds the speed
    double target = s.command / 100.0 * free;
    volts = clampTo(12 * target / free + 60 * (target - w) / free, -12, 12);
  } else if (s.stop_mode == 0) {
    s.current_ma = 0;
    return 0;                                   // coast: nothing
  } else if (s.stop_mode == 2) {
    // Hold: pushes back toward the held angle, full torque HOLD_FULL_DEG away, and damps
    double t = clampTo(stall * (s.hold_deg - angle_deg) / HOLD_FULL_DEG - stall * w / free, -stall, stall);
    dtdw = -stall / free;
    s.current_ma = 100 + (stall_ma - 100) * std::fabs(t) / stall;
    return t;
  }
  // Voltage (brake: 0 V, the windings short)
  double t = stall * (volts / 12.0 - w / free);
  if (std::fabs(t) < stall) dtdw = -stall / free;
  t = clampTo(t, -stall, stall);                // current limit
  s.current_ma = 100 + (stall_ma - 100) * std::fabs(t) / stall;
  return t;
}
double stallTorque(const MotorState& s, bool is55W) {
  double rpm = s.free_rpm > 0 ? s.free_rpm : 200;
  return is55W ? STALL_55W_200RPM * 200 / rpm : STALL_11W_100RPM * 100 / rpm;
}

// ============================================================================
// PHYSICS
// ============================================================================
void stepDrive(double dt) {
  // Each wheel's share of the weight, from MuJoCo's contacts on the last step
  for (int k = 0; k < 4; k++) wheel_load[k] = 0;
  for (int i = 0; i < d->ncon; i++) {
    const mjContact& c = d->contact[i];
    for (int k = 0; k < 4; k++) {
      if (c.geom[0] == wheel_geom[k] || c.geom[1] == wheel_geom[k]) {
        mjtNum f[6];
        mj_contactForce(m, d, i, f);
        wheel_load[k] += std::fabs(f[0]);
      }
    }
  }
  const mjtNum* R = d->xmat + 9 * robot_body;
  double fwd[3] = {R[1], R[4], 0}, right[3] = {R[0], R[3], 0};
  double nf = std::hypot(fwd[0], fwd[1]), nr = std::hypot(right[0], right[1]);
  for (int i = 0; i < 2; i++) { fwd[i] /= nf; right[i] /= nr; }
  mjtNum* xfrc = d->xfrc_applied + 6 * robot_body;
  for (int i = 0; i < 6; i++) xfrc[i] = 0;
  const mjtNum* com = d->xipos + 3 * robot_body;

  for (int s = 0; s < 2; s++) {
    Side& side = sides[s];
    // Motors (all on this side turn together), at the wheels
    double wm = side.w / gear, tau = 0, dtau = 0, fric = 0;
    double motor_deg = side.angle / gear * 180 / PI;
    for (int32_t p : side.ports) {
      MotorState& ms = motors()[p];
      double stall = stallTorque(ms, false), slope;
      tau += motorTorque(ms, stall, wm, motor_deg, slope) / gear;
      dtau += slope / (gear * gear);
      fric += stall * DRIVE_FRICTION_V / 12.0 / gear;
    }
    // Wheels on the tiles: forward grip with slip (linearised for an implicit step)
    double F[2], k[2], v[2], sum_rF = 0, sum_rrk = 0;
    for (int j = 0; j < 2; j++) {
      int g = side.wheels[j];
      mjtNum vel[6];
      mj_objectVelocity(m, d, mjOBJ_GEOM, wheel_geom[g], vel, 0);
      v[j] = vel[3] * fwd[0] + vel[4] * fwd[1];
      double x = (side.w * WHEEL_RADIUS - v[j]) / SLIP_SPEED, th = std::tanh(x);
      F[j] = GRIP * wheel_load[g] * th;
      k[j] = GRIP * wheel_load[g] / SLIP_SPEED * (1 - th * th);
      sum_rF += WHEEL_RADIUS * F[j];
      sum_rrk += WHEEL_RADIUS * WHEEL_RADIUS * k[j];
    }
    double net = tau - sum_rF;
    double denom = SIDE_INERTIA + dt * (sum_rrk - dtau);
    double w_new;
    if (std::fabs(side.w) < 1e-3 && std::fabs(net) <= fric) {
      w_new = 0;                                         // friction holds it
    } else {
      double dir = std::fabs(side.w) >= 1e-3 ? (side.w > 0 ? 1 : -1) : (net > 0 ? 1 : -1);
      w_new = side.w + dt * (net - dir * fric) / denom;
      if (side.w != 0 && (w_new > 0) != (side.w > 0) && std::fabs(net) <= fric) w_new = 0;
    }
    for (int j = 0; j < 2; j++) F[j] += k[j] * WHEEL_RADIUS * (w_new - side.w);
    side.w = w_new;
    side.angle += w_new * dt;

    // The wheels' grip pushes the robot: forward, and sideways against the rollers' resistance
    for (int j = 0; j < 2; j++) {
      int g = side.wheels[j];
      mjtNum vel[6];
      mj_objectVelocity(m, d, mjOBJ_GEOM, wheel_geom[g], vel, 0);
      double vside = vel[3] * right[0] + vel[4] * right[1];
      double Fs = side_model_2d ? 0 : -SIDE_GRIP * wheel_load[g] * std::tanh(vside / SLIP_SPEED);
      double f[3] = {F[j] * fwd[0] + Fs * right[0], F[j] * fwd[1] + Fs * right[1], 0};
      const mjtNum* p = d->geom_xpos + 3 * wheel_geom[g];
      double r[3] = {p[0] - com[0], p[1] - com[1], p[2] - WHEEL_RADIUS - com[2]};
      xfrc[0] += f[0];
      xfrc[1] += f[1];
      xfrc[3] += r[1] * f[2] - r[2] * f[1];
      xfrc[4] += r[2] * f[0] - r[0] * f[2];
      xfrc[5] += r[0] * f[1] - r[1] * f[0];
    }
    // The motors' encoders follow the wheels
    for (int32_t p : side.ports) {
      MotorState& ms = motors()[p];
      ms.rpm = side.w / gear * 60 / (2 * PI);
      ms.raw_deg = side.angle / gear * 180 / PI;
    }
  }
}

// SIM3D_SIDE_MODEL=2d: the 2D simulator's skid, a push at the robot's centre against its sideways speed, so that
// in a steady turn it slides SKID_2D x speed x turn rate sideways (and nothing holds back its turning)
void stepSkid2d() {
  if (!side_model_2d) return;
  mjtNum vel[6];
  mj_objectVelocity(m, d, mjOBJ_BODY, robot_body, vel, 0);
  const mjtNum* R = d->xmat + 9 * robot_body;
  double right[2] = {R[0], R[3]}, n = std::hypot(right[0], right[1]);
  double vside = (vel[3] * right[0] + vel[4] * right[1]) / n;
  double F = -m->body_subtreemass[robot_body] / SKID_2D * vside;
  d->xfrc_applied[6 * robot_body] += F * right[0] / n;
  d->xfrc_applied[6 * robot_body + 1] += F * right[1] / n;
}

void stepLift() {
  // The lift motors turn the winch; the carriage rises LIFT_IN_PER_DEG per degree
  double h = d->qpos[lift_qpos], hv = d->qvel[lift_dof];
  double deg = h / LIFT_IN_PER_DEG, w = hv / LIFT_IN_PER_DEG * PI / 180;
  double force = 0;
  bool idle = false;
  for (int32_t p : lift_ports) {
    MotorState& ms = motors()[p];
    double slope;
    bool zero_volts = ms.mode == 1 && ms.command == 0;
    idle = idle || zero_volts;
    if (zero_volts && lift_idle_hold) {
      // SIM3D_LIFT_IDLE=hold: as if 0 V held the lift where it was (as lift.brake() with HOLD would)
      MotorState held = ms;
      held.mode = 0;
      held.stop_mode = 2;
      force += motorTorque(held, stallTorque(ms, false), w, deg, slope) / (LIFT_IN_PER_DEG * 180 / PI);
      ms.current_ma = held.current_ma;
    } else {
      force += motorTorque(ms, stallTorque(ms, false), w, deg, slope) / (LIFT_IN_PER_DEG * 180 / PI);
    }
    ms.raw_deg = deg;
    ms.rpm = w * 60 / (2 * PI);
  }
  d->qfrc_applied[lift_dof] = force;
  // How far it has sunk since the code last sent it 0 V
  if (idle && !lift_ports.empty()) {
    double sag = (motors()[lift_ports[0]].hold_deg - deg) * LIFT_IN_PER_DEG;
    if (sag > lift_sag_most) { lift_sag_most = sag; lift_sag_at = now_ms; }
  }
}

void releaseHeld(const char* why) {
  if (claw.held < 0) return;
  Piece& p = pieces[claw.held];
  d->eq_active[p.weld] = 0;
  setHeldBits(p, false);
  for (int r : claw.riding) setHeldBits(pieces[r], false);
  // Over a goal? How high above what's on it the claw let go
  double bottom, top;
  pieceEnds(p, bottom, top);
  double px = d->xpos[3 * p.body], py = d->xpos[3 * p.body + 1];
  std::string note = at() + "  let go of " + describe(p);
  for (int r : claw.riding) note += " (with " + describe(pieces[r]) + ")";
  int k = goalUnder(px, py, 4.0);
  if (k >= 0) {
    std::vector<int> skip = claw.riding;
    skip.push_back(claw.held);
    double stack = goalStackTop(k, skip);
    double off = std::hypot(px - goals[k].x, py - goals[k].y);
    note += " over the " + goals[k].name + ": " + fmt(off) + " in off its centre, bottom " + fmt(bottom) + " in up, the top of what's on it " + fmt(stack) + " in";
    note += bottom >= stack ? " (cleared by " + fmt(bottom - stack) + " in)" : " (" + fmt(stack - bottom) + " in too low)";
    // The lift height that would put the bottom 0.3 in above it
    double need = liftHeight() + (stack + 0.3 - bottom);
    note += "; " + fmt(need / LIFT_IN_PER_DEG) + " lift deg would clear it by 0.3 in";
  } else {
    note += " at (" + fmt(px) + ", " + fmt(py) + "), not over a goal";
  }
  events.push_back(note + " [" + why + "]");
  claw.held = -1;
  claw.riding.clear();
  claw.pulled_in = false;
}

void tryGrab() {
  // A piece standing in front of the rollers, within reach: the lowest one (a stack's bottom piece)
  double lo = d->xpos[3 * robot_body + 2] + liftHeight() + CLAW_ROLLER_LOW, hi = lo + (CLAW_ROLLER_HIGH - CLAW_ROLLER_LOW);
  int best = -1;
  double best_bottom = 1e9;
  for (size_t i = 0; i < pieces.size(); i++) {
    const Piece& p = pieces[i];
    if (pieceTilt(p) > 35) continue;
    double r[3];
    toRobot(d->xpos + 3 * p.body, r);
    if (std::fabs(r[0]) > CLAW_CATCH_HALF || r[1] < CLAW_HOLD_Y - 1.0 || r[1] > CLAW_HOLD_Y + CLAW_CATCH_AHEAD) continue;
    double bottom, top;
    pieceEnds(p, bottom, top);
    if (top < lo || bottom > hi) continue;
    if (bottom < best_bottom) { best_bottom = bottom; best = (int)i; }
  }
  if (best < 0) return;
  // The rollers grip the outside of a stack: its lowest piece (a pin standing in a cup is inside the cup at the
  // rollers' height), with the rest riding on it
  for (size_t i = 0; i < pieces.size(); i++) {
    const Piece& q = pieces[i];
    if (std::hypot(d->xpos[3 * q.body] - d->xpos[3 * pieces[best].body], d->xpos[3 * q.body + 1] - d->xpos[3 * pieces[best].body + 1]) > 1.0) continue;
    if (pieceTilt(q) > 35) continue;
    double bottom, top;
    pieceEnds(q, bottom, top);
    if (top >= lo && bottom <= hi && bottom < best_bottom) { best_bottom = bottom; best = (int)i; }
  }
  Piece& p = pieces[best];
  // Hold it where it is for now (the weld's target is then pulled in to CLAW_HOLD_Y)
  mjtNum* data = m->eq_data + mjNEQDATA * p.weld;
  mjtNum diff[3], rel[3], qinv[4], qrel[4];
  mju_sub3(diff, d->xpos + 3 * p.body, d->xpos + 3 * carriage_body);
  mju_mulMatTVec3(rel, d->xmat + 9 * carriage_body, diff);
  mju_negQuat(qinv, d->xquat + 4 * carriage_body);
  mju_mulQuat(qrel, qinv, d->xquat + 4 * p.body);
  for (int i = 0; i < 3; i++) { data[i] = 0; data[3 + i] = rel[i]; }
  for (int i = 0; i < 4; i++) data[6 + i] = qrel[i];
  data[10] = 1;
  data[11] = 0;
  d->eq_active[p.weld] = 1;
  setHeldBits(p, true);
  claw.held = best;
  claw.pulled_in = false;
  claw.grab_ms = now_ms;
  // What rests in or on it goes with it
  claw.riding.clear();
  for (size_t i = 0; i < pieces.size(); i++) {
    if ((int)i == best) continue;
    const Piece& q = pieces[i];
    double bottom, top;
    pieceEnds(q, bottom, top);
    if (std::hypot(d->xpos[3 * q.body] - d->xpos[3 * p.body], d->xpos[3 * q.body + 1] - d->xpos[3 * p.body + 1]) < 0.8 && bottom > best_bottom + 0.5) {
      claw.riding.push_back((int)i);
      setHeldBits(q, true);
    }
  }
  double r[3];
  toRobot(d->xpos + 3 * p.body, r);
  std::string note = at() + "  took " + describe(p);
  for (int i : claw.riding) note += " (with " + describe(pieces[i]) + ")";
  note += " at (" + fmt(d->xpos[3 * p.body]) + ", " + fmt(d->xpos[3 * p.body + 1]) + "), " + fmt(r[0]) + " in " + (r[0] >= 0 ? "right" : "left") + " of the claw's middle";
  events.push_back(note);
}

void stepClaw(double dt) {
  if (claw_port < 0) return;
  MotorState& ms = motors()[claw_port];
  double slope;
  double stall = stallTorque(ms, true);
  double tau = motorTorque(ms, stall, claw.w, claw.angle, slope, 1800);
  double free = ms.free_rpm * 2 * PI / 60;
  bool shut = claw.open <= 0;
  double w_new = claw.w + dt * tau / CLAW_INERTIA;
  w_new = clampTo(w_new, -1.2 * free, 1.2 * free);
  // Pulling in: once the piece is against the backstop the rollers can't turn on
  if (shut && claw.held >= 0 && claw.pulled_in && w_new > 0) w_new = 0;
  // Opening: stops at fully open
  if (claw.open >= 1 && w_new < 0) w_new = 0;
  double turned = w_new * dt * 180 / PI;
  claw.angle += turned;
  if (turned < 0) claw.open = std::min(1.0, claw.open - turned / CLAW_OPEN_TRAVEL_DEG);
  else if (claw.open > 0) claw.open = std::max(0.0, claw.open - turned / CLAW_OPEN_TRAVEL_DEG);
  claw.w = w_new;
  ms.rpm = w_new * 60 / (2 * PI);
  ms.raw_deg = claw.angle;
  // Stalled against something: the current is what the torque needs
  if (w_new == 0 && tau != 0) ms.current_ma = 100 + (1800 - 100) * std::fabs(clampTo(tau, -stall, stall)) / stall;

  if (claw.held >= 0 && claw.open >= CLAW_LET_GO) releaseHeld("claw opened");
  if (claw.held < 0 && shut && claw.w > 0.2 * free) tryGrab();
  if (claw.held >= 0 && !claw.pulled_in) {
    // The rollers pull the piece back to CLAW_HOLD_Y on the middle line (if they're turning inward)
    mjtNum* data = m->eq_data + mjNEQDATA * pieces[claw.held].weld;
    double step = std::max(0.0, claw.w / free) * CLAW_PULL_SPEED * dt;
    double dx = 0 - data[3], dy = CLAW_HOLD_Y - data[4], dist = std::hypot(dx, dy);
    if (dist <= step) {
      data[3] = 0;
      data[4] = CLAW_HOLD_Y;
      claw.pulled_in = true;
    } else if (dist > 0) {
      data[3] += dx / dist * step;
      data[4] += dy / dist * step;
    }
  }
}

void stepSensors() {
  // Heading from the robot's turn (clockwise from +y), counted on past 360
  const mjtNum* R = d->xmat + 9 * robot_body;
  double heading = std::atan2(R[1], R[4]);
  double was = std::remainder(true_heading, 2 * PI);
  double delta = std::remainder(heading - was, 2 * PI);
  true_heading += delta;
  true_x = d->xpos[3 * robot_body];
  true_y = d->xpos[3 * robot_body + 1];
  mjtNum vel[6];
  mj_objectVelocity(m, d, mjOBJ_BODY, robot_body, vel, 0);
  turn_rate = -vel[2];
  for (auto& entry : imus()) entry.second.drift += imu_drift_dps * 0.001;

  // Distance sensors: a new reading about every 33 msec, ready about 40 msec later
  for (auto& entry : distances()) {
    DistanceState& ds = entry.second;
    while (!ds.queue.empty() && ds.queue.front().ready_ms <= now_ms) {
      ds.mm = ds.queue.front().mm;
      ds.stamp = ds.queue.front().stamp;
      ds.queue.pop_front();
    }
    if (!ds.mounted || now_ms < ds.next_sample) continue;
    ds.next_sample = now_ms + 33;
    double a = ds.mount.angle_deg * PI / 180;
    double local[3] = {ds.mount.x, ds.mount.y, sensorHeight(ds.mount.angle_deg)}, dir_local[3] = {std::sin(a), std::cos(a), 0};
    mjtNum from[3], dir[3];
    for (int i = 0; i < 3; i++) {
      from[i] = d->xpos[3 * robot_body + i] + R[3 * i] * local[0] + R[3 * i + 1] * local[1] + R[3 * i + 2] * local[2];
      dir[i] = R[3 * i] * dir_local[0] + R[3 * i + 1] * dir_local[1] + R[3 * i + 2] * dir_local[2];
    }
    mjtByte groups[mjNGROUP] = {1, 1, 0, 0, 0, 0};  // the field and the pieces, not the robot
    int geom = -1;
    double inches = mj_ray(m, d, from, dir, groups, 1, -1, &geom, nullptr);
    if (inches < 0) inches = 1e9;
    if (world.realistic) inches = inches * 1.012 + gauss(0.15 + 0.01 * inches);
    double mm = inches * 25.4;
    ds.queue.push_back({now_ms + (world.realistic ? 40 : 0), (mm < 20 || mm > 2000) ? 9999 : mm, (uint32_t)now_ms});
  }
}

void physicsStep() {
  const double dt = m->opt.timestep;
  stepDrive(dt);
  stepSkid2d();
  stepLift();
  stepClaw(dt);
  // Mechanism motors with nothing simulated behind them (the toggle's ratchet): speed follows the command
  for (auto& entry : motors()) {
    if (entry.first == claw_port || std::find(lift_ports.begin(), lift_ports.end(), entry.first) != lift_ports.end()) continue;
    bool drive = false;
    for (const Side& s : sides) drive = drive || std::find(s.ports.begin(), s.ports.end(), entry.first) != s.ports.end();
    if (drive) continue;
    MotorState& ms = entry.second;
    double target = ms.mode == 1 ? ms.command / 12.0 * ms.free_rpm : (ms.mode == 2 ? ms.command / 100.0 * ms.free_rpm : 0);
    double tau = (ms.mode == 0 && ms.stop_mode == 0) ? 0.4 : 0.05;
    ms.rpm += (target - ms.rpm) * (1 - std::exp(-dt / tau));
    ms.raw_deg += ms.rpm * 6.0 * dt;
  }
  mj_step(m, d);
  stepSensors();
}

// ============================================================================
// RECORDING AND OUTPUT
// ============================================================================
struct Sample {
  double t, robot[7], lift, open, bx, by, bh, mx, my;
  bool moving, mcl;
  int held;
  std::string moved;  // pieces that moved since the last sample: [index, x, y, z, qw, qx, qy, qz], ...
};
std::vector<Sample> samples;
bool recording = false;
double record_start = 0, next_record = 0;
std::string run_name, viewer_path, output_path;
double frame_turn_deg = 0, frame_x = 0, frame_y = 0;
bool frame_pending = false;
double trace_every = 0;  // SIM3D_TRACE=100: print the robot's state every 100 ms (for checking the simulator)

void resolveFrame(double raw_x, double raw_y, double raw_h) {
  double true_h = true_heading * 180.0 / PI;
  if (std::hypot(raw_x - true_x, raw_y - true_y) < 6 && std::fabs(std::remainder(raw_h - true_h, 360.0)) < 10) {
    frame_turn_deg = 0;
    frame_x = 0;
    frame_y = 0;
  } else {
    frame_turn_deg = true_h - raw_h;
    double turn = frame_turn_deg * PI / 180.0;
    frame_x = true_x - (raw_x * std::cos(turn) + raw_y * std::sin(turn));
    frame_y = true_y - (-raw_x * std::sin(turn) + raw_y * std::cos(turn));
  }
  frame_pending = false;
}

std::string piecePose(int i) {
  const Piece& p = pieces[i];
  std::ostringstream o;
  o << "[" << i;
  for (int k = 0; k < 3; k++) o << "," << fmt3(d->xpos[3 * p.body + k]);
  for (int k = 0; k < 4; k++) o << "," << fmt3(d->xquat[4 * p.body + k]);
  o << "]";
  return o.str();
}

void recordSample(bool all_pieces) {
  Sample s{};
  s.t = now_ms / 1000.0;  // the program's clock, as in the route's own log (the auton starts after initialize())
  for (int k = 0; k < 3; k++) s.robot[k] = d->xpos[3 * robot_body + k];
  for (int k = 0; k < 4; k++) s.robot[3 + k] = d->xquat[4 * robot_body + k];
  s.lift = liftHeight();
  s.open = claw.open;
  s.held = claw.held;
  double raw_x = belief.x ? *belief.x : 0, raw_y = belief.y ? *belief.y : 0, raw_h = belief.heading ? belief.heading() : 0;
  if (frame_pending) resolveFrame(raw_x, raw_y, raw_h);
  double turn = frame_turn_deg * PI / 180.0;
  s.bx = frame_x + raw_x * std::cos(turn) + raw_y * std::sin(turn);
  s.by = frame_y - raw_x * std::sin(turn) + raw_y * std::cos(turn);
  s.bh = raw_h + frame_turn_deg;
  s.moving = belief.motion_running ? *belief.motion_running : false;
  s.mcl = belief.mcl_running ? *belief.mcl_running : false;
  double mcl_raw_x = belief.mcl_x ? *belief.mcl_x : 0, mcl_raw_y = belief.mcl_y ? *belief.mcl_y : 0;
  s.mx = frame_x + mcl_raw_x * std::cos(turn) + mcl_raw_y * std::sin(turn);
  s.my = frame_y - mcl_raw_x * std::sin(turn) + mcl_raw_y * std::cos(turn);
  std::string moved;
  for (size_t i = 0; i < pieces.size(); i++) {
    Piece& p = pieces[i];
    std::vector<double> pose(7);
    for (int k = 0; k < 3; k++) pose[k] = d->xpos[3 * p.body + k];
    for (int k = 0; k < 4; k++) pose[3 + k] = d->xquat[4 * p.body + k];
    bool changed = all_pieces || p.last_rec.empty();
    if (!changed) {
      double dp = std::hypot(std::hypot(pose[0] - p.last_rec[0], pose[1] - p.last_rec[1]), pose[2] - p.last_rec[2]);
      double dq = std::fabs(pose[3] * p.last_rec[3] + pose[4] * p.last_rec[4] + pose[5] * p.last_rec[5] + pose[6] * p.last_rec[6]);
      changed = dp > 0.02 || dq < 0.99999;
    }
    if (changed) {
      p.last_rec = pose;
      moved += (moved.empty() ? "" : ",") + piecePose((int)i);
    }
  }
  s.moved = moved;
  samples.push_back(s);
}

void advanceTo(double target_ms) {
  while (now_ms < target_ms - 1e-9) {
    physicsStep();
    now_ms += 1.0;
    progress++;
    if (trace_every > 0 && std::fmod(now_ms, trace_every) < 0.5) {
      double bx = belief.x ? *belief.x : 0, by = belief.y ? *belief.y : 0, bh = belief.heading ? belief.heading() : 0;
      double turn = frame_turn_deg * PI / 180.0;
      const MotorState& lm = motors()[sides[0].ports[0]];
      const MotorState& rm = motors()[sides[1].ports[0]];
      std::fprintf(stderr, "t %6.2f  cmd %5.1f %5.1f%s  ", now_ms / 1000, lm.mode ? lm.command : 0.0, rm.mode ? rm.command : 0.0, lm.mode == 2 ? "%" : (lm.mode == 1 ? "V" : "s"));
      std::fprintf(stderr, "true %7.2f %7.2f %7.1f  rw %7.2f %7.2f %7.1f  sides %6.1f %6.1f rad/s  load %4.0f %4.0f %4.0f %4.0f  z %.3f  lift %.2f  open %.2f\n",
                   true_x, true_y, true_heading * 180 / PI, frame_x + bx * std::cos(turn) + by * std::sin(turn),
                   frame_y - bx * std::sin(turn) + by * std::cos(turn), bh + frame_turn_deg, sides[0].w, sides[1].w,
                   wheel_load[0], wheel_load[1], wheel_load[2], wheel_load[3], d->xpos[3 * robot_body + 2], liftHeight(), claw.open);
      if (claw.held >= 0) {
        double r[3];
        toRobot(d->xpos + 3 * pieces[claw.held].body, r);
        const mjtNum* data = m->eq_data + mjNEQDATA * pieces[claw.held].weld;
        std::fprintf(stderr, "        holding %s at %.2f %.2f %.2f in the robot's frame (weld target %.2f %.2f %.2f, pulled in %d)\n",
                     pieces[claw.held].name.c_str(), r[0], r[1], r[2], data[3], data[4], data[5], claw.pulled_in ? 1 : 0);
      }
      // What the robot and a held piece are touching (not the wheels on the tiles)
      for (int i = 0; i < d->ncon; i++) {
        const mjContact& c = d->contact[i];
        int b0 = m->geom_bodyid[c.geom[0]], b1 = m->geom_bodyid[c.geom[1]];
        bool robotish = b0 == robot_body || b1 == robot_body || b0 == carriage_body || b1 == carriage_body;
        bool held = claw.held >= 0 && (b0 == pieces[claw.held].body || b1 == pieces[claw.held].body);
        if (!robotish && !held) continue;
        if (c.geom[0] == wheel_geom[0] || c.geom[0] == wheel_geom[1] || c.geom[0] == wheel_geom[2] || c.geom[0] == wheel_geom[3] ||
            c.geom[1] == wheel_geom[0] || c.geom[1] == wheel_geom[1] || c.geom[1] == wheel_geom[2] || c.geom[1] == wheel_geom[3]) continue;
        mjtNum f[6];
        mj_contactForce(m, d, i, f);
        const char* n0 = mj_id2name(m, mjOBJ_GEOM, c.geom[0]);
        const char* n1 = mj_id2name(m, mjOBJ_GEOM, c.geom[1]);
        std::fprintf(stderr, "        touch %s / %s  depth %.3f  force %.0f  at %.2f %.2f %.2f\n",
                     n0 ? n0 : mj_id2name(m, mjOBJ_BODY, b0), n1 ? n1 : mj_id2name(m, mjOBJ_BODY, b1), -c.dist, f[0], c.pos[0], c.pos[1], c.pos[2]);
      }
    }
    if (recording && now_ms >= next_record) {
      recordSample(false);
      next_record += 10;
    }
    if (recording && now_ms - record_start >= world.time_limit_s * 1000.0) finishRun("time limit");
  }
}

// ============================================================================
// SCHEDULER (as in sim/sim-engine.cpp)
// ============================================================================
SimThread* pickNext() {
  SimThread* best = nullptr;
  for (SimThread* t : threadList()) {
    if (t->finished) continue;
    if (!best || t->wake < best->wake || (t->wake == best->wake && t->ticket < best->ticket)) best = t;
  }
  return best;
}

void switchFrom(std::unique_lock<std::mutex>& lk, SimThread* me) {
  SimThread* next = pickNext();
  if (!next) finishRun("every thread ended");
  if (next->wake > now_ms) advanceTo(next->wake);
  current = next;
  progress++;
  if (next == me) return;
  next->cv.notify_one();
  if (me->finished) return;
  me->cv.wait(lk, [me] { return current == me; });
}

void watchdog() {
  long last = progress.load();
  int stuck_seconds = 0;
  while (true) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    long now_progress = progress.load();
    stuck_seconds = now_progress == last ? stuck_seconds + 1 : 0;
    last = now_progress;
    if (stuck_seconds >= 30) {
      std::fprintf(stderr, "\nThe simulation is stuck at %.2f s: some code is looping without calling wait().\n"
                           "On the real robot this would freeze other tasks too. Add a wait(10, msec) inside the loop.\n",
                   now_ms / 1000.0);
      std::_Exit(2);
    }
  }
}

// ============================================================================
// SET-UP
// ============================================================================
void loadWorld() {
  const char* dir = std::getenv("SIM3D_MODEL_DIR");
  if (dir && *dir) model_dir = dir;
  std::string path = model_dir + "/world.xml";
  char error[1000] = "";
  m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
  if (!m) {
    std::fprintf(stderr, "Could not load the 3D model %s: %s\n", path.c_str(), error);
    std::_Exit(1);
  }
  d = mj_makeData(m);
  robot_body = mj_name2id(m, mjOBJ_BODY, "robot");
  carriage_body = mj_name2id(m, mjOBJ_BODY, "carriage");
  int lift_joint = mj_name2id(m, mjOBJ_JOINT, "lift");
  lift_qpos = m->jnt_qposadr[lift_joint];
  lift_dof = m->jnt_dofadr[lift_joint];
  robot_qpos = m->jnt_qposadr[m->body_jntadr[robot_body]];
  const char* wheels[4] = {"wheel_lf", "wheel_lb", "wheel_rf", "wheel_rb"};
  for (int k = 0; k < 4; k++) wheel_geom[k] = mj_name2id(m, mjOBJ_GEOM, wheels[k]);
  sides[0].wheels[0] = 0; sides[0].wheels[1] = 1;
  sides[1].wheels[0] = 2; sides[1].wheels[1] = 3;

  std::ifstream list(model_dir + "/pieces.txt");
  std::string line;
  while (std::getline(list, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream in(line);
    Piece p;
    in >> p.name >> p.kind >> p.colour[0] >> p.colour[1];
    p.body = mj_name2id(m, mjOBJ_BODY, p.name.c_str());
    p.weld = mj_name2id(m, mjOBJ_EQUALITY, ("hold_" + p.name).c_str());
    p.half_length = p.kind == "cup" ? 3.39 : 3.25;
    if (p.body < 0 || p.weld < 0) { std::fprintf(stderr, "The 3D model has no %s\n", p.name.c_str()); std::_Exit(1); }
    if (p.name == "preload") preload_index = (int)pieces.size();
    pieces.push_back(p);
  }

  mj_forward(m, d);
  // Goals: where each goal_top body's shapes are, and how high they reach
  for (int b = 0; b < m->nbody; b++) {
    const char* name = mj_id2name(m, mjOBJ_BODY, b);
    if (!name || std::strncmp(name, "goal_top_", 9) != 0) continue;
    // Its middle and top from its shapes' corners (MuJoCo moves and turns each mesh's own frame)
    double x = 0, y = 0, top = -1e9, lo_x = 1e9, hi_x = -1e9, lo_y = 1e9, hi_y = -1e9;
    for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
      int mesh = m->geom_dataid[g];
      if (m->geom_type[g] != mjGEOM_MESH || mesh < 0) continue;
      const mjtNum* R = d->geom_xmat + 9 * g;
      for (int v = m->mesh_vertadr[mesh]; v < m->mesh_vertadr[mesh] + m->mesh_vertnum[mesh]; v++) {
        const float* p = m->mesh_vert + 3 * v;
        double w[3];
        for (int i = 0; i < 3; i++) w[i] = d->geom_xpos[3 * g + i] + R[3 * i] * p[0] + R[3 * i + 1] * p[1] + R[3 * i + 2] * p[2];
        top = std::max(top, w[2]);
        lo_x = std::min(lo_x, w[0]); hi_x = std::max(hi_x, w[0]);
        lo_y = std::min(lo_y, w[1]); hi_y = std::max(hi_y, w[1]);
      }
    }
    x = (lo_x + hi_x) / 2;
    y = (lo_y + hi_y) / 2;
    Goal goal{"", x, y, top};
    bool alliance = top < 4;
    char buf[80];
    if (std::hypot(x, y) < 3) std::snprintf(buf, sizeof(buf), "centre goal");
    else if (alliance) std::snprintf(buf, sizeof(buf), "%s goal (%.1f, %.1f)", x + y < 0 ? "red" : "blue", x, y);
    else std::snprintf(buf, sizeof(buf), "black goal (%.1f, %.1f)", x, y);
    goal.name = buf;
    goals.push_back(goal);
  }
}

}  // namespace

// ============================================================================
// ENGINE HOOKS USED BY THE FAKE PROS CLASSES
// ============================================================================
double nowMs() { return now_ms; }

int32_t currentThreadId() { return current ? current->id : 0; }

void sleepMs(double ms) {
  if (!current) return;
  std::unique_lock<std::mutex> lk(sched_lock);
  SimThread* me = current;
  me->wake = now_ms + std::max(ms, 0.0);
  me->ticket = next_ticket++;
  switchFrom(lk, me);
  if (me->interrupted) throw Interrupted();
}

int32_t spawnThread(std::function<void()> body) {
  std::unique_lock<std::mutex> lk(sched_lock);
  SimThread* t = new SimThread();
  t->id = next_thread_id++;
  t->wake = now_ms;
  t->ticket = next_ticket++;
  t->body = std::move(body);
  threadList().push_back(t);
  std::thread([t] {
    {
      std::unique_lock<std::mutex> start(sched_lock);
      t->cv.wait(start, [t] { return current == t; });
    }
    try {
      if (!t->interrupted) t->body();
    } catch (Interrupted&) {
    }
    std::unique_lock<std::mutex> end(sched_lock);
    t->finished = true;
    switchFrom(end, t);
  }).detach();
  return t->id;
}

void interruptThread(int32_t id) {
  for (SimThread* t : threadList()) {
    if (t->id == id && !t->finished) {
      t->interrupted = true;
      t->wake = now_ms;
      t->ticket = next_ticket++;
    }
  }
}

bool threadRunning(int32_t id) {
  for (SimThread* t : threadList()) if (t->id == id) return !t->finished;
  return false;
}

void motorRegister(int32_t port, double free_rpm) { if (free_rpm > 0) motors()[port].free_rpm = free_rpm; }
void motorVoltage(int32_t port, double volts) {
  MotorState& s = motors()[port];
  if (volts == 0 && !(s.mode == 1 && s.command == 0)) s.hold_deg = s.raw_deg;  // where 0 V started (for SIM3D_LIFT_IDLE)
  s.mode = 1;
  s.command = std::max(-12.0, std::min(12.0, volts));
}
void motorPercent(int32_t port, double percent) { MotorState& s = motors()[port]; s.mode = 2; s.command = std::max(-100.0, std::min(100.0, percent)); }
void motorStop(int32_t port, int brake_mode) {
  MotorState& s = motors()[port];
  if (s.mode != 0 || s.stop_mode != (brake_mode < 0 ? s.stopping : brake_mode)) s.hold_deg = s.raw_deg;  // HOLD holds it here
  s.mode = 0;
  s.command = 0;
  s.stop_mode = brake_mode < 0 ? s.stopping : brake_mode;
}
void motorSetStopping(int32_t port, int brake_mode) { motors()[port].stopping = brake_mode; }
void motorSetVelocity(int32_t port, double percent) { motors()[port].velocity_setting = percent; }
double motorVelocitySetting(int32_t port) { return motors()[port].velocity_setting; }
double motorPositionDeg(int32_t port) { MotorState& s = motors()[port]; return s.raw_deg - s.zero_deg; }
void motorSetPositionDeg(int32_t port, double deg) { MotorState& s = motors()[port]; s.zero_deg = s.raw_deg - deg; }
double motorRpm(int32_t port) { return motors()[port].rpm; }
double motorFreeRpm(int32_t port) { return motors()[port].free_rpm; }
double motorCurrentMa(int32_t port) { return motors()[port].current_ma; }

// The flaps aren't simulated: this checks the robot is where a flip would work, back on the wall at a toggle
// (the middle of each wall; the toggle's bar reaches TOGGLE_BAR_END, 12.92 in, either way along it)
void toggleFlipped() {
  const mjtNum* R = d->xmat + 9 * robot_body;
  double back_x = d->xpos[3 * robot_body] - 7.64 * R[1], back_y = d->xpos[3 * robot_body + 1] - 7.64 * R[4];
  bool x_wall = std::fabs(back_x) > std::fabs(back_y);
  double gap = 70.20 - std::fabs(x_wall ? back_x : back_y);  // to the wall's face (field CAD)
  double along = x_wall ? true_y : true_x;
  double out_x = x_wall ? (back_x > 0 ? 1 : -1) : 0, out_y = x_wall ? 0 : (back_y > 0 ? 1 : -1);
  double off = std::acos(clampTo(-(R[1] * out_x + R[4] * out_y), -1, 1)) * 180 / PI;  // its back vs square to the wall
  toggle_flips++;
  std::string note = at() + "  flipped the toggle: the robot's back " + fmt(gap) + " in from the wall, " + fmt(off) +
                     " deg off square, its centre " + fmt(std::fabs(along)) + " in from the toggle's middle";
  if (gap > 1.0 || off > 10 || std::fabs(along) > 12.92) note += " -- NOT at the toggle";
  events.push_back(note + " (the flaps themselves aren't simulated)");
}

ImuState& imuAt(int32_t port) {
  auto it = imus().find(port);
  if (it == imus().end()) {
    ImuState state;
    state.zero_true_deg = true_heading * 180.0 / PI;
    it = imus().emplace(port, state).first;
  }
  return it->second;
}
double imuRotationDeg(int32_t port) {
  ImuState& imu = imuAt(port);
  if (imu.calibrate_until > now_ms) return 0;
  return (true_heading * 180.0 / PI - imu.zero_true_deg) * imu_scale_error + imu.drift + imu.offset;
}
void imuSetRotationDeg(int32_t port, double deg) {
  ImuState& imu = imuAt(port);
  imu.offset += deg - imuRotationDeg(port);
  frame_pending = true;
}
void imuCalibrate(int32_t port) {
  ImuState& imu = imuAt(port);
  imu.zero_true_deg = true_heading * 180.0 / PI;
  imu.offset = 0;
  imu.drift = 0;
  imu.calibrate_until = now_ms + 1000;
}
bool imuCalibrating(int32_t port) { return imuAt(port).calibrate_until > now_ms; }
double imuRateDps(int32_t port) { (void)port; return turn_rate * 180.0 / PI; }

double rotationSensorDeg(int32_t port) { return trackers()[port].deg; }
void rotationSensorSetDeg(int32_t port, double deg) { trackers()[port].deg = deg; }
double rotationSensorRpm(int32_t port) { return trackers()[port].rpm; }

void fieldPieceTaken(double x, double y) { (void)x; (void)y; }  // the 3D field's pieces move for real
double distanceMm(int32_t port) { auto it = distances().find(port); return it == distances().end() ? 9999 : it->second.mm; }
uint32_t distanceTimestamp(int32_t port) { auto it = distances().find(port); return it == distances().end() ? 0 : it->second.stamp; }

bool competitionEnabled() { return comp_enabled; }
bool competitionAutonomous() { return comp_auton; }

// ============================================================================
// RUNNER SIDE (sim/sim-engine.h)
// ============================================================================
void adoptMainThread() {
  SimThread* t = new SimThread();
  t->id = 0;
  threadList().push_back(t);
  current = t;
  std::thread(watchdog).detach();
}

void setup(const RobotSetup& robot_setup, const WorldSetup& world_setup, const BeliefSource& belief_source) {
  robot = robot_setup;
  world = world_setup;
  belief = belief_source;
  rng.seed(world.seed);
  LIFT_IN_PER_DEG = envOr("SIM3D_LIFT_IN_PER_DEG", LIFT_IN_PER_DEG);
  GRIP = envOr("SIM3D_GRIP", GRIP);
  SIDE_GRIP = envOr("SIM3D_SIDE_GRIP", SIDE_GRIP);
  const char* lift_idle = std::getenv("SIM3D_LIFT_IDLE");
  lift_idle_hold = lift_idle && std::strcmp(lift_idle, "hold") == 0;
  const char* side_model = std::getenv("SIM3D_SIDE_MODEL");
  side_model_2d = side_model && std::strcmp(side_model, "2d") == 0;
  trace_every = envOr("SIM3D_TRACE", 0);
  loadWorld();

  sides[0].ports = robot.left_ports;
  sides[1].ports = robot.right_ports;
  gear = robot.inches_per_motor_rev / (2 * PI * WHEEL_RADIUS);
  if (LIFT_LEFT) lift_ports.push_back(std::abs(LIFT_LEFT) - 1);
  if (LIFT_RIGHT) lift_ports.push_back(std::abs(LIFT_RIGHT) - 1);
  if (CLAW_MOTOR) claw_port = std::abs(CLAW_MOTOR) - 1;
  if (RATCHET_MOTOR) ratchet_port = std::abs(RATCHET_MOTOR) - 1;
  for (int32_t p : lift_ports) motors()[p].stopping = 2;

  // The robot on the tiles where the route starts, facing its heading
  true_x = world.start_x;
  true_y = world.start_y;
  true_heading = world.start_heading_deg * PI / 180.0;
  frame_turn_deg = world.start_heading_deg;
  frame_x = world.start_x;
  frame_y = world.start_y;
  mjtNum* q = d->qpos + robot_qpos;
  q[0] = world.start_x;
  q[1] = world.start_y;
  q[2] = 0.002;
  q[3] = std::cos(-true_heading / 2);
  q[4] = 0;
  q[5] = 0;
  q[6] = std::sin(-true_heading / 2);
  mj_forward(m, d);

  // The preload (SIM3D_PRELOAD=none for none): standing in the claw, held
  const char* preload = std::getenv("SIM3D_PRELOAD");
  if (preload_index >= 0 && !(preload && std::strcmp(preload, "none") == 0)) {
    Piece& p = pieces[preload_index];
    int jnt = m->body_jntadr[p.body];
    mjtNum* pq = d->qpos + m->jnt_qposadr[jnt];
    const mjtNum* R = d->xmat + 9 * robot_body;
    double local[3] = {0, CLAW_HOLD_Y, p.half_length + 0.05};
    for (int i = 0; i < 3; i++) pq[i] = d->xpos[3 * robot_body + i] + R[3 * i] * local[0] + R[3 * i + 1] * local[1] + R[3 * i + 2] * local[2];
    for (int i = 0; i < 4; i++) pq[3 + i] = q[3 + i];
    mj_forward(m, d);
    claw.w = 1;  // as if the rollers were already turning it in
    tryGrab();
    claw.w = 0;
    claw.pulled_in = true;
    events.clear();
  }

  if (world.realistic) {
    imu_scale_error = 0.996;
    imu_drift_dps = 0.4 / 60.0;
  }
  for (const DistanceMount& mount : robot.distance_sensors) {
    DistanceState& ds = distances()[mount.port];
    ds.mount = mount;
    ds.mounted = true;
    ds.next_sample = (mount.port % 4) * 8;
  }
  // Settle the robot onto its wheels before the program starts
  for (int i = 0; i < 200; i++) {
    stepDrive(m->opt.timestep);
    mj_step(m, d);
  }
  stepSensors();
}

void useHolonomicDrive(const std::vector<int32_t>& ports, double ratio) {
  (void)ports; (void)ratio;
  std::fprintf(stderr, "The 3D simulator only knows this robot's tank drive.\n");
}
void useStrafeWheel(int32_t port, double ratio) {
  (void)port; (void)ratio;
  std::fprintf(stderr, "The 3D simulator only knows this robot's tank drive.\n");
}

void setCompetition(bool enabled, bool autonomous) {
  comp_enabled = enabled;
  comp_auton = autonomous;
}

void startRecording(const std::string& name, const std::string& viewer, const std::string& output) {
  run_name = name;
  // The runner's defaults are the 2D simulator's: the 3D replay goes to sim3d/out/ with the 3D viewer
  viewer_path = viewer == "sim/viewer.html" ? "sim3d/viewer3d.html" : viewer;
  output_path = output.rfind("sim/out/", 0) == 0 ? "sim3d/out/" + output.substr(8) : output;
  // The preload is the alliance's colour (ESTIMATE: a pin; sim3d/README.md)
  if (preload_index >= 0 && name.rfind("Blue", 0) == 0) pieces[preload_index].colour[0] = pieces[preload_index].colour[1] = "blue";
  record_start = now_ms;
  next_record = now_ms;
  recording = true;
  recordSample(true);
  next_record += 10;
}

std::string readFile(const std::string& path) {
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

// What ended up on each goal, and which pin halves show (game manual <SC3>: not down inside a goal, not inside
// a cup's gray half)
std::string scoreReport(std::ostringstream& json) {
  std::ostringstream text;
  json << "[";
  for (size_t k = 0; k < goals.size(); k++) {
    const Goal& g = goals[k];
    std::map<std::string, int> shown;
    std::vector<std::string> on;
    for (size_t i = 0; i < pieces.size(); i++) {
      const Piece& p = pieces[i];
      double px = d->xpos[3 * p.body], py = d->xpos[3 * p.body + 1];
      if (std::hypot(px - g.x, py - g.y) > 1.2 || pieceTilt(p) > 25 || (int)i == claw.held) continue;
      double bottom, top;
      pieceEnds(p, bottom, top);
      if (top < g.top) continue;
      on.push_back(describe(p));
      if (p.kind != "pin") continue;
      double a[3];
      bodyAxis(p.body, a);
      for (int h = 0; h < 2; h++) {
        double s = h == 0 ? -1.7 : 1.7;
        double c[3] = {px + s * a[0], py + s * a[1], d->xpos[3 * p.body + 2] + s * a[2]};
        bool hidden = c[2] < g.top && std::hypot(c[0] - g.x, c[1] - g.y) < 2;
        for (const Piece& cup : pieces) {
          if (cup.kind != "cup" || hidden) continue;
          double ca[3];
          bodyAxis(cup.body, ca);
          double gc[3] = {d->xpos[3 * cup.body] - 1.7 * ca[0], d->xpos[3 * cup.body + 1] - 1.7 * ca[1], d->xpos[3 * cup.body + 2] - 1.7 * ca[2]};
          if (std::hypot(std::hypot(gc[0] - c[0], gc[1] - c[1]), gc[2] - c[2]) < 1.3) hidden = true;
        }
        if (!hidden) shown[p.colour[h]]++;
      }
    }
    text << "  " << g.name << ":";
    if (on.empty()) text << " nothing";
    for (size_t i = 0; i < on.size(); i++) text << (i ? ", " : " ") << on[i];
    if (!shown.empty()) {
      text << "  -> halves showing:";
      for (auto& e : shown) text << " " << e.second << " " << e.first;
    }
    text << "\n";
    json << (k ? "," : "") << "{\"name\":\"" << g.name << "\",\"x\":" << fmt(g.x) << ",\"y\":" << fmt(g.y) << ",\"shown\":{";
    bool first = true;
    for (auto& e : shown) { json << (first ? "" : ",") << "\"" << e.first << "\":" << e.second; first = false; }
    json << "}}";
  }
  json << "]";
  return text.str();
}

[[noreturn]] void finishRun(const std::string& reason) {
  recordSample(false);
  double duration = (now_ms - record_start) / 1000.0;
  double max_error = 0, max_error_t = 0, end_error = 0, end_heading_error = 0;
  for (const Sample& s : samples) {
    double e = std::hypot(s.bx - s.robot[0], s.by - s.robot[1]);
    if (e > max_error) { max_error = e; max_error_t = s.t; }
  }
  double end_heading = true_heading * 180 / PI;
  if (!samples.empty()) {
    const Sample& last = samples.back();
    end_error = std::hypot(last.bx - last.robot[0], last.by - last.robot[1]);
    end_heading_error = std::remainder(last.bh - end_heading, 360.0);
  }
  std::ostringstream score_json;
  std::string score = scoreReport(score_json);

  // Replay page: the 3D viewer with this run's data filled in
  std::ostringstream data;
  data << "{\"name\":\"";
  for (char c : run_name) { if (c == '"' || c == '\\') data << '\\'; data << c; }
  data << "\",\"reason\":\"" << reason << "\",\"limit\":" << fmt(world.time_limit_s)
       << ",\"autonStart\":" << fmt(record_start / 1000.0) << ",\"realistic\":" << (world.realistic ? "true" : "false")
       << ",\"liftInPerDeg\":" << LIFT_IN_PER_DEG << ",\"grip\":" << GRIP << ",\"sideGrip\":" << (side_model_2d ? std::string("\"2D simulator's skid\"") : fmt(SIDE_GRIP))
       << ",\"liftIdle\":\"" << (lift_idle_hold ? "holds" : "sinks") << "\",\"liftSag\":" << fmt(lift_sag_most)
       << ",\"maxError\":" << fmt(max_error) << ",\"endError\":" << fmt(end_error)
       << ",\"pieces\":[";
  for (size_t i = 0; i < pieces.size(); i++)
    data << (i ? "," : "") << "[\"" << pieces[i].name << "\",\"" << pieces[i].kind << "\",\"" << pieces[i].colour[0] << "\",\"" << pieces[i].colour[1] << "\"]";
  data << "],\"goals\":" << score_json.str() << ",\"events\":[";
  for (size_t i = 0; i < events.size(); i++) {
    data << (i ? "," : "") << "\"";
    for (char c : events[i]) { if (c == '"' || c == '\\') data << '\\'; data << c; }
    data << "\"";
  }
  // The robot's shapes (sim3d/model/robot.xml): body 0 the robot, 1 the lift's carriage
  data << "],\"robot\":[";
  bool first_geom = true;
  for (int g = 0; g < m->ngeom; g++) {
    int b = m->geom_bodyid[g];
    if (b != robot_body && b != carriage_body) continue;
    data << (first_geom ? "" : ",") << "{\"type\":\"" << (m->geom_type[g] == mjGEOM_SPHERE ? "sphere" : "box") << "\",\"body\":" << (b == carriage_body ? 1 : 0)
         << ",\"pos\":[" << fmt3(m->geom_pos[3 * g]) << "," << fmt3(m->geom_pos[3 * g + 1]) << "," << fmt3(m->geom_pos[3 * g + 2]) << "],\"size\":["
         << fmt3(m->geom_size[3 * g]) << "," << fmt3(m->geom_size[3 * g + 1]) << "," << fmt3(m->geom_size[3 * g + 2]) << "]}";
    first_geom = false;
  }
  data << "],\"shapes\":" << readFile(model_dir + "/shapes.json") << ",\"samples\":[";
  for (size_t i = 0; i < samples.size(); i++) {
    const Sample& s = samples[i];
    data << (i ? "," : "") << "[" << fmt(s.t);
    for (int k = 0; k < 3; k++) data << "," << fmt3(s.robot[k]);
    for (int k = 3; k < 7; k++) data << "," << fmt3(s.robot[k]);
    data << "," << fmt3(s.lift) << "," << fmt(s.open) << "," << s.held << "," << fmt(s.bx) << "," << fmt(s.by) << "," << fmt(s.bh)
         << "," << (s.moving ? 1 : 0) << "," << (s.mcl ? 1 : 0) << "," << fmt(s.mx) << "," << fmt(s.my) << ",[" << s.moved << "]]";
  }
  data << "]}";

  bool wrote = false;
  std::string html = readFile(viewer_path);
  // three.js goes inside the page, so it opens with no internet (sim3d/setup.sh downloads it)
  std::string three = readFile("sim3d/.deps/three/three.min.js");
  size_t three_at = html.find("/*THREE_JS*/");
  if (three_at != std::string::npos && !three.empty()) html.replace(three_at, 12, three);
  std::string marker = "/*SIM3D_DATA*/null";
  size_t pos = html.find(marker);
  if (pos != std::string::npos && !three.empty()) {
    html.replace(pos, marker.size(), data.str());
    std::ofstream out(output_path);
    if (out) { out << html; wrote = true; }
  }

  std::printf("\n%s after %.2f s (%s), 3D simulator\n", run_name.c_str(), duration, reason.c_str());
  if (!samples.empty()) {
    const Sample& last = samples.back();
    std::printf("  Robot ended at     x %7.2f  y %7.2f  heading %7.2f  (field coordinates)\n", last.robot[0], last.robot[1], end_heading);
    std::printf("  RW thought it was  x %7.2f  y %7.2f  heading %7.2f  (off by %.2f in, %.2f deg)\n", last.bx, last.by, last.bh, end_error, end_heading_error);
    std::printf("  Largest position error during the run: %.2f in at %.2f s\n", max_error, max_error_t);
  }
  std::printf("  What happened (claw and toggle):\n");
  if (events.empty()) std::printf("    nothing\n");
  for (const std::string& e : events) std::printf("    %s\n", e.c_str());
  if (claw.held >= 0) std::printf("    still holding %s\n", describe(pieces[claw.held]).c_str());
  if (lift_sag_most > 0.1)
    std::printf("  The lift sank up to %.2f in (at %.2f s) while the code sent its motors 0 V (SIM3D_LIFT_IDLE: sim3d/README.md)\n", lift_sag_most, lift_sag_at / 1000);
  std::printf("  On the goals at the end:\n%s", score.c_str());
  if (side_model_2d) std::printf("  ESTIMATES used: lift %.4f in/deg, grip %.2f forward; sideways the 2D simulator's skid (sim3d/README.md)\n", LIFT_IN_PER_DEG, GRIP);
  else std::printf("  ESTIMATES used: lift %.4f in/deg, grip %.2f forward and %.2f sideways (sim3d/README.md)\n", LIFT_IN_PER_DEG, GRIP, SIDE_GRIP);
  if (wrote) std::printf("  Replay: %s\n", output_path.c_str());
  else std::printf("  Could not write the replay (viewer %s, output %s; three.js from sh sim3d/setup.sh)\n", viewer_path.c_str(), output_path.c_str());
  std::fflush(stdout);
  std::_Exit(0);
}

}  // namespace rwsim

