// RW-Template 3D simulator engine. The same cooperative scheduler and hooks as the 2D simulator
// (sim/sim-engine.cpp, whose runner sim/sim-main.cpp it shares), with MuJoCo for the physics: the robot and its
// mechanisms (from the V4 CAD), the field's goals, walls and toggles, and every Cup and Pin as solid 3D bodies.
//
// What it simulates (sim3d/README.md has the whole story, and every ESTIMATE):
//   - The drive: each side's motors turn its wheels (V5 motor model: torque falls with speed, current limit);
//     the wheels grip the tiles up to GRIP x their share of the weight forward and SIDE_GRIP sideways (omni
//     rollers), and slip beyond that. MuJoCo carries the robot on four frictionless balls and works out
//     everything it bumps into: walls, goals, pieces, toggles.
//   - The cascade lift: the lift motors turn the winch, whose string pulls the first stage up; the other two
//     stages follow it (cascade, so the claw rises 3x as far). The string only pulls: it goes slack if something
//     holds the lift up. At 0 V the motors only brake, and the lift sinks under its own weight.
//   - The ratchet (Ratchet V2 in the CAD): the ratchet motor turns the ratchet axle. Forward, the pawls lock it to
//     the carrier, whose 48T turns the winch's 48T: it helps the lift up. Reverse, the pawls click (every 30 deg)
//     and the axle's 8T sprockets turn the flaps through chain at half its speed. The lift going up turns the
//     carrier under the pawls (click); coming down it drags the axle and the flaps with it.
//   - The roller claw, by contact: the claw motor turns the robot-left arm's pivot shaft; the two pivot shafts
//     are geared together, and each turns its roller through a chain (2x). Pulling in, the shafts' drag in the
//     arms' bearings swings the arms shut onto the piece, and the rollers pull it back against the backstop;
//     then the motor stalls and draws its stall current (how claw.cpp knows it has a grip). Reversed, a one-way
//     lock stops the rollers, so the shafts swing the arms open to their stop. What holds a piece is the rollers'
//     squeeze and friction.
//   - The field's toggles: bars that rest on their mounts by gravity and roll over when the flaps push them.
//   - The distance sensors: rays into the 3D field (goals, walls, pieces, and a piece in the claw).
//   - The IMU: the robot's turn, with the 2D simulator's error and drift.
// That is V4, from its hand-made model. Any other robot, built from its CAD by sim3d/tools/build_any.py, uses the same
// engine with its mechanisms read from its model folder: any-robot.h.
#include "sim-hooks.h"
#include "sim-engine.h"
#include "plan.h"  // the route as planned, for the replay
#ifndef SIM3D_ANY_ROBOT
#include "config.hpp"  // V4's motor ports and lift heights
#endif

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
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
// The numbers that can be changed without compiling (sim3d/settings.json lists them for the app): what each one was in this
// run, for its results (<replay>.json, "settings")
std::map<std::string, double> settings_used;
double setting(const char* name, double fallback) { return settings_used[name] = envOr(name, fallback); }
double clampTo(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ============================================================================
// ESTIMATES (sim3d/README.md says where each comes from and how to measure it)
// ============================================================================
// Lift: inches the claw rises per degree the lift motors turn. V4 CAD: the motors turn the winch shaft directly
// and the lift has three moving stages in cascade, so the claw rises 3x what the string winds: 3 x drum radius x
// pi / 180. The CAD doesn't show what the string winds on: 0.0272 is a 0.52 in radius (sim3d/model/robot.xml's
// string tendon): with a piece in the claw the lift climbs 25.7 in/s, its 36 in in about 1.45 s (901E, 2026-12-23:
// the real one reaches its top in "about 1.3 s", and "should be even faster" than this simulator had it; it was
// 0.0131, a guess, and 2.1 s). SIM3D_LIFT_IN_PER_DEG changes it.
double LIFT_IN_PER_DEG = 0.0272;
const int LIFT_STAGES = 3;
// Wheel grip on the tiles: forward, the pull test's pull / weight (TODO.md); sideways, an omni wheel's rollers.
double GRIP = 0.9;
// Sideways, an omni wheel rolls on its rollers: what holds the robot back is their bearings' and the foam's drag,
// up to SIDE_GRIP x the weight on the omni wheels. It holds back the drive's middle sliding sideways, not the
// robot's turning: so it holds the robot in a curve as long as the curve needs less than SIDE_GRIP g sideways
// (speed x turn rate), and past that the robot slides out. Slow curves don't drift; fast ones do. The drive's
// encoders can't see a slide.
// SIM3D_SIDE_MODEL=wheels: the drag at each wheel on its own (before 2026-12-23). In a turn the front wheels roll
// sideways one way and the back ones the other, so their drags cancel and the robot slid about 4 in for every
// radian it turned while moving, at any speed, which the real robots don't (901E's drive team, 2026-12-23).
// SIM3D_SIDE_MODEL=2d: a push in proportion to the sideways speed, the 2D simulator's skid (lateral_skid 0.012
// in sim/drive-model.h), to compare the two simulators.
double SIDE_GRIP = 0.2;
// How far the wheels sink into the foam tiles under the robot's weight (in). ESTIMATE: 0.06, from a 3.5 lb load a
// wheel on EVA foam of 1 to 2 MPa (0.05 to 0.075 in); not measured. It matters at the goals: V4's aligner plate is
// 0.377 in off the tiles in the CAD and a goal's base 0.39 to 0.41 in tall with a rounded rim, so on rigid tiles the
// plate's bottom edge met the rim's top 0.02 in down, and the base threw the robot up onto itself (all four wheels
// off the tiles, 0.07 in up) instead of stopping it. Sunk in, the plate meets the rim's side. SIM3D_TILE_SINK
double TILE_SINK = 0.06;
bool side_model_2d = false, side_model_wheels = false;
// The omni wheels this step (the side model's): their geoms and the weight on them
std::vector<int> omni_geoms;
double omni_load = 0;
// The lift with 0 V on its motors. lift.cpp sends lift.move(0) once the lift is where it should be, and PROS's
// docs say a voltage command doesn't use the motor's brake mode (HOLD): so here the motors only brake, the way a
// motor's windings drag when shorted, and the lift sinks under its own weight. SIM3D_LIFT_IDLE=hold instead holds
// it, as lift.brake() would (or if the lift's friction holds it on the robot).
bool lift_idle_hold = false;
double lift_sag_most = 0, lift_sag_at = 0;
const double SKID_2D = 0.012;
const double SLIP_SPEED = 1.0;          // in/s of slip over which the grip builds up (smooths the friction)
const double SIDE_INERTIA = 0.4;        // kg in^2: each side's two wheels, gears and motors, at the wheels
double DRIVE_FRICTION_V = 0.4;          // volts of the motor's push lost to friction (the 2D simulator's kS); SIM3D_DRIVE_FRICTION_V
const double WHEEL_RADIUS = 1.375;      // 2.75 in omni wheels
// V5 motors. 11W: 2.1 N m stall torque with the 100 rpm cartridge, 2.5 A current limit. 5.5W: about half.
const double NM = 1550.0031;            // kg in^2 / s^2 per N m (this simulator works in inches)
const double LBF = 175.13;              // kg in / s^2 per pound of force
double STALL_11W_100RPM = 2.1 * NM;        // SIM3D_STALL_11W (N m)
double STALL_55W_200RPM = 0.5 * NM;        // VEX: "maximum torque is 0.5 Nm"; SIM3D_STALL_55W (N m)
// A 5.5W motor's push at 12 V, from VEX's page on it ("maximum power is 5.5W", "maximum torque is 0.5 Nm", 200 rpm, "free
// speed is software-limited by the motor's processor ... to allow top speed under loads"): the motor inside could go
// faster than 200 rpm, so with a light load it still turns at 200. A straight line from 0.7 N m at 0 rpm to 0 at 300 rpm
// makes 5.5 W at its best speed; under it, never more than 0.5 N m, and never faster than 200 rpm. Both the
// 300 rpm and the straight line are ESTIMATES: a web search's summary of a VEX Forum thread (145625) gave "around 150% of
// the rated maximum velocity", but the thread itself couldn't be opened to check. They fit Ken's video: the claw's wheels
// turn at 400 rpm (the motor at 200) while it drags both arms. Only the claw's motor uses it. The toggle's ratchet motor is
// a 5.5W too, but keeps the plain line (0.5 N m at 0 rpm to 0 at 200) its flips were checked with: with this one, one sweep
// of the flaps rolls the toggle two faces, not one (sim3d/tools/mechtest flip), and nothing measured says which is real.
const double LINE_55W = 1.4, LINE_FREE_55W = 1.5;  // the line's torque at 0 rpm / the most it gives; its free speed / 200 rpm
const double HOLD_FULL_DEG = 5;         // motor HOLD: full torque this far off the held angle (ESTIMATE)
const double STALL_MA_11W = 2500;       // current at stall: the 11W's limit
double STALL_MA_55W = 1800;             // the 5.5W's, ESTIMATE; SIM3D_STALL_MA_55W
// The ratchet's pawls (CAD, Ratchet V2): an HS 12T on the axle and two pawls, a click every 30 deg
double PAWL_DEG = 30;
// The flaps' sweep: which way they turn when the ratchet motor runs in reverse (a flip). It depends on which way
// the string winds on the winch, which the CAD doesn't show. "up": the flaps' tips behind the robot come up from
// below and roll the toggle's field side up; "down": they move down (over the toggle's top first).
// SIM3D_FLAP_SWEEP. Up is how the real robot's turn (901E, 2026-12-23: "it can't flip the toggle" the other way);
// this was "down" until then, a guess.
bool flaps_sweep_down = false;
// Where the flaps are parked when the program starts (robot.xml's 0 is the CAD's pose, flat). toggle.cpp starts with
// them "parked clear of everything", but flat, the back flap reaches 0.95 in past the robot's back and into a toggle
// the robot is backed onto, so they can't start flat: clear means 54 to 126 deg from flat. ESTIMATE: upright, 90
// (+ = the back flaps down). SIM3D_FLAP_PARK_DEG.
double FLAP_PARK_DEG = 90;
double FLAP_STIFF = 0;  // the flaps' bending stiffness, from robot.xml (ESTIMATE there) or SIM3D_FLAP_STIFF
// The claw: the pivot shaft turning inside an arm's bearings drags the arm round with it (Ken's video,
// IMG_0953.mov: the arms swing shut as the rollers start). robot.xml's friction on the joints slip_l and slip_r
// (ESTIMATE there); SIM3D_CLAW_DRAG (N m) replaces it.
double CLAW_DRAG = 0;
// The rollers' one-way lock: how far a roller can turn back before it catches (ESTIMATE)
const double ROLLER_BACKLASH = 3 * 3.14159265358979323846 / 180;
// How far the claw's flex wheels squash: pounds per inch, pressed on the whole rim of a 0.5 in wide wheel (a thinner one in
// proportion). ESTIMATE, not measured: Ken's video, a Cup+Pin holding the wheels' axles 4.2 to 4.6 in apart, fits about 4 to
// 15. In the auton starts the preload stays put from 4 to 10. SIM3D_WHEEL_STIFF.
double WHEEL_STIFF = 7;
const double WHEEL_DAMP_KG = 0.01;       // ESTIMATE: the rubber damps this much weight on a slice without ringing
// The claw's backstop: the front face of its polycarbonate plate, this far ahead of the robot's centre (CAD)
const double CLAW_BACKSTOP_Y = 4.653;
// What counts as the claw holding a piece: touching both arms (their rollers or frames) for this long, and let go
// once it has touched neither... for this long
const double GRIP_TOUCH_MS = 30, LET_GO_MS = 100;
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
double BEAM_HALF_DEG = 14;  // the distance sensors' cone, either side of the middle, degrees. ESTIMATE (SIM3D_BEAM_HALF_DEG)
struct DistanceState {
  DistanceMount mount{}; bool mounted = false; double mm = 9999; uint32_t stamp = 0; double next_sample = 0; std::deque<Reading> queue;
  // For the replay: the last beam (the lens, the ray in the cone that found the nearest thing, how far; 0 = nothing
  // in range) and what the MCL last did with a reading (rwsim::mclReading) and when
  double from[3] = {0, 0, 0}, ray[3] = {0, 0, 0}, centre[3] = {0, 0, 0}, inches = 0;
  int verdict = 0; double verdict_ms = -1e9;
};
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
int robot_body = -1, carriage_body = -1, robot_qpos = -1;
int wheel_geom[4];                       // left front, left back, right front, right back
double wheel_load[4];                    // newtons... in kg in/s^2: each wheel's share of the weight, last step
std::string model_dir = "sim3d/model";

// The mechanisms (sim3d/model/robot.xml, from the V4 CAD; its comments say which part is which)
int j_winch = -1, j_axle = -1, j_lift[3] = {-1, -1, -1}, j_claw_shaft = -1, j_claw_shaft_r = -1, j_slip_l = -1,
    j_slip_r = -1, j_roller_l = -1, j_roller_r = -1, j_flaps = -1;
int t_string = -1, t_pawl = -1, t_arm_l = -1, t_arm_r = -1, e_flap_chain = -1;
int a_lift = -1, a_ratchet = -1, a_claw = -1;
double claw_shut = 0, claw_wide = 1;     // each arm's opening at its two stops, radians from the CAD's pose (its tendon's range)
// Bodies the replay moves, and where each sits in the robot's frame with every joint at 0 (the CAD's pose)
// The robot's moving bodies with shapes (robot.xml: the lift's stages, the claw's arms and rollers, the flaps and
// their bending ends...): every body on the robot that has a shape, found in the model
std::vector<int> mech_body;
std::vector<std::string> mech_name;
std::vector<std::array<double, 3>> mech_cad_pos;
std::vector<std::array<double, 4>> mech_cad_quat;
int arm_body[2] = {-1, -1};
std::vector<int> flap_joints;                // the flaps' bending hinges (robot.xml flap_*: a chain of them in each flap)
int flap_hinges = 1;                         // how many hinges each flap has
// Whether this body is a slice of a flex wheel (softenWheels()): no other body on a robot has two slides
bool wheelSlice(int b) {
  int j = m->body_jntadr[b];
  return m->body_jntnum[b] == 2 && m->jnt_type[j] == mjJNT_SLIDE && m->jnt_type[j + 1] == mjJNT_SLIDE && m->body_rootid[b] == robot_body;
}
int arm_side_of_body(int b);             // 0 left arm (or its roller), 1 right, -1 neither

struct Piece {
  std::string name, kind, colour[2];     // colour[0]: the half on the body's -z side
  int body = -1;
  double half_length = 3.25;             // from the middle to either end
  double radius = 1.0;                   // its widest, from its axis (from its shapes)
  std::vector<double> last_rec;          // pose when last recorded
  double touch_ms = -1;                  // since when it has touched both of the claw's arms (-1: it isn't)
  double bite_ms = -1;                   // since when both rollers have had hold of it at the claw's mouth (-1: they haven't)
};
std::vector<Piece> pieces;
int preload_index = -1;

// Goals (from the field model's goal_top bodies)
struct Goal { std::string name; double x, y, top; };
std::vector<Goal> goals;
std::vector<std::map<std::string, int>> goal_shown;  // per goal, the pin halves that show, by colour (scoreReport() fills it)
std::vector<std::map<std::string, int>> goal_halves; // per goal, every half of the pins on it, by colour, showing or not

// ---- Robot Skills (the 60 s run on your own; an auton whose name starts with "Skills") ----
// The field starts with every goal empty (game manual, skills set-up), the preload is the red/yellow pin with its
// yellow half up, and the 7 match-load pins and 7 cups (pieces.xml's pin_ml* and cup_ml*, standing in a row outside
// the left wall) come in at red's corner loader: the loading team member stands the next one on the tiles at the
// raised loader LOADER_WAIT_MS after the last one was taken and the robot has left. AN ESTIMATE: how quick the
// person is.
bool skills_run = false;
struct MatchLoad { int cup, pin; };       // indexes into pieces; cup -1: a bare pin
std::vector<MatchLoad> match_loads;
size_t next_match_load = 0;
double loader_clear_since = 0;            // since when nothing has stood at the loader's mouth and the robot has been away, ms
// Where a loaded piece stands: on the tiles in the middle of loader_3's tube (official field CAD: the clear tube is
// x -69.99 to -66.46, y -60.97 to -56.55), which the loading team member has slid up its bracket, out of the way
// (game manual figure SG11-2: "introduced through the back of the Loader while it is raised"; a lowered loader's
// bottom collar, 3.6 in up, would keep a Cup+Pin in). So the piece is against the wall, between the bracket's two
// flanges, and the robot has to reach right in for it. LOADER_RAISE_IN is AN ESTIMATE from that figure, where the
// bottom collar is level with the top of the wall.
double LOADER_SPOT_X = -68.22, LOADER_SPOT_Y = -58.7632;
const double LOADER_RAISE_IN = 8;
double LOADER_WAIT_MS = 1500;
bool loader_raised = false;
const double MIDFIELD_HALF = 23.55;       // the Midfield taken as the square between the four red/blue Cup+Pins on its edges. ESTIMATE: check the manual

// The field's toggles (sim3d/model/field.xml): bodies that roll on their mounts. Each has a site at the middle
// of each of its three faces, named <toggle>_face_<colour>: the highest one is the colour on top.
struct Toggle {
  std::string name, wall;
  int body = -1, lift_jnt = -1, turn_jnt = -1;
  std::vector<std::pair<std::string, int>> faces;  // colour, site
  std::string up, shown;                 // the colour on top now; the colour last reported
  double up_since = 0;
  int changes = 0;
  std::vector<double> last_rec;
};
std::vector<Toggle> toggles;

// The drive: two sides, each one spinning rotor for its wheels and motors
struct Side { std::vector<int32_t> ports; double w = 0, angle = 0; int wheels[2]; };
Side sides[2];
double gear = 0.75;                      // wheel turns per motor turn

// The claw: what it is holding (from its contacts)
struct Claw {
  int held = -1;                         // piece index
  std::vector<int> riding;               // pieces resting in or on the held one
  double lost_ms = -1;                   // since when the held piece has touched neither arm
  // Where the held piece was at lost_ms, as it left the arms: a let-go is only sure LET_GO_MS later, when the
  // piece has already fallen (into a goal's bore, say), so it is reported from here
  double lost_bottom = 0, lost_x = 0, lost_y = 0, lost_lift = 0;
} claw;
int32_t claw_port = -1, ratchet_port = -1;
std::vector<int32_t> lift_ports;

// The claw's grip (V4's ratchet roller claw). The rollers' rubber is modelled as thin hard slices on springs, and
// by their contacts alone a piece keyed onto a slice, stalled the rollers at the mouth, or sagged out of them, a
// different way with every 0.2 in of approach: the real flex wheels fold round a piece and their one-way locks
// keep it. So what the rollers do to a piece they have hold of is put in here directly:
//  - Bitten: both rollers touch a piece at the claw's mouth while the claw motor pulls in. It is drawn back to its
//    seat against the backstop no faster than the rollers' rims run (in proportion to the motor's volts), and no
//    harder than GRIP_DRAW_N.
//  - Seated, it is held where it sits on the carriage (and what stands in it with it), whatever the motor does:
//    the rollers can't turn back. Pulled harder than GRIP_HOLD_N it slips, and stays where it slipped to.
//  - The claw motor run backward opens the arms, and the piece is let go and drops.
// ESTIMATES, all of them: SIM3D_CLAW_DRAW_N, SIM3D_CLAW_HOLD_N; SIM3D_CLAW_HOLD=contact turns this off (contacts only).
struct Grip {
  int piece = -1;                        // the piece the rollers have hold of
  bool seated = false;                   // at its seat and held (else still being drawn in)
  double since_ms = 0, still_ms = -1, apart_ms = -1, open_ms = -1;
  std::vector<int> riders;               // pieces standing in or on it
  double rel[3] = {0, 0, 0};             // seated: where it sits, in the carriage's frame
  mjtNum quat[4] = {1, 0, 0, 0};         // seated: its turn in the carriage's frame
  std::vector<std::array<double, 3>> rider_rel;
  std::vector<std::array<mjtNum, 4>> rider_quat;
} grip;
bool grip_model = true;
double GRIP_DRAW_N = 12, GRIP_HOLD_N = 30;  // ESTIMATES. The hold was 10 N: a wall stack's cup slipped up to 0.5 in forward as it was dragged out of its row, and the real claw "grips both the pin and cup very well" (the team)
const double GRIP_RIM_IPS = 40;          // the rollers' rims at 12 V: 400 rpm x 2 in (200 rpm motor, 24T -> 12T)
const double GRIP_BITE_AHEAD = 2.6;      // a piece's middle this far ahead of the rollers' axles can still touch both
const double GRIP_BITE_SIDE = 1.6;       // ...and no further than this from the claw's middle
const double N_FORCE = 39.3701;          // 1 N in the model's units (kg in/s^2)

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
double qpos(int j) { return d->qpos[m->jnt_qposadr[j]]; }
double qvel(int j) { return d->qvel[m->jnt_dofadr[j]]; }
// How far the claw has risen from the bottom: the three stages' slides added up
extern std::vector<int> any_lift;
double liftHeight() {
  double h = 0;
  if (j_lift[0] < 0) for (int j : any_lift) h += qpos(j);
  else for (int j : j_lift) h += qpos(j);
  return h;
}
// How far open the claw's arms are, 0 shut to 1 at their stop
// The ratchet: the axle's turn, and how far it is ahead of the carrier (the winch); the pawls stop that at the seat
double axleAngle() { return qpos(j_axle); }
double pawlRho() { return qpos(j_axle) - qpos(j_winch); }
double& pawlSeat() { return m->tendon_range[2 * t_pawl + 1]; }
// A claw arm's opening (+ = open, 0 = shut): its turn on its pivot shaft plus the shaft's turn (robot.xml arm_l/_r)
double armOpen(int side) { return side ? qpos(j_slip_r) - qpos(j_claw_shaft_r) : qpos(j_slip_l) - qpos(j_claw_shaft); }
double clawOpen() { if (j_slip_l < 0) return 0; return clampTo(((armOpen(0) + armOpen(1)) / 2 - claw_shut) / (claw_wide - claw_shut), 0, 1); }
// A fixed tendon's coefficient for one of its joints
void setTendonCoef(int tendon, int joint, double coef) {
  for (int w = m->tendon_adr[tendon]; w < m->tendon_adr[tendon] + m->tendon_num[tendon]; w++)
    if (m->wrap_type[w] == mjWRAP_JOINT && m->wrap_objid[w] == joint) m->wrap_prm[w] = coef;
}
double tendonCoef(int tendon, int joint) {
  for (int w = m->tendon_adr[tendon]; w < m->tendon_adr[tendon] + m->tendon_num[tendon]; w++)
    if (m->wrap_type[w] == mjWRAP_JOINT && m->wrap_objid[w] == joint) return m->wrap_prm[w];
  return 0;
}
// A piece's lowest and highest points (along its axis, as if standing)
void pieceEnds(const Piece& p, double& bottom, double& top) {
  double a[3];
  bodyAxis(p.body, a);
  double c = d->xpos[3 * p.body + 2], reach = p.half_length * std::fabs(a[2]) + 1.6 * std::sqrt(std::max(0.0, 1 - a[2] * a[2]));
  bottom = c - reach;
  top = c + reach;
}
double pieceTilt(const Piece& p) { double a[3]; bodyAxis(p.body, a); return std::acos(clampTo(std::fabs(a[2]), 0, 1)) * 180 / PI; }
std::string describe(const Piece& p) {
  if (p.kind == "cup") return "cup " + p.name;
  return (p.colour[0] == p.colour[1] ? p.colour[0] : p.colour[0] + "-" + p.colour[1]) + " pin " + p.name;
}
double noNegZero(double v) { return std::fabs(v) < 0.005 ? 0.0 : v; }  // prints 0.00, not -0.00
std::string fmt(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.2f", value); return buf; }
std::string fmt3(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.3f", value); return buf; }
std::string fmt4(double value) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.4f", value); return buf; }
std::string at(double ms) { char buf[32]; std::snprintf(buf, sizeof(buf), "%5.2f s", ms / 1000.0); return buf; }
std::string at() { return at(now_ms); }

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
// The top of whatever is on a goal: its own top, or the top of the stack standing on it (not counting `skip`).
// The whole stack counts, piece on piece: a Cup+Pin on a goal is a cup with its pin standing 3.3 in out of its
// top, and the next piece has to come down over that pin. (Counting only what stood on the goal itself gave
// 9.96 in for a stack 13.3 in tall.)
double goalStackTop(int k, const std::vector<int>& skip) {
  double top = goals[k].top;
  for (bool grew = true; grew;) {
    grew = false;
    for (size_t i = 0; i < pieces.size(); i++) {
      if (std::find(skip.begin(), skip.end(), (int)i) != skip.end()) continue;
      const Piece& p = pieces[i];
      if (std::hypot(d->xpos[3 * p.body] - goals[k].x, d->xpos[3 * p.body + 1] - goals[k].y) > 1.5) continue;
      double bottom, ptop;
      pieceEnds(p, bottom, ptop);
      if (bottom < top + 0.5 && ptop > top + 0.01) { top = ptop; grew = true; }
    }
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
      double Fs = side_model_wheels ? -SIDE_GRIP * wheel_load[g] * std::tanh(vside / SLIP_SPEED) : 0;
      omni_geoms.push_back(wheel_geom[g]);
      omni_load += wheel_load[g];
      double f[3] = {F[j] * fwd[0] + Fs * right[0], F[j] * fwd[1] + Fs * right[1], 0};
      const mjtNum* p = d->geom_xpos + 3 * wheel_geom[g];
      double r[3] = {p[0] - com[0], p[1] - com[1], p[2] - (WHEEL_RADIUS - TILE_SINK) - com[2]};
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

// The omni wheels' sideways drag, pushing at the middle of the omni wheels against its sideways speed (the side
// model, above): the drive's middle, not the centre of mass, which is 1.61 in behind it on V4 (a push there moved
// the wheels in every turn). SIM3D_SIDE_MODEL=2d: the 2D simulator's skid, in proportion to that speed, so that in a
// steady turn the wheels slide SKID_2D x speed x turn rate sideways.
void stepSide() {
  if (side_model_wheels || omni_geoms.empty()) return;
  mjtNum vel[6];
  const mjtNum* R = d->xmat + 9 * robot_body;
  double right[2] = {R[0], R[3]}, n = std::hypot(right[0], right[1]);
  double vside = 0, at[2] = {0, 0};  // the wheels' middle: its sideways speed and where it is
  const double count = (double)omni_geoms.size();
  for (int g : omni_geoms) {
    mj_objectVelocity(m, d, mjOBJ_GEOM, g, vel, 0);
    vside += (vel[3] * right[0] + vel[4] * right[1]) / n / count;
    for (int i = 0; i < 2; i++) at[i] += d->geom_xpos[3 * g + i] / count;
  }
  double F = side_model_2d ? -m->body_subtreemass[robot_body] / SKID_2D * vside
                           : -SIDE_GRIP * omni_load * std::tanh(vside / SLIP_SPEED);
  double f[2] = {F * right[0] / n, F * right[1] / n};
  const mjtNum* com = d->xipos + 3 * robot_body;
  mjtNum* xfrc = d->xfrc_applied + 6 * robot_body;
  xfrc[0] += f[0];
  xfrc[1] += f[1];
  xfrc[5] += (at[0] - com[0]) * f[1] - (at[1] - com[1]) * f[0];
}

// ---- The mechanisms' motors: MuJoCo actuators ----
// One motor's push on its mechanism, as force = a + b x angle + c x speed (the motor's radians and rad/s), up to
// +-stall. The speed term goes to MuJoCo as part of the actuator, so its step handles it implicitly (stable with
// the mechanisms' small inertias).
struct Push { double a = 0, b = 0, c = 0, stall = 0; };
Push motorPush(const MotorState& s, double stall, bool claw_motor, double speed) {
  double free = s.free_rpm * 2 * PI / 60;
  Push f;
  f.stall = stall;
  if (s.mode == 1 && claw_motor) {
    f.a = LINE_55W * stall * s.command / 12.0;
    f.c = -LINE_55W * stall / (LINE_FREE_55W * free);
    // At its top speed the firmware takes off as much push as it needs to: a steep line down to 0 at 2% over it
    double way = speed > 0 ? 1 : -1, cap = 1.02 * free;
    double steep = -stall / (0.02 * free);
    if (s.command * way > 0 && std::fabs(steep * (std::fabs(speed) - cap)) < std::fabs(f.a + f.c * speed)) {
      f.a = -steep * cap * way;
      f.c = steep;
    }
  } else if (s.mode == 1) {
    f.a = stall * s.command / 12.0;          // volts (0 V: the windings short, so it brakes)
    f.c = -stall / free;
  } else if (s.mode == 2) {
    // Velocity: the motor's own controller (as motorTorque above: 12 V x target + 60 V per free speed of error)
    double target = s.command / 100.0 * free;
    f.a = 6 * stall * target / free;
    f.c = -6 * stall / free;
  } else if (s.stop_mode == 1) {
    f.c = -stall / free;                     // brake
  } else if (s.stop_mode == 2) {
    double kp = stall / (HOLD_FULL_DEG * PI / 180);  // hold: full torque HOLD_FULL_DEG off the held angle
    f.a = kp * s.hold_deg * PI / 180;
    f.b = -kp;
    f.c = -stall / free;
  }                                          // coast: nothing
  return f;
}
// Sets actuator `act` to these motors' pushes added up, and each motor's encoder and current from the
// mechanism's angle (motor radians) and speed. `idle_hold`: 0 V holds (SIM3D_LIFT_IDLE=hold).
void driveMotors(int act, const std::vector<int32_t>& ports, bool is55W, double angle, double speed, bool idle_hold = false, bool claw_motor = false) {
  double a = 0, b = 0, c = 0, stall_sum = 0;
  for (int32_t p : ports) {
    MotorState& ms = motors()[p];
    MotorState use = ms;
    if (idle_hold && ms.mode == 1 && ms.command == 0) { use.mode = 0; use.stop_mode = 2; }
    double stall = stallTorque(ms, is55W);
    Push f = motorPush(use, stall, claw_motor, speed);
    a += f.a; b += f.b; c += f.c; stall_sum += stall;
    double force = clampTo(f.a + f.b * angle + f.c * speed, -stall, stall);
    ms.current_ma = (use.mode == 0 && use.stop_mode == 0) ? 0 : 100 + ((is55W ? STALL_MA_55W : STALL_MA_11W) - 100) * std::fabs(force) / stall;
    ms.raw_deg = angle * 180 / PI;
    ms.rpm = speed * 60 / (2 * PI);
  }
  if (act < 0) return;
  m->actuator_gainprm[act * mjNGAIN] = 0;
  m->actuator_biasprm[act * mjNBIAS] = a;
  m->actuator_biasprm[act * mjNBIAS + 1] = b;
  m->actuator_biasprm[act * mjNBIAS + 2] = c;
  m->actuator_forcerange[2 * act] = -stall_sum;
  m->actuator_forcerange[2 * act + 1] = stall_sum;
  d->ctrl[act] = 0;
}

#include "any-robot.h"

void stepMechanisms() {
  if (any_robot) { stepMechanismsAny(); return; }
  // The lift motors turn the winch directly (+ = winding the string in, the lift going up)
  double w = qpos(j_winch), wv = qvel(j_winch);
  driveMotors(a_lift, lift_ports, false, w, wv, lift_idle_hold);
  // How far it has sunk since the code last sent it 0 V
  if (!lift_ports.empty()) {
    const MotorState& lm = motors()[lift_ports[0]];
    if (lm.mode == 1 && lm.command == 0) {
      double sag = (lm.hold_deg - lm.raw_deg) * LIFT_IN_PER_DEG;
      if (sag > lift_sag_most) { lift_sag_most = sag; lift_sag_at = now_ms; }
    }
  }
  // The ratchet motor turns the ratchet axle (+ = forward, the pawls' locking way: helps the lift up)
  if (ratchet_port >= 0) driveMotors(a_ratchet, {ratchet_port}, true, axleAngle(), qvel(j_axle));
  // The pawls: the axle can't get ahead of the carrier past the tooth a pawl sits behind; as the carrier turns
  // on (lift going up) it clicks past the next
  double rho = pawlRho(), &seat = pawlSeat(), tooth = PAWL_DEG * PI / 180;
  if (rho < seat - tooth) seat -= tooth * std::floor((seat - rho) / tooth);
  // The claw motor turns the robot-left pivot shaft (+ = pulling in)
  if (claw_port >= 0) driveMotors(a_claw, {claw_port}, true, qpos(j_claw_shaft), qvel(j_claw_shaft), false, true);
  // (The pivot shafts drag their arms round by the friction on slip_l and slip_r: MuJoCo does that)
  // The rollers' one-way locks: a roller can't turn outward more than its backlash
  for (int j : {j_roller_l, j_roller_r}) {
    double& floor_at = m->jnt_range[2 * j];
    if (qpos(j) - ROLLER_BACKLASH > floor_at) floor_at = qpos(j) - ROLLER_BACKLASH;
  }
}

// ---- What the claw holds, from its contacts ----
int arm_side_of_body(int b) {
  for (int up = b; up > 0; up = m->body_parentid[up])  // an arm or anything on it (its roller)
    for (int side = 0; side < 2; side++) if (up == arm_body[side]) return side;
  return -1;
}

void releaseHeld(const char* why) {
  if (claw.held < 0) return;
  Piece& p = pieces[claw.held];
  // Over a goal? How high above what's on it the claw let go: where the piece was as it left the arms (checkClaw()
  // noted it then), so not after it has dropped
  double bottom = claw.lost_bottom, px = claw.lost_x, py = claw.lost_y;
  std::string note = at(claw.lost_ms) + "  let go of " + describe(p);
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
    double need = claw.lost_lift + (stack + 0.3 - bottom);
    note += "; " + fmt(need / LIFT_IN_PER_DEG) + " lift deg would clear it by 0.3 in";
  } else {
    note += " at (" + fmt(px) + ", " + fmt(py) + "), not over a goal";
  }
  events.push_back(note + " [" + why + "]");
  claw.held = -1;
  claw.riding.clear();
  claw.lost_ms = -1;
}

void tookPiece(int i) {
  Piece& p = pieces[i];
  claw.held = i;
  claw.lost_ms = -1;
  // What rests in or on it goes with it
  claw.riding.clear();
  double best_bottom, top;
  pieceEnds(p, best_bottom, top);
  for (size_t k = 0; k < pieces.size(); k++) {
    if ((int)k == i) continue;
    const Piece& q = pieces[k];
    double bottom, qtop;
    pieceEnds(q, bottom, qtop);
    if (std::hypot(d->xpos[3 * q.body] - d->xpos[3 * p.body], d->xpos[3 * q.body + 1] - d->xpos[3 * p.body + 1]) < 0.8 && bottom > best_bottom + 0.5)
      claw.riding.push_back((int)k);
  }
  double r[3];
  toRobot(d->xpos + 3 * p.body, r);
  std::string note = at() + "  took " + describe(p);
  for (int k : claw.riding) note += " (with " + describe(pieces[k]) + ")";
  note += " at (" + fmt(d->xpos[3 * p.body]) + ", " + fmt(d->xpos[3 * p.body + 1]) + "), " + fmt(std::fabs(r[0])) + " in " +
          (r[0] >= 0 ? "right" : "left") + " of the claw's middle, " + fmt(r[1]) + " in ahead of the robot's centre";
  events.push_back(note);
}

// ---- The claw's grip (struct Grip, above) ----
// The rollers and arms against a piece they have hold of: no contacts between the two while the grip has it (the
// grip stands in for them). Done with the shapes' collision bits: gripSetup() gives the arms' shapes a bit of
// their own (8, and 128 for what they are touched by), and a gripped piece's shapes drop those two.
// (MuJoCo keeps each body's bits, all its shapes' together, for its first pass over pairs of bodies)
void gripBodyBits(int b) {
  m->body_contype[b] = m->body_conaffinity[b] = 0;
  for (int g = m->body_geomadr[b]; g >= 0 && g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
    m->body_contype[b] |= m->geom_contype[g];
    m->body_conaffinity[b] |= m->geom_conaffinity[g];
  }
}
void gripSetup() {
  if (any_robot || !grip_model) return;
  for (int g = 0; g < m->ngeom; g++) {
    int b = m->geom_bodyid[g];
    bool arm = arm_side_of_body(b) >= 0;
    bool piece = false;
    for (const Piece& p : pieces) piece = piece || p.body == b;
    if (arm) {
      if (m->geom_contype[g] == 0 && m->geom_conaffinity[g] == 0) continue;  // a shape that is only drawn
      m->geom_contype[g] = 8;
      m->geom_conaffinity[g] = (m->geom_conaffinity[g] & ~4) | 128;
    } else {
      if (m->geom_conaffinity[g] & 2) m->geom_conaffinity[g] |= 8;
      if (piece && (m->geom_contype[g] & 4)) m->geom_contype[g] |= 128;
    }
  }
  for (int b = 0; b < m->nbody; b++) gripBodyBits(b);
}
void gripTouches(int piece, bool touches) {
  int b = pieces[piece].body;
  for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++) {
    if (!(m->geom_contype[g] & 4)) continue;
    if (touches) { m->geom_contype[g] |= 128; m->geom_conaffinity[g] |= 8; }
    else { m->geom_contype[g] &= ~128; m->geom_conaffinity[g] &= ~8; }
  }
  gripBodyBits(b);
}

bool grip_trace = false;
std::vector<int> grip_dropped;  // let go of, the arms not yet clear of them: no contacts with the arms (gripClear())
void gripLetGo(const char* why = "") {
  if (grip_trace && grip.piece >= 0) std::fprintf(stderr, "GRIP %.2f let go of %s (%s, %s)\n", now_ms / 1000, pieces[grip.piece].name.c_str(), grip.seated ? "seated" : "drawing", why);
  if (grip.piece >= 0) {
    for (int j : {j_roller_l, j_roller_r}) m->jnt_range[2 * j + 1] = 1e6;
    for (int j : {j_slip_l, j_slip_r, j_claw_shaft, j_claw_shaft_r}) d->qfrc_applied[m->jnt_dofadr[j]] = 0;
    for (int i = 0; i < 6; i++) d->xfrc_applied[6 * pieces[grip.piece].body + i] = 0;
    for (int r : grip.riders) for (int i = 0; i < 6; i++) d->xfrc_applied[6 * pieces[r].body + i] = 0;
    // The arms and rollers still overlap what they held (the grip squeezes the wheels into it): their contacts with
    // it stay off until they are clear of it (gripClear()), or they would wedge in it and the claw couldn't open
    grip_dropped.push_back(grip.piece);
    for (int r : grip.riders) grip_dropped.push_back(r);
  }
  grip = Grip();
}

// Every 10 ms: a piece the claw let go of touches the arms and rollers again once they are clear of it: both
// rollers' rims off it, or all of it below the rollers
void gripClear() {
  for (size_t k = 0; k < grip_dropped.size();) {
    const Piece& p = pieces[grip_dropped[k]];
    double at[3], bottom, top, nearest = 1e9;
    toRobot(d->xpos + 3 * p.body, at);
    pieceEnds(p, bottom, top);
    for (int j : {j_roller_l, j_roller_r}) {
      double axle[3];
      toRobot(d->xanchor + 3 * j, axle);
      nearest = std::min(nearest, std::hypot(axle[0] - at[0], axle[1] - at[1]));
    }
    bool clear = nearest > p.radius + 1.0 + 0.05 || top < liftHeight() + 1.0 || at[1] < CLAW_BACKSTOP_Y - 1;
    if (clear) {
      gripTouches(grip_dropped[k], true);
      grip_dropped.erase(grip_dropped.begin() + k);
    } else {
      k++;
    }
  }
}

// A world point's velocity as part of `body` (its own turning included)
void pointVelocity(int body, const mjtNum p[3], double out[3]) {
  mjtNum vel[6];
  mj_objectVelocity(m, d, mjOBJ_XBODY, body, vel, 0);  // world axes: turning, then the body origin's speed (mjOBJ_BODY would give its centre of mass's)
  const mjtNum* o = d->xpos + 3 * body;
  double r[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
  out[0] = vel[3] + vel[1] * r[2] - vel[2] * r[1];
  out[1] = vel[4] + vel[2] * r[0] - vel[0] * r[2];
  out[2] = vel[5] + vel[0] * r[1] - vel[1] * r[0];
}

// Where a piece is in the carriage's frame (the claw rides on the carriage), and back
void toCarriage(const mjtNum p[3], double out[3]) {
  const mjtNum* R = d->xmat + 9 * carriage_body;
  const mjtNum* c = d->xpos + 3 * carriage_body;
  double diff[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
  for (int i = 0; i < 3; i++) out[i] = R[i] * diff[0] + R[3 + i] * diff[1] + R[6 + i] * diff[2];
}
void fromCarriage(const double rel[3], double out[3]) {
  const mjtNum* R = d->xmat + 9 * carriage_body;
  const mjtNum* c = d->xpos + 3 * carriage_body;
  for (int i = 0; i < 3; i++) out[i] = c[i] + R[3 * i] * rel[0] + R[3 * i + 1] * rel[1] + R[3 * i + 2] * rel[2];
}

// A force on a piece (at its centre of mass) and the same force back on the carriage, there
void gripPush(int body, const double f[3], const double torque[3]) {
  mjtNum* x = d->xfrc_applied + 6 * body;
  mjtNum* c = d->xfrc_applied + 6 * carriage_body;
  const mjtNum* at = d->xipos + 3 * body;
  const mjtNum* cc = d->xipos + 3 * carriage_body;
  double r[3] = {at[0] - cc[0], at[1] - cc[1], at[2] - cc[2]};
  for (int i = 0; i < 3; i++) { x[i] = f[i]; x[3 + i] = torque[i]; c[i] -= f[i]; c[3 + i] -= torque[i]; }
  c[3] -= r[1] * f[2] - r[2] * f[1];
  c[4] -= r[2] * f[0] - r[0] * f[2];
  c[5] -= r[0] * f[1] - r[1] * f[0];
}

// Holds one body at `rel` and `quat` in the carriage's frame: a stiff, damped spring up to GRIP_HOLD_N. Past that
// it slips: `rel` follows it.
void gripHold(int body, double rel[3], const mjtNum quat[4]) {
  const double mass = m->body_mass[body], k = 3000, c = 2 * std::sqrt(k * mass), cap = GRIP_HOLD_N * N_FORCE;
  double want[3], now_rel[3], vp[3], vc[3], f[3], torque[3];
  fromCarriage(rel, want);
  const mjtNum* at = d->xpos + 3 * body;
  toCarriage(at, now_rel);
  double e[3] = {want[0] - at[0], want[1] - at[1], want[2] - at[2]}, stretch = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
  if (k * stretch > cap) {
    double keep = cap / (k * stretch);
    for (int i = 0; i < 3; i++) { rel[i] = now_rel[i] + (rel[i] - now_rel[i]) * keep; e[i] *= keep; }
  }
  pointVelocity(body, at, vp);
  pointVelocity(carriage_body, at, vc);
  for (int i = 0; i < 3; i++) f[i] = k * e[i] - c * (vp[i] - vc[i]);
  // Its turn: toward the turn it was gripped at, as the carriage turns
  mjtNum target[4], inv[4], err[4], vel[6], cvel[6];
  mju_mulQuat(target, d->xquat + 4 * carriage_body, quat);
  mju_negQuat(inv, d->xquat + 4 * body);
  mju_mulQuat(err, target, inv);                       // the turn still to make, world axes
  if (err[0] < 0) for (int i = 0; i < 4; i++) err[i] = -err[i];
  double sn = std::sqrt(err[1] * err[1] + err[2] * err[2] + err[3] * err[3]), angle = 2 * std::atan2(sn, err[0]);
  mj_objectVelocity(m, d, mjOBJ_BODY, body, vel, 0);
  mj_objectVelocity(m, d, mjOBJ_BODY, carriage_body, cvel, 0);
  const double inertia = std::max({m->body_inertia[3 * body], m->body_inertia[3 * body + 1], m->body_inertia[3 * body + 2]});
  const double kt = 600, ct = 2 * std::sqrt(kt * inertia), tcap = 0.2 * N_FORCE * N_FORCE;
  for (int i = 0; i < 3; i++) {
    double spring = sn > 1e-9 ? kt * angle * err[1 + i] / sn : 0;
    torque[i] = clampTo(spring, -tcap, tcap) - ct * (vel[i] - cvel[i]);
  }
  gripPush(body, f, torque);
}

// The opening (radians) at which one arm's roller just touches a piece at (x, y) in the robot's frame: its axle
// swung about the arm's pivot until it is a roller and the piece's waist away from the piece's axis
double armFit(int side, const Piece& p, const double at[3]) {
  int ja = side ? j_slip_r : j_slip_l, jr = side ? j_roller_r : j_roller_l;
  double pivot[3], axle[3], now_open = armOpen(side);
  toRobot(d->xanchor + 3 * ja, pivot);
  toRobot(d->xanchor + 3 * jr, axle);
  double vx = axle[0] - pivot[0], vy = axle[1] - pivot[1];
  double way = side ? 1 : -1;                // opening swings the robot-right arm's roller to +x: clockwise from above
  double want = 1.0 + 0.82 * p.radius - 0.06;  // roller radius + the piece where the wheels meet it, a little squashed
  auto gap = [&](double open) {
    double a = -way * (open - now_open), c = std::cos(a), sn = std::sin(a);  // + a = anticlockwise
    double x = pivot[0] + vx * c - vy * sn, y = pivot[1] + vx * sn + vy * c;
    return std::hypot(x - at[0], y - at[1]) - want;
  };
  double lo = claw_shut, hi = claw_wide;
  if (gap(lo) >= 0) return lo;
  if (gap(hi) <= 0) return hi;
  for (int i = 0; i < 24; i++) {
    double mid = (lo + hi) / 2;
    if (gap(mid) < 0) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}

// Swings the arms to fit round the piece the rollers have (a torque between each arm and the carriage: the arm's
// tendon). Drawing in, the pivot shafts go on turning under them and the rollers spin; with the piece at its seat
// the rollers are stopped against it (gripSeat() locks them), so the motor stalls, as it does on the real claw.
void gripArms(const Piece& p) {
  double at[3];
  toRobot(d->xpos + 3 * p.body, at);
  const double k = 20000, c = 280;
  for (int side = 0; side < 2; side++) {
    int ja = side ? j_slip_r : j_slip_l, js = side ? j_claw_shaft_r : j_claw_shaft;
    double torque = k * (armFit(side, p, at) - armOpen(side)) - c * (qvel(ja) - qvel(js));
    d->qfrc_applied[m->jnt_dofadr[ja]] = torque;
    d->qfrc_applied[m->jnt_dofadr[js]] = -torque;
  }
}

// Every physics step: the rollers' pull on the piece they have hold of
void stepGrip() {
  if (any_robot || !grip_model || claw_port < 0 || carriage_body < 0) return;
  for (int i = 0; i < 6; i++) d->xfrc_applied[6 * carriage_body + i] = 0;
  for (int j : {j_slip_l, j_slip_r, j_claw_shaft, j_claw_shaft_r}) d->qfrc_applied[m->jnt_dofadr[j]] = 0;
  if (grip.piece < 0) return;
  const MotorState& cm = motors()[claw_port];
  double volts = cm.mode == 1 ? cm.command : 0;
  // Run backward, the arms swing open and it drops
  if (volts < 0) {
    if (grip.open_ms < 0) grip.open_ms = now_ms;
    if (now_ms - grip.open_ms >= 40) { gripLetGo("claw opened"); return; }
  } else {
    grip.open_ms = -1;
  }
  Piece& p = pieces[grip.piece];
  const mjtNum* at = d->xpos + 3 * p.body;
  double r[3];
  toRobot(at, r);
  double seat_y = CLAW_BACKSTOP_Y + p.radius, ex = -r[0], ey = seat_y - r[1];
  gripArms(p);
  if (grip.seated) {
    double want[3];
    fromCarriage(grip.rel, want);
    if (std::hypot(want[0] - at[0], want[1] - at[1]) > 3 || std::fabs(want[2] - at[2]) > 4) { gripLetGo("torn out"); return; }  // torn out
    // Slipped forward of its seat (dragged out of a wall stack's row, say) with the rollers still turning in:
    // they draw it back, as they drew it in, no faster than their rims run. What stands in it comes with it.
    if (volts > 0) {
      double wr[3];
      toRobot(want, wr);
      double back = std::min(wr[1] - seat_y, GRIP_RIM_IPS * clampTo(volts / 12.0, 0, 1) * m->opt.timestep);
      if (back > 1e-4) {
        const mjtNum* R = d->xmat + 9 * robot_body;
        double move[3] = {-back * R[1], -back * R[4], -back * R[7]};  // along the robot's forward axis, backward
        auto shift = [&](double rel[3]) {
          double w[3];
          fromCarriage(rel, w);
          mjtNum moved[3] = {w[0] + move[0], w[1] + move[1], w[2] + move[2]};
          toCarriage(moved, rel);
        };
        shift(grip.rel);
        for (auto& rr : grip.rider_rel) shift(rr.data());
      }
    }
    gripHold(p.body, grip.rel, grip.quat);
    if (grip_trace && std::fmod(now_ms, 50.0) < 0.5) {
      std::string touching;
      for (int i = 0; i < d->ncon; i++) {
        int b0 = m->geom_bodyid[d->contact[i].geom[0]], b1 = m->geom_bodyid[d->contact[i].geom[1]];
        if (b0 != p.body && b1 != p.body) continue;
        const char* n = mj_id2name(m, mjOBJ_BODY, b0 == p.body ? b1 : b0);
        std::string name = n ? n : "?";
        if (touching.find(name) == std::string::npos) touching += " " + name;
      }
      std::fprintf(stderr, "GRIP %.2f holding %s: %.2f right %.2f ahead, %.2f above the lift, touching%s\n", now_ms / 1000, p.name.c_str(), r[0], r[1], at[2] - liftHeight(), touching.c_str());
    }
    for (size_t k = 0; k < grip.riders.size(); k++) gripHold(pieces[grip.riders[k]].body, grip.rider_rel[k].data(), grip.rider_quat[k].data());
    return;
  }
  // Being drawn in: along the way to its seat no faster than the rims run, and centred between the rollers
  double pull = clampTo(volts / 12.0, 0, 1);
  double vp[3], vr[3];
  pointVelocity(p.body, at, vp);
  pointVelocity(robot_body, at, vr);
  const mjtNum* R = d->xmat + 9 * robot_body;
  double vx = (vp[0] - vr[0]) * R[0] + (vp[1] - vr[1]) * R[3], vy = (vp[0] - vr[0]) * R[1] + (vp[1] - vr[1]) * R[4];  // robot frame
  double mass = m->body_mass[p.body];
  for (int k : grip.riders) mass += m->body_mass[pieces[k].body];
  double cap = GRIP_DRAW_N * N_FORCE * pull;
  double want_vy = std::copysign(std::min(GRIP_RIM_IPS * pull, 25 * std::fabs(ey)), ey);
  // Its seat is behind it (ey < 0): pulled backward, never pushed forward. Pushed in past its seat: eased back out.
  double fy = ey < 0 ? clampTo(mass * (want_vy - vy) / 0.01, -cap, 0) : clampTo(mass * (want_vy - vy) / 0.01, 0, cap * 0.5);
  double kx = 600, fx = clampTo(kx * ex - 2 * std::sqrt(kx * mass) * vx, -cap * 0.5, cap * 0.5);
  double share = m->body_mass[p.body] / mass, f[3], none[3] = {0, 0, 0};
  f[0] = (fx * R[0] + fy * R[1]) * share;
  f[1] = (fx * R[3] + fy * R[4]) * share;
  f[2] = 0;
  // The wheels have it at two heights, so it stays standing as it comes (pulled at its middle alone, with its
  // foot dragging on the tiles, it tipped 20 degrees and jammed under the carriage)
  auto upright = [&](int body, double torque[3]) {
    double a[3];
    mjtNum vel[6];
    bodyAxis(body, a);
    mj_objectVelocity(m, d, mjOBJ_BODY, body, vel, 0);
    double up = a[2] >= 0 ? 1 : -1;
    const double inertia = std::max({m->body_inertia[3 * body], m->body_inertia[3 * body + 1], m->body_inertia[3 * body + 2]});
    const double kt = 600, ct = 2 * std::sqrt(kt * inertia);
    double turn[3] = {a[1] * up, -a[0] * up, 0};  // axis x up: the turn that stands it up
    for (int i = 0; i < 3; i++) torque[i] = kt * turn[i] - ct * vel[i];
  };
  upright(p.body, none);
  if (grip_trace && std::fmod(now_ms, 50.0) < 0.5)
    std::fprintf(stderr, "GRIP %.2f drawing %s: %.2f right %.2f ahead, v %.1f, pull %.2f fy %.0f of %.0f, arms %.1f %.1f deg (fit %.1f %.1f), tilt %.0f\n", now_ms / 1000,
                 p.name.c_str(), r[0], r[1], vy, pull, fy, cap, armOpen(0) * 180 / PI, armOpen(1) * 180 / PI, armFit(0, p, r) * 180 / PI, armFit(1, p, r) * 180 / PI, pieceTilt(p));
  gripPush(p.body, f, none);
  for (int k : grip.riders) {
    double fr[3] = {f[0] / share * m->body_mass[pieces[k].body] / mass, f[1] / share * m->body_mass[pieces[k].body] / mass, 0}, tr[3];
    upright(pieces[k].body, tr);
    gripPush(pieces[k].body, fr, tr);
  }
  // Seated: at its seat, or stopped short of it by the backstop
  bool there = std::fabs(ex) < 0.3 && std::fabs(ey) < 0.25;
  bool stopped = std::fabs(ey) < 0.8 && std::fabs(ex) < 0.6 && std::hypot(vx, vy) < 6;
  if (stopped) { if (grip.still_ms < 0) grip.still_ms = now_ms; } else grip.still_ms = -1;
  if (there || (grip.still_ms >= 0 && now_ms - grip.still_ms >= 20)) {
    grip.seated = true;
    for (int j : {j_roller_l, j_roller_r}) m->jnt_range[2 * j + 1] = qpos(j) + ROLLER_BACKLASH;  // stopped against the piece
    if (grip_trace) std::fprintf(stderr, "GRIP %.2f seated %s at %.2f right, %.2f ahead (seat %.2f)\n", now_ms / 1000, p.name.c_str(), r[0], r[1], seat_y);
    mjtNum inv[4];
    mju_negQuat(inv, d->xquat + 4 * carriage_body);
    // Held hard against the backstop, centred between the rollers: its seat, at the height it came in at (it can
    // stop a few tenths of an inch short while it is still dragging on the tiles)
    double seat_r[3] = {0, seat_y, r[2]}, seat_w[3];
    const mjtNum* RR = d->xmat + 9 * robot_body;
    for (int i = 0; i < 3; i++) seat_w[i] = d->xpos[3 * robot_body + i] + RR[3 * i] * seat_r[0] + RR[3 * i + 1] * seat_r[1] + RR[3 * i + 2] * seat_r[2];
    double slide[3] = {seat_w[0] - at[0], seat_w[1] - at[1], seat_w[2] - at[2]};
    mjtNum seat_at[3] = {seat_w[0], seat_w[1], seat_w[2]};
    toCarriage(seat_at, grip.rel);
    mju_mulQuat(grip.quat, inv, d->xquat + 4 * p.body);
    grip.rider_rel.clear();
    grip.rider_quat.clear();
    for (int k : grip.riders) {
      std::array<double, 3> rel;
      std::array<mjtNum, 4> q;
      mjtNum rider_at[3] = {d->xpos[3 * pieces[k].body] + slide[0], d->xpos[3 * pieces[k].body + 1] + slide[1], d->xpos[3 * pieces[k].body + 2] + slide[2]};
      toCarriage(rider_at, rel.data());
      mju_mulQuat(q.data(), inv, d->xquat + 4 * pieces[k].body);
      grip.rider_rel.push_back(rel);
      grip.rider_quat.push_back(q);
    }
  }
}

// Every 10 ms (from checkClaw()): whether the rollers have bitten a piece, or lost the one they were drawing in.
// sides_touched: bit 1 the left arm, bit 2 the right, by piece. `mouth`: the rollers' axles, in ahead of the robot's centre.
void checkGrip(const std::vector<int>& sides_touched, double mouth) {
  if (any_robot || !grip_model || claw_port < 0) return;
  const MotorState& cm = motors()[claw_port];
  bool pulling = cm.mode == 1 && cm.command > 0;
  gripClear();
  if (grip.piece >= 0) {
    if (grip.seated) return;
    // Drawing in: given up when the motor stops pulling, the piece is out of the mouth (knocked away, or the robot
    // has backed off it), or it hasn't got to its seat in a second (jammed against something)
    double r[3];
    toRobot(d->xpos + 3 * pieces[grip.piece].body, r);
    bool out = std::fabs(r[0]) > GRIP_BITE_SIDE + 0.8 || r[1] > mouth + GRIP_BITE_AHEAD + 0.8;
    if (!pulling) gripLetGo("motor stopped pulling");
    else if (out) gripLetGo("out of the mouth");
    else if (now_ms - grip.since_ms > 1000) gripLetGo("jammed");
    return;
  }
  int best = -1;
  double best_bottom = 1e9;
  for (size_t i = 0; i < pieces.size(); i++) {
    Piece& p = pieces[i];
    double r[3];
    toRobot(d->xpos + 3 * p.body, r);
    // (one just let go of, still between the rollers as they close again, is bitten again)
    // One spinning roller on it is enough to start it in: it rolls the piece along its rim to the other
    bool between = sides_touched[i] != 0 || std::find(grip_dropped.begin(), grip_dropped.end(), (int)i) != grip_dropped.end();
    bool bitten = pulling && between && std::fabs(r[0]) <= GRIP_BITE_SIDE && r[1] <= mouth + GRIP_BITE_AHEAD && r[1] >= CLAW_BACKSTOP_Y;
    if (!bitten) { p.bite_ms = -1; continue; }
    if (p.bite_ms < 0) p.bite_ms = now_ms;  // (bitten at the first touch: spinning rubber has a piece the moment it meets it. Waiting 30 ms, a robot rolling through a loose piece at 45 in/s knocked it away first)
    double bottom, top;
    pieceEnds(p, bottom, top);
    if (bottom < best_bottom) { best_bottom = bottom; best = (int)i; }
  }
  if (best < 0) return;
  // The rollers' top wheels can catch a pin standing in a cup before the low ones catch the cup: it is the stack
  // they have, so its bottom piece (the one it stands in, at the claw's height) is the one drawn in
  for (bool found = true; found;) {
    found = false;
    double bottom, top;
    pieceEnds(pieces[best], bottom, top);
    for (size_t k = 0; k < pieces.size() && !found; k++) {
      if ((int)k == best) continue;
      const Piece& q = pieces[k];
      double qb, qt;
      pieceEnds(q, qb, qt);
      bool under = std::hypot(d->xpos[3 * q.body] - d->xpos[3 * pieces[best].body], d->xpos[3 * q.body + 1] - d->xpos[3 * pieces[best].body + 1]) < 0.8 &&
                   qb < bottom - 0.5 && qt > bottom - 0.5;
      if (under && qb > best_bottom - 4.5) { best = (int)k; found = true; }
    }
  }
  pieceEnds(pieces[best], best_bottom, mouth);  // (mouth: unused from here on)
  grip = Grip();
  grip.piece = best;
  grip.since_ms = now_ms;
  if (grip_trace) { double r[3]; toRobot(d->xpos + 3 * pieces[best].body, r); std::fprintf(stderr, "GRIP %.2f bitten %s at %.2f right, %.2f ahead\n", now_ms / 1000, pieces[best].name.c_str(), r[0], r[1]); }
  const Piece& p = pieces[best];
  for (size_t k = 0; k < pieces.size(); k++) {  // what stands in or on it comes with it (as tookPiece())
    if ((int)k == best) continue;
    const Piece& q = pieces[k];
    double bottom, top;
    pieceEnds(q, bottom, top);
    if (std::hypot(d->xpos[3 * q.body] - d->xpos[3 * p.body], d->xpos[3 * q.body + 1] - d->xpos[3 * p.body + 1]) < 0.8 && bottom > best_bottom + 0.5)
      grip.riders.push_back((int)k);
  }
  gripTouches(best, false);
  for (int k : grip.riders) gripTouches(k, false);
  for (int k : std::vector<int>(grip.riders.begin(), grip.riders.end())) grip_dropped.erase(std::remove(grip_dropped.begin(), grip_dropped.end(), k), grip_dropped.end());
  grip_dropped.erase(std::remove(grip_dropped.begin(), grip_dropped.end(), best), grip_dropped.end());
}

// Every 10 ms: a piece touching both arms (or their rollers) for GRIP_TOUCH_MS is held; the held piece touching
// neither for LET_GO_MS has been let go
void checkClaw() {
  std::vector<int> sides_touched(pieces.size(), 0);  // bit 1 left arm, bit 2 right arm
  std::map<int, int> piece_of_body;
  for (size_t i = 0; i < pieces.size(); i++) piece_of_body[pieces[i].body] = (int)i;
  if (any_robot) anyHolds(sides_touched);
  else for (int c = 0; c < d->ncon; c++) {
    int b0 = m->geom_bodyid[d->contact[c].geom[0]], b1 = m->geom_bodyid[d->contact[c].geom[1]];
    for (int pass = 0; pass < 2; pass++) {
      int side = arm_side_of_body(pass ? b1 : b0);
      auto it = piece_of_body.find(pass ? b0 : b1);
      if (side >= 0 && it != piece_of_body.end()) sides_touched[it->second] |= 1 << side;
    }
  }
  // Between the arms: its middle no further ahead than the rollers' axles. A piece pushed along in front of the shut
  // rollers touches both too.
  double mouth = -1e9;
  for (int j : {j_roller_l, j_roller_r}) {
    double r[3];
    toRobot(d->xanchor + 3 * j, r);
    mouth = std::max(mouth, r[1]);
  }
  for (size_t i = 0; i < pieces.size(); i++) {
    Piece& p = pieces[i];
    bool both = sides_touched[i] == 3;
    if (both && (int)i != claw.held) {
      double r[3];
      toRobot(d->xpos + 3 * p.body, r);
      both = r[1] <= mouth;
    }
    if (!both) p.touch_ms = -1;
    else if (p.touch_ms < 0) p.touch_ms = now_ms;
  }
  checkGrip(sides_touched, mouth);
  // A piece the rollers are still drawing in isn't held yet; one they hold at its seat is, whatever touches it
  if (grip.piece >= 0 && !grip.seated) pieces[grip.piece].touch_ms = -1;
  if (grip.piece >= 0 && grip.seated && claw.held != grip.piece) tookPiece(grip.piece);  // (in place of a rider noted first)
  if (claw.held >= 0) {
    if (sides_touched[claw.held] || (grip.seated && grip.piece == claw.held)) claw.lost_ms = -1;
    else if (claw.lost_ms < 0) {
      claw.lost_ms = now_ms;
      const Piece& p = pieces[claw.held];
      double top;
      pieceEnds(p, claw.lost_bottom, top);
      claw.lost_x = d->xpos[3 * p.body];
      claw.lost_y = d->xpos[3 * p.body + 1];
      claw.lost_lift = liftHeight();
    }
    if (claw.lost_ms >= 0 && now_ms - claw.lost_ms >= LET_GO_MS) {
      if (any_robot) {
        releaseHeld("no longer held");
      } else {
        const MotorState& cm = motors()[claw_port];
        releaseHeld(cm.mode == 1 && cm.command < 0 ? "claw opened" : "slipped out");
      }
    }
  }
  if (claw.held < 0) {
    // The lowest piece held (a stack's bottom piece, with the rest riding on it)
    int best = -1;
    double best_bottom = 1e9;
    for (size_t i = 0; i < pieces.size(); i++) {
      if (pieces[i].touch_ms < 0 || now_ms - pieces[i].touch_ms < GRIP_TOUCH_MS) continue;
      double bottom, top;
      pieceEnds(pieces[i], bottom, top);
      if (bottom < best_bottom) { best_bottom = bottom; best = (int)i; }
    }
    if (best >= 0) tookPiece(best);
  }
}

// ---- The field's toggles ----
std::string toggleColourUp(const Toggle& t) {
  std::string best;
  double best_z = -1e9;
  for (auto& f : t.faces) {
    double z = d->site_xpos[3 * f.second + 2];
    if (z > best_z) { best_z = z; best = f.first; }
  }
  return best;
}
// Seated: down in its slots and resting on a face (within 5 deg of one of its rest positions)
bool toggleSeated(const Toggle& t) {
  if (t.lift_jnt >= 0 && qpos(t.lift_jnt) > 0.05) return false;
  if (t.turn_jnt < 0) return true;
  double a = qpos(t.turn_jnt) * 180 / PI;
  double off = std::fabs(std::remainder(a, 120.0));
  return off < 5;
}
bool toggleTouchedByRobot(const Toggle& t) {
  for (int c = 0; c < d->ncon; c++) {
    int b0 = m->geom_bodyid[d->contact[c].geom[0]], b1 = m->geom_bodyid[d->contact[c].geom[1]];
    int other = b0 == t.body ? b1 : (b1 == t.body ? b0 : -1);
    if (other < 0) continue;
    for (int b = other; b > 0; b = m->body_parentid[b]) if (b == robot_body) return true;
  }
  return false;
}
// Every 10 ms: a toggle that has shown a new colour on top for 100 ms has changed
void checkToggles() {
  for (Toggle& t : toggles) {
    if (t.faces.empty()) continue;
    std::string up = toggleColourUp(t);
    if (up != t.up) { t.up = up; t.up_since = now_ms; }
    if (t.up != t.shown && now_ms - t.up_since >= 100) {
      events.push_back(at() + "  the toggle on the " + t.wall + " turned " + t.up + " (was " + t.shown + ")");
      t.shown = t.up;
      t.changes++;
    }
  }
}

// ---- Robot Skills ----
// Stands a piece upright at a place, at rest. Pieces off the field are asleep, and a sleeping body moved by hand
// leaves its shapes behind (MuJoCo only refreshes awake bodies), so it is woken first, the way MuJoCo wakes one
// itself: a force on it (a thousandth of a newton's worth, upward). movePieces() then moves it, next tick.
struct PieceMove { int piece; double x, y, z; std::string note; bool upside_down; };
std::vector<PieceMove> piece_moves;
void putPiece(int piece, double x, double y, double z, const std::string& note = "", bool upside_down = false) {
  d->xfrc_applied[6 * pieces[piece].body + 2] = 1e-3;
  piece_moves.push_back({piece, x, y, z, note, upside_down});
}
// Every 10 ms: the moves whose pieces are awake by now
void movePieces() {
  for (size_t k = 0; k < piece_moves.size();) {
    const PieceMove& mv = piece_moves[k];
    const Piece& p = pieces[mv.piece];
    if (d->body_awake[p.body] != mjS_AWAKE) { k++; continue; }
    int jnt = m->body_jntadr[p.body];
    mjtNum* q = d->qpos + m->jnt_qposadr[jnt];
    q[0] = mv.x; q[1] = mv.y; q[2] = mv.z;
    q[3] = mv.upside_down ? 0 : 1; q[4] = mv.upside_down ? 1 : 0; q[5] = q[6] = 0;  // upside down: half a turn about x (a Cup's gray half up, as pieces.xml has the wall stacks' cups)
    for (int i = 0; i < 6; i++) d->qvel[m->jnt_dofadr[jnt] + i] = 0;
    d->xfrc_applied[6 * p.body + 2] = 0;
    if (!mv.note.empty()) events.push_back(at() + "  " + mv.note);
    piece_moves.erase(piece_moves.begin() + k);
  }
}

void setUpSkills() {
  skills_run = true;
  auto find = [](const std::string& name) { for (size_t i = 0; i < pieces.size(); i++) if (pieces[i].name == name) return (int)i; return -1; };
  // Every goal empty: the pins that start on the black goals and the centre goal stand outside the left wall
  int parked = 0;
  for (const Goal& g : goals)
    for (const Piece& p : pieces) {
      if (std::hypot(d->xpos[3 * p.body] - g.x, d->xpos[3 * p.body + 1] - g.y) > 1.2) continue;
      putPiece((int)(&p - &pieces[0]), -82, 20 + 4 * parked++, p.half_length + 0.05);
    }
  // The preload: the red/yellow pin, yellow half up (its red half goes down into the goal)
  if (preload_index >= 0) { pieces[preload_index].colour[0] = "red"; pieces[preload_index].colour[1] = "yellow"; }
  // The match loads, in the order and the way up the loading team member brings them (the route's order,
  // src/auton/routes.cpp). <SG11> lets them be handed over "separately or nested together", any way up. Only the
  // halves that show score (<SC3>), and a Cup hides the pin half inside its gray half, so every Cup comes gray
  // half up with the pin's red or blue half down in it and the yellow half standing out of the top (as the wall
  // stacks stand). On a goal that Cup's clear half then goes over the yellow top of the pin below, which shows:
  // every half showing on the stack is yellow. A bare pin comes yellow half up for the same reason.
  // Pins pin_ml1 to pin_ml3 are red/yellow, pin_ml4 to pin_ml7 blue/yellow (pieces.txt).
  //   1  Cup + red/yellow pin   the top of the left red goal: its yellow top, and the yellow top of the pin under it
  //   2  bare blue/yellow pin   the first on the bottom red goal, blue half down in the goal
  //   3  Cup + blue/yellow pin  onto the bottom red goal
  //   4  Cup + blue/yellow pin
  //   5  Cup + red/yellow pin
  //   6  Cup + red/yellow pin   its top: five yellow halves show on that goal
  //   7  bare blue/yellow pin   the first on the centre goal (the field's own Cup+Pins go on it, gray half down)
  const int order[7][2] = {{1, 1}, {0, 4}, {2, 5}, {3, 6}, {4, 2}, {5, 3}, {0, 7}};  // cup_ml (0: none), pin_ml
  for (auto& o : order) {
    MatchLoad l{o[0] ? find("cup_ml" + std::to_string(o[0])) : -1, find("pin_ml" + std::to_string(o[1]))};
    if (l.pin < 0 || (o[0] && l.cup < 0)) continue;
    match_loads.push_back(l);
  }
  // The loader, raised for the run: field.xml's shapes for it are the hulls of a lowered one (a solid block where
  // the piece stands), so those go, and world.xml's loader_3_raised (the raised tube's walls and the bracket's two
  // flanges) comes on. Alpha 0 also hides a shape from the distance sensors' beams.
  auto setBody = [](const char* name, bool on) {
    int b = mj_name2id(m, mjOBJ_BODY, name);
    for (int g = 0; b >= 0 && g < m->ngeom; g++)
      if (m->geom_bodyid[g] == b) { m->geom_contype[g] = on ? 1 : 0; m->geom_conaffinity[g] = on ? 70 : 0; m->geom_rgba[4 * g + 3] = on ? 1 : 0; }
    return b >= 0;
  };
  if (setBody("loader_3_raised", true)) { setBody("loader_3", false); setBody("loader_bar_3", false); setBody("loader_side_3", false); loader_raised = true; }
  else { LOADER_SPOT_X = -64.7; std::fprintf(stderr, "Note: this world has no loader_3_raised (sim3d/model/world.xml): the loader stays down, and match loads stand in front of it\n"); }
  if (match_loads.empty()) std::fprintf(stderr, "Note: the field model has no match loads (pin_ml*, cup_ml*): the loader stays empty\n");
  if (const char* e = std::getenv("SIM3D_LOADER_WAIT_MS")) LOADER_WAIT_MS = std::atof(e);
  loader_clear_since = now_ms;
}

// Every 10 ms of a skills run: the loading team member
void checkLoader() {
  movePieces();
  if (next_match_load >= match_loads.size() || !piece_moves.empty()) return;
  bool clear = std::hypot(d->xpos[3 * robot_body] - LOADER_SPOT_X, d->xpos[3 * robot_body + 1] - LOADER_SPOT_Y) > 16;  // the robot has left
  for (const Piece& p : pieces)
    if (std::hypot(d->xpos[3 * p.body] - LOADER_SPOT_X, d->xpos[3 * p.body + 1] - LOADER_SPOT_Y) < 5) clear = false;      // something stands there still
  if (!clear) { loader_clear_since = now_ms; return; }
  if (now_ms - loader_clear_since < LOADER_WAIT_MS) return;
  const MatchLoad& l = match_loads[next_match_load++];
  const Piece& pin = pieces[l.pin];
  std::string note = "match load " + std::to_string(next_match_load) + " at the loader: ";
  if (l.cup >= 0) {
    const Piece& cup = pieces[l.cup];
    putPiece(l.cup, LOADER_SPOT_X, LOADER_SPOT_Y, cup.half_length + 0.01, note + describe(cup) + " (gray half up) with " + describe(pin), true);
    putPiece(l.pin, LOADER_SPOT_X, LOADER_SPOT_Y, cup.half_length + 0.01 + 3.345);  // standing in the cup's top half, as the wall stacks' pins do
  } else {
    putPiece(l.pin, LOADER_SPOT_X, LOADER_SPOT_Y, pin.half_length + 0.01, note + describe(pin) + ", no cup");
  }
  loader_clear_since = now_ms;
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
    int on = robot_body;
    auto cad = any_sensor_of.find(entry.first);
    if (cad != any_sensor_of.end()) {                // where the CAD has it, on whatever body carries it
      const AnySensor& c = any_sensors[cad->second];
      local[2] = c.p[2];
      on = c.body;
    }
    const mjtNum* R = d->xmat + 9 * on;
    for (int i = 0; i < 3; i++) {
      from[i] = d->xpos[3 * on + i] + R[3 * i] * local[0] + R[3 * i + 1] * local[1] + R[3 * i + 2] * local[2];
      dir[i] = R[3 * i] * dir_local[0] + R[3 * i + 1] * dir_local[1] + R[3 * i + 2] * dir_local[2];
    }
    mjtByte groups[mjNGROUP] = {1, 1, 0, 0, 0, 0};  // the field and the pieces, not the robot
    // A time-of-flight sensor sees a cone and reports the nearest thing in it: a fan of rays across the cone, level
    // (BEAM_HALF_DEG either side; 0 = one ray down the middle, as before 2026-12-23)
    double inches = 1e9;
    const int fan = BEAM_HALF_DEG > 0 ? 4 : 0;
    for (int k = -fan; k <= fan; k++) {
      double r = fan ? BEAM_HALF_DEG * PI / 180 * k / fan : 0, c = std::cos(r), sn = std::sin(r);
      double dl[3] = {dir_local[0] * c + dir_local[1] * sn, -dir_local[0] * sn + dir_local[1] * c, 0};
      mjtNum ray[3];
      for (int i = 0; i < 3; i++) ray[i] = R[3 * i] * dl[0] + R[3 * i + 1] * dl[1] + R[3 * i + 2] * dl[2];
      int geom = -1;
      double hit = mj_ray(m, d, from, ray, groups, 1, -1, &geom, nullptr);
      if (hit >= 0 && hit < inches) {
        inches = hit;
        for (int i = 0; i < 3; i++) ds.ray[i] = ray[i];
      }
    }
    for (int i = 0; i < 3; i++) {
      ds.from[i] = from[i];
      ds.centre[i] = dir[i];
    }
    if (world.realistic) inches = inches * 1.012 + gauss(0.15 + 0.01 * inches);
    double mm = inches * 25.4;
    ds.inches = (mm < 20 || mm > 2000) ? 0 : inches;
    ds.queue.push_back({now_ms + (world.realistic ? 40 : 0), (mm < 20 || mm > 2000) ? 9999 : mm, (uint32_t)now_ms});
  }
}

// Rolling resistance for a piece lying on the tiles. MuJoCo's contacts here are 3-D (sliding friction only), so
// nothing slowed a piece rolling on its side: a bare Cup knocked over at a wall stack rolled 45 in across the
// field in 10 s and lay in the robot's way 40 s later (Skills, seed 18). A 6-D contact on the tiles would do
// it, but with 91 pieces on them that overflows the solver's memory. So: a torque against the piece's rolling
// (the horizontal part of its spin), SIM3D_ROLL_RESISTANCE times its radius times its weight, and never more
// than stops it within the step. ESTIMATE 0.02, hard plastic on foam: a Cup rolling at 9 in/s stops in about a
// foot. Only pieces lying down and low: one standing, held or on a goal is left alone.
double roll_resistance = 0.02;
void stepRolling() {
  const double dt = m->opt.timestep, g = -m->opt.gravity[2];
  for (const Piece& p : pieces) {
    int dof = m->jnt_dofadr[m->body_jntadr[p.body]];
    mjtNum* f = d->qfrc_applied + dof + 3;   // a free body's turning: in its own frame
    if (f[0] != 0 || f[1] != 0 || f[2] != 0) f[0] = f[1] = f[2] = 0;
    if (roll_resistance <= 0 || d->body_awake[p.body] != mjS_AWAKE) continue;
    const mjtNum* R = d->xmat + 9 * p.body;
    if (std::fabs(R[8]) > 0.7 || d->xipos[3 * p.body + 2] > p.radius + 0.5) continue;  // standing, or off the tiles
    const mjtNum* wl = d->qvel + dof + 3;
    double w[3];
    for (int i = 0; i < 3; i++) w[i] = R[3 * i] * wl[0] + R[3 * i + 1] * wl[1] + R[3 * i + 2] * wl[2];
    double wh = std::hypot(w[0], w[1]);
    if (wh < 0.05) continue;
    double mass = m->body_mass[p.body];
    double torque = std::min(roll_resistance * p.radius * mass * g, mass * p.radius * p.radius * wh / dt);
    double tw[3] = {-torque * w[0] / wh, -torque * w[1] / wh, 0};
    for (int i = 0; i < 3; i++) f[i] = R[i] * tw[0] + R[3 + i] * tw[1] + R[6 + i] * tw[2];
  }
}

void physicsStep() {
  const double dt = m->opt.timestep;
  omni_geoms.clear();
  omni_load = 0;
  stepRolling();
  if (any_robot) stepDriveAny(dt); else stepDrive(dt);
  stepSide();
  stepMechanisms();
  stepGrip();
  // Motors with nothing simulated behind them: speed follows the command
  for (auto& entry : motors()) {
    if (entry.first == claw_port || entry.first == ratchet_port || std::find(lift_ports.begin(), lift_ports.end(), entry.first) != lift_ports.end()) continue;
    bool drive = false;
    for (const Side& s : sides) drive = drive || std::find(s.ports.begin(), s.ports.end(), entry.first) != s.ports.end();
    if (drive && !any_robot) continue;
    if (any_robot && anyDrives(entry.first)) continue;
    MotorState& ms = entry.second;
    double target = ms.mode == 1 ? ms.command / 12.0 * ms.free_rpm : (ms.mode == 2 ? ms.command / 100.0 * ms.free_rpm : 0);
    double tau = (ms.mode == 0 && ms.stop_mode == 0) ? 0.4 : 0.05;
    ms.rpm += (target - ms.rpm) * (1 - std::exp(-dt / tau));
    ms.raw_deg += ms.rpm * 6.0 * dt;
  }
  mj_step(m, d);
  stepSensors();
  if (std::fmod(now_ms, 10.0) < 0.5) {
    checkClaw();
    checkToggles();
    if (skills_run) checkLoader();
  }
}

// ============================================================================
// RECORDING AND OUTPUT
// ============================================================================
struct Sample {
  double t, robot[7], lift, open, bx, by, bh, mx, my;
  bool moving, mcl;
  int held;
  std::string moved;  // pieces that moved since the last sample: [index, x, y, z, qw, qx, qy, qz], ...
  std::vector<double> mech;  // each mechanism body's pose against its CAD pose, in the robot's frame (7 each)
  std::vector<double> ch;  // the spinning parts' angles (radians). V4: winch, carrier, axle, left wheels, right wheels
  std::string mov;        // field toggles that moved: [index, x, y, z, qw, qx, qy, qz], ...
  std::string beams;      // each distance sensor: [lens x, y, z, ray x, y, z, inches (0 = nothing), the MCL's verdict,
                          // the cone's middle x, y]
};
std::vector<Sample> samples;
bool recording = false;
double record_start = 0, next_record = 0;
std::string run_name, viewer_path, output_path;
double frame_turn_deg = 0, frame_x = 0, frame_y = 0;
bool frame_pending = false;
// Where the auton itself says it starts: RW's pose at the auton's first moment (its setPose()), in its own coordinates
double code_start_x = 0, code_start_y = 0, code_start_h = 0;
bool code_start_known = false;
double trace_every = 0;  // SIM3D_TRACE=100: print the robot's state every 100 ms (for checking the simulator)

// The coordinates RW's pose is in: the field's (an auton whose first setPose() agrees with where the robot stands), or
// the auton's own (it calls its start 0, 0, 0, say), then placed on the field where the robot is. An auton in the
// field's coordinates stays in them: a later setPose() that is wrong shows as RW being off, however far.
bool frame_is_field = false;
void resolveFrame(double raw_x, double raw_y, double raw_h) {
  double true_h = true_heading * 180.0 / PI;
  bool agrees = std::hypot(raw_x - true_x, raw_y - true_y) < 6 && std::fabs(std::remainder(raw_h - true_h, 360.0)) < 10;
  if (!code_start_known) {
    code_start_x = raw_x;
    code_start_y = raw_y;
    code_start_h = raw_h;
    code_start_known = true;
    frame_is_field = agrees;
  }
  if (frame_is_field || agrees) {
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

// The claw's rollers (the shafts with a one-way lock), for the replay: their joint, and which way (+1 or -1) pulls in
std::vector<std::pair<int, double>> clawRollers() {
  if (!any_robot) return {{j_roller_l, 1.0}, {j_roller_r, 1.0}};
  std::vector<std::pair<int, double>> all;
  for (const AnyOneWay& o : any_oneways) all.push_back({o.joint, o.sign > 0 ? 1.0 : -1.0});
  return all;
}

void recordSample(bool all_pieces) {
  Sample s{};
  s.t = now_ms / 1000.0;  // the program's clock, as in the route's own log (the auton starts after initialize())
  for (int k = 0; k < 3; k++) s.robot[k] = d->xpos[3 * robot_body + k];
  for (int k = 0; k < 4; k++) s.robot[3 + k] = d->xquat[4 * robot_body + k];
  s.lift = liftHeight();
  s.open = clawOpen();
  s.held = claw.held;
  double raw_x = belief.x ? *belief.x : 0, raw_y = belief.y ? *belief.y : 0, raw_h = belief.heading ? belief.heading() : 0;
  if (frame_pending) resolveFrame(raw_x, raw_y, raw_h);
  double turn = frame_turn_deg * PI / 180.0;
  s.bx = frame_x + raw_x * std::cos(turn) + raw_y * std::sin(turn);
  s.by = frame_y - raw_x * std::sin(turn) + raw_y * std::cos(turn);
  s.bh = raw_h + frame_turn_deg;
  if (!belief.x) {                  // code that keeps no position the simulator can read: nothing to compare
    s.bx = true_x;
    s.by = true_y;
    s.bh = true_heading * 180 / PI;
  }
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
  for (auto& entry : distances()) {
    const DistanceState& ds = entry.second;
    if (!ds.mounted) continue;
    int verdict = now_ms - ds.verdict_ms < 120 ? ds.verdict : 0;  // (a reading every 33 ms: older is no verdict now)
    std::ostringstream b;
    b << "[" << fmt3(ds.from[0]) << "," << fmt3(ds.from[1]) << "," << fmt3(ds.from[2]) << "," << fmt4(ds.ray[0]) << ","
      << fmt4(ds.ray[1]) << "," << fmt4(ds.ray[2]) << "," << fmt(ds.inches) << "," << verdict << "," << fmt4(ds.centre[0]) << ","
      << fmt4(ds.centre[1]) << "]";
    s.beams += (s.beams.empty() ? "" : ",") + b.str();
  }
  // The mechanisms: pose = robot^-1 x body x (its CAD pose)^-1, so that a CAD point p (robot frame) is now at
  // robot x pose x p
  const mjtNum* pr = d->xpos + 3 * robot_body;
  const mjtNum* qr = d->xquat + 4 * robot_body;
  mjtNum qr_inv[4];
  mju_negQuat(qr_inv, qr);
  s.mech.assign(7 * mech_body.size(), 0);
  for (size_t k = 0; k < mech_body.size(); k++) {
    int b = mech_body[k];
    mjtNum diff[3], rel_p[3], rel_q[4], q0_inv[4], qm[4], rp0[3];
    mju_sub3(diff, d->xpos + 3 * b, pr);
    mju_rotVecQuat(rel_p, diff, qr_inv);
    mju_mulQuat(rel_q, qr_inv, d->xquat + 4 * b);
    mju_negQuat(q0_inv, mech_cad_quat[k].data());
    mju_mulQuat(qm, rel_q, q0_inv);
    mju_rotVecQuat(rp0, mech_cad_pos[k].data(), qm);
    for (int i = 0; i < 3; i++) s.mech[7 * k + i] = rel_p[i] - rp0[i];
    for (int i = 0; i < 4; i++) s.mech[7 * k + 3 + i] = qm[i];
  }
  // The winch's real turn about +x (its sign: which way the string winds, SIM3D_FLAP_SWEEP); the carrier's 48T
  // meshes with it, so it turns the other way; the axle turns with the carrier when the pawls hold it
  if (any_robot) {
    for (const AnyChannel& c : any_channels) s.ch.push_back(anyValue(c.terms));
    for (int j : any_shown) s.ch.push_back(qpos(j));
  } else {
    double sigma = flaps_sweep_down ? 1 : -1, w = qpos(j_winch);
    s.ch = {sigma * w, -sigma * w, -sigma * axleAngle(), sides[0].angle, sides[1].angle};
  }
  for (auto& r : clawRollers()) s.ch.push_back(r.second * qvel(r.first) * 60 / (2 * PI));  // rpm, + = pulling in
  std::string mov;
  for (size_t i = 0; i < toggles.size(); i++) {
    Toggle& t = toggles[i];
    std::vector<double> pose(7);
    for (int k = 0; k < 3; k++) pose[k] = d->xpos[3 * t.body + k];
    for (int k = 0; k < 4; k++) pose[3 + k] = d->xquat[4 * t.body + k];
    bool changed = all_pieces || t.last_rec.empty();
    if (!changed) {
      double dp = std::hypot(std::hypot(pose[0] - t.last_rec[0], pose[1] - t.last_rec[1]), pose[2] - t.last_rec[2]);
      double dq = std::fabs(pose[3] * t.last_rec[3] + pose[4] * t.last_rec[4] + pose[5] * t.last_rec[5] + pose[6] * t.last_rec[6]);
      changed = dp > 0.01 || dq < 0.99999;
    }
    if (!changed) continue;
    t.last_rec = pose;
    std::ostringstream o;
    o << "[" << i;
    for (int k = 0; k < 7; k++) o << "," << (k < 3 ? fmt3(pose[k]) : fmt4(pose[k]));
    o << "]";
    mov += (mov.empty() ? "" : ",") + o.str();
  }
  s.mov = mov;
  samples.push_back(s);
}

// The end of the period (the run's time limit). Game manual <SC1>: "Scores are calculated five seconds after the
// Match ends, or once all Scoring Objects, Field Elements, and Robots on the Field come to rest, whichever comes
// first." So the field control cuts the motors (every one at 0 V, and nothing the code sends after that reaches
// them), and the physics runs on until the robot and every piece have been still for REST_MS, or GRACE_MS. A
// piece let go just before the end then counts where it lands, as it does on a field. The run's length and the
// route error are still those at the end of the period.
const double GRACE_MS = 5000, REST_MS = 250;
const double REST_IN_PER_S = 0.3, REST_RAD_PER_S = 0.15;  // slower than this counts as still
double period_ended_ms = -1;   // when the motors were cut (-1: the run ended by itself)
double rest_after_ms = 0;      // how long after that everything came to rest
double period_end_heading = 0; // true_heading when the motors were cut
std::string still_moving;      // what had not come to rest GRACE_MS after that
bool robot_disabled = false;

bool everythingStill() {
  auto still = [](int body) {
    int jnt = m->body_jntadr[body];
    if (jnt < 0 || m->jnt_type[jnt] != mjJNT_FREE) return true;
    const mjtNum* v = d->qvel + m->jnt_dofadr[jnt];
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) < REST_IN_PER_S && std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]) < REST_RAD_PER_S;
  };
  if (!still(robot_body)) return false;
  for (const Piece& p : pieces)
    if (!still(p.body)) return false;
  return true;
}

[[noreturn]] void endOfPeriod() {
  period_ended_ms = now_ms;
  period_end_heading = true_heading;
  robot_disabled = true;
  recordSample(false);
  for (auto& entry : motors()) {
    MotorState& ms = entry.second;
    if (!(ms.mode == 1 && ms.command == 0)) ms.hold_deg = ms.raw_deg;
    ms.mode = 1;
    ms.command = 0;
  }
  double next_sample = now_ms + 10;
  for (double still_ms = 0; now_ms - period_ended_ms < GRACE_MS && still_ms < REST_MS;) {
    physicsStep();
    now_ms += 1.0;
    still_ms = everythingStill() ? still_ms + 1 : 0;
    if (now_ms >= next_sample) {
      recordSample(false);
      next_sample += 10;
    }
  }
  rest_after_ms = now_ms - period_ended_ms;
  if (rest_after_ms >= GRACE_MS) {  // what was still moving at the 5 s mark
    auto moving = [](int body) {
      int jnt = m->body_jntadr[body];
      if (jnt < 0 || m->jnt_type[jnt] != mjJNT_FREE) return false;
      const mjtNum* v = d->qvel + m->jnt_dofadr[jnt];
      return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) >= REST_IN_PER_S || std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]) >= REST_RAD_PER_S;
    };
    if (moving(robot_body)) still_moving = "the robot";
    for (const Piece& p : pieces)
      if (moving(p.body)) still_moving += (still_moving.empty() ? "" : ", ") + p.name;
  }
  finishRun("time limit");
}

void advanceTo(double target_ms) {
  while (now_ms < target_ms - 1e-9) {
    physicsStep();
    now_ms += 1.0;
    progress++;
    if (any_robot && trace_every > 0 && std::fmod(now_ms, trace_every) < 0.5) {
      double bx = belief.x ? *belief.x : 0, by = belief.y ? *belief.y : 0;
      std::fprintf(stderr, "t %6.2f  true %7.2f %7.2f %7.1f  code %7.2f %7.2f  z %.3f  lift %.2f\n", now_ms / 1000, true_x, true_y, true_heading * 180 / PI, bx, by, d->xpos[3 * robot_body + 2], liftHeight());
      traceAny();
    } else if (trace_every > 0 && std::fmod(now_ms, trace_every) < 0.5) {
      double bx = belief.x ? *belief.x : 0, by = belief.y ? *belief.y : 0, bh = belief.heading ? belief.heading() : 0;
      double turn = frame_turn_deg * PI / 180.0;
      const MotorState& lm = motors()[sides[0].ports[0]];
      const MotorState& rm = motors()[sides[1].ports[0]];
      std::fprintf(stderr, "t %6.2f  cmd %5.1f %5.1f%s  ", now_ms / 1000, lm.mode ? lm.command : 0.0, rm.mode ? rm.command : 0.0, lm.mode == 2 ? "%" : (lm.mode == 1 ? "V" : "s"));
      std::fprintf(stderr, "true %7.2f %7.2f %7.1f  rw %7.2f %7.2f %7.1f  sides %6.1f %6.1f rad/s  load %4.0f %4.0f %4.0f %4.0f  z %.3f\n",
                   true_x, true_y, true_heading * 180 / PI, frame_x + bx * std::cos(turn) + by * std::sin(turn),
                   frame_y - bx * std::sin(turn) + by * std::cos(turn), bh + frame_turn_deg, sides[0].w, sides[1].w,
                   wheel_load[0], wheel_load[1], wheel_load[2], wheel_load[3], d->xpos[3 * robot_body + 2]);
      std::fprintf(stderr, "        lift %.2f in (winch %.0f deg, string %.3f)  ratchet %.0f deg (pawl at %.0f)  flaps %.0f deg  arms %.0f %.0f deg  rollers %.0f %.0f deg  claw %.0f mA %.0f rpm\n",
                   liftHeight(), qpos(j_winch) * 180 / PI, d->ten_length[t_string], pawlRho() * 180 / PI,
                   pawlSeat() * 180 / PI, qpos(j_flaps) * 180 / PI, armOpen(0) * 180 / PI, armOpen(1) * 180 / PI,
                   qpos(j_roller_l) * 180 / PI, qpos(j_roller_r) * 180 / PI, claw_port >= 0 ? motors()[claw_port].current_ma : 0.0,
                   claw_port >= 0 ? motors()[claw_port].rpm : 0.0);
      for (const Toggle& t : toggles)  // a toggle off its seat, or turned
        if (t.turn_jnt >= 0 && t.lift_jnt >= 0 && (std::fabs(qpos(t.turn_jnt)) > 0.01 || std::fabs(qpos(t.lift_jnt)) > 0.02))
          std::fprintf(stderr, "        toggle %s: turned %.1f deg, lifted %.2f in, %s up\n", t.wall.c_str(), qpos(t.turn_jnt) * 180 / PI, qpos(t.lift_jnt), toggleColourUp(t).c_str());
      if (claw.held >= 0) {
        double r[3];
        toRobot(d->xpos + 3 * pieces[claw.held].body, r);
        std::fprintf(stderr, "        holding %s at %.2f %.2f %.2f in the robot's frame\n", pieces[claw.held].name.c_str(), r[0], r[1], r[2]);
      }
      // What the robot and a held piece are touching (not the wheels on the tiles)
      for (int i = 0; i < d->ncon; i++) {
        const mjContact& c = d->contact[i];
        int b0 = m->geom_bodyid[c.geom[0]], b1 = m->geom_bodyid[c.geom[1]];
        auto onRobot = [](int b) { for (; b > 0; b = m->body_parentid[b]) if (b == robot_body) return true; return false; };
        bool robotish = onRobot(b0) || onRobot(b1);
        bool held = claw.held >= 0 && (b0 == pieces[claw.held].body || b1 == pieces[claw.held].body);
        if (!robotish && !held) continue;
        if (c.geom[0] == wheel_geom[0] || c.geom[0] == wheel_geom[1] || c.geom[0] == wheel_geom[2] || c.geom[0] == wheel_geom[3] ||
            c.geom[1] == wheel_geom[0] || c.geom[1] == wheel_geom[1] || c.geom[1] == wheel_geom[2] || c.geom[1] == wheel_geom[3]) continue;
        mjtNum f[6];
        mj_contactForce(m, d, i, f);
        const char* n0 = mj_id2name(m, mjOBJ_GEOM, c.geom[0]);
        const char* n1 = mj_id2name(m, mjOBJ_GEOM, c.geom[1]);
        // The whole push of the first shape on the second, in the field's axes (normal and friction)
        double w[3];
        for (int k = 0; k < 3; k++) w[k] = c.frame[k] * f[0] + c.frame[3 + k] * f[1] + c.frame[6 + k] * f[2];
        std::fprintf(stderr, "        touch %s / %s  depth %.3f  force %.0f  at %.2f %.2f %.2f  push %.0f %.0f %.0f\n",
                     n0 ? n0 : mj_id2name(m, mjOBJ_BODY, b0), n1 ? n1 : mj_id2name(m, mjOBJ_BODY, b1), -c.dist, f[0], c.pos[0], c.pos[1], c.pos[2], w[0], w[1], w[2]);
      }
    }
    if (recording && now_ms >= next_record) {
      recordSample(false);
      next_record += 10;
    }
    if (recording && now_ms - record_start >= world.time_limit_s * 1000.0) endOfPeriod();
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
// A file of the field's: beside the robot's model, or in sim3d/model (where the field is) for an imported robot
std::string fieldFile(const std::string& name) {
  std::string here = model_dir + "/" + name;
  return std::ifstream(here).good() ? here : "sim3d/model/" + name;
}

// The model's own numbers (robot.xml, field.xml and pieces.xml give them), changed by the environment: weights and frictions.
// Nothing set: the model as it is.
void changeModel() {
  auto root = [](int g) { return m->body_rootid[m->geom_bodyid[g]]; };
  auto kindOf = [](int b) {              // 'p' a pin, 'c' a cup, 0 neither (build-field.py's names; both are free bodies)
    const char* name = mj_id2name(m, mjOBJ_BODY, b);
    if (!name || m->body_jntnum[b] != 1 || m->jnt_type[m->body_jntadr[b]] != mjJNT_FREE) return 0;
    if (std::strncmp(name, "pin", 3) == 0 || std::strcmp(name, "preload") == 0) return (int)'p';
    return std::strncmp(name, "cup", 3) == 0 ? (int)'c' : 0;
  };
  // The sliding friction of every shape that `which` picks
  auto friction = [](const char* name, auto which) {
    for (int g = 0; g < m->ngeom; g++) if (which(g)) m->geom_friction[3 * g] = setting(name, m->geom_friction[3 * g]);
  };
  friction("SIM3D_PIECE_FRICTION", [&](int g) { return kindOf(m->geom_bodyid[g]) != 0; });
  roll_resistance = setting("SIM3D_ROLL_RESISTANCE", 0.02);
  // The field's walls (field.xml's "wall*" boxes; aluminium rails and polycarbonate panels)
  friction("SIM3D_WALL_FRICTION", [&](int g) { const char* n = mj_id2name(m, mjOBJ_GEOM, g); return n && std::strncmp(n, "wall", 4) == 0; });
  friction("SIM3D_TILE_FRICTION", [&](int g) { const char* n = mj_id2name(m, mjOBJ_GEOM, g); return n && std::strcmp(n, "tiles") == 0; });
  // The goals and their stands: hard plastic. field.xml leaves them MuJoCo's default friction, 1, and MuJoCo uses
  // the larger of two touching shapes' frictions. So the robot's frame and aligner plate (0.3 in robot.xml: "metal
  // and polycarbonate on the field's plastic") and the pieces (0.4) all met a goal at 1, as rubber would. A robot
  // seated 1.5 deg askew on a black goal then wedged its two aligner plates onto the stand (260 N a side) and
  // spun its wheels for 0.7 to 3 s without backing off (Red Solo AWP, seed 4). ESTIMATE: 0.3, the frame's own.
  for (int g = 0; g < m->ngeom; g++) {
    const char* body = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[g]);
    const char* geom = mj_id2name(m, mjOBJ_GEOM, g);
    bool goal = (body && (std::strncmp(body, "stand_", 6) == 0 || std::strncmp(body, "goal_top_", 9) == 0)) || (geom && std::strncmp(geom, "goal_base_", 10) == 0);
    if (goal) m->geom_friction[3 * g] = setting("SIM3D_GOAL_FRICTION", 0.3);
  }
  // The toggles' mounts (field.xml's class "mount"): fixed, above the pieces' and toggles' priority, and not the tiles
  friction("SIM3D_TOGGLE_FRICTION", [&](int g) { return root(g) != robot_body && m->geom_priority[g] == 2 && m->geom_contype[g] == 1; });
  // The robot's rubber (robot.xml's priority 2): its flex wheels, and the rest (the toggle's flaps)
  friction("SIM3D_WHEEL_FRICTION", [&](int g) { return wheelSlice(m->geom_bodyid[g]); });
  friction("SIM3D_FLAP_FRICTION", [&](int g) { return root(g) == robot_body && m->geom_priority[g] == 2 && !wheelSlice(m->geom_bodyid[g]); });
  // Weights: every part's mass and inertia by the same factor
  bool weighed = false;
  auto weigh = [&](int b, double k) {
    if (k == 1) return;
    weighed = true;
    m->body_mass[b] *= k;
    for (int i = 0; i < 3; i++) m->body_inertia[3 * b + i] *= k;
  };
  double grams[2] = {0, 0};
  for (int b = 1; b < m->nbody; b++) if (int kind = kindOf(b)) grams[kind == 'c'] = m->body_mass[b] * 1000;
  double pin = grams[0] > 0 ? setting("SIM3D_PIN_G", grams[0]) / grams[0] : 1, cup = grams[1] > 0 ? setting("SIM3D_CUP_G", grams[1]) / grams[1] : 1;
  double kg = m->body_subtreemass[robot_body], robot_scale = setting("SIM3D_ROBOT_KG", kg) / kg;
  for (int b = 1; b < m->nbody; b++) {
    int kind = kindOf(b);
    if (kind) weigh(b, kind == 'c' ? cup : pin);
    else if (m->body_rootid[b] == robot_body) weigh(b, robot_scale);
  }
  if (!weighed) return;
  mj_setConst(m, d);                     // what MuJoCo works out from the masses
  mj_deleteData(d);
  d = mj_makeData(m);
}

void loadWorld() {
  const char* dir = std::getenv("SIM3D_MODEL_DIR");
  if (dir && *dir) model_dir = dir;
  std::string path = model_dir + "/world.xml";
  // MuJoCo's warnings go to this run's own output, not to a MUJOCO_LOG.TXT in the folder it runs in
  mju_user_warning = [](const char* msg) { std::fprintf(stderr, "MuJoCo: %s\n", msg); };
  char error[1000] = "";
  m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
  if (!m) {
    std::fprintf(stderr, "Could not load the 3D model %s: %s\n", path.c_str(), error);
    std::_Exit(1);
  }
  d = mj_makeData(m);
  // Every name sim3d/model/robot.xml must have (sim3d/tools/build-robot.py writes it)
  bool missing = false;
  auto need = [&](mjtObj type, const char* name) {
    int id = mj_name2id(m, type, name);
    if (id < 0) { std::fprintf(stderr, "The 3D model has no %s\n", name); missing = true; }
    return id;
  };
  robot_body = need(mjOBJ_BODY, "robot");
  if (robot_body >= 0) changeModel();
  bool any = std::ifstream(model_dir + "/mechanisms.txt").good();
  if (any && robot_body >= 0) loadMechanisms(model_dir + "/mechanisms.txt");
  if (!any_robot) {
  carriage_body = need(mjOBJ_BODY, "carriage");
  j_winch = need(mjOBJ_JOINT, "winch");
  j_axle = need(mjOBJ_JOINT, "axle");
  j_lift[0] = need(mjOBJ_JOINT, "lift1");
  j_lift[1] = need(mjOBJ_JOINT, "lift2");
  j_lift[2] = need(mjOBJ_JOINT, "lift3");
  j_claw_shaft = need(mjOBJ_JOINT, "claw_shaft");
  j_claw_shaft_r = need(mjOBJ_JOINT, "claw_shaft_r");
  j_slip_l = need(mjOBJ_JOINT, "slip_l");
  j_slip_r = need(mjOBJ_JOINT, "slip_r");
  j_roller_l = need(mjOBJ_JOINT, "roller_l");
  j_roller_r = need(mjOBJ_JOINT, "roller_r");
  j_flaps = need(mjOBJ_JOINT, "flaps");
  t_string = need(mjOBJ_TENDON, "string");
  t_pawl = need(mjOBJ_TENDON, "pawl");
  t_arm_l = need(mjOBJ_TENDON, "arm_l");
  t_arm_r = need(mjOBJ_TENDON, "arm_r");
  e_flap_chain = need(mjOBJ_EQUALITY, "flap_chain");
  a_lift = need(mjOBJ_ACTUATOR, "lift_motors");
  a_ratchet = need(mjOBJ_ACTUATOR, "ratchet_motor");
  a_claw = need(mjOBJ_ACTUATOR, "claw_motor");
  arm_body[0] = need(mjOBJ_BODY, "arm_l");
  arm_body[1] = need(mjOBJ_BODY, "arm_r");
  need(mjOBJ_BODY, "flaps");
  const char* wheels[4] = {"wheel_lf", "wheel_lb", "wheel_rf", "wheel_rb"};
  for (int k = 0; k < 4; k++) wheel_geom[k] = need(mjOBJ_GEOM, wheels[k]);
  if (missing) std::_Exit(1);
  sides[0].wheels[0] = 0; sides[0].wheels[1] = 1;
  sides[1].wheels[0] = 2; sides[1].wheels[1] = 3;
  claw_shut = m->tendon_range[2 * t_arm_l];
  claw_wide = m->tendon_range[2 * t_arm_l + 1];
  }
  if (missing) std::_Exit(1);
  robot_qpos = m->jnt_qposadr[m->body_jntadr[robot_body]];
  // The moving bodies (any body on the robot with a shape) and each one's pose in the robot's frame with every
  // joint at 0 (the CAD's pose); the flaps' bending ends (bodies under "flaps")
  std::vector<double> start(d->qpos, d->qpos + m->nq);  // (an imported robot's start angles are already in)
  mju_copy(d->qpos, m->qpos0, m->nq);
  mj_kinematics(m, d);
  int flaps_body = mj_name2id(m, mjOBJ_BODY, "flaps"), flap_count = 0;
  for (int b = 1; b < m->nbody; b++) {
    bool shaped = m->body_geomnum[b] > 0;  // its own shapes, or its flex wheels' slices (a claw roller has only those)
    for (int c = b + 1; c < m->nbody && !shaped; c++) shaped = m->body_parentid[c] == b && wheelSlice(c);
    if (b == robot_body || wheelSlice(b) || (!shaped && !any_robot)) continue;
    int up = b;
    while (up > 0 && up != robot_body) up = m->body_parentid[up];
    if (up != robot_body) continue;
    mech_body.push_back(b);
    mech_name.push_back(mj_id2name(m, mjOBJ_BODY, b));
    mjtNum diff[3], qinv[4];
    std::array<double, 3> pos;
    std::array<double, 4> quat;
    mju_sub3(diff, d->xpos + 3 * b, d->xpos + 3 * robot_body);
    mju_negQuat(qinv, d->xquat + 4 * robot_body);
    mju_rotVecQuat(pos.data(), diff, qinv);
    mju_mulQuat(quat.data(), qinv, d->xquat + 4 * b);
    mech_cad_pos.push_back(pos);
    mech_cad_quat.push_back(quat);
    up = b;
    while (up > 0 && up != flaps_body) up = m->body_parentid[up];
    if (up == flaps_body && b != flaps_body && m->body_jntnum[b] == 1) {
      flap_joints.push_back(m->body_jntadr[b]);
      if (m->body_parentid[b] == flaps_body) flap_count++;
    }
  }
  if (flap_count) flap_hinges = (int)flap_joints.size() / flap_count;

  mju_copy(d->qpos, start.data(), m->nq);

  std::ifstream list(fieldFile("pieces.txt"));
  std::string line;
  while (std::getline(list, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream in(line);
    Piece p;
    in >> p.name >> p.kind >> p.colour[0] >> p.colour[1];
    p.body = mj_name2id(m, mjOBJ_BODY, p.name.c_str());
    if (p.body < 0) { std::fprintf(stderr, "The 3D model has no %s\n", p.name.c_str()); std::_Exit(1); }
    // Its length and widest radius from its shapes' corners, in its own frame (its axis is z)
    double lo = 1e9, hi = -1e9, r = 0;
    for (int g = m->body_geomadr[p.body]; g < m->body_geomadr[p.body] + m->body_geomnum[p.body]; g++) {
      int mesh = m->geom_dataid[g];
      if (m->geom_type[g] != mjGEOM_MESH || mesh < 0) continue;
      mjtNum R[9];
      mju_quat2Mat(R, m->geom_quat + 4 * g);
      for (int v = m->mesh_vertadr[mesh]; v < m->mesh_vertadr[mesh] + m->mesh_vertnum[mesh]; v++) {
        const float* q = m->mesh_vert + 3 * v;
        double w[3];
        for (int i = 0; i < 3; i++) w[i] = m->geom_pos[3 * g + i] + R[3 * i] * q[0] + R[3 * i + 1] * q[1] + R[3 * i + 2] * q[2];
        lo = std::min(lo, w[2]);
        hi = std::max(hi, w[2]);
        r = std::max(r, std::hypot(w[0], w[1]));
      }
    }
    p.half_length = hi > lo ? (hi - lo) / 2 : (p.kind == "cup" ? 3.24 : 3.25);
    p.radius = r > 0 ? r : 1.0;
    if (p.name == "preload") preload_index = (int)pieces.size();
    pieces.push_back(p);
  }

  // The field's toggles: bodies named toggle_*, with joints <name>_lift and <name>_turn and sites <name>_face_<colour>
  for (int b = 0; b < m->nbody; b++) {
    const char* name = mj_id2name(m, mjOBJ_BODY, b);
    if (!name || std::strncmp(name, "toggle_", 7) != 0 || std::strchr(name + 7, '_')) continue;
    Toggle t;
    t.name = name;
    std::string suffix = t.name.substr(7);
    t.wall = suffix == "px" ? "+x wall" : suffix == "nx" ? "-x wall" : suffix == "py" ? "+y wall" : suffix == "ny" ? "-y wall" : suffix;
    t.body = b;
    t.lift_jnt = mj_name2id(m, mjOBJ_JOINT, (t.name + "_lift").c_str());
    t.turn_jnt = mj_name2id(m, mjOBJ_JOINT, (t.name + "_turn").c_str());
    std::string prefix = t.name + "_face_";
    for (int s = 0; s < m->nsite; s++) {
      const char* sn = mj_id2name(m, mjOBJ_SITE, s);
      if (sn && std::strncmp(sn, prefix.c_str(), prefix.size()) == 0) t.faces.push_back({sn + prefix.size(), s});
    }
    if (t.faces.empty()) std::fprintf(stderr, "Note: the field's %s has no face sites, so its colour isn't reported\n", name);
    toggles.push_back(t);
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
  if (robot_disabled) return;
  MotorState& s = motors()[port];
  if (volts == 0 && !(s.mode == 1 && s.command == 0)) s.hold_deg = s.raw_deg;  // where 0 V started (for SIM3D_LIFT_IDLE)
  s.mode = 1;
  s.command = std::max(-12.0, std::min(12.0, volts));
}
void motorPercent(int32_t port, double percent) { if (robot_disabled) return; MotorState& s = motors()[port]; s.mode = 2; s.command = std::max(-100.0, std::min(100.0, percent)); }
void motorStop(int32_t port, int brake_mode) {
  if (robot_disabled) return;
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

// flipToggle() is starting a flip. The flaps turn for real here (true: the robot's own code runs the ratchet
// motor); this notes where the robot was: its back on the wall at a toggle (the middle of each wall; the toggle's
// bar reaches TOGGLE_BAR_END, 12.92 in, either way along it)
bool toggleFlipped() {
  const mjtNum* R = d->xmat + 9 * robot_body;
  double back_x = d->xpos[3 * robot_body] - 7.64 * R[1], back_y = d->xpos[3 * robot_body + 1] - 7.64 * R[4];
  bool x_wall = std::fabs(back_x) > std::fabs(back_y);
  double gap = 70.20 - std::fabs(x_wall ? back_x : back_y);  // to the wall's face (field CAD)
  double along = x_wall ? true_y : true_x;
  double out_x = x_wall ? (back_x > 0 ? 1 : -1) : 0, out_y = x_wall ? 0 : (back_y > 0 ? 1 : -1);
  double off = std::acos(clampTo(-(R[1] * out_x + R[4] * out_y), -1, 1)) * 180 / PI;  // its back vs square to the wall
  toggle_flips++;
  std::string note = at() + "  flipToggle(): the robot's back " + fmt(gap) + " in from the wall, " + fmt(off) +
                     " deg off square, its centre " + fmt(std::fabs(along)) + " in from the toggle's middle";
  if (j_flaps >= 0) note += "; flaps at " + fmt(qpos(j_flaps) * 180 / PI) + " deg";
  if (gap > 1.0 || off > 10 || std::fabs(along) > 12.92) note += " -- NOT at the toggle";
  events.push_back(note);
  return true;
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
void mclReading(int32_t port, int what) {
  auto it = distances().find(port);
  if (it == distances().end()) return;
  it->second.verdict = what;
  it->second.verdict_ms = now_ms;
}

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

void setupV4();
void softenWheels();
void startOnField();
void setup(const RobotSetup& robot_setup, const WorldSetup& world_setup, const BeliefSource& belief_source) {
  robot = robot_setup;
  world = world_setup;
  belief = belief_source;
  rng.seed(world.seed);
  LIFT_IN_PER_DEG = envOr("SIM3D_LIFT_IN_PER_DEG", LIFT_IN_PER_DEG);
  GRIP = setting("SIM3D_GRIP", GRIP);
  SIDE_GRIP = setting("SIM3D_SIDE_GRIP", SIDE_GRIP);
  TILE_SINK = setting("SIM3D_TILE_SINK", TILE_SINK);
  DRIVE_FRICTION_V = setting("SIM3D_DRIVE_FRICTION_V", DRIVE_FRICTION_V);
  STALL_11W_100RPM = setting("SIM3D_STALL_11W", 2.1) * NM;
  STALL_55W_200RPM = setting("SIM3D_STALL_55W", 0.5) * NM;
  STALL_MA_55W = setting("SIM3D_STALL_MA_55W", STALL_MA_55W);
  GRIP_DRAW_N = setting("SIM3D_CLAW_DRAW_N", GRIP_DRAW_N);
  GRIP_HOLD_N = setting("SIM3D_CLAW_HOLD_N", GRIP_HOLD_N);
  const char* grip_how = std::getenv("SIM3D_CLAW_HOLD");
  grip_model = !(grip_how && std::strcmp(grip_how, "contact") == 0);
  grip_trace = std::getenv("SIM3D_CLAW_TRACE") != nullptr;
  const char* lift_idle = std::getenv("SIM3D_LIFT_IDLE");
  lift_idle_hold = lift_idle && std::strcmp(lift_idle, "hold") == 0;
  const char* side_model = std::getenv("SIM3D_SIDE_MODEL");
  side_model_2d = side_model && std::strcmp(side_model, "2d") == 0;
  side_model_wheels = side_model && std::strcmp(side_model, "wheels") == 0;
  trace_every = envOr("SIM3D_TRACE", 0);
  BEAM_HALF_DEG = setting("SIM3D_BEAM_HALF_DEG", BEAM_HALF_DEG);
  PAWL_DEG = setting("SIM3D_PAWL_DEG", PAWL_DEG);
  FLAP_PARK_DEG = setting("SIM3D_FLAP_PARK_DEG", FLAP_PARK_DEG);
  const char* sweep = std::getenv("SIM3D_FLAP_SWEEP");
  flaps_sweep_down = sweep && std::strcmp(sweep, "down") == 0;
  loadWorld();
  WHEEL_STIFF = setting("SIM3D_WHEEL_STIFF", WHEEL_STIFF);
  softenWheels();
  if (any_robot) setupAny();
  else setupV4();
  gripSetup();
  if (!any_robot || any_string >= 0) settings_used["SIM3D_LIFT_IN_PER_DEG"] = LIFT_IN_PER_DEG;
  if (!any_robot) {
    settings_used["SIM3D_CLAW_DRAG"] = CLAW_DRAG / NM;
    settings_used["SIM3D_FLAP_STIFF"] = FLAP_STIFF / NM;
  }
  startOnField();
}

// A robot's flex wheels: each is cut into slices (build-robot.py, wheel_slices()), and each slice is a body that slides
// sideways on its shaft (two sliding joints) against springs, so a wheel squashes where something presses on it
void softenWheels() {
  for (int b = 1; b < m->nbody; b++) {
    if (!wheelSlice(b)) continue;
    double k = WHEEL_STIFF * LBF * 2 * m->geom_size[3 * m->body_geomadr[b] + 1] / 0.5;  // kg/s^2
    for (int j = m->body_jntadr[b]; j < m->body_jntadr[b] + 2; j++) {
      m->jnt_stiffness[j] = k;
      m->dof_damping[m->jnt_dofadr[j]] = 2 * std::sqrt(k * WHEEL_DAMP_KG);
    }
  }
}

void setupV4() {
  // The wheels sunk into the foam tiles: the balls that carry the robot are that much smaller than the wheels
  for (int k = 0; k < 4; k++) m->geom_size[3 * wheel_geom[k]] = WHEEL_RADIUS - TILE_SINK;
  // An alliance goal's base: V4 meets its one smooth shape (goal_base_*, bit 256, which robot.xml's shapes look
  // for), and the 24 slices it is cut into for the pieces (*_rim_*) meet only the pieces and the toggles from here on. The slices' flat inner
  // faces caught the aligner like gear teeth (sim3d/tools/smooth-goal-contact.py has the whole story).
  for (int g = 0; g < m->ngeom; g++) {
    const char* name = mj_id2name(m, mjOBJ_GEOM, g);
    if (!name) continue;
    if (std::strncmp(name, "goal_top_", 9) == 0 && std::strstr(name, "_rim_")) {
      m->geom_contype[g] = 128;
      m->geom_conaffinity[g] = 4 | 64;
    }
  }
  // The string: the first stage can't sit lower than the string wound on the winch allows (cascade: the claw
  // rises LIFT_STAGES x that), so its winch coefficient is the drum's radius
  if (std::getenv("SIM3D_LIFT_IN_PER_DEG")) setTendonCoef(t_string, j_winch, -LIFT_IN_PER_DEG / LIFT_STAGES * 180 / PI);
  else LIFT_IN_PER_DEG = -tendonCoef(t_string, j_winch) * LIFT_STAGES * PI / 180;
  // The flaps' chain: they turn at half the axle's speed (flaps = k x axle), the way SIM3D_FLAP_SWEEP says
  double& k = m->eq_data[mjNEQDATA * e_flap_chain + 1];
  k = flaps_sweep_down ? -std::fabs(k) : std::fabs(k);
  // The claw: the friction dragging each arm round with its pivot shaft, and how far the arms open
  if (std::getenv("SIM3D_CLAW_DRAG")) {
    double drag = envOr("SIM3D_CLAW_DRAG", 0) * NM;
    m->dof_frictionloss[m->jnt_dofadr[j_slip_l]] = m->dof_frictionloss[m->jnt_dofadr[j_slip_r]] = drag;
  }
  CLAW_DRAG = m->dof_frictionloss[m->jnt_dofadr[j_slip_l]];
  // The flaps' bending stiffness (robot.xml, ESTIMATE there); SIM3D_FLAP_STIFF (N m per radian) replaces it. It is a
  // whole flap's, 3EI/L; each of its n hinges carries L/n of it, so EI/(L/n) = stiffness x n/3 (build-robot.py).
  // The rubber's damping keeps its share of the stiffness
  double per_hinge = flap_hinges / 3.0;
  if (std::getenv("SIM3D_FLAP_STIFF"))
    for (int j : flap_joints) {
      double k = envOr("SIM3D_FLAP_STIFF", 0) * NM * per_hinge;
      if (m->jnt_stiffness[j] > 0) m->dof_damping[m->jnt_dofadr[j]] *= k / m->jnt_stiffness[j];
      m->jnt_stiffness[j] = k;
    }
  FLAP_STIFF = flap_joints.empty() ? 0 : m->jnt_stiffness[flap_joints[0]] / per_hinge;
  claw_shut = setting("SIM3D_CLAW_SHUT_DEG", claw_shut * 180 / PI) * PI / 180;
  claw_wide = setting("SIM3D_CLAW_OPEN_DEG", claw_wide * 180 / PI) * PI / 180;
  for (int t : {t_arm_l, t_arm_r}) {
    m->tendon_range[2 * t] = claw_shut;
    m->tendon_range[2 * t + 1] = claw_wide;
  }

  sides[0].ports = robot.left_ports;
  sides[1].ports = robot.right_ports;
  gear = robot.inches_per_motor_rev / (2 * PI * WHEEL_RADIUS);
#ifndef SIM3D_ANY_ROBOT
  if (LIFT_LEFT) lift_ports.push_back(std::abs(LIFT_LEFT) - 1);
  if (LIFT_RIGHT) lift_ports.push_back(std::abs(LIFT_RIGHT) - 1);
  if (CLAW_MOTOR) claw_port = std::abs(CLAW_MOTOR) - 1;
  if (RATCHET_MOTOR) ratchet_port = std::abs(RATCHET_MOTOR) - 1;
#endif
  for (int32_t p : lift_ports) motors()[p].stopping = 2;

}

// One claw arm opened by this angle (radians from the CAD's pose) with its pivot shaft at 0, its roller turned to match (the
// chain: 2x) and that roller's one-way lock set where it is
void poseArm(int side, double angle) {
  int ja = side ? j_slip_r : j_slip_l, jr = side ? j_roller_r : j_roller_l;
  d->qpos[m->jnt_qposadr[ja]] = angle;  // with the pivot shafts at 0, the arm's turn on its shaft is its opening
  d->qpos[m->jnt_qposadr[jr]] = 2 * angle;
  m->jnt_range[2 * jr] = 2 * angle - ROLLER_BACKLASH;
}

void startOnField() {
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
  q[2] = 0.002 - (any_robot ? 0 : TILE_SINK);
  q[3] = std::cos(-true_heading / 2);
  q[4] = 0;
  q[5] = 0;
  q[6] = std::sin(-true_heading / 2);
  // The flaps parked (FLAP_PARK_DEG): the axle turned to match (flaps = k x axle), the pawls seated where it is
  if (!any_robot) {
    double k = m->eq_data[mjNEQDATA * e_flap_chain + 1];
    d->qpos[m->jnt_qposadr[j_flaps]] = FLAP_PARK_DEG * PI / 180;
    d->qpos[m->jnt_qposadr[j_axle]] = FLAP_PARK_DEG * PI / 180 / k;
    pawlSeat() = pawlRho();
  }
  // The claw's arms at their shut stop (0 is the CAD's pose); the preload opens them, below
  if (any_robot) startArmsAny();
  else for (int side = 0; side < 2; side++) poseArm(side, claw_shut);
  mj_forward(m, d);

  // The preload (SIM3D_PRELOAD=none for none): standing on the tiles in the claw, against the backstop, with the
  // arms open just enough to touch it (clawGrab() then squeezes it)
  const char* preload = std::getenv("SIM3D_PRELOAD");
  if (any_robot && preload_index >= 0 && !(preload && std::strcmp(preload, "none") == 0)) {
    placePreloadAny(pieces[preload_index]);
  } else if (preload_index >= 0 && !(preload && std::strcmp(preload, "none") == 0)) {
    Piece& p = pieces[preload_index];
    int jnt = m->body_jntadr[p.body];
    mjtNum* pq = d->qpos + m->jnt_qposadr[jnt];
    const mjtNum* R = d->xmat + 9 * robot_body;
    double local[3] = {0, CLAW_BACKSTOP_Y + p.radius + 0.02, p.half_length + 0.02 + TILE_SINK};
    for (int i = 0; i < 3; i++) pq[i] = d->xpos[3 * robot_body + i] + R[3 * i] * local[0] + R[3 * i + 1] * local[1] + R[3 * i + 2] * local[2];
    for (int i = 0; i < 4; i++) pq[3 + i] = q[3 + i];
    // Clear of the robot's parts in front of the backstop (the front distance sensor's shape is 0.1 in ahead of it,
    // V4 CAD): moved forward until it touches none of them (the arms and rollers aside: they open next)
    auto onRobot = [](int b) { for (; b > 0; b = m->body_parentid[b]) if (b == robot_body) return true; return false; };
    for (int tries = 0; tries < 20; tries++) {
      mj_forward(m, d);
      double deepest = 0;
      for (int c = 0; c < d->ncon; c++) {
        int b0 = m->geom_bodyid[d->contact[c].geom[0]], b1 = m->geom_bodyid[d->contact[c].geom[1]];
        int other = b0 == p.body ? b1 : (b1 == p.body ? b0 : -1);
        if (other < 0 || !onRobot(other) || arm_side_of_body(other) >= 0) continue;
        deepest = std::min(deepest, (double)d->contact[c].dist);
      }
      if (deepest > -1e-4) break;
      local[1] += -deepest + 0.01;
      for (int i = 0; i < 3; i++) pq[i] += R[3 * i + 1] * (-deepest + 0.01);
    }
    // The arms' angle at which the rollers just clear it (rollers are 1.000 in in radius: CAD)
    for (int side = 0; side < 2; side++) {
      int ja = side ? j_slip_r : j_slip_l, jr = side ? j_roller_r : j_roller_l;
      double pivot[3], roll[3], piece_at[3] = {local[0], local[1], 0};
      toRobot(d->xanchor + 3 * ja, pivot);  // the arm's pivot and the roller's axle (the bodies' frames are on the robot's)
      toRobot(d->xanchor + 3 * jr, roll);
      double sgn = side ? -1 : 1;  // + opens: the left arm turns about +z, the right about -z
      double angle = claw_shut;
      for (int step = 0; step <= 1000; step++) {
        angle = claw_shut + (claw_wide - claw_shut) * step / 1000.0;
        double c = std::cos(sgn * (angle - claw_shut)), s = std::sin(sgn * (angle - claw_shut));  // (roll: where it is shut)
        double rx = pivot[0] + c * (roll[0] - pivot[0]) - s * (roll[1] - pivot[1]);
        double ry = pivot[1] + s * (roll[0] - pivot[0]) + c * (roll[1] - pivot[1]);
        if (std::hypot(rx - piece_at[0], ry - piece_at[1]) >= p.radius + 1.0 + 0.01) break;
      }
      poseArm(side, angle);
    }
    mj_forward(m, d);
    events.clear();
  }
  if (any_robot) seatAny();

  if (world.realistic) {
    imu_scale_error = 1 - setting("SIM3D_IMU_ERROR", 0.4) / 100;     // percent of every turn it misses
    imu_drift_dps = setting("SIM3D_IMU_DRIFT", 0.4) / 60.0;          // degrees a minute
  }
  for (const DistanceMount& mount : robot.distance_sensors) {
    DistanceState& ds = distances()[mount.port];
    ds.mount = mount;
    ds.mounted = true;
    ds.next_sample = (mount.port % 4) * 8;
  }
  // Settle the robot onto its wheels before the program starts (its motors coasting)
  for (int i = 0; i < 300; i++) {
    if (any_robot) stepDriveAny(m->opt.timestep); else stepDrive(m->opt.timestep);
    stepMechanisms();
    mj_step(m, d);
  }
  if (any_robot) zeroAny();
  stepSensors();
  for (Toggle& t : toggles) {
    if (t.faces.empty()) continue;
    t.up = t.shown = toggleColourUp(t);
    t.up_since = now_ms;
  }
  checkClaw();
  events.clear();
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
  // The preload (game manual <SG5>: a red/yellow pin, blue/yellow for blue), the alliance's half up (ESTIMATE)
  if (preload_index >= 0 && name.rfind("Blue", 0) == 0) pieces[preload_index].colour[1] = "blue";
  if (name.rfind("Skills", 0) == 0 || std::getenv("SIM3D_SKILLS")) {
    setUpSkills();
    if (world.time_limit_s == SIM_SECONDS) world.time_limit_s = 60;  // a skills run is a minute, unless --time says otherwise
  }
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
  goal_shown.assign(goals.size(), {});
  goal_halves.assign(goals.size(), {});
  for (size_t k = 0; k < goals.size(); k++) {
    const Goal& g = goals[k];
    std::map<std::string, int>& shown = goal_shown[k];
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
      goal_halves[k][p.colour[0]]++;
      goal_halves[k][p.colour[1]]++;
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
    json << (k ? "," : "") << "{\"name\":\"" << g.name << "\",\"x\":" << fmt(g.x) << ",\"y\":" << fmt(g.y) << ",\"top\":" << fmt(g.top) << ",\"shown\":{";
    bool first = true;
    for (auto& e : shown) { json << (first ? "" : ",") << "\"" << e.first << "\":" << e.second; first = false; }
    json << "}}";
  }
  json << "]";
  return text.str();
}

// A red skills run's score, from the pins on the goals (scoreReport() first), the toggles and where the robot
// stands. Game manual v2.2:
//   <RSC3> red halves 5, only in a red quadrant or on the centre goal; blue halves 5, only in a blue quadrant or
//          on the centre goal; yellow halves 10 where they are owned: in a quadrant, when its toggle is set to the
//          quadrant's colour (<SC4>: seated, no robot touching it); on the centre goal, when the robot ends in the
//          Midfield. 8 for the robot ending in the Midfield.
//   <SC3>  only the halves that show count: "A Pin Half is considered visible unless it is partially or fully
//          nested inside a Goal or the opaque half of a Cup."
// A quadrant is red or blue by the alliance goal in it (the manual's Quadrant): the -x and -y walls' are red, the
// +x and +y walls' blue. A goal's quadrant is the wall it is nearest (the field's diagonals divide them).
// `halves`: per goal, the halves to count. The score is the count over the halves that show (goal_shown). The
// count over every half (goal_halves) is printed beside it, as what the pins would be worth if nothing hid them:
// 66799T's own run adds up to its published 118 only that way, which was an earlier manual's wording or theirs.
// The robot ends in the Midfield when its centre is inside it. <SC6> asks only for any part of it inside, so
// this is the stricter test. TODO: the Midfield's size is an estimate (MIDFIELD_HALF).
int skillsScore(const std::vector<std::map<std::string, int>>& halves, std::string& text) {
  std::ostringstream out;
  int total = 0;
  double rx = d->xpos[3 * robot_body], ry = d->xpos[3 * robot_body + 1];
  bool midfield = std::fabs(rx) < MIDFIELD_HALF && std::fabs(ry) < MIDFIELD_HALF;
  for (size_t k = 0; k < goals.size() && k < halves.size(); k++) {
    const Goal& g = goals[k];
    auto count = [&](const char* c) { auto it = halves[k].find(c); return it == halves[k].end() ? 0 : it->second; };
    int red = count("red"), blue = count("blue"), yellow = count("yellow");
    if (!red && !blue && !yellow) continue;
    int points = 0;
    if (std::hypot(g.x, g.y) < 3) {  // the centre goal
      points = 5 * (red + blue) + (midfield ? 10 * yellow : 0);
      out << "      " << g.name << ": " << red << " red x 5 + " << blue << " blue x 5 + " << yellow << " yellow x " << (midfield ? 10 : 0)
          << (midfield ? " (the robot ended in the Midfield)" : " (the robot did not end in the Midfield)") << " = " << points << "\n";
    } else {
      std::string wall = std::fabs(g.x) > std::fabs(g.y) ? (g.x < 0 ? "-x wall" : "+x wall") : (g.y < 0 ? "-y wall" : "+y wall");
      std::string quadrant = wall[0] == '-' ? "red" : "blue";
      bool owned = false;
      std::string up = "none";
      for (const Toggle& t : toggles)
        if (t.wall == wall && !t.faces.empty()) { up = toggleColourUp(t); owned = up == quadrant && toggleSeated(t) && !toggleTouchedByRobot(t); }
      int own = quadrant == "red" ? red : blue, other = quadrant == "red" ? blue : red;
      points = 5 * own + (owned ? 10 * yellow : 0);
      out << "      " << g.name << ": " << own << " " << quadrant << " x 5 + " << yellow << " yellow x " << (owned ? 10 : 0);
      if (other) out << " + " << other << (quadrant == "red" ? " blue" : " red") << " x 0";
      out << " (a " << quadrant << " quadrant; the " << wall << "'s toggle: " << up << (owned || up != quadrant ? "" : ", but not seated or the robot is on it") << ") = " << points << "\n";
    }
    total += points;
  }
  if (midfield) total += 8;
  out << "      the robot " << (midfield ? "ended in the Midfield: 8" : "did not end in the Midfield: 0") << "\n";
  text = out.str();
  return total;
}

// The Autonomous Win Point for a match auton, game manual v2.2 <SC8>, as far as one robot decides it: "At least
// six (6) Pin Halves Scored for your Alliance", "At least two (2) Goals each contain at least two (2) Pin Halves
// Scored for your Alliance" (neither counting quadrants on the far side of the Autonomous Line), and "Neither
// Robot is contacting the Field Perimeter"; 7 halves and 3 goals at events that qualify for Worlds (Signature
// events, region championships). A half is Scored when it shows (<SC3>) and is ours: our colour, or yellow in a
// quadrant whose toggle is set to our colour (<SC5>). The yellow halves on the centre goal are not judged in the
// Autonomous Period (<SC7>). `ours`: "red" or "blue". Run scoreReport() first.
std::string awpReport(const std::string& ours) {
  int halves = 0, goals_with_two = 0;
  for (size_t k = 0; k < goals.size() && k < goal_shown.size(); k++) {
    const Goal& g = goals[k];
    auto count = [&](const std::string& c) { auto it = goal_shown[k].find(c); return it == goal_shown[k].end() ? 0 : it->second; };
    int scored = count(ours);
    if (std::hypot(g.x, g.y) >= 3) {  // a quadrant's goal
      std::string wall = std::fabs(g.x) > std::fabs(g.y) ? (g.x < 0 ? "-x wall" : "+x wall") : (g.y < 0 ? "-y wall" : "+y wall");
      if ((wall[0] == '-' ? "red" : "blue") != ours) continue;  // the far side of the Autonomous Line
      for (const Toggle& t : toggles)
        if (t.wall == wall && !t.faces.empty() && toggleColourUp(t) == ours && toggleSeated(t) && !toggleTouchedByRobot(t)) scored += count("yellow");
    }
    halves += scored;
    if (scored >= 2) goals_with_two++;
  }
  bool on_wall = false;
  for (int c = 0; c < d->ncon && !on_wall; c++) {
    const char* n0 = mj_id2name(m, mjOBJ_GEOM, d->contact[c].geom[0]);
    const char* n1 = mj_id2name(m, mjOBJ_GEOM, d->contact[c].geom[1]);
    bool wall0 = n0 && std::strncmp(n0, "wall", 4) == 0, wall1 = n1 && std::strncmp(n1, "wall", 4) == 0;
    if (wall0 == wall1) continue;
    for (int b = m->geom_bodyid[d->contact[c].geom[wall0 ? 1 : 0]]; b > 0; b = m->body_parentid[b]) if (b == robot_body) on_wall = true;
  }
  bool ordinary = halves >= 6 && goals_with_two >= 2 && !on_wall, worlds = halves >= 7 && goals_with_two >= 3 && !on_wall;
  std::ostringstream out;
  out << "  Autonomous Win Point (game manual <SC8>), this robot alone: " << halves << " pin halves scored for " << ours << ", "
      << goals_with_two << (goals_with_two == 1 ? " goal" : " goals") << " with 2 or more, the robot " << (on_wall ? "is touching" : "is not touching") << " the wall\n"
      << "    an ordinary event (6 halves, 2 goals): " << (ordinary ? "earned" : "not earned")
      << "; a Signature event or region championship (7 halves, 3 goals): " << (worlds ? "earned" : "not earned") << "\n";
  return out.str();
}

[[noreturn]] void finishRun(const std::string& reason) {
  recordSample(false);
  // A run that reached its time limit went on to rest with the motors cut (endOfPeriod()): its length, and what
  // the code knew of where it was, are those at the end of the period; the score is taken at rest.
  double ended_ms = period_ended_ms >= 0 ? period_ended_ms : now_ms;
  double duration = (ended_ms - record_start) / 1000.0;
  double max_error = 0, max_error_t = 0, end_error = 0, end_heading_error = 0;
  size_t at_end = samples.empty() ? 0 : samples.size() - 1;  // the last sample of the period itself
  while (at_end > 0 && samples[at_end].t > ended_ms / 1000.0 + 1e-6) at_end--;
  for (size_t i = 0; i <= at_end && i < samples.size(); i++) {
    const Sample& s = samples[i];
    double e = std::hypot(s.bx - s.robot[0], s.by - s.robot[1]);
    if (e > max_error) { max_error = e; max_error_t = s.t; }
  }
  double end_heading = true_heading * 180 / PI;
  if (!samples.empty()) {
    const Sample& last = samples[at_end];
    if (period_ended_ms >= 0) end_heading = period_end_heading * 180 / PI;
    end_error = std::hypot(last.bx - last.robot[0], last.by - last.robot[1]);
    end_heading_error = std::remainder(last.bh - end_heading, 360.0);
  }
  std::ostringstream score_json;
  std::string score = scoreReport(score_json);
  std::string skills_text, skills_shown_text;
  int skills_points = skills_run ? skillsScore(goal_halves, skills_text) : 0;              // every half of every pin on a goal
  int skills_shown_points = skills_run ? skillsScore(goal_shown, skills_shown_text) : 0;   // only the halves that show
  size_t pins_on_goals = 0;
  for (auto& g : goal_halves) for (auto& e : g) pins_on_goals += e.second;
  pins_on_goals /= 2;
  // The toggles at the end: the colour on top, and whether it counts (<SC4>: seated and not touched by a robot)
  std::ostringstream toggle_json, toggle_text;
  toggle_json << "[";
  for (size_t i = 0; i < toggles.size(); i++) {
    const Toggle& t = toggles[i];
    std::string up = t.faces.empty() ? "?" : toggleColourUp(t);
    bool seated = toggleSeated(t), touched = toggleTouchedByRobot(t);
    toggle_json << (i ? "," : "") << "{\"name\":\"" << t.name << "\",\"wall\":\"" << t.wall << "\",\"up\":\"" << up << "\",\"changes\":" << t.changes
                << ",\"seated\":" << (seated ? "true" : "false") << ",\"touched\":" << (touched ? "true" : "false") << "}";
    toggle_text << "  The toggle on the " << t.wall << ": " << up << " on top";
    if (t.changes) toggle_text << " (changed " << t.changes << (t.changes == 1 ? " time)" : " times)");
    if (!seated) toggle_text << ", NOT seated on its mounts";
    if (touched) toggle_text << ", the robot is touching it";
    if (t.lift_jnt >= 0 && t.turn_jnt >= 0) toggle_text << "  [turned " << fmt(qpos(t.turn_jnt) * 180 / PI) << " deg, lifted " << fmt(qpos(t.lift_jnt)) << " in]";
    toggle_text << "\n";
  }
  toggle_json << "]";

  // Replay page: the 3D viewer with this run's data filled in
  std::ostringstream data;
  data << "{\"name\":\"";
  for (char c : run_name) { if (c == '"' || c == '\\') data << '\\'; data << c; }
  data << "\",\"reason\":\"" << reason << "\",\"limit\":" << fmt(world.time_limit_s)
       << ",\"autonStart\":" << fmt(record_start / 1000.0) << ",\"raisedLoaders\":" << (loader_raised ? "[[" + fmt(LOADER_SPOT_X) + "," + fmt(LOADER_SPOT_Y) + "," + fmt(LOADER_RAISE_IN) + "]]" : std::string("[]")) << ",\"periodEnd\":" << (period_ended_ms >= 0 ? fmt(period_ended_ms / 1000.0) : std::string("null")) << ",\"realistic\":" << (world.realistic ? "true" : "false")
       << ",\"liftInPerDeg\":" << (any_robot && any_string < 0 ? 0 : LIFT_IN_PER_DEG) << ",\"grip\":" << GRIP << ",\"sideGrip\":" << (side_model_2d ? std::string("\"2D simulator's skid\"") : side_model_wheels ? "\"" + fmt(SIDE_GRIP) + " at each wheel\"" : fmt(SIDE_GRIP))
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
  // The robot's collision shapes as boxes (each geom's bounding box), in the robot's frame at the CAD pose, by the
  // body they move with: the replay draws them if the CAD mesh (robot-mesh.js) isn't there
  data << "],\"robot\":[";
  mjData* d0 = mj_makeData(m);  // every joint at 0
  mj_kinematics(m, d0);
  bool first_geom = true;
  for (int g = 0; g < m->ngeom; g++) {
    // The nearest mechanism body it is on (a roller is inside its arm), or the robot itself
    const char* body_name = nullptr;
    bool on_robot = false;
    for (int up = m->geom_bodyid[g]; up > 0; up = m->body_parentid[up]) {
      for (size_t k = 0; k < mech_body.size() && !body_name; k++) if (up == mech_body[k]) body_name = mech_name[k].c_str();
      if (up == robot_body) { on_robot = true; break; }
    }
    if (!on_robot) continue;
    if (!body_name) body_name = "robot";
    const mjtNum* aabb = m->geom_aabb + 6 * g;
    mjtNum centre_w[3], diff[3], local[3], qinv[4], qg[4];
    mju_mulMatVec3(centre_w, d0->geom_xmat + 9 * g, aabb);
    for (int i = 0; i < 3; i++) centre_w[i] += d0->geom_xpos[3 * g + i];
    mju_sub3(diff, centre_w, d0->xpos + 3 * robot_body);
    mju_negQuat(qinv, d0->xquat + 4 * robot_body);
    mju_rotVecQuat(local, diff, qinv);
    mjtNum gq[4];
    mju_mat2Quat(gq, d0->geom_xmat + 9 * g);
    mju_mulQuat(qg, qinv, gq);
    bool sphere = m->geom_type[g] == mjGEOM_SPHERE;
    data << (first_geom ? "" : ",") << "{\"type\":\"" << (sphere ? "sphere" : "box") << "\",\"body\":\"" << body_name << "\",\"pos\":["
         << fmt3(local[0]) << "," << fmt3(local[1]) << "," << fmt3(local[2]) << "],\"size\":["
         << fmt3(sphere ? m->geom_size[3 * g] : aabb[3]) << "," << fmt3(aabb[4]) << "," << fmt3(aabb[5]) << "],\"quat\":["
         << fmt3(qg[0]) << "," << fmt3(qg[1]) << "," << fmt3(qg[2]) << "," << fmt3(qg[3]) << "]}";
    first_geom = false;
  }
  mj_deleteData(d0);
  // Solid blocks put on the field (tools/field.py: geoms named block...), for the replay
  data << "],\"blocks\":[";
  const char* block_comma = "";
  for (int g = 0; g < m->ngeom; g++) {
    const char* name = mj_id2name(m, mjOBJ_GEOM, g);
    if (!name || std::strncmp(name, "block", 5) != 0) continue;
    data << block_comma << "[" << fmt3(d->geom_xpos[3 * g]) << "," << fmt3(d->geom_xpos[3 * g + 1]) << "," << fmt3(d->geom_xpos[3 * g + 2]) << ","
         << fmt3(2 * m->geom_size[3 * g]) << "," << fmt3(2 * m->geom_size[3 * g + 1]) << "," << fmt3(2 * m->geom_size[3 * g + 2]) << ","
         << fmt4(std::atan2(d->geom_xmat[9 * g + 3], d->geom_xmat[9 * g])) << "]";
    block_comma = ",";
  }
  data << "],\"mech\":[";
  for (size_t k = 0; k < mech_body.size(); k++) data << (k ? "," : "") << "\"" << mech_name[k] << "\"";
  data << "],\"channels\":[";
  if (any_robot) {
    const char* comma = "";
    for (const AnyChannel& c : any_channels) { data << comma << "\"" << c.name << "\""; comma = ","; }
    for (int j : any_shown) { data << comma << "\"" << (m->jnt_type[j] == mjJNT_SLIDE ? "in:" : "deg:") << mj_id2name(m, mjOBJ_JOINT, j) << "\""; comma = ","; }
  } else data << "\"winch\",\"carrier\",\"axle\",\"wheel_l\",\"wheel_r\"";
  const std::vector<std::pair<int, double>> rollers = clawRollers();
  for (auto& r : rollers) data << ",\"rpm:" << mj_id2name(m, mjOBJ_BODY, m->jnt_bodyid[r.first]) << "\"";
  // Each claw roller's axle, in the robot's frame at the CAD pose (the drawing marks one spoke of its wheels)
  data << "],\"rollers\":[";
  for (size_t i = 0; i < rollers.size(); i++) {
    int j = rollers[i].first, b = m->jnt_bodyid[j];
    size_t k = std::find(mech_body.begin(), mech_body.end(), b) - mech_body.begin();
    if (k == mech_body.size()) continue;
    mjtNum at[3], axis[3];
    mju_rotVecQuat(at, m->jnt_pos + 3 * j, mech_cad_quat[k].data());
    mju_rotVecQuat(axis, m->jnt_axis + 3 * j, mech_cad_quat[k].data());
    data << (i ? "," : "") << "{\"body\":\"" << mech_name[k] << "\",\"at\":[";
    for (int c = 0; c < 3; c++) data << (c ? "," : "") << fmt3(at[c] + mech_cad_pos[k][c]);
    data << "],\"axis\":[";
    for (int c = 0; c < 3; c++) data << (c ? "," : "") << fmt4(axis[c]);
    data << "]}";
  }
  data << "],\"anyRobot\":" << (any_robot ? "true" : "false") << ",\"movable\":[";
  for (size_t i = 0; i < toggles.size(); i++) data << (i ? "," : "") << "\"" << toggles[i].name << "\"";
  data << "],\"toggles\":" << toggle_json.str() << ",\"believes\":" << (belief.x ? "true" : "false") << ",\"robotKg\":" << fmt3(m->body_subtreemass[robot_body]);
  if (!any_robot) data << ",\"flapSweep\":\"" << (flaps_sweep_down ? "down" : "up") << "\",\"clawDrag\":" << fmt3(CLAW_DRAG / NM)
       << ",\"pawlDeg\":" << fmt(PAWL_DEG) << ",\"flapPark\":" << fmt(FLAP_PARK_DEG) << ",\"flapStiff\":" << fmt4(FLAP_STIFF / NM);
  data << ",\"beamHalf\":" << fmt(BEAM_HALF_DEG);
  data << ",\"shapes\":" << readFile(fieldFile("shapes.json")) << ",\"samples\":[";
  // The replay ends with the period. What the pieces do after the buzzer (the settling the score waits for, <SC1>)
  // is kept for REPLAY_TAIL_S at most, with the viewer's clock stopped at the buzzer, and then the last sample
  // of all, so the last picture is always what was scored.
  const double REPLAY_TAIL_S = 1.0;
  double tail_from = period_ended_ms >= 0 ? period_ended_ms / 1000.0 + REPLAY_TAIL_S : 1e18, last_t = 0;
  for (size_t i = 0; i < samples.size(); i++) {
    const Sample& s = samples[i];
    bool last = i + 1 == samples.size();
    if (s.t > tail_from + 1e-6 && !last) continue;
    double shown_t = last && s.t > tail_from + 1e-6 ? last_t + 0.01 : s.t;
    last_t = shown_t;
    data << (i ? "," : "") << "[" << fmt(shown_t);
    for (int k = 0; k < 3; k++) data << "," << fmt3(s.robot[k]);
    for (int k = 3; k < 7; k++) data << "," << fmt4(s.robot[k]);
    data << "," << fmt3(s.lift) << "," << fmt(s.open) << "," << s.held << "," << fmt(s.bx) << "," << fmt(s.by) << "," << fmt(s.bh)
         << "," << (s.moving ? 1 : 0) << "," << (s.mcl ? 1 : 0) << "," << fmt(s.mx) << "," << fmt(s.my) << ",[" << s.moved << "],[";
    for (size_t k = 0; k < s.mech.size(); k++) data << (k ? "," : "") << (k % 7 < 3 ? fmt3(s.mech[k]) : fmt4(s.mech[k]));
    data << "],[";
    for (size_t k = 0; k < s.ch.size(); k++) data << (k ? "," : "") << fmt3(s.ch[k]);
    data << "],[" << s.mov << "],[" << s.beams << "]]";
  }
  // The route as planned (sim/plan.h), in the field's coordinates as RW's position is: [time s, x, y, 1 if it starts]
  data << "],\"plan\":[";
  {
    rwsim::Plan& plan = rwsim::plan();
    std::lock_guard<std::mutex> g(plan.lock);
    double turn = frame_turn_deg * PI / 180.0;
    for (size_t i = 0; i < plan.points.size(); i++) {
      const rwsim::PlanPoint& q = plan.points[i];
      data << (i ? "," : "") << "[" << fmt(q.t_ms / 1000.0) << "," << fmt3(frame_x + q.x * std::cos(turn) + q.y * std::sin(turn))
           << "," << fmt3(frame_y - q.x * std::sin(turn) + q.y * std::cos(turn)) << "," << (q.start ? 1 : 0) << "]";
    }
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
    // The CAD robot and field for the replay, next to it (a page opened from a file can load a script beside it),
    // named by their contents so a replay keeps drawing what it was run with after they are rebuilt
    for (const std::string part : {"robot", "field"}) {
      std::string mesh = readFile(part == "field" ? fieldFile("field-render.js") : model_dir + "/" + part + "-render.js");
      if (mesh.empty()) continue;
      uint64_t h = 1469598103934665603ull;  // FNV-1a
      for (unsigned char c : mesh) h = (h ^ c) * 1099511628211ull;
      char name[40];
      std::snprintf(name, sizeof name, "%s-mesh-%08llx.js", part.c_str(), (unsigned long long)(h & 0xffffffffull));
      size_t slash = output_path.find_last_of('/');
      std::string mesh_path = (slash == std::string::npos ? std::string("") : output_path.substr(0, slash + 1)) + name;
      if (readFile(mesh_path).size() != mesh.size()) {
        std::ofstream mesh_out(mesh_path, std::ios::binary);
        mesh_out << mesh;
      }
      std::string tag = "<script src=\"" + part + "-mesh.js\">";
      size_t at = html.find(tag);
      if (at != std::string::npos) html.replace(at, tag.size(), std::string("<script src=\"") + name + "\">");
    }
    std::ofstream out(output_path);
    if (out) { out << html; wrote = true; }
  }

  // The same results for scripts (sim3d/run-all.sh): <replay>.json
  {
    std::string json_path = output_path;
    size_t dot = json_path.rfind(".html");
    json_path = (dot == std::string::npos ? json_path : json_path.substr(0, dot)) + ".json";
    std::ofstream js(json_path);
    auto quoted = [](const std::string& text) {
      std::string q = "\"";
      for (char c : text) { if (c == '"' || c == '\\') q += '\\'; q += c; }
      return q + "\"";
    };
    js << "{\"name\":" << quoted(run_name) << ",\"reason\":" << quoted(reason) << ",\"seconds\":" << fmt(duration)
       << ",\"maxError\":" << fmt(max_error) << ",\"maxErrorAt\":" << fmt(max_error_t) << ",\"endError\":" << fmt(end_error)
       << ",\"codeStart\":" << (code_start_known ? "[" + fmt(code_start_x) + "," + fmt(code_start_y) + "," + fmt(code_start_h) + "]" : std::string("null"))
       << ",\"endHeadingError\":" << fmt(end_heading_error) << ",\"liftSag\":" << fmt(lift_sag_most)
       << ",\"holding\":" << quoted(claw.held >= 0 ? describe(pieces[claw.held]) : "") << ",\"goals\":" << score_json.str()
       << ",\"toggles\":" << toggle_json.str() << (skills_run ? ",\"skillsScore\":" + std::to_string(skills_points) + ",\"skillsScoreShown\":" + std::to_string(skills_shown_points) + ",\"pinsOnGoals\":" + std::to_string(pins_on_goals) : std::string()) << ",\"events\":[";
    for (size_t i = 0; i < events.size(); i++) js << (i ? "," : "") << quoted(events[i]);
    js << "],\"settings\":{";
    const char* comma = "";
    for (auto& e : settings_used) { char v[32]; std::snprintf(v, sizeof v, "%.6g", e.second); js << comma << quoted(e.first) << ":" << v; comma = ","; }
    js << "},\"replay\":" << quoted(wrote ? output_path : "") << "}\n";
  }

  // SIM3D_SAMPLES: the run as numbers, for sim3d/tools/study.py
  if (const char* path = std::getenv("SIM3D_SAMPLES")) {
    std::ofstream out(path);
    out << "t,x,y,heading,code_x,code_y,code_heading,lift,held\n";
    for (const Sample& s : samples)
      out << fmt4(s.t) << "," << fmt3(s.robot[0]) << "," << fmt3(s.robot[1]) << ","
          << fmt3(-2 * std::atan2(s.robot[6], s.robot[3]) * 180 / PI) << "," << fmt3(s.bx) << "," << fmt3(s.by) << "," << fmt3(s.bh) << "," << fmt3(s.lift)
          << "," << (s.held >= 0 ? pieces[s.held].name : std::string()) << "\n";
  }

  std::printf("\n%s after %.2f s (%s), 3D simulator\n", run_name.c_str(), duration, reason.c_str());
  if (!samples.empty()) {
    const Sample& last = samples[at_end];
    std::printf("  Robot ended at     x %7.2f  y %7.2f  heading %7.2f  (field coordinates)\n", last.robot[0], last.robot[1], end_heading);
    if (belief.x) std::printf("  RW thought it was  x %7.2f  y %7.2f  heading %7.2f  (off by %.2f in, %.2f deg)\n", last.bx, last.by, last.bh, end_error, end_heading_error);
    if (period_ended_ms >= 0) {
      const Sample& rest = samples.back();
      std::string after = rest_after_ms < GRACE_MS ? "everything had come to rest " + fmt(rest_after_ms / 1000) + " s later"
                                                   : "5 s later " + (still_moving.empty() ? std::string("something") : still_moving) + " was still moving";
      std::printf("  Those are at the end of the period. The motors were cut there; %s, with the robot at x %.2f  y %.2f. The score below is taken then (game manual <SC1>)\n",
                  after.c_str(), rest.robot[0], rest.robot[1]);
    }
    if (code_start_known)
      std::printf("  The auton's own start (RW's pose as it began): %.2f,%.2f,%.2f\n", noNegZero(code_start_x),
                  noNegZero(code_start_y), noNegZero(code_start_h));
    if (belief.x) std::printf("  Largest position error during the run: %.2f in at %.2f s\n", max_error, max_error_t);
  }
  std::printf(any_robot ? "  What happened (pieces and toggles):\n" : "  What happened (claw and toggle):\n");
  if (events.empty()) std::printf("    nothing\n");
  for (const std::string& e : events) std::printf("    %s\n", e.c_str());
  if (claw.held >= 0) std::printf("    still holding %s\n", describe(pieces[claw.held]).c_str());
  if (lift_sag_most > 0.1)
    std::printf("  The lift sank up to %.2f in (at %.2f s) while the code sent its motors 0 V (SIM3D_LIFT_IDLE: sim3d/README.md)\n", lift_sag_most, lift_sag_at / 1000);
  std::printf("  On the goals at the end:\n%s", score.c_str());
  std::printf("%s", toggle_text.str().c_str());
  if (!skills_run && !any_robot && (run_name.rfind("Red", 0) == 0 || run_name.rfind("Blue", 0) == 0))
    std::printf("%s", awpReport(run_name.rfind("Red", 0) == 0 ? "red" : "blue").c_str());
  if (skills_run) {
    std::printf("  Skills: %zu pins on goals; match loads brought to the loader: %zu of %zu\n", pins_on_goals, next_match_load, match_loads.size());
    std::printf("    Skills score (game manual v2.2 <RSC3>; only the pin halves that show count, <SC3>): %d\n%s", skills_shown_points, skills_shown_text.c_str());
    std::printf("    Not the score: every half of every pin on a goal, hidden ones too, would come to %d\n", skills_points);
  }
  std::string sideways = side_model_2d ? std::string("sideways the 2D simulator's skid") : fmt(SIDE_GRIP) + (side_model_wheels ? " sideways at each wheel" : " sideways");
  if (any_robot)
    std::printf("  ESTIMATES used: %sgrip %.2f forward and %s, frictions as V4's (sim3d/README.md)\n",
                any_string >= 0 ? ("lift " + fmt4(LIFT_IN_PER_DEG) + " in per motor degree, ").c_str() : "", GRIP, sideways.c_str());
  else std::printf("  ESTIMATES used: lift %.4f in/deg, grip %.2f forward and %s, flaps sweep %s from %.0f deg and bend %.3f N m/rad, claw drag %.3f N m (sim3d/README.md)\n",
              LIFT_IN_PER_DEG, GRIP, sideways.c_str(), flaps_sweep_down ? "down" : "up", FLAP_PARK_DEG, FLAP_STIFF / NM, CLAW_DRAG / NM);
  if (wrote) std::printf("  Replay: %s\n", output_path.c_str());
  else std::printf("  Could not write the replay (viewer %s, output %s; three.js from sh sim3d/setup.sh)\n", viewer_path.c_str(), output_path.c_str());
  std::fflush(stdout);
  std::_Exit(0);
}

}  // namespace rwsim

