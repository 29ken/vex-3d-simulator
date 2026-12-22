// Checks the 3D simulator's mechanisms on their own, without the robot's code: drives the lift, ratchet and claw
// motors with fixed voltages and prints what the lift, ratchet, flaps, claw and the field's toggle do.
// Build and run: sh sim3d/tools/mechtest.sh [flip|lift|claw|all] [replay name]
// It includes the engine itself, to read its state directly. MECHTEST_EVERY=10 prints the flip every 10 ms (default
// 100); MECHTEST_CONTACTS=1 also lists the flaps' contacts. For the flip, MECHTEST_ALONG=6.78 stands the robot that
// far along the wall from the toggle's middle (default 4.86, as the autons), and MECHTEST_PRESS=0 leaves out the 4 V that
// hold its back on the wall. The simulator's SIM3D_* options apply (sim3d/README.md).
#include "../engine3d.cpp"

#include <cstdio>
#include <string>

using namespace rwsim;

namespace {
std::vector<int32_t> LIFT, LEFT = {20, 21, 22}, RIGHT = {23, 24, 25};
int32_t CLAW = -1, RATCHET = -1;

void volts(const std::vector<int32_t>& ports, double v) { for (int32_t p : ports) motorVoltage(p, v); }
void volts(int32_t port, double v) { motorVoltage(port, v); }
double deg(double rad) { return rad * 180 / PI; }

void status(const char* what) {
  std::printf("%-34s t %5.2f  lift %5.2f in  winch %6.0f deg  ratchet axle %6.0f deg (pawl seat %5.0f past the winch)  flaps %6.1f deg  string %6.3f\n", what,
              now_ms / 1000, liftHeight(), deg(qpos(j_winch)), deg(axleAngle()), deg(pawlSeat()),
              deg(qpos(j_flaps)), d->ten_length[t_string]);
  std::printf("%-34s          arms %5.1f %5.1f deg  rollers %7.0f %7.0f deg  claw %5.0f rpm %5.0f mA  lift %5.0f rpm %5.0f mA  ratchet %5.0f rpm %5.0f mA\n", "",
              deg(armOpen(0)), deg(armOpen(1)), deg(qpos(j_roller_l)), deg(qpos(j_roller_r)), motors()[CLAW].rpm, motors()[CLAW].current_ma,
              motors()[LIFT[0]].rpm, motors()[LIFT[0]].current_ma, motors()[RATCHET].rpm, motors()[RATCHET].current_ma);
  // MECHTEST_CONTACTS=1: what the preload touches (where, in the robot's frame, and the friction used)
  if (std::getenv("MECHTEST_CONTACTS") && preload_index >= 0) {
    int pb = pieces[preload_index].body;
    double at[3];
    toRobot(d->xpos + 3 * pb, at);
    std::printf("%-34s          preload at %.2f %.2f %.2f:", "", at[0], at[1], at[2]);
    for (int c = 0; c < d->ncon; c++) {
      const mjContact& con = d->contact[c];
      int g = m->geom_bodyid[con.geom[0]] == pb ? con.geom[1] : (m->geom_bodyid[con.geom[1]] == pb ? con.geom[0] : -1);
      if (g < 0) continue;
      const char* gn = mj_id2name(m, mjOBJ_GEOM, g);
      double r[3];
      toRobot(con.pos, r);
      std::printf(" [%s at %.2f %.2f %.2f mu %.2f]", gn ? gn : mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[g]), r[0], r[1], r[2], con.friction[0]);
    }
    std::printf("\n");
  }
}
// How far each flap's tip is bent: the sum of its hinges
void printBends() {
  for (size_t i = 0; i < flap_joints.size(); i += flap_hinges) {
    double bend = 0;
    for (int h = 0; h < flap_hinges; h++) bend += deg(qpos(flap_joints[i + h]));
    std::printf(" %s %4.0f", mj_id2name(m, mjOBJ_JOINT, flap_joints[i]), bend);
  }
}
void flushEvents() {
  for (const std::string& e : events) std::printf("    event: %s\n", e.c_str());
  events.clear();
}
void wait(double ms) { sleepMs(ms); }

void liftTest() {
  std::printf("\n== Lift: 12 V up for 0.6 s, the ratchet coasting ==\n");
  status("start");
  volts(LIFT, 12);
  for (int i = 0; i < 3; i++) { wait(200); status("lift motors 12 V"); }
  std::printf("\n== 0 V for 1 s (the motors brake; the lift sinks and drags the ratchet axle and the flaps) ==\n");
  volts(LIFT, 0);
  for (int i = 0; i < 2; i++) { wait(500); status("lift motors 0 V"); }
  std::printf("\n== 12 V up with the ratchet motor helping (12 V forward) for 0.4 s ==\n");
  volts(LIFT, 12);
  volts(RATCHET, 12);
  for (int i = 0; i < 2; i++) { wait(200); status("lift 12 V + ratchet 12 V"); }
  std::printf("\n== HOLD for 1 s ==\n");
  for (int32_t p : LIFT) motorStop(p, 2);
  volts(RATCHET, 0);
  wait(1000);
  status("lift HOLD");
  std::printf("\n== Down: -6 V for 0.6 s, then 0 V ==\n");
  volts(LIFT, -6);
  for (int i = 0; i < 3; i++) { wait(200); status("lift -6 V"); }
  volts(LIFT, 0);
  wait(500);
  status("lift 0 V");
  flushEvents();
}

void flipTest() {
  std::printf("\n== Flip: pressed back onto the wall at 4 V (as moves.cpp's TOGGLE_PRESS_VOLTS), ratchet motor -12 V until the flaps\n"
              "   have turned 180 deg, then 0 V (the lift at HOLD) ==\n");
  for (int32_t p : LIFT) motorStop(p, 2);
  double press = envOr("MECHTEST_PRESS", 4);  // volts that hold the robot's back on the wall (0: just standing there)
  volts(LEFT, -press);
  volts(RIGHT, -press);
  wait(40);
  status("start");
  std::printf("  robot at %.3f %.3f %.3f; toggle_nx body at %.3f %.3f %.3f\n", d->xpos[3 * robot_body], d->xpos[3 * robot_body + 1],
              d->xpos[3 * robot_body + 2], d->xpos[3 * mj_name2id(m, mjOBJ_BODY, "toggle_nx")], d->xpos[3 * mj_name2id(m, mjOBJ_BODY, "toggle_nx") + 1],
              d->xpos[3 * mj_name2id(m, mjOBJ_BODY, "toggle_nx") + 2]);
  double start = qpos(j_flaps);
  volts(RATCHET, -12);
  double began = now_ms;
  while (std::fabs(qpos(j_flaps) - start) < PI && now_ms - began < 3000) {
    wait(10);
    if (std::fmod(now_ms - began, envOr("MECHTEST_EVERY", 100)) < 5) {
      status("ratchet -12 V");
      std::printf("%-34s          bends", "");
      printBends();
      if (std::getenv("MECHTEST_CONTACTS"))
        for (int i = 0; i < d->ncon; i++) {
          const mjContact& c = d->contact[i];
          const char* n1 = mj_id2name(m, mjOBJ_GEOM, c.geom[0]);
          const char* n2 = mj_id2name(m, mjOBJ_GEOM, c.geom[1]);
          std::string a = n1 ? n1 : "?", b = n2 ? n2 : "?";
          if (a.find("flap") != std::string::npos || b.find("flap") != std::string::npos)
            std::printf("\n      contact %s / %s %.3f", a.c_str(), b.c_str(), c.dist);
        }
      for (Toggle& t : toggles)
        if (t.name == "toggle_nx")
          std::printf("   toggle_nx turned %.1f deg, lifted %.3f in%s", deg(qpos(t.turn_jnt)), qpos(t.lift_jnt),
                      d->tree_asleep[m->body_treeid[t.body]] >= 0 ? " (asleep)" : "");
      std::printf("\n");
    }
  }
  volts(RATCHET, 0);
  wait(300);
  volts(LEFT, 0);
  volts(RIGHT, 0);
  wait(1200);
  status("after");
  std::printf("  flaps' bend (deg):");
  printBends();
  std::printf("\n");
  for (Toggle& t : toggles)
    if (!t.faces.empty())
      std::printf("  toggle %s (%s): %s on top, turned %.1f deg, lifted %.3f in, seated %d\n", t.name.c_str(), t.wall.c_str(), toggleColourUp(t).c_str(),
                  t.turn_jnt >= 0 ? deg(qpos(t.turn_jnt)) : 0.0, t.lift_jnt >= 0 ? qpos(t.lift_jnt) : 0.0, toggleSeated(t) ? 1 : 0);
  for (int i = 0; i < d->ncon; i++) {  // what still touches it
    const mjContact& c = d->contact[i];
    std::string g[2];
    bool bar = false;
    for (int k = 0; k < 2; k++) {
      const char* gn = mj_id2name(m, mjOBJ_GEOM, c.geom[k]);
      const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[c.geom[k]]);
      g[k] = std::string(bn ? bn : "?") + ":" + (gn ? gn : "?");
      if (bn && std::string(bn) == "toggle_nx") bar = true;
    }
    if (bar) std::printf("    touching: %s / %s, %.3f in\n", g[0].c_str(), g[1].c_str(), c.dist);
  }
  flushEvents();
}

void clawTest() {
  std::printf("\n== Claw: the preload in it; pull in at 12 V (the arms swing shut, the rollers pull it back, the motor stalls) ==\n");
  status("start");
  volts(CLAW, 12);
  for (int i = 0; i < 5; i++) { wait(100); status("claw 12 V"); }
  volts(CLAW, 30 / 127.0 * 12);
  wait(200);
  status("claw grip power 30");
  flushEvents();
  std::printf("\n== Lift it 3 in with the grip on, then drive forward and stop hard ==\n");
  volts(LIFT, 12);
  while (liftHeight() < 3 && now_ms < 60000) wait(10);
  for (int32_t p : LIFT) motorStop(p, 2);
  status("lifted");
  volts(LEFT, 12);
  volts(RIGHT, 12);
  if (std::getenv("MECHTEST_CONTACTS"))
    for (int i = 0; i < 10; i++) { wait(50); status("driving 12 V"); }
  else
    wait(500);
  volts(LEFT, -12);
  volts(RIGHT, -12);
  wait(250);
  volts(LEFT, 0);
  volts(RIGHT, 0);
  wait(500);
  status("after driving");
  flushEvents();
  std::printf("\n== Open: -12 V until the arms stop, then -12 power to hold them ==\n");
  volts(CLAW, -12);
  for (int i = 0; i < 6; i++) { wait(100); status("claw -12 V"); }
  volts(CLAW, -12 / 127.0 * 12);
  wait(500);
  status("claw open hold");
  flushEvents();
}
}  // namespace

int main(int argc, char** argv) {
  std::string which = argc > 1 ? argv[1] : "all";
  if (LIFT_LEFT) LIFT.push_back(std::abs(LIFT_LEFT) - 1);
  if (LIFT_RIGHT) LIFT.push_back(std::abs(LIFT_RIGHT) - 1);
  CLAW = std::abs(CLAW_MOTOR) - 1;
  RATCHET = std::abs(RATCHET_MOTOR) - 1;
  adoptMainThread();
  RobotSetup robot_setup;
  robot_setup.left_ports = LEFT;
  robot_setup.right_ports = RIGHT;
  robot_setup.inches_per_motor_rev = 2 * PI * 1.375 * 0.75;
  for (int32_t p : LEFT) motorRegister(p, 600);
  for (int32_t p : RIGHT) motorRegister(p, 600);
  for (int32_t p : LIFT) motorRegister(p, 200);
  motorRegister(CLAW, 200);
  motorRegister(RATCHET, 200);
  WorldSetup world_setup;
  // Red Left's start: the robot's back on the -x wall at its toggle
  world_setup.start_x = -62.61;
  // MECHTEST_ALONG: how far along the wall the robot's middle is from the toggle's (the autons start at 4.86)
  world_setup.start_y = -envOr("MECHTEST_ALONG", 4.86);
  world_setup.start_heading_deg = 90;
  world_setup.realistic = false;
  world_setup.time_limit_s = 1000;
  BeliefSource belief;
  setup(robot_setup, world_setup, belief);
  for (int32_t p : LIFT) motorSetStopping(p, 2);
  std::printf("Robot mass %.2f kg; lift %.4f in/deg; flaps sweep %s, parked at %.0f deg; claw drag %.3f N m; arms open to %.0f deg\n",
              m->body_subtreemass[robot_body], LIFT_IN_PER_DEG, flaps_sweep_down ? "down" : "up", FLAP_PARK_DEG, CLAW_DRAG / NM, deg(claw_open_range));
  // A replay of the test, if named: sim3d/out/<name>.html
  if (argc > 2) startRecording(argv[2], "sim3d/viewer3d.html", std::string("sim3d/out/") + argv[2] + ".html");
  if (which == "flip" || which == "all") flipTest();
  if (which == "lift" || which == "all") liftTest();
  if (which == "claw" || which == "all") clawTest();
  std::fflush(stdout);
  if (argc > 2) finishRun("test done");
  std::_Exit(0);
}
