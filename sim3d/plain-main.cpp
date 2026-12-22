// Runs a PROS project that doesn't use RW-Template in the 3D simulator: initialize(), competition_initialize(), then
// autonomous(), on a robot built from its CAD (sim3d/tools/run_any.py builds this instead of sim/sim-main.cpp when the
// project has no include/rw). There is no position to show from the code, since each library keeps its own.
#include "main.h"
#include "sim-engine.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
  rwsim::adoptMainThread();
  rwsim::RobotSetup robot;  // the drive's ports come from the wiring (sim3d/tools/wire.py)
  rwsim::WorldSetup world;
  std::string output = "sim3d/out/autonomous.html", viewer = "sim/viewer.html";
  bool ports = false;
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (arg == "--ports") ports = true;
    else if (arg == "--list") { std::printf("No list of autons here: autonomous() decides what runs.\n"); return 0; }
    else if (arg == "--start") {
      if (std::sscanf(next(), "%lf,%lf,%lf", &world.start_x, &world.start_y, &world.start_heading_deg) != 3) { std::fprintf(stderr, "--start needs X,Y,HEADING\n"); return 1; }
    }
    else if (arg == "--time") world.time_limit_s = std::atof(next());
    else if (arg == "--ideal") world.realistic = false;
    else if (arg == "--seed") world.seed = (unsigned)std::atoi(next());
    else if (arg == "--out") output = next();
    else if (arg == "--viewer") viewer = next();
  }
  static double x = 0, y = 0;
  rwsim::BeliefSource belief;
  belief.x = &x;
  belief.y = &y;
  rwsim::setup(robot, world, belief);
  initialize();
  if (ports) {
    std::printf("PORTS {\"motors\":[");
    bool first = true;
    for (auto& e : rwsim::motorsMade()) {
      std::printf("%s{\"port\":%d,\"reversed\":%s,\"rpm\":%.0f}", first ? "" : ",", (int)e.first + 1, e.second.reversed ? "true" : "false", e.second.rpm);
      first = false;
    }
    std::printf("],\"left\":[],\"right\":[],\"sensors\":[],\"track\":0,\"inches_per_turn\":0,\"autons\":[]}\n");
    std::fflush(stdout);
    std::_Exit(0);
  }
  competition_initialize();
  rwsim::startRecording("autonomous", viewer, output);
  rwsim::setCompetition(true, true);
  autonomous();
  pros::delay(1000);
  rwsim::finishRun("auton finished");
}
