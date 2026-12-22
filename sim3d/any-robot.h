// Any robot's mechanisms, for sim3d/engine3d.cpp (which includes this inside its own namespace). Used when the
// model folder has a mechanisms.txt (sim3d/tools/build_any.py writes it from the robot's CAD); V4's hand-made model
// has none and doesn't use any of this.
//
// What it does differently from V4's: every number comes from the CAD instead of being written here. Each side can
// have several gear trains, each with its own wheels and motors, 11 W or 5.5 W, at their own ratios. Every other
// motor turns a joint of the model, and any gears, chains, linkages, strings and ratchets are couplings in the model.
// wiring.txt says which code port is on which motor, and which way round (sim3d/tools/wire.py).

struct AnyMotor {
  std::string id;
  double watts = 11;
  double turns = 1;            // motor turns per turn of the train, or per radian of the joint (+ = the motor's own +)
  int train = -1, joint = -1;
  int32_t port = -1;           // the code's (from 0), or -1: nothing in the code runs it
  double sign = 1;             // -1: the code's + is the motor's -
  double zero = 0;             // where its joint was when the program started: its encoder's 0
};
struct AnyWheel { int geom; double radius; bool full; double load = 0; };
struct AnyTrain {
  std::string name;
  int side = 0;
  double inertia = 0.1, w = 0, angle = 0;
  std::vector<AnyWheel> wheels;
  std::vector<int> motors;
};
struct AnyTerm { int joint = -1, train = -1; double coef = 1; };
struct AnyChannel { std::string name; std::vector<AnyTerm> terms; };
struct AnyRatchet { int tendon; double tooth; };
struct AnyOneWay { int joint; double sign; };
struct AnyFollow { int joint; std::vector<AnyTerm> terms; };
struct AnySensor { double p[3]; int body; };

bool any_robot = false;
std::vector<AnyMotor> any_motors;
std::vector<AnyTrain> any_trains;
std::vector<AnyChannel> any_channels;
std::vector<AnyRatchet> any_ratchets;
std::vector<AnyOneWay> any_oneways;
std::vector<AnyFollow> any_follows;
std::vector<AnySensor> any_sensors;
std::vector<int> any_lift, any_arms;
std::vector<int> any_shown;            // the joints the replay gives the angle or height of
std::map<int, int> any_actuator;       // joint -> its actuator
int any_string = -1, any_winch = -1;
std::map<int32_t, int> any_sensor_of;  // distance sensor port -> which of the CAD's it is

double anyValue(const std::vector<AnyTerm>& terms) {
  double v = 0;
  for (const AnyTerm& t : terms) v += t.coef * (t.joint >= 0 ? qpos(t.joint) : any_trains[t.train].angle);
  return v;
}
bool anyDrives(int32_t port) {
  for (const AnyMotor& a : any_motors) if (a.port == port) return true;
  return false;
}

void loadMechanisms(const std::string& path) {
  auto fail = [&](const std::string& why) {
    std::fprintf(stderr, "%s: %s\n", path.c_str(), why.c_str());
    std::_Exit(1);
  };
  auto joint = [&](const std::string& name) {
    int id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (id < 0) fail("the 3D model has no joint " + name);
    return id;
  };
  auto train = [&](const std::string& name) {
    for (size_t i = 0; i < any_trains.size(); i++) if (any_trains[i].name == name) return (int)i;
    fail("no train " + name);
    return -1;
  };
  auto terms = [&](std::istringstream& in) {
    std::vector<AnyTerm> out;
    std::string name;
    double coef;
    while (in >> name >> coef) {
      AnyTerm t;
      t.coef = coef;
      if (name.rfind("train:", 0) == 0) t.train = train(name.substr(6));
      else t.joint = joint(name);
      out.push_back(t);
    }
    return out;
  };
  std::ifstream list(path);
  std::string line;
  while (std::getline(list, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream in(line);
    std::string what, name, on, kind;
    in >> what >> name;
    if (what == "train") {
      AnyTrain t;
      t.name = name;
      in >> on >> t.inertia;
      t.side = on == "right";
      any_trains.push_back(t);
    } else if (what == "wheel") {
      AnyWheel w;
      in >> on >> w.radius >> kind;
      w.geom = mj_name2id(m, mjOBJ_GEOM, name.c_str());
      if (w.geom < 0) fail("the 3D model has no wheel " + name);
      w.full = kind == "full";
      any_trains[train(on)].wheels.push_back(w);
    } else if (what == "motor") {
      AnyMotor a;
      a.id = name;
      in >> a.watts >> kind >> on >> a.turns;
      if (kind == "drive") { a.train = train(on); any_trains[a.train].motors.push_back((int)any_motors.size()); }
      else {
        a.joint = joint(on);
        int act = mj_name2id(m, mjOBJ_ACTUATOR, ("act_" + on).c_str());
        if (act < 0) fail("the 3D model has no actuator act_" + on);
        any_actuator[a.joint] = act;
      }
      any_motors.push_back(a);
    } else if (what == "channel") {
      any_channels.push_back({name, terms(in)});
    } else if (what == "ratchet") {
      double clicks = 12;
      in >> clicks;
      int t = mj_name2id(m, mjOBJ_TENDON, name.c_str());
      if (t < 0) fail("the 3D model has no tendon " + name);
      any_ratchets.push_back({t, 2 * PI / clicks});
    } else if (what == "lift") {
      any_lift.push_back(joint(name));
    } else if (what == "string") {
      in >> on;
      any_string = mj_name2id(m, mjOBJ_TENDON, name.c_str());
      any_winch = joint(on);
    } else if (what == "arm") {
      in >> on;
      any_arms.push_back(joint(on));
    } else if (what == "start") {
      double v = 0;
      in >> v;
      d->qpos[m->jnt_qposadr[joint(name)]] = v;
    } else if (what == "oneway") {
      double sign = 1;
      in >> sign;
      any_oneways.push_back({joint(name), sign});
    } else if (what == "follow") {
      any_follows.push_back({joint(name), terms(in)});
    } else if (what == "sensor") {
      AnySensor s;
      s.p[0] = std::atof(name.c_str());
      in >> s.p[1] >> s.p[2] >> on;
      s.body = mj_name2id(m, mjOBJ_BODY, on.c_str());
      if (s.body >= 0) any_sensors.push_back(s);
    } else {
      fail("a line this engine doesn't know: " + line);
    }
  }
  for (int j : any_arms) any_shown.push_back(j);
  for (auto& a : any_actuator) if (std::find(any_arms.begin(), any_arms.end(), a.first) == any_arms.end()) any_shown.push_back(a.first);
  any_robot = true;
}

// Which code port turns which motor: SIM3D_WIRING, or wiring.txt beside the model ("port MOTOR PORT SIGN" lines)
void loadWiring(const std::string& fallback) {
  const char* env = std::getenv("SIM3D_WIRING");
  std::ifstream list(env && *env ? std::string(env) : fallback);
  std::string line;
  while (std::getline(list, line)) {
    std::istringstream in(line);
    std::string what, id;
    int port = 0;
    double sign = 1;
    if (!(in >> what >> id >> port >> sign) || what != "port") continue;
    for (AnyMotor& a : any_motors) if (a.id == id && port) { a.port = std::abs(port) - 1; a.sign = sign < 0 ? -1 : 1; }
  }
}

// A motor as it really is. The V5 firmware counts a 5.5 W motor as if it had the cartridge the code names, though it
// always turns at 200 rpm: its readings are that much bigger, and its speeds are fractions of its own 200
MotorState realMotor(const AnyMotor& a, const MotorState& s, double& scale) {
  MotorState use = s;
  scale = 1;
  if (a.watts < 8) {
    scale = s.free_rpm / 200;
    use.free_rpm = 200;
    use.hold_deg = s.hold_deg / scale;
  }
  return use;
}

void stepDriveAny(double dt) {
  std::map<int, AnyWheel*> by_geom;
  for (AnyTrain& t : any_trains) for (AnyWheel& w : t.wheels) { w.load = 0; by_geom[w.geom] = &w; }
  for (int i = 0; i < d->ncon; i++) {
    for (int k = 0; k < 2; k++) {
      auto it = by_geom.find(d->contact[i].geom[k]);
      if (it == by_geom.end()) continue;
      mjtNum f[6];
      mj_contactForce(m, d, i, f);
      it->second->load += std::fabs(f[0]);
    }
  }
  const mjtNum* R = d->xmat + 9 * robot_body;
  double fwd[2] = {R[1], R[4]}, right[2] = {R[0], R[3]};
  double nf = std::hypot(fwd[0], fwd[1]), nr = std::hypot(right[0], right[1]);
  for (int i = 0; i < 2; i++) { fwd[i] /= nf; right[i] /= nr; }
  mjtNum* xfrc = d->xfrc_applied + 6 * robot_body;
  for (int i = 0; i < 6; i++) xfrc[i] = 0;
  const mjtNum* com = d->xipos + 3 * robot_body;
  for (AnyTrain& t : any_trains) {
    double tau = 0, dtau = 0, fric = 0, inertia = t.inertia;
    for (int n : t.motors) {
      const AnyMotor& a = any_motors[n];
      double k = a.sign * a.turns, stall, scale, slope = 0;
      if (a.port < 0) {                              // plugged into nothing: its gears still drag
        fric += (a.watts < 8 ? STALL_55W_200RPM : STALL_11W_100RPM / 2) * DRIVE_FRICTION_V / 12.0 * std::fabs(k);
        continue;
      }
      MotorState& ms = motors()[a.port];
      MotorState use = realMotor(a, ms, scale);
      stall = stallTorque(use, a.watts < 8);
      tau += k * motorTorque(use, stall, t.w * k, t.angle * k * 180 / PI, slope, a.watts < 8 ? STALL_MA_55W : STALL_MA_11W);
      ms.current_ma = use.current_ma;
      dtau += slope * k * k;
      fric += stall * DRIVE_FRICTION_V / 12.0 * std::fabs(k);
      double cartridge = a.watts < 8 ? 18 : 3600 / std::max(use.free_rpm, 1.0);
      inertia += (a.watts < 8 ? 1e-6 : 2e-6) * NM * cartridge * cartridge * k * k;  // its rotor (ESTIMATE, build-robot.py)
    }
    size_t n = t.wheels.size();
    std::vector<double> F(n), k(n);
    double sum_rF = 0, sum_rrk = 0;
    for (size_t j = 0; j < n; j++) {
      AnyWheel& w = t.wheels[j];
      mjtNum vel[6];
      mj_objectVelocity(m, d, mjOBJ_GEOM, w.geom, vel, 0);
      double x = (t.w * w.radius - (vel[3] * fwd[0] + vel[4] * fwd[1])) / SLIP_SPEED, th = std::tanh(x);
      F[j] = GRIP * w.load * th;
      k[j] = GRIP * w.load / SLIP_SPEED * (1 - th * th);
      sum_rF += w.radius * F[j];
      sum_rrk += w.radius * w.radius * k[j];
    }
    double net = tau - sum_rF, denom = inertia + dt * (sum_rrk - dtau), w_new;
    if (std::fabs(t.w) < 1e-3 && std::fabs(net) <= fric) {
      w_new = 0;
    } else {
      double dir = std::fabs(t.w) >= 1e-3 ? (t.w > 0 ? 1 : -1) : (net > 0 ? 1 : -1);
      w_new = t.w + dt * (net - dir * fric) / denom;
      if (t.w != 0 && (w_new > 0) != (t.w > 0) && std::fabs(net) <= fric) w_new = 0;
    }
    for (size_t j = 0; j < n; j++) {
      AnyWheel& w = t.wheels[j];
      double push = F[j] + k[j] * w.radius * (w_new - t.w);
      mjtNum vel[6];
      mj_objectVelocity(m, d, mjOBJ_GEOM, w.geom, vel, 0);
      double vside = vel[3] * right[0] + vel[4] * right[1];
      // A traction wheel grips sideways at its own contact; omni wheels' drag goes to stepSide() unless SIM3D_SIDE_MODEL=wheels
      double Fs = 0;
      if (w.full) Fs = -GRIP * w.load * std::tanh(vside / SLIP_SPEED);
      else if (side_model_wheels) Fs = -SIDE_GRIP * w.load * std::tanh(vside / SLIP_SPEED);
      else {
        omni_geoms.push_back(w.geom);
        omni_load += w.load;
      }
      double f[2] = {push * fwd[0] + Fs * right[0], push * fwd[1] + Fs * right[1]};
      const mjtNum* p = d->geom_xpos + 3 * w.geom;
      double r[3] = {p[0] - com[0], p[1] - com[1], p[2] - w.radius - com[2]};
      xfrc[0] += f[0];
      xfrc[1] += f[1];
      xfrc[3] += -r[2] * f[1];
      xfrc[4] += r[2] * f[0];
      xfrc[5] += r[0] * f[1] - r[1] * f[0];
    }
    t.w = w_new;
    t.angle += w_new * dt;
    for (int i : t.motors) {
      const AnyMotor& a = any_motors[i];
      if (a.port < 0) continue;
      double scale;
      MotorState& ms = motors()[a.port];
      realMotor(a, ms, scale);
      ms.rpm = a.sign * a.turns * t.w * 60 / (2 * PI) * scale;
      ms.raw_deg = a.sign * a.turns * t.angle * 180 / PI * scale;
    }
  }
}

// Whether the motor on this joint turns a claw's one-way rollers (they follow it): then it has motorPush()'s claw curve
bool turnsClawRollers(int joint) {
  for (const AnyOneWay& o : any_oneways) {
    if (o.joint == joint) return true;
    for (const AnyFollow& f : any_follows)
      if (f.joint == o.joint)
        for (const AnyTerm& t : f.terms) if (t.joint == joint) return true;
  }
  return false;
}

void stepMechanismsAny() {
  for (auto& entry : any_actuator) {
    int j = entry.first, act = entry.second;
    double q = qpos(j), v = qvel(j), A = 0, B = 0, C = 0, most = 0;
    for (AnyMotor& a : any_motors) {
      if (a.joint != j || a.port < 0) continue;
      double k = a.sign * a.turns, scale;
      MotorState& ms = motors()[a.port];
      MotorState use = realMotor(a, ms, scale);
      bool lift = j == any_winch;
      if (lift && lift_idle_hold && ms.mode == 1 && ms.command == 0) { use.mode = 0; use.stop_mode = 2; }
      double stall = stallTorque(use, a.watts < 8);
      Push f = motorPush(use, stall, a.watts < 8 && turnsClawRollers(j), k * v);
      A += k * (f.a - f.b * k * a.zero); B += k * k * f.b; C += k * k * f.c; most += std::fabs(k) * stall;
      f.a -= f.b * k * a.zero;
      double force = clampTo(f.a + f.b * k * q + f.c * k * v, -stall, stall);
      double full = a.watts < 8 ? STALL_MA_55W : STALL_MA_11W;
      ms.current_ma = (use.mode == 0 && use.stop_mode == 0) ? 0 : 100 + (full - 100) * std::fabs(force) / stall;
      ms.raw_deg = k * (q - a.zero) * 180 / PI * scale;
      ms.rpm = k * v * 60 / (2 * PI) * scale;
      if (lift && ms.mode == 1 && ms.command == 0) {
        double sag = std::fabs(ms.hold_deg - ms.raw_deg) * LIFT_IN_PER_DEG;
        if ((ms.hold_deg - ms.raw_deg) * k > 0 && sag > lift_sag_most) { lift_sag_most = sag; lift_sag_at = now_ms; }
      }
    }
    m->actuator_gainprm[act * mjNGAIN] = 0;
    m->actuator_biasprm[act * mjNBIAS] = A;
    m->actuator_biasprm[act * mjNBIAS + 1] = B;
    m->actuator_biasprm[act * mjNBIAS + 2] = C;
    m->actuator_forcerange[2 * act] = -most;
    m->actuator_forcerange[2 * act + 1] = most;
    d->ctrl[act] = 0;
  }
  for (AnyRatchet& r : any_ratchets) {
    double rho = 0;
    for (int w = m->tendon_adr[r.tendon]; w < m->tendon_adr[r.tendon] + m->tendon_num[r.tendon]; w++) rho += m->wrap_prm[w] * qpos(m->wrap_objid[w]);
    double& seat = m->tendon_range[2 * r.tendon + 1];
    if (rho < seat - r.tooth) seat -= r.tooth * std::floor((seat - rho) / r.tooth);
  }
  for (AnyOneWay& o : any_oneways) {
    double q = qpos(o.joint);
    double& stop = m->jnt_range[2 * o.joint + (o.sign > 0 ? 0 : 1)];
    if (o.sign > 0) stop = std::max(stop, q - ROLLER_BACKLASH);
    else stop = std::min(stop, q + ROLLER_BACKLASH);
  }
}

// How each piece is held, as checkClaw() counts it: 3 = gripped (squeezed between two things on the robot, one of them
// moving) or carried (off the floor, resting on the robot's mechanisms); 1 = touching a mechanism; 0 = not
void anyHolds(std::vector<int>& held) {
  std::map<int, int> piece_of_body;
  for (size_t i = 0; i < pieces.size(); i++) piece_of_body[pieces[i].body] = (int)i;
  struct Touch { double n[3]; bool moving; };
  std::vector<std::vector<Touch>> on(pieces.size());
  std::vector<bool> other(pieces.size(), false);
  std::vector<double> up(pieces.size(), 0);
  for (int c = 0; c < d->ncon; c++) {
    const mjContact& con = d->contact[c];
    int b[2] = {m->geom_bodyid[con.geom[0]], m->geom_bodyid[con.geom[1]]};
    for (int k = 0; k < 2; k++) {
      auto it = piece_of_body.find(b[k]);
      if (it == piece_of_body.end()) continue;
      int with = b[1 - k];
      bool robot_part = false;
      for (int a = with; a > 0; a = m->body_parentid[a]) robot_part = robot_part || a == robot_body;
      if (!robot_part) { if (!piece_of_body.count(with)) other[it->second] = true; continue; }
      double s = k == 1 ? 1 : -1;  // the contact's normal points from geom 0 to geom 1
      mjtNum f[6];
      mj_contactForce(m, d, c, f);
      Touch t{{s * con.frame[0], s * con.frame[1], s * con.frame[2]}, with != robot_body};
      up[it->second] += t.n[2] * f[0] + s * (con.frame[5] * f[1] + con.frame[8] * f[2]);
      on[it->second].push_back(t);
    }
  }
  for (size_t i = 0; i < pieces.size(); i++) {
    held[i] = 0;
    for (const Touch& a : on[i]) if (a.moving) held[i] = 1;
    if (!held[i]) continue;
    for (const Touch& a : on[i])
      for (const Touch& b : on[i])
        if (a.n[0] * b.n[0] + a.n[1] * b.n[1] + a.n[2] * b.n[2] < -0.5) held[i] = 3;
    if (!other[i] && up[i] > 0.3 * m->body_mass[pieces[i].body] * 386) held[i] = 3;
  }
}

// The joints that a change to the arms' angles turns with them (chains to rollers on them), set to match
void settleFollowers() {
  for (int pass = 0; pass < 3; pass++)
    for (const AnyFollow& f : any_follows) d->qpos[m->jnt_qposadr[f.joint]] = anyValue(f.terms);
}

// The deepest contact between a piece and the robot (0: none); skip: ignore the arms and what is on them
double robotOverlap(int body, bool skip_arms) {
  mj_forward(m, d);
  double deepest = 0;
  for (int c = 0; c < d->ncon; c++) {
    int b0 = m->geom_bodyid[d->contact[c].geom[0]], b1 = m->geom_bodyid[d->contact[c].geom[1]];
    int with = b0 == body ? b1 : (b1 == body ? b0 : -1);
    if (with < 0) continue;
    bool on_robot = false, on_arm = false;
    for (int a = with; a > 0; a = m->body_parentid[a]) {
      on_robot = on_robot || a == robot_body;
      for (int j : any_arms) on_arm = on_arm || m->jnt_bodyid[j] == a;
    }
    if (on_robot && !(skip_arms && on_arm)) deepest = std::min(deepest, (double)d->contact[c].dist);
  }
  return deepest;
}

// Arms whose stops leave out the CAD's pose (fixes.json: a claw drawn further shut than it goes) start at the nearer stop
void startArmsAny() {
  for (int j : any_arms)
    if (m->jnt_limited[j]) d->qpos[m->jnt_qposadr[j]] = clampTo(0, m->jnt_range[2 * j], m->jnt_range[2 * j + 1]);
  settleFollowers();
}

// The preload in the robot's grip: standing on the tiles in front, moved back until it meets the robot (its arms
// opened first, if it has arms that swing sideways), then the arms closed until they just touch it
void placePreloadAny(Piece& p) {
  mjtNum* pq = d->qpos + m->jnt_qposadr[m->body_jntadr[p.body]];
  struct Arm { int first; double second, shut; };  // joint, its angle when open and when shut
  std::vector<Arm> arms;
  for (int j : any_arms) {
    if (std::fabs(m->jnt_axis[3 * j + 2]) < 0.7 || !m->jnt_limited[j]) continue;
    double lo = m->jnt_range[2 * j], hi = m->jnt_range[2 * j + 1];
    arms.push_back({j, std::fabs(lo) > std::fabs(hi) ? lo : hi, clampTo(0, lo, hi)});
  }
  auto pose = [&](double y, double open) {
    const mjtNum* R = d->xmat + 9 * robot_body;
    double local[3] = {0, y, p.half_length + 0.02};
    for (int i = 0; i < 3; i++) pq[i] = d->xpos[3 * robot_body + i] + R[3 * i] * local[0] + R[3 * i + 1] * local[1] + R[3 * i + 2] * local[2];
    for (int i = 0; i < 4; i++) pq[3 + i] = d->qpos[robot_qpos + 3 + i];
    for (auto& a : arms) d->qpos[m->jnt_qposadr[a.first]] = a.shut + (a.second - a.shut) * open;
    settleFollowers();
  };
  double y = 20;
  pose(y, 1);
  while (y > 1) {
    pose(y - 0.1, 1);
    if (robotOverlap(p.body, !arms.empty()) < 0) break;
    y -= 0.1;
  }
  if (arms.empty()) { pose(y, 0); mj_forward(m, d); return; }
  double open = 1;
  while (open > 0) {
    pose(y, open - 0.01);
    if (robotOverlap(p.body, false) < 0) break;
    open -= 0.01;
  }
  pose(y, std::max(open, 0.0));
  mj_forward(m, d);
}

void setupAny() {
  loadWiring(model_dir + "/wiring.txt");
  // SIM3D_BEND: how stiff the rubber parts that bend are, times build_any.py's estimate
  double bend = setting("SIM3D_BEND", 1);
  for (int j = 0; j < m->njnt; j++) if (m->jnt_stiffness[j] > 0 && m->body_rootid[m->jnt_bodyid[j]] == robot_body && !wheelSlice(m->jnt_bodyid[j])) m->jnt_stiffness[j] *= bend;
  // Drive motors nobody wired: the code's left and right ports in order
  for (int side = 0; side < 2; side++) {
    std::vector<int32_t> ports = side ? robot.right_ports : robot.left_ports;
    for (AnyMotor& a : any_motors) if (a.train >= 0) ports.erase(std::remove(ports.begin(), ports.end(), a.port), ports.end());
    for (AnyMotor& a : any_motors) {
      if (a.train < 0 || any_trains[a.train].side != side || a.port >= 0 || ports.empty()) continue;
      a.port = ports.front();
      a.sign = a.turns < 0 ? -1 : 1;
      ports.erase(ports.begin());
    }
    for (int32_t p : ports) std::fprintf(stderr, "Port %d is in the code's %s drive, but the CAD has no motor left for it.\n", p + 1, side ? "right" : "left");
  }
  for (AnyMotor& a : any_motors) {
    if (a.port < 0 || a.joint < 0) continue;
    // Its rotor turns faster or slower with another cartridge than build_any.py's 200 rpm
    double cartridge = a.watts < 8 ? 18 : 3600 / std::max(motors()[a.port].free_rpm, 1.0);
    m->dof_armature[m->jnt_dofadr[a.joint]] += (a.watts < 8 ? 1e-6 : 2e-6) * NM * (cartridge * cartridge - 18 * 18) * a.turns * a.turns;
  }
  if (any_string >= 0) {
    double turns = 1;
    for (const AnyMotor& a : any_motors) if (a.joint == any_winch) turns = std::fabs(a.turns);
    if (std::getenv("SIM3D_LIFT_IN_PER_DEG")) {
      double c = LIFT_IN_PER_DEG / any_lift.size() * 180 / PI * turns;
      setTendonCoef(any_string, any_winch, tendonCoef(any_string, any_winch) < 0 ? -c : c);
    } else {
      LIFT_IN_PER_DEG = std::fabs(tendonCoef(any_string, any_winch)) * any_lift.size() * PI / 180 / turns;
    }
  }
  // Each of the code's distance sensors is the CAD's nearest one, whose height and body it takes
  for (const DistanceMount& mount : robot.distance_sensors) {
    double best = 3.5;
    for (size_t i = 0; i < any_sensors.size(); i++) {
      double off = std::hypot(any_sensors[i].p[0] - mount.x, any_sensors[i].p[1] - mount.y);
      if (off < best) { best = off; any_sensor_of[mount.port] = (int)i; }
    }
  }
}

// Everything where it is now: pawls and one-way rollers against their stops (the preload's in: before settling)
void seatAny() {
  for (AnyOneWay& o : any_oneways) {
    m->jnt_limited[o.joint] = 1;
    double q = qpos(o.joint);
    m->jnt_range[2 * o.joint] = o.sign > 0 ? q - ROLLER_BACKLASH : -1e6;
    m->jnt_range[2 * o.joint + 1] = o.sign > 0 ? 1e6 : q + ROLLER_BACKLASH;
  }
  for (AnyRatchet& r : any_ratchets) {
    double rho = 0;
    for (int w = m->tendon_adr[r.tendon]; w < m->tendon_adr[r.tendon] + m->tendon_num[r.tendon]; w++) rho += m->wrap_prm[w] * qpos(m->wrap_objid[w]);
    m->tendon_range[2 * r.tendon + 1] = rho;
  }
}

// The program starts: a V5 motor's position is 0 wherever it was when the brain started (the robot has settled first,
// so an arm that sags has sagged)
void zeroAny() {
  for (AnyTrain& t : any_trains) t.angle = 0;
  for (AnyMotor& a : any_motors) {
    if (a.joint >= 0) a.zero = qpos(a.joint);
    if (a.port >= 0) { MotorState& ms = motors()[a.port]; ms.raw_deg = ms.zero_deg = ms.hold_deg = 0; }
  }
}

void traceAny() {
  std::fprintf(stderr, "       ");
  for (const AnyTrain& t : any_trains) std::fprintf(stderr, " %s %.1f rad/s", t.name.c_str(), t.w);
  for (int b = 1; b < m->nbody; b++) {
    if (m->body_rootid[b] != robot_body || b == robot_body || wheelSlice(b)) continue;
    int j = m->body_jntadr[b];
    std::fprintf(stderr, "  %s %.2f", mj_id2name(m, mjOBJ_BODY, b), m->jnt_type[j] == mjJNT_SLIDE ? qpos(j) : qpos(j) * 180 / PI);
  }
  for (const AnyMotor& a : any_motors) if (a.port >= 0 && a.joint >= 0)
    std::fprintf(stderr, "  %s(port %d) %.1f %.0f mA %.0f rpm", a.id.c_str(), a.port + 1, motors()[a.port].command, motors()[a.port].current_ma, motors()[a.port].rpm);
  std::fprintf(stderr, "\n");
}
