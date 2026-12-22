#include "mcl.hpp"
#include "claw.hpp"
#include "runlog.hpp"
#include "main.h"
#include "rw-config.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#ifdef RW_SIM_PROS
#include "sim-hooks.h"
#endif

extern double field_half_size;  // RW's: the walls are this far from the centre

DistanceSensor distanceSensor(int i) {
    switch (i) {
        case 0: return {"right", &right_sensor, right_sensor_offsetX, right_sensor_offsetY, 90, SCALE_RIGHT};
        case 1: return {"back", &back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180, SCALE_BACK};
        default: return {"left", &left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270, SCALE_LEFT};
    }
}

double sensorInches(pros::Distance& sensor) {
    std::int32_t mm = sensor.get();  // PROS_ERR when unplugged
    return (mm == PROS_ERR || mm <= 0 || mm >= 9999) ? -1 : mm / 25.4;
}

namespace {

// Every number here is a starting guess until a practice run says otherwise.
constexpr int PARTICLES = 150;
constexpr double START_SPREAD_IN = 0.75;      // how far off the position may be when it has just been set
constexpr double JUMP_IN = 3;                 // a bigger change than this in one step is setPose(), not driving
constexpr double MOTION_NOISE_IN = 0.02;      // what the odometry may have got wrong, per 30 ms step...
constexpr double MOTION_NOISE_PER_IN = 0.08;  // ...plus this much of the distance driven in it
constexpr int LAG_TICKS = 4;                  // a reading is about 40 ms old (10 ms ticks)
constexpr double MIN_RANGE_IN = 1.5, MAX_RANGE_IN = 60;
constexpr double MAX_TURN_DPS = 150;          // old readings are least use while spinning
constexpr double MAX_OFF_SQUARE_DEG = 12;     // clear walls only echo when the beam is near square to them
// (In the 3D simulator, whose beam reads at any angle, 20 or 25 made the position worse, not better: an angled beam
// catches goals and pieces more often. Widen it only if the angle test in TODO.md says the real sensor reads there.)
constexpr double CONE_TAN = 0.25;             // the beam's half-width, about 14 degrees
constexpr double EDGE_IN = 1;                 // a beam this close to a thing's edge might or might not catch it
constexpr double BACK_TOGGLE_RANGE_IN = 11.5; // further out, the back sensor's beam catches a toggle
constexpr double TOGGLE_HALF_IN = 12.9;       // a toggle is 25.8 in long, centred on its wall
constexpr double NOISE_IN = 0.6, NOISE_PER_IN = 0.02;  // how well a reading has to fit: sensor noise and our own
constexpr double MISFIT = 0.05;               // what a reading that fits nothing still counts for
constexpr double GAIN = 0.25;                 // how much of the way the position moves toward the guesses each step
constexpr double MAX_STEP_IN = 0.3;           // and never more than this
// A wall reading that says the position is out by more than LOST_IN is beyond
// what easing can fix (wheels spinning against a wall run the odometry on by
// inches). If the sensor says the same thing RELOCATE_AFTER readings running,
// and it is within how far out the position may be by now (below), the position
// is moved there in one go. Further out than that, something else is in the
// beam: ignored.
constexpr double LOST_IN = 2;
constexpr int RELOCATE_AFTER = 3;
// How far out the position may be, along x and along y: it starts at
// START_SPREAD_IN when the position is set, and grows by DRIFT_PER_IN of each
// inch driven and by every inch the wheels slip (below). A wall reading along an
// axis brings it back down. A relocation may move the position up to
// RELOCATE_SIGMAS times it, but never less than RELOCATE_MIN_IN or more than
// RELOCATE_MAX_IN. (Before 2026-12-23 that was a fixed 6 in, so once the
// position was out by more than 6 in no wall could bring it back.)
constexpr double DRIFT_PER_IN = 0.05;     // TODO: practice. The 3D simulator's runs drift 2-3 in in 40-60 in
constexpr double RELOCATE_SIGMAS = 3;
constexpr double RELOCATE_MIN_IN = 6, RELOCATE_MAX_IN = 30;
constexpr double FIXED_SPREAD_IN = 1.0;   // how far out the position may be just after a wall has set it
// Slip: RW's odometry takes the distance from the drive encoders and the turn
// from the IMU. When the encoders say the robot turned more (or less) than the
// IMU did, a side's wheels have slipped or spun: on the tiles, or lifted off them
// on a goal's base or against a wall stack. The difference, in inches at the
// wheels, counts as slip: the position may be out by that much more, and the
// guesses spread by it. Under SLIP_IGNORE_DEG a step is the IMU's and the
// encoders' own small differences.
constexpr double SLIP_IGNORE_DEG = 1.0;   // per 30 ms step. TODO: practice (log it while driving normally)
constexpr double ROBOT_HALF_WIDTH_IN = 6.0;  // the robot's centre is at least this far from any wall (V4 CAD: 12.28 in wide)

// Everything on the field that can be in a beam's way, in field coordinates
// (both alliances' sides), as circles. Goals 2.81 (the centre one 4.4, a guess),
// wall stacks and loose Cup+Pins 1.58, loaders about 3.2. Only the walls are
// measured from: at the sensors' height a goal isn't that circle (official field
// CAD: the alliance goals are 3.25 in tall, under every sensor).
struct Thing {
    double x, y, r;
    bool goal = false;  // a goal: never taken, so mclTaken() leaves it
    bool gone = false;  // taken by the robot
};
Thing things[] = {
    {0, 0, 4.4, true},  // the centre goal (its size is a guess)
    {-47.09, -23.55, 2.81, true}, {-47.09, 23.55, 2.81, true}, {47.09, -23.55, 2.81, true}, {47.09, 23.55, 2.81, true},
    {-23.55, -47.09, 2.81, true}, {-23.55, 47.09, 2.81, true}, {23.55, -47.09, 2.81, true}, {23.55, 47.09, 2.81, true},
    {-68.7, -23.6, 1.58}, {-68.7, 23.6, 1.58}, {68.7, -23.6, 1.58}, {68.7, 23.6, 1.58},
    {-23.6, -68.7, 1.58}, {-23.6, 68.7, 1.58}, {23.6, -68.7, 1.58}, {23.6, 68.7, 1.58},
    {-45.9, -47.6, 1.58}, {-23.4, -25.3, 1.58}, {-22.8, -1.9, 1.58}, {-2.4, -24.2, 1.58},
    {45.9, 47.6, 1.58}, {23.4, 25.3, 1.58}, {22.8, 1.9, 1.58}, {2.4, 24.2, 1.58},
    {-68.5, -58.7, 3.2}, {-68.5, 58.7, 3.2}, {68.5, -58.7, 3.2}, {68.5, 58.7, 3.2},
};

struct Particle {
    double x, y, weight;
};
Particle cloud[PARTICLES];
std::atomic<bool> enabled{false};
// How far out the position may be along x and along y (above); read by scoreOnGoal() through mclUncertainty()
std::atomic<double> spreadX{START_SPREAD_IN}, spreadY{START_SPREAD_IN};
double slipTotal = 0, slipFixed = 0;  // inches of slip in this auton, and how far that moved the position back, for the line printed at its end

// Small and fast random numbers (xorshift); the same every run.
std::uint32_t randomState = 2463534242u;
double uniform() {
    randomState ^= randomState << 13;
    randomState ^= randomState >> 17;
    randomState ^= randomState << 5;
    return randomState / 4294967296.0;
}
// Bell-shaped, about `sigma` wide: three uniform numbers added up are close enough.
double gaussian(double sigma) { return sigma * 2.0 * (uniform() + uniform() + uniform() - 1.5); }

void spreadAround(double x, double y) {
    for (Particle& p : cloud) p = {x + gaussian(START_SPREAD_IN), y + gaussian(START_SPREAD_IN), 1.0 / PARTICLES};
}

// How far along a beam (from sx, sy, pointing bx, by) the first wall is.
double wallDistance(double sx, double sy, double bx, double by, bool& xWall) {
    double tx = std::fabs(bx) > 1e-6 ? ((bx > 0 ? field_half_size : -field_half_size) - sx) / bx : 1e9;
    double ty = std::fabs(by) > 1e-6 ? ((by > 0 ? field_half_size : -field_half_size) - sy) / by : 1e9;
    xWall = tx < ty;
    return xWall ? tx : ty;
}

// One reading that can be used: where its sensor is from the robot's centre,
// which way its beam points (field directions), and the wall it lands on.
struct Beam {
    double ox, oy, bx, by;
    double reading;
    bool xWall = false;  // the wall is one that gives x (the left or right one)
    double toWall = 0;   // how far away the wall should be
};

// Looks along one sensor's beam from where the robot thinks it was when the
// reading was taken. False if the reading can't be used: the beam isn't near
// square to a wall, or something could be in its way before the wall.
bool plan(const DistanceSensor& m, double x, double y, double heading, double reading, Beam& b) {
    double h = heading * M_PI / 180, a = (heading + m.facing) * M_PI / 180;
    b = {m.x * std::cos(h) + m.y * std::sin(h), -m.x * std::sin(h) + m.y * std::cos(h), std::sin(a), std::cos(a),
         reading};
    double sx = x + b.ox, sy = y + b.oy;
    bool& xWall = b.xWall;
    double& toWall = b.toWall;
    toWall = wallDistance(sx, sy, b.bx, b.by, xWall);
    double offSquare = std::acos(std::fmin(1.0, std::fabs(xWall ? b.bx : b.by))) * 180 / M_PI;
    if (offSquare > MAX_OFF_SQUARE_DEG) return false;
    // The back sensor is 7.95 in up and the toggles 10.7 in: from further
    // out than BACK_TOGGLE_RANGE_IN its beam catches a toggle, if it lands on one.
    if (m.facing == 180 && toWall > BACK_TOGGLE_RANGE_IN) {
        double alongWall = xWall ? sy + b.by * toWall : sx + b.bx * toWall;
        if (std::fabs(alongWall) < TOGGLE_HALF_IN + toWall * CONE_TAN) return false;
    }
    for (const Thing& t : things) {
        if (t.gone) continue;
        double dx = t.x - sx, dy = t.y - sy;
        double along = dx * b.bx + dy * b.by;
        if (along <= 0 || along - t.r > toWall) continue;  // behind the sensor, or past the wall
        double across = std::fabs(dx * b.by - dy * b.bx);
        if (across <= t.r + along * CONE_TAN + EDGE_IN) return false;  // a goal, piece or loader in the beam
    }
    return true;
}

// Makes each guess count for more the better it explains the reading.
// shiftX, shiftY: how far the robot has moved since the reading was taken.
void weigh(const Beam& b, double shiftX, double shiftY) {
    double noise = NOISE_IN + NOISE_PER_IN * b.reading;
    for (Particle& p : cloud) {
        double sx = p.x - shiftX + b.ox, sy = p.y - shiftY + b.oy;
        bool xWall;
        double off = (b.reading - wallDistance(sx, sy, b.bx, b.by, xWall)) / noise;
        p.weight *= MISFIT + std::exp(-0.5 * off * off);
    }
}

// Scales the weights to add up to 1, and when a few guesses hold most of the
// weight, replaces the cloud with copies drawn in proportion to it.
void resample() {
    double total = 0, squares = 0;
    for (const Particle& p : cloud) total += p.weight;
    if (total <= 0) {
        for (Particle& p : cloud) p.weight = 1.0 / PARTICLES;
        return;
    }
    for (Particle& p : cloud) {
        p.weight /= total;
        squares += p.weight * p.weight;
    }
    if (1 / squares > PARTICLES / 2.0) return;
    static Particle old[PARTICLES];
    std::copy(cloud, cloud + PARTICLES, old);
    double pointer = uniform() / PARTICLES, sum = old[0].weight;
    for (int i = 0, k = 0; i < PARTICLES; i++, pointer += 1.0 / PARTICLES) {
        while (sum < pointer && k < PARTICLES - 1) sum += old[++k].weight;
        cloud[i] = {old[k].x, old[k].y, 1.0 / PARTICLES};
    }
}

struct Pose {
    double x, y, heading;
};
Pose history[LAG_TICKS + 1];  // the last few poses, newest first: readings are LAG_TICKS old
// The pose and the drive encoders (motor degrees) at the end of the last step
struct Last {
    double x, y, heading, left, right;
};
Last last;

// One sensor's readings: the last one (to know a new one), and for how many
// running it has said the position is out: by about `off`, or (wheels slipping
// while the robot stands still) with the robot really at about `place`.
struct Sensor {
    double reading = -1, off = 0, place = 0;
    int count = 0;
};
Sensor sensors[DISTANCE_SENSORS];

// Totals for the line printed when an auton ends.
int readingsUsed = 0, relocations = 0, slips = 0;
double movedX = 0, movedY = 0;

// Moves the robot's position along one axis, and the remembered poses with it.
void movePosition(bool xAxis, double by) {
    (xAxis ? x_pos : y_pos) += by;
    (xAxis ? movedX : movedY) += by;
    for (Pose& p : history) (xAxis ? p.x : p.y) += by;
}

// One step, every 30 ms (the sensors update about every 33): move the guesses
// with the robot, weigh them by the new readings, ease the position toward them.
void step() {
    double dx = x_pos - last.x, dy = y_pos - last.y, driven = std::hypot(dx, dy);
    double heading = getInertialHeading(), left = getLeftRotationDegree(), right = getRightRotationDegree();
    if (driven > JUMP_IN) {
        // The position was just set from something solid (setPose()).
        spreadAround(x_pos, y_pos);
        for (Pose& p : history) p = {x_pos, y_pos, heading};
        last = {x_pos, y_pos, heading, left, right};
        spreadX = spreadY = START_SPREAD_IN;
        return;
    }
    // Slip: the encoders' turn against the IMU's, in inches at the wheels. Turning
    // clockwise (+), the left wheels go further than the right ones.
    double dLeft = (left - last.left) / 360.0 * wheel_distance_in, dRight = (right - last.right) / 360.0 * wheel_distance_in;
    double imuTurn = (heading - last.heading) * M_PI / 180;
    double slipIgnoreIn = SLIP_IGNORE_DEG * M_PI / 180 * distance_between_wheels / 2;
    double slip = std::max(0.0, std::fabs((dLeft - dRight) / 2 - imuTurn * distance_between_wheels / 2) - slipIgnoreIn);
    if (slip > 0) {
        slipTotal += slip;
        slips++;
    }
    // When the encoders say the robot turned more than the IMU did, a side spun. Given the IMU's turn, each side
    // says how far the robot went; a spinning side says more than it went, so the smaller is taken, and when the
    // two don't agree on the way (a turn on the spot that is stuck: one side spins forward, the other back) it
    // went nowhere. RW's odometry took the two sides' average: take the difference back out, along the way the
    // robot faces. (When the IMU turned more, something pushed the robot round, a goal or a wall: the wheels
    // skidded sideways and the distance is still about right. Only the uncertainty grows.)
    if (slip > 0 && std::fabs(dLeft - dRight) / 2 > std::fabs(imuTurn) * distance_between_wheels / 2) {
        double byLeft = dLeft - imuTurn * distance_between_wheels / 2, byRight = dRight + imuTurn * distance_between_wheels / 2;
        double forward = byLeft * byRight <= 0 ? 0 : (std::fabs(byLeft) < std::fabs(byRight) ? byLeft : byRight);
        double fix = forward - (dLeft + dRight) / 2;
        double h = (heading + last.heading) / 2 * M_PI / 180;
        movePosition(true, fix * std::sin(h));
        movePosition(false, fix * std::cos(h));
        slipFixed += std::fabs(fix);
        dx += fix * std::sin(h);
        dy += fix * std::cos(h);
        driven = std::hypot(dx, dy);
    }
    double noise = MOTION_NOISE_IN + MOTION_NOISE_PER_IN * driven + slip;
    for (Particle& p : cloud) {
        p.x += dx + gaussian(noise);
        p.y += dy + gaussian(noise);
    }
    // The robot's centre can't be nearer a wall than half its width: a position past that is odometry run on by
    // wheels spinning against something, and the wall is the nearest place it can be
    double inside = field_half_size - ROBOT_HALF_WIDTH_IN;
    if (std::fabs(x_pos) > inside) movePosition(true, std::clamp(x_pos, -inside, inside) - x_pos);
    if (std::fabs(y_pos) > inside) movePosition(false, std::clamp(y_pos, -inside, inside) - y_pos);
    for (Particle& p : cloud) {
        p.x = std::clamp(p.x, -inside, inside);
        p.y = std::clamp(p.y, -inside, inside);
    }
    spreadX = std::min(RELOCATE_MAX_IN, spreadX + DRIFT_PER_IN * std::fabs(dx) + slip);
    spreadY = std::min(RELOCATE_MAX_IN, spreadY + DRIFT_PER_IN * std::fabs(dy) + slip);

    bool tellsX = false, tellsY = false;
    for (int i = 0; i < DISTANCE_SENSORS; i++) {
        Sensor& sensor = sensors[i];
        DistanceSensor m = distanceSensor(i);
        double reading = sensorInches(*m.sensor);
        if (reading < 0) continue;
        reading *= m.scale * distance_sensor_scale;
        bool fresh = reading != sensor.reading;
        sensor.reading = reading;
        if (!fresh || reading < MIN_RANGE_IN || reading > MAX_RANGE_IN) continue;
        if (std::fabs(odom_turn_rate_dps) > MAX_TURN_DPS) continue;
        const Pose& then = history[LAG_TICKS];
        Beam b;
        if (!plan(m, then.x, then.y, then.heading, reading, b)) continue;
        // How far out the position looks along that wall's axis.
        double off = (b.toWall - reading) * (b.xWall ? b.bx : b.by);
        double mayBeOut = std::clamp(RELOCATE_SIGMAS * (b.xWall ? spreadX : spreadY), RELOCATE_MIN_IN, RELOCATE_MAX_IN);
        if (std::fabs(off) > LOST_IN && std::fabs(off) < mayBeOut) {
            double place = (b.xWall ? then.x : then.y) + off;
            bool same = std::fabs(off - sensor.off) < 1 || std::fabs(place - sensor.place) < 1;
            sensor.count = same ? sensor.count + 1 : 1;
            sensor.off = off;
            sensor.place = place;
            if (sensor.count >= RELOCATE_AFTER) {
                say("MCL: %s sensor, %d readings running: %c moved %+.1f in\n", m.name, sensor.count,
                    b.xWall ? 'x' : 'y', off);
                movePosition(b.xWall, off);
                for (Particle& p : cloud) (b.xWall ? p.x : p.y) += off;
                (b.xWall ? spreadX : spreadY) = FIXED_SPREAD_IN;
                sensor.count = 0;
                relocations++;
                continue;
            }
        } else {
            sensor.count = 0;
        }
        weigh(b, x_pos - then.x, y_pos - then.y);
        // A wall tells the robot its place along one axis: x for the left and right walls.
        if (b.xWall) tellsX = true;
        else tellsY = true;
        // ...so the position along it may be out by less now: a fifth of the way back down each reading
        std::atomic<double>& spread = b.xWall ? spreadX : spreadY;
        if (std::fabs(off) <= LOST_IN) spread = std::max(FIXED_SPREAD_IN, spread - 0.2 * (spread - FIXED_SPREAD_IN));
        readingsUsed++;
    }
    if (tellsX || tellsY) resample();

    double meanX = 0, meanY = 0;
    for (const Particle& p : cloud) {
        meanX += p.x * p.weight;
        meanY += p.y * p.weight;
    }
    // Along an axis the sensors spoke for, ease the position toward the guesses.
    // Along one they didn't, keep the guesses centred on the odometry.
    if (tellsX) movePosition(true, std::clamp(GAIN * (meanX - x_pos), -MAX_STEP_IN, MAX_STEP_IN));
    else for (Particle& p : cloud) p.x += x_pos - meanX;
    if (tellsY) movePosition(false, std::clamp(GAIN * (meanY - y_pos), -MAX_STEP_IN, MAX_STEP_IN));
    else for (Particle& p : cloud) p.y += y_pos - meanY;
    last = {x_pos, y_pos, heading, left, right};
}

void loop() {
    bool wasOn = false;
    int tick = 0;
    while (true) {
        bool on = enabled;
        Pose now{x_pos, y_pos, getInertialHeading()};
        if (on && !wasOn) {  // a new auton
            spreadAround(now.x, now.y);
            for (Pose& p : history) p = now;
            last = {now.x, now.y, now.heading, getLeftRotationDegree(), getRightRotationDegree()};
            for (Sensor& sensor : sensors) sensor = {};
            readingsUsed = relocations = slips = 0;
            movedX = movedY = slipTotal = slipFixed = 0;
            spreadX = spreadY = START_SPREAD_IN;
        }
        if (!on && wasOn) {
            say("MCL: %d readings used, moved the position %+.2f in in x and %+.2f in in y in all (%d in one go); "
                "the wheels slipped %.1f in (%d steps), taken back out %.1f in\n", readingsUsed, movedX, movedY, relocations, slipTotal, slips, slipFixed);
        }
        wasOn = on;
        if (on) {
            for (int i = LAG_TICKS; i > 0; i--) history[i] = history[i - 1];
            history[0] = now;
            if (++tick % 3 == 0) step();
        }
        pros::delay(10);
    }
}

}  // namespace

void initMcl() { pros::Task task(loop, "MCL"); }

void mclEnable(bool on) {
    if (on) {
        for (Thing& t : things) t.gone = false;
    }
    enabled = on;
}

double mclUncertainty() { return std::max(spreadX.load(), spreadY.load()); }

void mclPositionSet(double spreadXIn, double spreadYIn) {
    if (spreadXIn >= 0) spreadX = spreadXIn;
    if (spreadYIn >= 0) spreadY = spreadYIn;
}

void mclTaken(double x, double y) {
#ifdef RW_SIM_PROS
    rwsim::fieldPieceTaken(x, y);  // the simulator's sensors stop seeing it too
#endif
    for (Thing& t : things) {
        if (!t.goal && std::hypot(t.x - x, t.y - y) < 3) t.gone = true;
    }
}
