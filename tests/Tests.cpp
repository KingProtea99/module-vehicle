// Vehicle module tests, in a real PhysicsWorld at 30 ticks per second: standing, driving, braking, slopes, steering, drifting, jumping,
// turning over, odd settings, and the same result again.
#include "vehicle/sim/Vehicle.h"
#include "vehicle/sim/VehicleSystem.h"
#include "vehicle/view/VehicleView.h"

#include "mealkit/core/Composition.h"
#include "mealkit/core/Hash.h"
#include "mealkit/sim/Table.h"

#include <cstdio>
#include <functional>
#include <type_traits>

static int g_failed = 0;
#define CHECK(x)                                                                                                       \
    do {                                                                                                               \
        if (!(x)) {                                                                                                    \
            std::printf("%s(%d): FAIL %s\n", __FILE__, __LINE__, #x);                                                  \
            ++g_failed;                                                                                                \
        }                                                                                                              \
    } while (0)

using namespace vehicle;
static_assert(std::is_trivially_copyable_v<Car>);

constexpr f32 kGravity = 9.81f;
constexpr f32 kDt = 1.0f / 30.0f;

struct Track {
    PhysicsWorld physics;
    Tuning tuning;
    Car car;
    f32 dt = kDt;
    DriveResult last;
    u32 landings = 0, recoveries = 0;

    explicit Track(const Tuning& t = {}, u32 threads = 1) : tuning(t) {
        physics.init(256, threads);
        physics.setGravity({0, -kGravity, 0});
    }
    void ground(Quat rotation = {}) {
        mealkit::physics::BodyDesc d;
        d.motion = mealkit::physics::Motion::Static;
        d.position = rotate(rotation, Vec3{0, -1, 0});
        d.rotation = rotation;
        physics.createBox({500, 1, 500}, d);
    }
    void put(Vec3 at, f32 yaw = 0.0f) { car = spawn(physics, tuning, at, yaw); }
    void run(f32 seconds, Input input, const std::function<void()>& each = {}) {
        for (u32 i = 0; i < static_cast<u32>(seconds / dt + 0.5f); ++i) {
            last = drive(physics, car, tuning, input, kGravity, dt);
            landings += last.landedAfter > 0;
            recoveries += last.recovered;
            physics.step(dt);
            if (each) each();
        }
    }
    Vec3 at() const { return physics.position(car.body); }
    Vec3 facing() const { return forward(physics.rotation(car.body)); }
    f32 upright() const { return up(physics.rotation(car.body)).y; }
    bool allDown() const { return car.wheels[0].grounded && car.wheels[1].grounded && car.wheels[2].grounded && car.wheels[3].grounded; }
    mealkit::u64 hash() const {
        mealkit::Hasher h;
        physics.hashState(h);
        mealkit::reflect::hashStruct(mealkit::reflect::typeOf<Car>(), &car, h);
        return h.value;
    }
};

static f32 near(f32 a, f32 b) { return detail::absolute(a - b); }

static void standing() {
    Track w;
    w.ground();
    w.put({0, 1.5f, 0});
    w.run(3, {});
    CHECK(w.allDown() && w.landings == 1 && w.car.airTicks == 0);
    CHECK(near(w.at().y, restHeight(w.tuning, kGravity)) < 0.02f && w.upright() > 0.9999f);
    const Vec3 before = w.at();
    w.run(10, {});
    CHECK(length(w.at() - before) < 0.01f && near(w.car.speed, 0) < 0.01f);

    // Parked across and along a 15 degree slope it stays (it leans on its springs first)
    for (const f32 yaw : {0.0f, mealkit::kDetHalfPi, 0.7f}) {
        Track s;
        const Quat slope = mealkit::detQuatFromAxisAngle({1, 0, 0}, 0.26f);
        s.ground(slope);
        s.car = spawn(s.physics, s.tuning, rotate(slope, Vec3{0, 0.75f, 0}), yaw);
        s.physics.setTransform(s.car.body, s.physics.position(s.car.body), slope * mealkit::detYawQuat(yaw));
        s.run(3, {});
        const Vec3 from = s.at();
        s.run(10, {});
        if (length(s.at() - from) >= 0.05f) std::printf("yaw %.2f: moved %.3f m in 10 s\n", static_cast<double>(yaw), static_cast<double>(length(s.at() - from)));
        CHECK(s.allDown() && length(s.at() - from) < 0.05f);
    }
}

static void driving() {
    for (const Drivetrain d : {Drivetrain::Rear, Drivetrain::Front, Drivetrain::All}) {
        Tuning t;
        t.drive = d;
        Track w(t);
        w.ground();
        w.put({0, 0.8f, -400});
        w.run(1, {});
        w.run(1, {1, 0, false});
        const f32 afterOne = w.car.speed;
        CHECK(afterOne > (d == Drivetrain::Front ? 0.5f : 0.9f) * t.acceleration && afterOne < 1.05f * t.acceleration); // driving off lifts the front
        w.run(14, {1, 0, false});
        CHECK(w.car.speed > 0.93f * t.topSpeed && w.car.speed <= t.topSpeed + 0.1f);
        CHECK(near(w.at().x, 0) < 0.05f && near(w.facing().x, 0) < 0.001f && w.upright() > 0.99f); // straight on
        // Braking: the way back is a stop first, then reverse
        const f32 fast = w.car.speed, from = w.at().z;
        w.run(fast / t.braking + 0.5f, {-1, 0, false});
        CHECK(w.car.speed < 1.0f && w.at().z - from < 1.3f * fast * fast / (2 * t.braking));
        w.run(5, {-1, 0, false});
        CHECK(w.car.speed < -0.9f * t.reverseSpeed && w.car.speed > -t.reverseSpeed - 0.1f && w.upright() > 0.99f);
    }
    // Coasting slows down, and a tuning without grip goes nowhere
    Track c;
    c.ground();
    c.put({0, 0.8f, 0});
    c.run(3, {1, 0, false});
    const f32 speed = c.car.speed;
    c.run(5, {});
    CHECK(near(speed - c.car.speed, 5 * c.tuning.coasting) < 0.5f);
    Tuning ice;
    ice.grip = 0;
    Track i(ice);
    i.ground();
    i.put({0, 0.8f, 0});
    i.run(3, {1, 1, false});
    CHECK(near(i.at().z, 0) < 0.01f);
}

static void steering() {
    // Right is +x, left mirrors it
    Vec3 end[2];
    f32 drifted[2] = {};
    for (int side = 0; side < 2; ++side) {
        Track w;
        w.ground();
        w.put({0, 0.8f, 0});
        w.run(1.5f, {1, 0, false});
        w.run(1.5f, {0.3f, side ? -1.0f : 1.0f, false});
        end[side] = w.at();
        CHECK(w.upright() > 0.95f);
    }
    CHECK(end[0].x > 2.0f && near(end[0].x, -end[1].x) < 0.05f && near(end[0].z, end[1].z) < 0.05f);

    // The handbrake lets the rear go: the car points further into the turn than it travels
    for (int hand = 0; hand < 2; ++hand) {
        Track w;
        w.ground();
        w.put({0, 0.8f, 0});
        w.run(2.0f, {1, 0, false});
        f32 most = 0;
        bool slid = false;
        w.run(1.2f, {0, 1, hand == 1}, [&] {
            const Vec3 v = w.physics.linearVelocity(w.car.body);
            const f32 angle = detail::absolute(dot(normalize(v), rotate(w.physics.rotation(w.car.body), Vec3{1, 0, 0})));
            most = angle > most ? angle : most;
            slid = slid || w.car.wheels[2].sliding;
        });
        drifted[hand] = most;
        CHECK(slid == (hand == 1) && w.upright() > 0.9f);
    }
    if (drifted[1] <= 2.0f * drifted[0]) std::printf("slip %.3f, with the handbrake %.3f\n", static_cast<double>(drifted[0]), static_cast<double>(drifted[1]));
    CHECK(drifted[1] > 2.0f * drifted[0]);

    // Braking hard in a fast turn: more grip at the rear keeps the car from spinning around
    f32 spun[2] = {};
    for (int stable = 0; stable < 2; ++stable) {
        Tuning t;
        t.topSpeed = 38.0f, t.acceleration = 13.0f, t.braking = 18.0f, t.grip = 1.9f, t.fastSteering = 0.14f;
        t.rearGrip = stable ? 1.4f : 1.0f;
        Track w(t);
        w.ground();
        w.put({0, 0.8f, 0});
        w.run(2.5f, {1, 0, false});
        w.run(1.5f, {-1, 1, false}, [&] {
            const Vec3 v = w.physics.linearVelocity(w.car.body);
            if (lengthSq(v) < 25.0f) return;
            const f32 aside = detail::absolute(dot(normalize(v), rotate(w.physics.rotation(w.car.body), Vec3{1, 0, 0})));
            spun[stable] = aside > spun[stable] ? aside : spun[stable];
        });
    }
    if (spun[1] >= 0.6f * spun[0]) std::printf("aside %.3f, with more rear grip %.3f\n", static_cast<double>(spun[0]), static_cast<double>(spun[1]));
    CHECK(spun[1] < 0.6f * spun[0]);

    // Full steering at top speed doesn't tip it over
    Track w;
    w.ground();
    w.put({0, 0.8f, -400});
    w.run(10, {1, 0, false});
    f32 lean = 1;
    w.run(4, {1, 1, false}, [&] { lean = w.upright() < lean ? w.upright() : lean; });
    w.run(4, {1, -1, false}, [&] { lean = w.upright() < lean ? w.upright() : lean; });
    CHECK(lean > 0.9f);
}

static void jumping() {
    Track w;
    w.ground();
    mealkit::physics::BodyDesc ramp;
    ramp.motion = mealkit::physics::Motion::Static;
    ramp.rotation = mealkit::detQuatFromAxisAngle({1, 0, 0}, -0.25f);
    ramp.position = {0, 0, 40};
    w.physics.createBox({4, 0.5f, 6}, ramp);
    w.put({0, 0.8f, 0});
    w.run(1, {});
    w.landings = 0;
    f32 top = 0;
    u32 air = 0;
    w.run(5, {1, 0, false}, [&] {
        top = w.at().y > top ? w.at().y : top;
        air = w.car.airTicks > air ? w.car.airTicks : air;
    });
    w.run(2, {});
    CHECK(top > 2.0f && air > 10 && w.landings >= 1 && w.allDown() && w.upright() > 0.95f && w.at().z > 50);
}

static void turnedOver() {
    Track w;
    w.ground();
    w.put({0, 1, 0}, 1.0f);
    w.physics.setTransform(w.car.body, {0, 1, 0}, mealkit::detYawQuat(1.0f) * mealkit::detQuatFromAxisAngle({0, 0, 1}, mealkit::kDetPi));
    w.run(1.5f, {1, 0, false});
    CHECK(w.upright() < -0.9f && w.recoveries == 0 && w.car.stuckTicks > 0);
    w.run(4, {});
    CHECK(w.recoveries == 1 && w.upright() > 0.99f && w.allDown());
    CHECK(near(w.facing().x, mealkit::detSin(1.0f)) < 0.05f && near(w.facing().z, mealkit::detCos(1.0f)) < 0.05f);

    Tuning never;
    never.recoverAfter.value = 0;
    Track n(never);
    n.ground();
    n.put({0, 1, 0});
    n.physics.setTransform(n.car.body, {0, 1, 0}, mealkit::detQuatFromAxisAngle({0, 0, 1}, mealkit::kDetPi));
    n.run(6, {});
    CHECK(n.recoveries == 0 && n.upright() < -0.9f);
}

// Settings a designer may well try must not make it explode, at 30 and at 60 ticks per second
static void oddSettings() {
    for (const f32 dt : {1.0f / 30.0f, 1.0f / 60.0f}) {
        for (int kind = 0; kind < 6; ++kind) {
            Tuning t;
            if (kind == 0) t.springFrequency = 6, t.springDamping = 0;
            if (kind == 1) t.springFrequency = 6, t.springDamping = 2;
            if (kind == 2) t.springFrequency = 0.5f, t.springDamping = 0;
            if (kind == 3) t.mass = 50, t.grip = 5, t.rollResistance = 1;
            if (kind == 4) t.halfSize = {1.5f, 1.2f, 4.0f}, t.mass = 12000, t.axleFront = 2.8f, t.axleRear = 2.5f, t.wheelSide = 1.2f, t.wheelRadius = 0.6f, t.mountHeight = -0.6f;
            if (kind == 5) t.steeringTime = 0, t.grip = 5, t.topSpeed = 80, t.acceleration = 50;
            Track w(t);
            w.dt = dt;
            w.ground();
            w.put({0, 2, 0});
            w.run(2, {});
            CHECK(detail::absolute(w.at().x) + detail::absolute(w.at().z) < 0.1f);
            f32 top = 0;
            for (int i = 0; i < 6; ++i)
                w.run(1, {i % 3 == 2 ? -1.0f : 1.0f, i % 2 ? -0.6f : 0.6f, i == 4}, [&] { top = w.at().y > top ? w.at().y : top; });
            const Vec3 v = w.physics.linearVelocity(w.car.body);
            const bool sane = lengthSq(v) < 100.0f * 100.0f && top < 6.0f && w.at().y > 0.0f;
            if (!sane) std::printf("kind %d dt %.3f: speed %.1f, highest %.1f, at %.1f\n", kind, static_cast<double>(dt), static_cast<double>(length(v)), static_cast<double>(top), static_cast<double>(w.at().y));
            CHECK(sane);
        }
    }
}

// The cars of docs/index.md "Setting up a car" do what it says there
static void setups() {
    const auto leanIn = [](const Tuning& t) { // the most it leans in a long turn at full speed
        Track w(t);
        w.ground();
        w.put({0, restHeight(t, kGravity) + 0.05f, 0});
        w.run(5, {1, 0, false});
        f32 lean = 1;
        w.run(4, {1, 1, false}, [&] { lean = w.upright() < lean ? w.upright() : lean; });
        return lean;
    };
    Tuning kart;
    kart.mass = 200, kart.halfSize = {0.6f, 0.2f, 0.9f}, kart.travel = 0.1f, kart.springFrequency = 4, kart.grip = 2.5f, kart.fastSteering = 0.3f;
    kart.wheelRadius = 0.15f, kart.axleFront = kart.axleRear = 0.6f, kart.wheelSide = 0.5f;
    Tuning truck;
    truck.mass = 8000, truck.acceleration = 3, truck.braking = 7, truck.topSpeed = 20, truck.springFrequency = 1.4f, truck.steeringTime = 0.5f;
    Tuning tall;
    tall.rollResistance = 0.2f, tall.wheelSide = 0.5f, tall.fastSteering = 0.4f;
    const f32 k = leanIn(kart), h = leanIn(truck), n = leanIn(tall);
    if (k < 0.95f || h < 0.95f || n >= 0.7f) std::printf("upright: kart %.3f, truck %.3f, tall %.3f\n", static_cast<double>(k), static_cast<double>(h), static_cast<double>(n));
    CHECK(k > 0.95f && h > 0.95f && n < 0.7f);
}

static void sameAgain() {
    const auto play = [](Track& w, u32 from, u32 to) {
        for (u32 i = from; i < to; ++i) w.run(kDt, {i % 90 < 70 ? 1.0f : -1.0f, i % 50 < 25 ? 0.8f : -0.5f, i % 70 > 60});
    };
    Track a({}, 1), b({}, 3);
    for (Track* w : {&a, &b}) {
        w->ground();
        w->put({0, 1, 0}, 0.3f);
        mealkit::physics::BodyDesc crate;
        crate.mass = 80;
        for (int i = 0; i < 6; ++i) {
            crate.position = {static_cast<f32>(i) * 1.5f, 0.5f, 25.0f};
            w->physics.createBox({0.5f, 0.5f, 0.5f}, crate);
        }
    }
    play(a, 0, 150);
    play(b, 0, 150);
    CHECK(a.hash() == b.hash());
    // Rewound and played again
    mealkit::physics::PhysicsSnapshot snapshot;
    a.physics.save(snapshot);
    const Car car = a.car;
    play(a, 150, 300);
    const mealkit::u64 first = a.hash();
    CHECK(a.physics.restore(snapshot));
    a.car = car;
    play(a, 150, 300);
    play(b, 150, 300);
    CHECK(a.hash() == first && b.hash() == first);
    std::printf("hash %016llx\n", static_cast<unsigned long long>(first));

    remove(a.physics, a.car);
    CHECK(a.car.body == mealkit::physics::kInvalidBody && drive(a.physics, a.car, a.tuning, {1, 0, false}, kGravity, kDt).landedAfter == 0);
}

static void view() {
    Track w;
    w.ground();
    w.put({0, 0.8f, 0}, mealkit::kDetHalfPi);
    w.run(2, {});
    const Quat r = w.physics.rotation(w.car.body);
    const WheelPose left = wheelPose(w.car, w.tuning, 0, w.at(), r), right = wheelPose(w.car, w.tuning, 1, w.at(), r);
    // Facing +x: the front is at +x, the right side at -z, and the wheels touch the ground
    CHECK(near(left.position.x, 1.3f) < 0.02f && near(left.position.z, 0.8f) < 0.02f && near(right.position.z, -0.8f) < 0.02f);
    CHECK(near(left.position.y, w.tuning.wheelRadius) < 0.02f && skid(w.car, w.tuning) == 0.0f);
    const f32 before = w.car.wheels[0].turned;
    w.run(kDt * 3, {1, 0, false});
    CHECK(w.car.wheels[0].turned > before && speedRatio(w.car, w.tuning) > 0.0f && kmPerHour(w.car) > 1.0f);
}

static Tuning motorbike() { // docs/index.md "Setting up a car"
    Tuning t;
    t.twoWheels = true;
    t.mass = 220, t.halfSize = {0.22f, 0.3f, 0.9f}, t.wheelRadius = 0.32f, t.axleFront = 0.7f, t.axleRear = 0.7f, t.travel = 0.25f;
    t.springFrequency = 2.5f, t.topSpeed = 38, t.acceleration = 11, t.grip = 1.8f, t.steering = 0.5f, t.fastSteering = 0.1f, t.rollResistance = 0.8f;
    return t;
}

static f32 leanOf(const Track& w) { // to the right is positive
    const Quat r = w.physics.rotation(w.car.body);
    return -rotate(r, Vec3{1, 0, 0}).y;
}

static void motorbikes() {
    // Stands, drives off straight, on both wheels, and stops again without tipping over
    for (const f32 dt : {1.0f / 30.0f, 1.0f / 60.0f}) {
        Track w(motorbike());
        w.dt = dt;
        w.ground();
        w.put({0, 1.2f, -400});
        w.run(3, {});
        CHECK(near(w.at().y, restHeight(w.tuning, kGravity)) < 0.03f && w.upright() > 0.999f && w.car.wheels[0].grounded && w.car.wheels[2].grounded);
        CHECK(!w.car.wheels[1].grounded && !w.car.wheels[3].grounded);
        const Vec3 before = w.at();
        w.run(5, {});
        CHECK(length(w.at() - before) < 0.02f);
        f32 lowest = 1;
        w.run(12, {1, 0, false}, [&] { lowest = w.upright() < lowest ? w.upright() : lowest; });
        CHECK(w.car.speed > 0.9f * w.tuning.topSpeed && near(w.at().x, 0) < 0.1f && lowest > 0.97f);
        const f32 fast = w.car.speed, from = w.at().z;
        w.run(fast / w.tuning.braking + 0.7f, {-1, 0, false}, [&] { lowest = w.upright() < lowest ? w.upright() : lowest; });
        if (w.car.speed >= 1.0f || lowest <= 0.95f) std::printf("bike dt %.3f: speed %.2f, upright %.3f\n", static_cast<double>(dt), static_cast<double>(w.car.speed), static_cast<double>(lowest));
        CHECK(w.car.speed < 1.0f && w.at().z - from < 1.5f * fast * fast / (2 * w.tuning.braking) && lowest > 0.95f);

        // Leans into the turn, the same to both sides, and comes up again after it
        f32 lean[2], x[2];
        for (int side = 0; side < 2; ++side) {
            Track b(motorbike());
            b.dt = dt;
            b.ground();
            b.put({0, 0.9f, 0});
            b.run(2, {1, 0, false});
            b.run(2, {0.3f, side ? -1.0f : 1.0f, false});
            lean[side] = leanOf(b), x[side] = b.at().x;
            b.run(2, {0.3f, 0, false});
            CHECK(b.upright() > 0.98f && b.recoveries == 0);
        }
        if (lean[0] <= 0.3f) std::printf("bike lean %.3f %.3f\n", static_cast<double>(lean[0]), static_cast<double>(lean[1]));
        CHECK(lean[0] > 0.3f && lean[0] < mealkit::detSin(0.9f) && near(lean[0], -lean[1]) < 0.02f && x[0] > 3.0f && near(x[0], -x[1]) < 0.1f);
    }
    // A jump: lands on its wheels, upright
    Track j(motorbike());
    j.ground();
    mealkit::physics::BodyDesc ramp;
    ramp.motion = mealkit::physics::Motion::Static;
    ramp.rotation = mealkit::detQuatFromAxisAngle({1, 0, 0}, -0.25f);
    ramp.position = {0, 0, 40};
    j.physics.createBox({4, 0.5f, 6}, ramp);
    j.put({0, 0.8f, 0});
    u32 air = 0;
    j.run(5, {1, 0, false}, [&] { air = j.car.airTicks > air ? j.car.airTicks : air; });
    j.run(2, {});
    CHECK(air > 10 && j.upright() > 0.98f && j.car.wheels[0].grounded && j.car.wheels[2].grounded && j.at().z > 50);
    // Knocked flat it stays down, then stands up by itself
    Track f(motorbike());
    f.ground();
    f.put({0, 1, 0});
    f.physics.setTransform(f.car.body, {0, 0.4f, 0}, mealkit::detQuatFromAxisAngle({0, 0, 1}, mealkit::kDetHalfPi));
    f.run(1, {});
    CHECK(f.upright() < 0.3f);
    f.run(4, {});
    CHECK(f.recoveries == 1 && f.upright() > 0.99f);
    // Wheel poses for drawing: two, in the middle
    CHECK(hasWheel(f.tuning, 0) && !hasWheel(f.tuning, 1) && hasWheel(f.tuning, 2) && !hasWheel(f.tuning, 3) && wheelCount(f.tuning) == 2);
}

// The system as a game runs it: what a car does becomes events, and a row gives it a boost
static void composed() {
    namespace sys = mealkit::systems;
    const char* text = R"(@format compose 1
kind Car
  use vehicle
    minJump 0.2
    minDrift 0.5
order
  vehicle
  flow
)";
    sys::Composition composition;
    std::vector<std::string> errors;
    CHECK(sys::parseComposition(text, "game.compose", composition, errors));
    sys::Runner runner;
    sys::ComponentStore parts;
    CHECK(runner.setup(composition, {"Car"}, parts, errors));
    mealkit::sim::Table<sys::FlowRow> flow;
    flow.ids = {"jump_boost"};
    flow.rows.emplace_back();
    flow.rows[0].when = "vehicle.landed";
    flow.rows[0].run = "vehicle.boost";
    flow.rows[0].amount = 50;
    flow.rows[0].duration = mealkit::Ticks::seconds(1.0f);
    CHECK(runner.setFlow(flow, errors));
    for (const std::string& e : errors) std::printf("%s\n", e.c_str());
    runner.place(parts, "Car", 0, 0);
    const u32 rate = mealkit::reflect::tickRate();
    Car car;
    Tuning t;
    const auto tick = [&](u32 at, DriveResult r) {
        runner.clearEvents();
        report(*parts.edit<Rules>("Car", 0, "vehicle"), car, r, t);
        runner.step(parts, at);
        return runner.events().size();
    };
    CHECK(tick(1, {2, false}) == 0); // a hop
    CHECK(tick(2, {rate, true}) == 2 && runner.events()[0].event.value == 1.0f);
    CHECK(parts.value("Car", 0, "enginePower", 1.0f) == 100.0f / 100.0f + 0.5f);
    CHECK(powered(t, 1.5f).topSpeed == t.topSpeed * 1.5f && powered(t, 0.0f).topSpeed == 1.0f);
    CHECK(tick(rate, {}) == 0 && parts.value("Car", 0, "enginePower", 1.0f) == 1.5f);
    tick(rate + 2, {});
    CHECK(parts.value("Car", 0, "enginePower", 1.0f) == 1.0f);
    car.wheels[2].sliding = true;
    car.speed = 10;
    u32 drifts = 0;
    for (u32 i = 0; i < rate; ++i) drifts += static_cast<u32>(tick(100 + i, {}));
    CHECK(drifts == 1);
    car.wheels[2].sliding = false;
    CHECK(tick(300, {}) == 1 && std::strcmp(runner.events()[0].system->events[runner.events()[0].event.event], "driftEnd") == 0 && runner.events()[0].event.value == 1.0f);
}

int main() {
    motorbikes();
    composed();
    standing();
    driving();
    steering();
    jumping();
    turnedOver();
    oddSettings();
    setups();
    sameAgain();
    view();
    if (g_failed) {
        std::printf("%d check(s) failed\n", g_failed);
        return 1;
    }
    std::printf("vehicle tests passed\n");
    return 0;
}
