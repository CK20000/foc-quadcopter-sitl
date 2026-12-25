#include <gz/plugin/Register.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/System.hh>
#include <sdf/Root.hh>
#include <sdf/Element.hh>
#include "dynamics.hh"
#include <gz/sim/components/Pose.hh>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include "frames.hh"
#include "propulsion.h"
#include "timing.hh"
#include "flight.hh"
#include "trim.h"

namespace quad {
namespace sim = gz::sim;
using ECM = sim::EntityComponentManager;

[[noreturn]] void stop(const char *reason) {
    std::fprintf(stderr, "FOC SITL STOP: %s\n", reason);
    std::fflush(stderr);
    std::_Exit(2);
}

class System final : public sim::System, public sim::ISystemConfigure,
                     public sim::ISystemUpdate {
    sdf::Root scene;
    Flight flight;
    bool live = false;
    Dynamics physics;
    sim::Entity aircraft = sim::kNullEntity;
    Motion motion;
    PropulsionState prop{};
    float command[4]{}, contact[4]{};
    Vec breeze, gust, air;
    std::ofstream trace;

    Vec wind(double t) const {
        // Periodic, smooth 1.5 s gust. Clocked by the solver, never GUI time.
        const double phase = std::fmod(t, 7.0) - 3.0;
        if (phase <= 0.0 || phase >= 1.5) return breeze;
        const double s = std::sin(phase * 3.141592653589793 / 1.5);
        return breeze + gust * (s*s);
    }

    void benchTrace() {
        trace << ticks << ',' << motion.pose.Pos().Z() << ',' << motion.velocity.X()
              << ',' << motion.velocity.Y() << ',' << motion.velocity.Z()
              << ',' << air.X() << ',' << air.Y() << ',' << air.Z();
        for (int i = 0; i < 4; ++i) {
            trace << ',' << prop.rpm[i] << ',' << prop.idc[i] << ',' << prop.state[i]
                  << ',' << prop.load[i] << ',' << prop.resisted[i];
        }
        trace << '\n';
    }
    Timing timer;
    uint64_t ticks = 0;
    std::string mode;
    Meter meters[4]{};
    std::ofstream axes;

    void motors(bool free) {
        if (propulsion_step(command, contact, &prop)) stop("nonfinite command or motor result");
        if (mode != "trim") return;
        for (int i = 0; i < 4; ++i) {
            capture(&meters[i], propulsion_scope(i), prop.thrust[i],
                    std::abs(prop.omega[i]), prop.idc[i], free);
        }
    }

    void prepareStand() {
        float trim[4];
        std::ifstream input("trim.txt");
        for (float &u : trim) {
            if (!(input >> u) || u <= 0 || u > 1) stop("invalid trim input");
        }
        for (int k = 0; k < PRE_ROLL; ++k) {
            stand_input(k, trim, command);
            motors(false);
        }
    }

    void writeProbes() {
        // Signed fixtures through the identical frame conversion used in flight.
        std::ofstream out("packets.bin", std::ios::binary);
        for (int i = 0; i < 3; ++i) {
            for (int sign : {1,-1}) {
                Motion probe;
                Vec angles;
                angles[i] = sign * 8.0 * 3.141592653589793 / 180.0;
                probe.pose.Rot().SetFromEuler(angles);
                probe.pose.Pos()[i] = sign * 10.;
                probe.velocity[i] = sign * 3.;
                probe.rate[i] = sign * 0.5;
                probe.specific[i] = sign * G;
                ImuPacket bytes = probe.packet(Dt);
                out.write(reinterpret_cast<char *>(&bytes), sizeof(bytes));
            }
        }
        if (!out.good()) stop("could not write sensor fixtures");
    }

    void axisLog(const Motion &before) {
        const auto imu = motion.packet((ticks + 1) * Dt);
        const auto dw = (motion.rate - before.rate) / Dt;
        axes << ticks << ',' << dw.X() << ',' << dw.Y() << ',' << dw.Z();
        for (auto x : imu.gyro) axes << ',' << x;
        for (auto x : imu.accel) axes << ',' << x;
        axes << ',' << motion.velocity.Z() << '\n';
        if (ticks == 4) axes.close();
    }

    void finishStand() {
        FILE *fp = std::fopen("result.csv", "w");
        if (!fp) stop("no result file");
        summary(fp, command, meters, motion.pose.Pos().Z() - 3., motion.velocity.Z(),
                motion.rate.X(), motion.rate.Y(), motion.rate.Z());
        std::fclose(fp);
        const auto &w = timer.published;
        std::printf("tick_us=%.3f active_us=%.3f foc_us=%.3f p99_us=%.0f max_us=%.3f "
                    "overruns=%.0f rtf=%.4f\n", w.period, w.work, w.foc, w.p99work,
                    w.maxwork, w.overruns, w.rtf);
        std::fflush(stdout);
    }

  public:
    ~System() override {
        logger_stop();
        propulsion_destroy();
    }

    void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &plugin,
                   ECM &, sim::EventManager &) override {
        // WorldSdf in Harmonic may not exist yet during Configure. Use the
        // very file used to start this server, including all models and joints.
        const char *file = std::getenv("FOC_WORLD");
        const auto errors = scene.Load(file ? file : plugin->FilePath());
        for (const auto &err : errors) std::fprintf(stderr, "%s\n", err.Message().c_str());
        if (!errors.empty() || scene.WorldCount() != 1) stop("cannot parse world");
        try {
            physics.load(*scene.WorldByIndex(0));
        } catch (const std::exception &e) {
            stop(e.what());
        }
        physics.sample(motion);
        physics.broadPhase(motion);
        breeze = scene.WorldByIndex(0)->WindLinearVelocity();
        if (plugin->HasElement("gust")) gust = plugin->Get<Vec>("gust");
        const auto *run = std::getenv("FOC_RUN");
        if (!run) stop("select a run via launcher");
        mode = run;
        if ((mode == "trim" || mode == "axes") &&
            (physics.discs() || breeze.Length() > 0. || gust.Length() > 0.)) {
            stop("invalid stand: disable collisions and disturbances");
        }
        if (mode == "axes") {
            writeProbes();
            axes.open("axes.csv");
            axes << std::setprecision(14) << "tick,ax,ay,az,gx,gy,gz,fx,fy,fz,vz\n";
            return;
        }
        if (propulsion_init()) stop("cannot initialize four independent engines");
        live = mode == "flight";
        if ((live || mode == "impact") && logger_init()) stop("fault logger failed");
        if (live) {
            if (!physics.discs()) stop("flight world needs four prop colliders");
            if (!flight.start()) stop("could not open RC and SITL; check device and UDP ports");
        } else if (mode == "trim") {
            prepareStand();
        } else if (mode == "impact" || mode == "air" || mode == "rest") {
            trace.open("trace.csv");
            trace << std::setprecision(11) << "tick,z,vx,vy,vz,wind_x,wind_y,wind_z";
            for (int i = 0; i < 4; ++i) {
                for (const auto *key : {"rpm", "mag", "state", "load", "actual"}) {
                    trace << ',' << key << i;
                }
            }
            trace << '\n';
            if (mode == "impact") {
                prepareStand();
                physics.dropTest(1.5);
                physics.sample(motion);
            }
        } else stop("unknown scenario");
    }

    void Update(const sim::UpdateInfo &info, ECM &ecm) override {
        if (info.paused) return;
        // Amortize Gazebo server bookkeeping, NOT physics. A batch contains
        // either 1 or 8 independent 125 us DART ForwardStep calls, each with
        // its own motor/feedback and IMU UDP exchange. No coalesced forces.
        if (info.dt != Period && info.dt != Period * 8) stop("invalid solver cadence");
        if (!ticks) {
            aircraft = ecm.EntityByComponents(sim::components::Model(), sim::components::Name("quad"));
            if (aircraft == sim::kNullEntity) stop("missing model in Gazebo");
        }
        for (auto step = info.dt / Period; step > 0; --step) tick();
        ecm.SetComponentData<sim::components::Pose>(aircraft, motion.pose);
    }

  private:
    void tick() {
        if (live) flight.pace();
        timer.begin();
        if (live && !flight.receive(ticks, command)) stop("motor socket failed");
        if (mode == "axes") {
            // First tick pure free fall, then a calibrated pulse on each hub.
            prop = {};
            if (ticks >= 1 && ticks <= 4) {
                const auto i = ticks - 1;
                prop.thrust[i] = 1.f;
                prop.torque[i] = -spin_sign[i] * K_DRAG_TORQUE / K_THRUST_REAL;
            }
        } else if (mode != "air") {
            const auto t0 = Clock::now();
            motors(true);
            timer.motor(t0);
        }
        physics.broadPhase(motion);
        const Vec up = motion.pose.Rot().RotateVector(Vec::UnitZ);
        for (unsigned i = 0; i < 4; ++i) {
            // Wrench at the individual hub. DART, not this system, computes r x F.
            physics.rotor(i, up * prop.thrust[i], up * prop.torque[i]);
        }
        const Vec angular = motion.pose.Rot().RotateVector(motion.rate);
        air = wind(ticks * Dt);
        physics.body((air - motion.velocity) * (0.650 * 0.25), -angular * (0.005 * 2.));
        Motion before = motion;
        physics.step(motion);
        physics.loads(contact, before, motion); // applied on the next six PWM cycles; no sticky load
        if (trace.is_open() && (mode == "impact" || ticks % 80 == 0)) benchTrace();
        if (!motion.pose.IsFinite() || !motion.rate.IsFinite() || !motion.specific.IsFinite()) {
            stop("invalid body motion");
        }
        if (mode == "axes" && ticks <= 4) axisLog(before);
        if (live || mode == "impact") logger_record((ticks + 1) * Dt, &prop);
        if (live) flight.publish(ticks + 1, motion, air, prop, timer.published);
        timer.end();
        ++ticks;
        if (mode == "trim" && ticks == FREE_TICKS) finishStand();
        if (mode == "rest" && ticks % 8000 == 0) {
            const auto &w = timer.published;
            std::printf("Rest work %.2f period %.2f p99 %.0f over %.0f\n", w.work, w.period,
                        w.p99work, w.overruns);
        }
    }
};
}  // namespace quad

GZ_ADD_PLUGIN(quad::System, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemUpdate)
