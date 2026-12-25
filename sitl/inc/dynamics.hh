#pragma once
#include <gz/math/eigen3/Conversions.hh>
#include <gz/plugin/Loader.hh>
#include <gz/physics/FindFeatures.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/GetContacts.hh>
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/InstallationDirectories.hh>
#include <gz/physics/Link.hh>
#include <gz/physics/World.hh>
#include <gz/physics/RemoveEntities.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <vector>
#include <gz/physics/RequestEngine.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <sdf/World.hh>
#include <array>
#include <algorithm>
#include <chrono>
#include <stdexcept>
#include "frames.hh"

namespace quad {
namespace phys = gz::physics;
using gz::math::eigen3::convert;

// Use Harmonic's own engine via its public feature API. The standard scene
// pose-delta stream filters tiny motions. Do not differentiate that stream at
// 8 kHz. Sample the engine frame immediately after each real ForwardStep.
struct Required : phys::FeatureList<phys::sdf::ConstructSdfWorld,
    phys::sdf::ConstructSdfModel, phys::RemoveModelFromWorld,
    phys::GetModelFromWorld, phys::GetLinkFromModel, phys::AddLinkExternalForceTorque,
    phys::LinkFrameSemantics, phys::ForwardStep,
    phys::GetShapeFromLink, phys::GetContactsFromLastStepFeature, phys::CollisionDetector, phys::SetFreeGroupWorldVelocity> {};

class Dynamics {
    using Policy = phys::FeaturePolicy3d;
    using Body = phys::LinkPtr<Policy, Required>;
    gz::plugin::Loader loader;
    phys::EnginePtr<Policy, Required> engine;
    phys::WorldPtr<Policy, Required> world;
    Body base;
    std::array<size_t, 4> discId{};
    bool haveDiscs = false, soleFloor = false, clearOfObjects = false;
    bool canSkipReadback(const Motion &s) const {
        // Only an unrotated flat ground plane remains active. No prop can be
        // in its manifold when this entire conservative envelope is above it.
        // This never skips collision detection, constraints or a physics tick.
        const auto up = s.pose.Rot().RotateVector(Vec::UnitZ);
        return clearOfObjects && up.Z() > 0 &&
               s.pose.Pos().Z() > .04 + .24 * std::hypot(up.X(), up.Y());
    }
    std::array<Body, 4> rotors;
    phys::ForwardStep::Input input;
    phys::ForwardStep::Output output;
    phys::ForwardStep::State state;

    // Conservative broad phase for the static course only. DART is still
    // responsible for every narrow phase, contact, force and integration.
    // All model SDF stays resident in the Gazebo scene. Only activate distant
    // immovable DART objects when the quad approaches their bounding boxes.
    struct Obstacle {
        const sdf::Model *model;
        Vec lo{1e10, 1e10, 1e10};
        Vec hi{-1e10, -1e10, -1e10};
        bool active = true;
    };
    std::vector<Obstacle> fixed;

    void indexCourse(const sdf::World &scene) {
        for (uint64_t i = 0; i < scene.ModelCount(); ++i) {
            const auto *model = scene.ModelByIndex(i);
            if (!model->Static() || model->Name() == "apron" || model->LinkCount() != 1 ||
                model->ModelCount() || !model->PoseRelativeTo().empty()) continue;
            const auto *link = model->LinkByIndex(0);
            if (!link->PoseRelativeTo().empty() || !link->CollisionCount()) continue;
            Obstacle obstacle{model};
            bool supported = true;
            for (uint64_t k = 0; k < link->CollisionCount(); ++k) {
                const auto *c = link->CollisionByIndex(k);
                const auto pose = model->RawPose() * link->RawPose() * c->RawPose();
                const auto *g = c->Geom();
                Vec half;
                if (!c->PoseRelativeTo().empty()) supported = false;
                if (const auto *box = g->BoxShape()) half = box->Size() * 0.5;
                else if (const auto *cyl = g->CylinderShape()) {
                    half = Vec(cyl->Radius(), cyl->Radius(), 0.5*cyl->Length());
                } else {
                    supported = false;
                    break;
                }
                for (int j = 0; j < 8; ++j) {
                    Vec corner = half;
                    for (int a = 0; a < 3; ++a) {
                        if (j & (1 << a)) corner[a] *= -1;
                    }
                    const Vec p = pose.Pos() + pose.Rot().RotateVector(corner);
                    obstacle.lo.Min(p);
                    obstacle.hi.Max(p);
                }
            }
            if (supported) fixed.push_back(obstacle);
        }
    }


  public:
    void load(const sdf::World &scene) {
        const auto lib = phys::getEngineInstallDir() + "/libgz-physics-dartsim-plugin.so";
        loader.LoadLib(lib);
        for (const auto &name : phys::FindFeatures3d<Required>::From(loader)) {
            engine = phys::RequestEngine3d<Required>::From(loader.Instantiate(name));
            if (engine) break;
        }
        if (!engine) throw std::runtime_error("Missing Harmonic DART engine: " + lib);
        world = engine->ConstructWorld(scene);
        if (!world) throw std::runtime_error("Could not construct SDF world");
        indexCourse(scene);
        soleFloor = scene.ModelByName("apron") && scene.ModelCount() == 2 + fixed.size();
        std::fprintf(stderr, "DART collision backend: %s\n", world->GetCollisionDetector().c_str());
        auto model = world->GetModel("quad");
        if (!model) throw std::runtime_error("No quad in world");
        base = model->GetLink("base_link");
        if (!base) throw std::runtime_error("No base link");
        for (unsigned i = 0; i < 4; ++i) {
            rotors[i] = model->GetLink("rotor_" + std::to_string(i));
            if (!rotors[i]) throw std::runtime_error("Missing rotor link");
            auto count = rotors[i]->GetShapeCount();
            if (i == 0) haveDiscs = count == 1;
            if (count != static_cast<size_t>(haveDiscs)) {
                throw std::runtime_error("Require one disc per rotor, or none on the free stand");
            }
            if (haveDiscs) discId[i] = rotors[i]->GetShape(0)->EntityID();
        }
        input.Get<std::chrono::steady_clock::duration>() = std::chrono::microseconds(125);
    }

    void broadPhase(const Motion &state) {
        // Every point on the assembled quad is inside a 0.24 m sphere. Use
        // 0.80 m, an extra two steps of travel and a wide unload hysteresis.
        const double near = .80 + 2. * Dt * state.velocity.Length();
        clearOfObjects = soleFloor;
        for (auto &s : fixed) {
            const double range = s.active ? near + .65 : near;
            const auto &p = state.pose.Pos();
            bool close = true;
            for (int i = 0; i < 3; ++i) {
                if (p[i] < s.lo[i]-range || p[i] > s.hi[i]+range) close = false;
            }
            if (close) clearOfObjects = false;
            if (close == s.active) continue;
            if (close) {
                if (!world->ConstructModel(*s.model)) throw std::runtime_error("Obstacle activation failed");
            } else {
                if (!world->RemoveModel(s.model->Name())) throw std::runtime_error("Obstacle removal failed");
            }
            s.active = close;
        }
    }

    void rotor(unsigned i, const Vec &force, const Vec &torque) {
        rotors[i]->AddExternalForce(convert(force));
        rotors[i]->AddExternalTorque(convert(torque));
    }

    void body(const Vec &force, const Vec &torque) {
        base->AddExternalForce(convert(force));
        base->AddExternalTorque(convert(torque));
    }

    void sample(Motion &motion) const {
        const auto frame = base->FrameDataRelativeToWorld();
        const Vec v = convert(frame.linearVelocity);
        const Vec acceleration = (v - motion.velocity) / Dt;
        motion.pose = convert(frame.pose);
        motion.velocity = v;
        const auto &q = motion.pose.Rot();
        motion.rate = q.RotateVectorReverse(convert(frame.angularVelocity));
        motion.specific = q.RotateVectorReverse(acceleration + Vec(0, 0, G));
    }

    void dropTest(double speed) {
        base->FindFreeGroup()->SetWorldLinearVelocity(Eigen::Vector3d(0, 0, -speed));
    }

    bool discs() const { return haveDiscs; }

    void loads(float (&next)[4], const Motion &before, const Motion &after) {
        // One swept cylinder per rotor; identify *both* sides by DART collision
        // identity. Body/landing-gear contacts must never brake a motor.
        std::fill_n(next, 4, 0.f);
        if (!haveDiscs || (canSkipReadback(before) && canSkipReadback(after))) return;
        using Contacts = phys::GetContactsFromLastStepFeature::World<Policy, Required>;
        for (const auto &contact : world->GetContactsFromLastStep()) {
            const auto &point = contact.Get<Contacts::ContactPoint>();
            for (size_t m = 0; m < 4; ++m) {
                if (discId[m] != point.collision1->EntityID() &&
                    discId[m] != point.collision2->EntityID()) continue;
                const auto *data = contact.Query<Contacts::ExtraContactData>();
                if (!data) throw std::runtime_error("DART did not supply contact forces");
                const auto frame = rotors[m]->FrameDataRelativeToWorld();
                const Eigen::Vector3d local = frame.pose.inverse() * point.point;
                // Proxy for blade friction at the resolved point on the swept
                // disc. Normal force is in newtons. No fake stalled flag.
                const double radius = std::clamp(std::hypot(local.x(), local.y()), .006, .0635);
                const double normal = std::abs(data->force.dot(data->normal));
                next[m] += static_cast<float>(0.35 * radius * normal);
            }
        }
    }

    void step(Motion &motion) {
        world->Step(output, state, input);
        sample(motion);
    }
};
}
