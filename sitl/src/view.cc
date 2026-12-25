// Receive-only Gazebo Sim world. No physics engine, ROS executor, clock,
// control path or link back to the solver. Safe to start and stop in flight.
#include "wire.hh"
#include <gz/plugin/Register.hh>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/transport/Node.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace quad {
namespace sim = gz::sim;
namespace c = sim::components;
using Pose = gz::math::Pose3d;
using ECM = sim::EntityComponentManager;

class Viewer final : public sim::System, public sim::ISystemConfigure,
                     public sim::ISystemPreUpdate {
    int socketFd = -1;
    sim::Entity quad = sim::kNullEntity, flag = sim::kNullEntity;
    std::array<sim::Entity, 4> hubs{};
    std::array<Pose, 4> mounts{};
    unsigned messages = 0, connectedFrames = 0;
    gz::transport::Node node;
    gz::transport::Node::Publisher camera;

    void followOnOpen() {
        if (!camera.HasConnections()) {
            connectedFrames = 0;
            return;
        }
        // Harmonic reads follow_target from SDF but initializes mode to NONE.
        // Explicit FOLLOW after the GUI connects. Do not continuously override
        // a user's camera choices. Also works for a late-joining GUI.
        if (++connectedFrames != 45 && connectedFrames != 155) return;
        gz::msgs::CameraTrack msg;
        msg.set_track_mode(gz::msgs::CameraTrack::FOLLOW);
        msg.mutable_follow_target()->set_name("quad");
        auto *offset = msg.mutable_follow_offset();
        offset->set_x(-.56);
        offset->set_y(-.34);
        offset->set_z(.34);
        msg.set_track_pgain(1.0);
        msg.set_follow_pgain(1.0);
        camera.Publish(msg);
    }

    static sim::Entity model(const ECM &ecm, const char *name) {
        return ecm.EntityByComponents(c::Model(), c::Name(name));
    }

    void orient(ECM &ecm, sim::Entity entity, const Pose &pose) {
        ecm.SetComponentData<c::Pose>(entity, pose);
        ecm.SetChanged(entity, c::Pose::typeId, sim::ComponentState::PeriodicChange);
    }

    void initScene(ECM &ecm) {
        quad = model(ecm, "quad");
        flag = model(ecm, "windsock");
        if (!quad || !flag) std::_Exit(3);
        for (int i = 0; i < 4; ++i) {
            hubs[i] = sim::Model(quad).LinkByName(ecm, "rotor_" + std::to_string(i));
            if (!hubs[i]) std::_Exit(3);
            mounts[i] = ecm.Component<c::Pose>(hubs[i])->Data();
        }
    }

  public:
    ~Viewer() override {
        if (socketFd >= 0) close(socketFd);
    }

    void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                   ECM &, sim::EventManager &) override {
        camera = node.Advertise<gz::msgs::CameraTrack>("/gui/track");
        socketFd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_port = htons(9101);
        local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (socketFd < 0 || bind(socketFd, reinterpret_cast<sockaddr *>(&local), sizeof(local))) {
            std::perror("FOC viewer port 9101");
            std::_Exit(2);
        }
    }

    void PreUpdate(const sim::UpdateInfo &, ECM &ecm) override {
        if (!quad) initScene(ecm);
        followOnOpen();
        Frame latest{};
        for (int j = 0; j < 256; ++j) {
            Frame data{};
            const auto bytes = recv(socketFd, &data, sizeof(data), MSG_TRUNC);
            if (bytes < 0) break;
            if (bytes == sizeof(Frame) && data.tag == WireTag && data.tick) latest = data;
        }
        if (!latest.tick) return;
        const auto &s = latest;
        const Pose pose({s.x, s.y, s.z}, {s.qw, s.qx, s.qy, s.qz});
        if (!pose.IsFinite()) return;
        orient(ecm, quad, pose);
        for (int m = 0; m < 4; ++m) {
            auto mount = mounts[m];
            mount.Rot().SetFromEuler(0., 0., s.motors[m].visualAngle);
            orient(ecm, hubs[m], mount);
        }
        auto windPose = ecm.Component<c::Pose>(flag)->Data();
        windPose.Rot().SetFromEuler(0., std::atan2(1.0 - s.windZ, std::hypot(s.windX,s.windY)),
                                   std::atan2(s.windY, s.windX));
        orient(ecm, flag, windPose);
        if (++messages % 64 == 1) {
            std::fprintf(stderr, "Viewer frame %ld z=%.4f speed=%.1f %.1f %.1f %.1f rad/s\n",
                         s.tick, s.z, s.motors[0].spin, s.motors[1].spin,
                         s.motors[2].spin, s.motors[3].spin);
        }
    }
};
}
GZ_ADD_PLUGIN(quad::Viewer, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
