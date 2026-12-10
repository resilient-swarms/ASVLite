#pragma once
#include <ASVLite/asv.h>
#include <ASVLite/sea_surface.h>
#include <memory>
#include <vector>
#include <array>

// Number of wave components and ASVs — compile-time constants
static constexpr size_t kWN  = 15;   // wave components
static constexpr int    kNAsv = 2;   // number of ASVs

struct AsvState {
    double x, y, z;
    double roll, pitch, yaw_N;
    double L_wl, B_wl, D, T;
};

struct World {
    static constexpr double kHs    = 2.0;
    static constexpr double kHeadN = 0.0;   // waves from North
    static constexpr int    kSeed  = 42;
    static constexpr double kDt    = 0.04;  // 40 ms fixed step

    ASVLite::SeaSurface<kWN> sea{kHs, kHeadN, kSeed};

    ASVLite::AsvSpecification spec{.L_wl=0.3, .B_wl=0.3, .D=0.3, .T=0.1};

    // Both start facing North (yaw_N=0); separated 20m East
    ASVLite::Asv<kWN> asv0{spec, &sea, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    ASVLite::Asv<kWN> asv1{spec, &sea, {20.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};

    // Thrust: ASV0 gets 0.1N forward, ASV1 none
    ASVLite::Geometry::Coordinates3D thrust_pos{};
    ASVLite::Geometry::Coordinates3D thrust_fwd{0.1, 0.0, 0.0};
    ASVLite::Geometry::Coordinates3D zero3d{};

    double sim_time = 0.0;
    bool   paused   = false;

    // Trajectory: positions sampled every kTrajEvery steps
    static constexpr int kTrajEvery = 10;
    int traj_counter = 0;
    std::vector<std::array<float,2>> traj0, traj1;  // (x,y) in metres

    void step(double speed_mul = 1.0) {
        if (paused) return;
        int steps = std::max(1, static_cast<int>(speed_mul));
        for (int s = 0; s < steps; ++s) {
            asv0.step_simulation(thrust_pos, thrust_fwd);
            asv1.step_simulation(zero3d, zero3d);
            sim_time += kDt;
            if (++traj_counter >= kTrajEvery) {
                traj_counter = 0;
                auto p0 = asv0.get_position();
                auto p1 = asv1.get_position();
                traj0.push_back({(float)p0.keys.x, (float)p0.keys.y});
                traj1.push_back({(float)p1.keys.x, (float)p1.keys.y});
            }
        }
    }

    AsvState state(int idx) const {
        const auto& a = (idx == 0) ? asv0 : asv1;
        auto pos = a.get_position();
        auto att = a.get_attitude();
        return {pos.keys.x, pos.keys.y, pos.keys.z,
                att.keys.x, att.keys.y, att.keys.z,
                spec.L_wl, spec.B_wl, spec.D, spec.T};
    }

    // Sea elevation at world (x,y) — delegates to SeaSurface which owns the formula
    double elevation(double wx, double wy) const {
        ASVLite::Geometry::Coordinates3D loc{wx, wy, 0.0};
        return sea.get_elevation(loc, sim_time);
    }
};
