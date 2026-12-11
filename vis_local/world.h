#pragma once
#include <ASVLite/asv.h>
#include <ASVLite/sea_surface.h>
#include <memory>
#include <vector>
#include <array>

static constexpr int kNAsv = 2;

struct AsvState {
    double x, y, z;
    double roll, pitch, yaw_N;
    double L_wl, B_wl, D, T;
};

// ── Type-erased base ─────────────────────────────────────────────────────────
struct WorldBase {
    static constexpr double kDt     = 0.04;
    static constexpr int kTrajEvery = 10;

    bool   paused       = false;
    double sim_time     = 0.0;
    int    traj_counter = 0;
    std::vector<std::array<float,2>> traj0, traj1;

    virtual void step(double speed_mul = 1.0) = 0;
    virtual AsvState state(int idx) const     = 0;
    virtual double elevation(double wx, double wy) const = 0;
    virtual ~WorldBase() = default;
};

// ── Concrete world templated on number of wave components ─────────────────────
template<size_t kWN>
struct World : WorldBase {
    explicit World(double hs = 2.0, double headN = 0.0, int seed = 42)
        : sea{hs, headN, seed},
          asv0{spec, &sea, {0.0,  0.0, 0.0}, {0.0, 0.0, 0.0}},
          asv1{spec, &sea, {20.0, 0.0, 0.0}, {0.0, 0.0, 0.0}} {}

    // Declaration order = initialisation order; sea must come before asvs.
    ASVLite::SeaSurface<kWN>  sea;
    ASVLite::AsvSpecification spec{.L_wl=0.3, .B_wl=0.3, .D=0.3, .T=0.1};
    ASVLite::Asv<kWN>         asv0;
    ASVLite::Asv<kWN>         asv1;

    ASVLite::Geometry::Coordinates3D thrust_pos{};
    ASVLite::Geometry::Coordinates3D thrust_fwd{0.1, 0.0, 0.0};
    ASVLite::Geometry::Coordinates3D zero3d{};

    void step(double speed_mul = 1.0) override {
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

    AsvState state(int idx) const override {
        const auto& a = (idx == 0) ? asv0 : asv1;
        auto pos = a.get_position();
        auto att = a.get_attitude();
        return {pos.keys.x, pos.keys.y, pos.keys.z,
                att.keys.x, att.keys.y, att.keys.z,
                spec.L_wl, spec.B_wl, spec.D, spec.T};
    }

    double elevation(double wx, double wy) const override {
        ASVLite::Geometry::Coordinates3D loc{wx, wy, 0.0};
        return sea.get_elevation(loc, sim_time);
    }
};

// Factory — only instantiates the three listed sizes
inline std::unique_ptr<WorldBase> makeWorld(int n, double hs, double headN, int seed) {
    switch (n) {
        case  7: return std::make_unique<World< 7>>(hs, headN, seed);
        case 31: return std::make_unique<World<31>>(hs, headN, seed);
        default: return std::make_unique<World<15>>(hs, headN, seed);
    }
}
