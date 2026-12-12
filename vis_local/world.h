#pragma once
#include <ASVLite/asv.h>
#include <ASVLite/sea_surface.h>
#include <memory>
#include <vector>
#include <array>

// Smarty platform hull specification (ASVLite paper: diameter=0.32m, height=0.21m, draught=0.11m)
static const ASVLite::AsvSpecification kSmartySpec{.L_wl=0.32, .B_wl=0.32, .D=0.21, .T=0.11};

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
    std::vector<std::vector<std::array<float,2>>> trajs;  // trajs[asv_idx][point]

    virtual void step(double speed_mul = 1.0) = 0;
    virtual AsvState state(int idx) const     = 0;
    virtual int      nAsvs()        const     = 0;
    virtual double elevation(double wx, double wy) const = 0;
    virtual ~WorldBase() = default;
};

// ── Concrete world templated on number of wave components ─────────────────────
template<size_t kWN>
struct World : WorldBase {
    explicit World(double hs, double headN, int seed,
                   int n, const std::vector<std::array<double,2>>& initPos)
        : sea{hs, headN, seed}
    {
        trajs.resize(n);
        asvs.reserve(n);
        for (int i = 0; i < n; ++i)
            asvs.emplace_back(kSmartySpec, &sea,
                ASVLite::Geometry::Coordinates3D{initPos[i][0], initPos[i][1], 0.0},
                ASVLite::Geometry::Coordinates3D{0.0, 0.0, 0.0});
    }

    // Declaration order = initialisation order; sea must come before asvs.
    ASVLite::SeaSurface<kWN>         sea;
    std::vector<ASVLite::Asv<kWN>>   asvs;
    ASVLite::Geometry::Coordinates3D zero3d{};

    int nAsvs() const override { return (int)asvs.size(); }

    void step(double speed_mul = 1.0) override {
        if (paused) return;
        int steps = std::max(1, static_cast<int>(speed_mul));
        for (int s = 0; s < steps; ++s) {
            for (auto& asv : asvs) asv.step_simulation(zero3d, zero3d);
            sim_time += kDt;
            if (++traj_counter >= kTrajEvery) {
                traj_counter = 0;
                for (int i = 0; i < (int)asvs.size(); ++i) {
                    auto p = asvs[i].get_position();
                    trajs[i].push_back({(float)p.keys.x, (float)p.keys.y});
                }
            }
        }
    }

    AsvState state(int idx) const override {
        const auto& a = asvs[idx];
        auto pos = a.get_position();
        auto att = a.get_attitude();
        return {pos.keys.x, pos.keys.y, pos.keys.z,
                att.keys.x, att.keys.y, att.keys.z,
                kSmartySpec.L_wl, kSmartySpec.B_wl, kSmartySpec.D, kSmartySpec.T};
    }

    double elevation(double wx, double wy) const override {
        ASVLite::Geometry::Coordinates3D loc{wx, wy, 0.0};
        return sea.get_elevation(loc, sim_time);
    }
};

// Factory — only instantiates the three listed wave component counts
inline std::unique_ptr<WorldBase> makeWorld(
    int waveN, double hs, double headN, int seed,
    int nAsvs, const std::vector<std::array<double,2>>& initPos)
{
    switch (waveN) {
        case  9: return std::make_unique<World< 9>>(hs, headN, seed, nAsvs, initPos);
        case 31: return std::make_unique<World<31>>(hs, headN, seed, nAsvs, initPos);
        default: return std::make_unique<World<15>>(hs, headN, seed, nAsvs, initPos);
    }
}
