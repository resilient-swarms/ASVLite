// ASVLite local visualizer — ImGui + ImPlot + OpenGL wave rendering
// Build: see build.sh

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "world.h"
#include "wave_renderer.h"

#include <memory>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>

// ── Orbit camera ─────────────────────────────────────────────────────────────
struct Camera {
    float azimuth   =   0.0f;   // degrees, 0 = camera south of target, looking north
    float elevation =  30.0f;   // degrees above horizontal
    float distance  = 180.0f;   // metres (kExtent * 1.5)

    glm::vec3 eye(glm::vec3 target) const {
        float el = glm::radians(elevation);
        float az = glm::radians(azimuth);
        return target + glm::vec3(
             distance * std::sin(az) * std::cos(el),
            -distance * std::cos(az) * std::cos(el),
             distance * std::sin(el));
    }

    void orbit(float daz, float del) {
        azimuth   += daz;
        elevation  = std::clamp(elevation - del, 5.0f, 85.0f);
    }

    void zoom(float factor) {
        distance = std::clamp(distance * factor, 5.0f, 400.0f);
    }

    void pan(float dx, float dy, glm::vec3& target) {
        float az    = glm::radians(azimuth);
        float scale = distance * 0.001f;
        glm::vec3 right  { std::cos(az), std::sin(az), 0.0f};
        glm::vec3 forward{-std::sin(az), std::cos(az), 0.0f};
        target -= right   * (dx * scale);
        target += forward * (dy * scale);
    }

    // World XY direction (e=east, n=north) → screen offset (x right, y down)
    std::pair<float,float> worldToScreen(float e, float n) const {
        float az = glm::radians(azimuth);
        return { e * std::cos(az) + n * std::sin(az),
                 e * std::sin(az) - n * std::cos(az) };
    }
};

// ── Screenshot helper ─────────────────────────────────────────────────────────
static void writePPM(const char* path, int W, int H) {
    std::vector<uint8_t> px(W * H * 3);
    glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    FILE* f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int r = H-1; r >= 0; --r)
        fwrite(&px[r * W * 3], 1, W * 3, f);
    fclose(f);
    fprintf(stdout, "Screenshot saved: %s\n", path);
}

int main(int argc, char** argv) {
    int   maxFrames = 0;
    char  screenshotPath[256] = {};
    float cli_hs    = -1.f;   // <0 = use default
    float cli_el    = -1.f;
    float cli_az    = -9999.f;
    float cli_dist  = -1.f;
    int   cli_speed = -1;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i],"--frames")     && i+1<argc) maxFrames = atoi(argv[++i]);
        if (!strcmp(argv[i],"--screenshot") && i+1<argc) strncpy(screenshotPath, argv[++i], 255);
        if (!strcmp(argv[i],"--hs")         && i+1<argc) cli_hs    = (float)atof(argv[++i]);
        if (!strcmp(argv[i],"--el")         && i+1<argc) cli_el    = (float)atof(argv[++i]);
        if (!strcmp(argv[i],"--az")         && i+1<argc) cli_az    = (float)atof(argv[++i]);
        if (!strcmp(argv[i],"--dist")       && i+1<argc) cli_dist  = (float)atof(argv[++i]);
        if (!strcmp(argv[i],"--speed")      && i+1<argc) cli_speed = atoi(argv[++i]);
    }

    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
    if (!glfwInit()) { fprintf(stderr,"glfwInit failed\n"); return 1; }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_VISIBLE, GLFW_TRUE);

    GLFWwindow* win = glfwCreateWindow(1600, 900, "ASVLite Visualizer", nullptr, nullptr);
    if (!win) { fprintf(stderr,"glfwCreateWindow failed\n"); glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) { fprintf(stderr,"glewInit failed\n"); return 1; }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(win, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    // Wave parameters — world is rebuilt when these change
    float waveHs      = 2.0f;
    float waveHeadDeg = 0.0f;   // CW from North, direction waves travel
    int   waveSeed    = 42;
    int   waveN       = 15;     // number of component waves (9 / 15 / 31)
    float prevHs      = waveHs;
    float prevHeadDeg = waveHeadDeg;
    int   prevSeed    = waveSeed;
    int   prevN       = waveN;

    // Initial conditions — applied on Restart; numAsvs change auto-rebuilds
    int   numAsvs     = 2;
    int   prevNumAsvs = numAsvs;
    float asvInitPos[4][2] = {{0.0f,0.0f},{20.0f,0.0f},{40.0f,0.0f},{60.0f,0.0f}};

    if (cli_hs >= 0.f) { waveHs = cli_hs; prevHs = waveHs; }

    // Build helper — always uses current params
    auto buildWorld = [&]() {
        std::vector<std::array<double,2>> pos(numAsvs);
        for (int i = 0; i < numAsvs; ++i) pos[i] = {asvInitPos[i][0], asvInitPos[i][1]};
        float hw = std::fmod(waveHeadDeg, 360.0f);
        return makeWorld(waveN, (double)waveHs, (double)glm::radians(hw), waveSeed, numAsvs, pos);
    };

    auto world = buildWorld();
    WaveRenderer wr;
    wr.init();

    int   speedSteps = 1;
    float zExag      = 3.0f;
    int   followAsv  = 0;

    Camera    cam;
    if (cli_el   >= 0.f)       cam.elevation = cli_el;
    if (cli_az   > -9998.f)    cam.azimuth   = cli_az;
    if (cli_dist >= 0.f)       cam.distance  = std::clamp(cli_dist, 5.0f, 400.0f);
    if (cli_speed > 0)         speedSteps    = cli_speed;
    glm::vec3 camTarget{0.0f, 0.0f, 0.0f};
    glm::vec3 panOffset{0.0f, 0.0f, 0.0f};  // world-space offset from follow target
    int       lastFollow = followAsv;

    // Per-ASV trajectory extractors
    auto trajX = [&](int idx) -> std::vector<float> {
        if (idx >= world->nAsvs()) return {};
        const auto& t = world->trajs[idx];
        std::vector<float> v; v.reserve(t.size());
        for (auto& p : t) v.push_back(p[0]);
        return v;
    };
    auto trajY = [&](int idx) -> std::vector<float> {
        if (idx >= world->nAsvs()) return {};
        const auto& t = world->trajs[idx];
        std::vector<float> v; v.reserve(t.size());
        for (auto& p : t) v.push_back(p[1]);
        return v;
    };

    // ASV display colours — orange, blue, green, yellow
    static const ImVec4 kAsvCols[] = {
        {1.00f, 0.44f, 0.26f, 1.0f},
        {0.26f, 0.70f, 1.00f, 1.0f},
        {0.35f, 0.85f, 0.40f, 1.0f},
        {0.95f, 0.80f, 0.20f, 1.0f},
    };

    int frame = 0;
    while (!glfwWindowShouldClose(win)) {
        if (maxFrames > 0 && frame >= maxFrames) break;
        glfwPollEvents();

        // Rebuild world if sea-state or ASV count changed
        bool seaChanged = (waveHs != prevHs || waveHeadDeg != prevHeadDeg ||
                           waveSeed != prevSeed || waveN != prevN);
        bool countChanged = (numAsvs != prevNumAsvs);
        if (seaChanged || countChanged) {
            prevHs = waveHs; prevHeadDeg = waveHeadDeg;
            prevSeed = waveSeed; prevN = waveN;
            prevNumAsvs = numAsvs;
            world = buildWorld();
            panOffset = glm::vec3(0, 0, 0);
            followAsv = std::min(followAsv, numAsvs - 1);
        }

        world->step((double)speedSteps);

        // camTarget = followed ASV position + accumulated pan offset
        auto stFollow = world->state(followAsv);
        if (followAsv != lastFollow) {
            panOffset  = glm::vec3(0.0f, 0.0f, 0.0f);
            lastFollow = followAsv;
        }
        camTarget = glm::vec3((float)stFollow.x, (float)stFollow.y, 0.0f) + panOffset;

        glm::vec3 camEye = cam.eye(camTarget);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        int winW, winH; glfwGetFramebufferSize(win, &winW, &winH);

        // ── Controls panel ──────────────────────────────────────────────────
        ImGui::SetNextWindowPos ({0, 0},             ImGuiCond_Always);
        ImGui::SetNextWindowSize({270, (float)winH}, ImGuiCond_Always);
        ImGui::Begin("Controls", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

        ImGui::SeparatorText("Simulation");
        if (ImGui::Button(world->paused ? "Resume##p" : "Pause##p", {122,0}))
            world->paused = !world->paused;
        ImGui::SameLine();
        if (ImGui::Button("Restart", {122,0})) {
            prevHs = waveHs; prevHeadDeg = waveHeadDeg;
            prevSeed = waveSeed; prevN = waveN;
            prevNumAsvs = numAsvs;
            world = buildWorld();
            panOffset = glm::vec3(0, 0, 0);
            followAsv = std::min(followAsv, numAsvs - 1);
        }
        ImGui::Spacing();
        ImGui::Text("Time: %.1f s", world->sim_time);
        ImGui::SliderInt("Speed (steps/fr)", &speedSteps, 1, 200);
        ImGui::SliderFloat("Z exaggeration",  &zExag, 1.0f, 10.0f);

        ImGui::SeparatorText("Initial Conditions");
        static const char* kAsvTypes[] = {"Smarty"};
        static int asvTypeIdx = 0;
        ImGui::Combo("ASV type", &asvTypeIdx, kAsvTypes, 1);
        ImGui::SliderInt("Num ASVs", &numAsvs, 1, 4);
        for (int i = 0; i < numAsvs; ++i) {
            char lbl[24]; snprintf(lbl, sizeof lbl, "ASV %d pos (m)", i);
            ImGui::DragFloat2(lbl, asvInitPos[i], 1.0f, -1000.0f, 1000.0f, "%.0f");
        }
        ImGui::TextDisabled("(positions apply on Restart)");

        ImGui::SeparatorText("Sea State");
        ImGui::SliderFloat("Hs (m)",         &waveHs,      0.1f, 8.0f,   "%.1f");
        ImGui::SliderFloat("Wave dir (deg)", &waveHeadDeg, 0.0f, 360.0f, "%.0f");
        ImGui::SliderInt  ("Seed",           &waveSeed,    0,    999);
        // N component waves: minimum safe odd N is 9 (Bretschneider spectrum constraint)
        static const char* kNLabels[] = {"9 (fast)", "15 (default)", "31 (realistic)"};
        static const int   kNVals[]   = {9, 15, 31};
        int nIdx = (waveN == 9) ? 0 : (waveN == 31) ? 2 : 1;
        if (ImGui::Combo("Wave components", &nIdx, kNLabels, 3))
            waveN = kNVals[nIdx];
        ImGui::TextDisabled("(sim restarts on change)");

        ImGui::SeparatorText("Rendering");
        ImGui::SliderInt  ("Mesh density",   &wr.meshN,     32,  256);
        ImGui::SliderFloat("Ripple detail",  &wr.rippleStr,  0.0f, 1.0f,    "%.2f");
        ImGui::SliderFloat("Sun glint",      &wr.glintPow,  10.0f, 1000.0f, "%.0f");
        ImGui::SliderFloat("Whitecaps",      &wr.foamAmt,    0.0f, 1.0f,    "%.2f");

        ImGui::SeparatorText("Camera");
        ImGui::Text("az %.0f  el %.0f  d %.0f m",
                    cam.azimuth, cam.elevation, cam.distance);
        if (ImGui::Button("Reset view")) {
            cam = Camera{};
            panOffset = glm::vec3(0.0f, 0.0f, 0.0f);
        }
        ImGui::TextDisabled("LMB drag: orbit");
        ImGui::TextDisabled("RMB drag: pan");
        ImGui::TextDisabled("Scroll: zoom");

        ImGui::SeparatorText("Follow");
        for (int i = 0; i < world->nAsvs(); ++i) {
            if (i > 0) ImGui::SameLine();
            char lbl[20]; snprintf(lbl, sizeof lbl, "ASV %d##f", i);
            ImGui::RadioButton(lbl, &followAsv, i);
        }

        for (int i = 0; i < world->nAsvs(); ++i) {
            char hdr[16]; snprintf(hdr, sizeof hdr, "ASV %d", i);
            ImGui::SeparatorText(hdr);
            auto st = world->state(i);
            ImGui::PushStyleColor(ImGuiCol_Text, kAsvCols[i % 4]);
            ImGui::Text("pos  (%.2f, %.2f, %.3f) m", st.x, st.y, st.z);
            ImGui::Text("yaw_N %.1f deg", st.yaw_N * 180.0 / M_PI);
            ImGui::PopStyleColor();
        }

        ImGui::End();

        // ── Close-up wave view — no padding, no title bar ────────────────────
        float panelX = 270.0f, panelW = (float)winW - 270.0f;
        float topH   = (float)winH * 0.62f;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,  ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::SetNextWindowPos ({panelX, 0},    ImGuiCond_Always);
        ImGui::SetNextWindowSize({panelW, topH}, ImGuiCond_Always);
        ImGui::Begin("Close-up", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar |
            ImGuiWindowFlags_NoTitleBar);
        ImGui::PopStyleVar(2);
        {
            ImVec2 avail = ImGui::GetContentRegionAvail();
            int vpW = std::max(16, (int)avail.x);
            int vpH = std::max(16, (int)avail.y);
            camEye = cam.eye(camTarget);
            wr.hs = waveHs;
            wr.render(*world, camEye, camTarget, zExag, vpW, vpH);

            ImGui::Image((ImTextureID)(intptr_t)wr.fboTexture(), avail, {0,1}, {1,0});
            ImVec2 imageMin = ImGui::GetItemRectMin();

            // Invisible button over the image to capture mouse events
            ImGui::SetCursorScreenPos(imageMin);
            ImGui::InvisibleButton("##waveview", avail,
                ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);

            if (ImGui::IsItemHovered()) {
                float wheel = ImGui::GetIO().MouseWheel;
                if (wheel != 0.0f) cam.zoom(1.0f - wheel * 0.12f);
            }
            if (ImGui::IsItemActive()) {
                ImVec2 d = ImGui::GetIO().MouseDelta;
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Left))
                    cam.orbit(d.x * 0.4f, d.y * 0.4f);
                if (ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
                    cam.pan(d.x, d.y, panOffset);
                    // Clamp pan so ASVs stay within the wave mesh (half-extent 240m, guard 60m)
                    panOffset.x = std::clamp(panOffset.x, -180.0f, 180.0f);
                    panOffset.y = std::clamp(panOffset.y, -180.0f, 180.0f);
                }
            }

            // ── Compass rose (top-right corner) ──────────────────────────────
            ImDrawList* dl = ImGui::GetWindowDrawList();
            float cr = 34.0f;
            ImVec2 cc{imageMin.x + avail.x - cr - 14, imageMin.y + cr + 14};
            dl->AddCircleFilled(cc, cr + 3, IM_COL32(0,0,0,110));
            dl->AddCircle      (cc, cr + 3, IM_COL32(255,255,255,55));

            struct CardDir { float e, n; const char* lbl; ImU32 col; };
            CardDir dirs[] = {
                { 0, 1, "N", IM_COL32(255, 85, 85, 255)},
                { 1, 0, "E", IM_COL32(190,190,190,255)},
                { 0,-1, "S", IM_COL32(190,190,190,255)},
                {-1, 0, "W", IM_COL32(190,190,190,255)},
            };
            for (auto& d2 : dirs) {
                auto [sx, sy] = cam.worldToScreen(d2.e, d2.n);
                dl->AddText({cc.x + sx*(cr-5) - 4, cc.y + sy*(cr-5) - 7}, d2.col, d2.lbl);
                if (d2.lbl[0] == 'N')
                    dl->AddLine(cc,
                        {cc.x + sx*(cr-10), cc.y + sy*(cr-10)},
                        IM_COL32(255, 85, 85, 220), 2.0f);
            }

            // Wave direction indicator (below compass)
            {
                float wdRad = glm::radians(waveHeadDeg);
                auto [sx2, sy2] = cam.worldToScreen(std::sin(wdRad), std::cos(wdRad));
                ImVec2 wcc{imageMin.x + avail.x - cr - 14, imageMin.y + cr*3 + 28};
                float wr2 = 20.0f;
                dl->AddCircleFilled(wcc, wr2, IM_COL32(0, 0, 0, 180));
                dl->AddCircle      (wcc, wr2, IM_COL32(255,255,255,120), 0, 1.5f);
                // Tail → head arrow in bright yellow-white
                ImVec2 tip {wcc.x + sx2*(wr2-4), wcc.y + sy2*(wr2-4)};
                ImVec2 tail{wcc.x - sx2*(wr2-8), wcc.y - sy2*(wr2-8)};
                dl->AddLine(tail, tip, IM_COL32(255,230,80,255), 2.5f);
                dl->AddCircleFilled(tip, 4.0f, IM_COL32(255,230,80,255));
                // Label with shadow for legibility
                ImVec2 lpos{wcc.x - 10, wcc.y + wr2 + 3};
                dl->AddText({lpos.x+1, lpos.y+1}, IM_COL32(0,0,0,200),   "waves");
                dl->AddText(lpos,                  IM_COL32(255,230,80,255), "waves");
            }
        }
        ImGui::End();

        // ── Trajectory view ─────────────────────────────────────────────────
        ImGui::SetNextWindowPos ({panelX, topH},               ImGuiCond_Always);
        ImGui::SetNextWindowSize({panelW, (float)winH - topH}, ImGuiCond_Always);
        ImGui::Begin("Trajectory", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        // Time clock
        {
            double t = world->sim_time;
            int mins  = (int)(t / 60.0);
            double s  = std::fmod(t, 60.0);
            ImGui::SameLine(ImGui::GetContentRegionAvail().x - 90);
            ImGui::Text("T  %02d:%04.1f", mins, s);
        }

        if (ImPlot::BeginPlot("##traj", ImGui::GetContentRegionAvail())) {
            ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_NoButtons);

            // Centroid of all ASVs + range to encompass all of them
            float sumX = 0, sumY = 0;
            for (int i = 0; i < world->nAsvs(); ++i) {
                auto st = world->state(i);
                sumX += (float)st.x; sumY += (float)st.y;
            }
            float cx = sumX / world->nAsvs();
            float cy = sumY / world->nAsvs();
            float maxDist = 0;
            for (int i = 0; i < world->nAsvs(); ++i) {
                auto st = world->state(i);
                float d = std::sqrt(((float)st.x-cx)*((float)st.x-cx) +
                                    ((float)st.y-cy)*((float)st.y-cy));
                maxDist = std::max(maxDist, d);
            }
            float rng = std::max(maxDist * 1.4f + 40.0f, 60.0f);
            ImPlot::SetupAxes("East (m)", "North (m)");
            ImPlot::SetupAxesLimits(cx-rng, cx+rng, cy-rng, cy+rng, ImGuiCond_Always);

            for (int i = 0; i < world->nAsvs(); ++i) {
                ImVec4 col = kAsvCols[i % 4];
                char lbl[16]; snprintf(lbl, sizeof lbl, "ASV %d", i);
                auto xi = trajX(i); auto yi = trajY(i);
                if (!xi.empty()) ImPlot::PlotLine(lbl, xi.data(), yi.data(), (int)xi.size(),
                    ImPlotSpec(ImPlotProp_LineColor, col, ImPlotProp_LineWeight, 1.5f));
                auto st = world->state(i);
                float px[1] = {(float)st.x}, py[1] = {(float)st.y};
                char slbl[16]; snprintf(slbl, sizeof slbl, "##p%d", i);
                ImPlot::PlotScatter(slbl, px, py, 1,
                    ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 8.0f,
                               ImPlotProp_MarkerFillColor, col, ImPlotProp_MarkerLineColor, col));
            }
            ImPlot::EndPlot();
        }
        ImGui::End();

        // ── Composite ───────────────────────────────────────────────────────
        ImGui::Render();
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, winW, winH);
        glClearColor(0.1f, 0.1f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        if (maxFrames > 0 && frame == maxFrames-1 && screenshotPath[0])
            writePPM(screenshotPath, winW, winH);

        glfwSwapBuffers(win);
        ++frame;
    }

    fprintf(stdout, "Rendered %d frames\n", frame);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
