// ASVLite local visualizer — ImGui + ImPlot + OpenGL wave rendering
// Build: see build.sh

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include "world.h"
#include "wave_renderer.h"

#include <memory>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <string>

// ── Screenshot helper (--frames N --screenshot path.ppm) ──────────────────────
static void writePPM(const char* path, int W, int H) {
    std::vector<uint8_t> px(W * H * 3);
    glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    FILE* f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    // flip rows (OpenGL origin is bottom-left)
    for (int r = H-1; r >= 0; --r)
        fwrite(&px[r * W * 3], 1, W * 3, f);
    fclose(f);
    fprintf(stdout, "Screenshot saved: %s\n", path);
}

int main(int argc, char** argv) {
    // Parse --frames N --screenshot path
    int    maxFrames = 0;
    char   screenshotPath[256] = {};
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i],"--frames")     && i+1<argc) maxFrames = atoi(argv[++i]);
        if (!strcmp(argv[i],"--screenshot") && i+1<argc) strncpy(screenshotPath, argv[++i], 255);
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

    auto world = std::make_unique<World>();
    WaveRenderer wr;
    wr.init();

    // Simulation speed slider: steps per rendered frame
    int   speedSteps = 1;    // 1 = real-time (40ms/step at ~25fps)
    float zExag      = 3.0f; // wave z-exaggeration
    int   followAsv  = 0;    // which ASV to follow in close-up (-1=mean)

    // For trajectory plot we need flat arrays
    auto trajX = [&](int idx) -> std::vector<float> {
        const auto& t = (idx==0) ? world->traj0 : world->traj1;
        std::vector<float> v; v.reserve(t.size());
        for (auto& p : t) v.push_back(p[0]);
        return v;
    };
    auto trajY = [&](int idx) -> std::vector<float> {
        const auto& t = (idx==0) ? world->traj0 : world->traj1;
        std::vector<float> v; v.reserve(t.size());
        for (auto& p : t) v.push_back(p[1]);
        return v;
    };

    int frame = 0;
    while (!glfwWindowShouldClose(win)) {
        if (maxFrames > 0 && frame >= maxFrames) break;
        glfwPollEvents();

        // ── Advance simulation ──
        world->step((double)speedSteps);

        // ── Camera target: follow chosen ASV ──
        auto st = world->state(followAsv);
        float tx = (float)st.x, ty = (float)st.y;

        // ── Render wave close-up into FBO ──
        // Size from the ImGui panel — use a fixed 800×450 for simplicity
        // (will be driven by GetContentRegionAvail once the layout is set)
        wr.render(*world, tx, ty, zExag, 800, 450);

        // ── ImGui frame ──
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        int winW, winH; glfwGetFramebufferSize(win, &winW, &winH);

        // ── Controls panel ──────────────────────────────────────────────────
        ImGui::SetNextWindowPos({0, 0}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({260, (float)winH}, ImGuiCond_Always);
        ImGui::Begin("Controls", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

        ImGui::SeparatorText("Simulation");
        if (ImGui::Button(world->paused ? "Resume##p" : "Pause##p", {120,0}))
            world->paused = !world->paused;
        ImGui::SameLine();
        if (ImGui::Button("Restart", {120,0})) {
            world = std::make_unique<World>();
        }

        ImGui::Spacing();
        ImGui::Text("Time: %.1f s", world->sim_time);
        ImGui::SliderInt("Speed (steps/frame)", &speedSteps, 1, 200);
        ImGui::SliderFloat("Z exaggeration", &zExag, 1.0f, 10.0f);

        ImGui::SeparatorText("View");
        ImGui::Text("Follow ASV:");
        ImGui::RadioButton("ASV 0", &followAsv, 0); ImGui::SameLine();
        ImGui::RadioButton("ASV 1", &followAsv, 1);

        ImGui::SeparatorText("ASV 0");
        auto s0 = world->state(0);
        ImGui::Text("pos  (%.2f, %.2f, %.3f) m", s0.x, s0.y, s0.z);
        ImGui::Text("yaw_N %.1f°", s0.yaw_N * 180.0 / M_PI);

        ImGui::SeparatorText("ASV 1");
        auto s1 = world->state(1);
        ImGui::Text("pos  (%.2f, %.2f, %.3f) m", s1.x, s1.y, s1.z);
        ImGui::Text("yaw_N %.1f°", s1.yaw_N * 180.0 / M_PI);

        ImGui::End();

        // ── Close-up wave view ──────────────────────────────────────────────
        float panelX = 260.0f, panelW = (float)winW - 260.0f;
        float topH   = (float)winH * 0.60f;
        ImGui::SetNextWindowPos({panelX, 0}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({panelW, topH}, ImGuiCond_Always);
        ImGui::Begin("Close-up", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
        {
            ImVec2 avail = ImGui::GetContentRegionAvail();
            int vpW = std::max(16, (int)avail.x);
            int vpH = std::max(16, (int)avail.y);
            if (vpW != wr.fboW() || vpH != wr.fboH()) {
                // Re-render at correct size
                wr.render(*world, tx, ty, zExag, vpW, vpH);
            }
            // Flip UVs: OpenGL y=0 is bottom
            ImGui::Image((ImTextureID)(intptr_t)wr.fboTexture(),
                         avail, {0,1}, {1,0});
        }
        ImGui::End();

        // ── Trajectory view ─────────────────────────────────────────────────
        ImGui::SetNextWindowPos({panelX, topH}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({panelW, (float)winH - topH}, ImGuiCond_Always);
        ImGui::Begin("Trajectory", nullptr,
            ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        if (ImPlot::BeginPlot("##traj", ImGui::GetContentRegionAvail())) {
            ImPlot::SetupAxes("East (m)", "North (m)",
                              ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            auto x0 = trajX(0); auto y0 = trajY(0);
            auto x1 = trajX(1); auto y1 = trajY(1);
            if (!x0.empty()) ImPlot::PlotLine("ASV0", x0.data(), y0.data(), (int)x0.size());
            if (!x1.empty()) ImPlot::PlotLine("ASV1", x1.data(), y1.data(), (int)x1.size());
            // Current positions as scatter with explicit marker spec
            float cx0[1]={(float)s0.x}, cy0[1]={(float)s0.y};
            float cx1[1]={(float)s1.x}, cy1[1]={(float)s1.y};
            ImPlotSpec markerSpec(ImPlotProp_Marker, ImPlotMarker_Circle, ImPlotProp_MarkerSize, 8.0f);
            ImPlot::PlotScatter("##p0", cx0, cy0, 1, markerSpec);
            ImPlot::PlotScatter("##p1", cx1, cy1, 1, markerSpec);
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
