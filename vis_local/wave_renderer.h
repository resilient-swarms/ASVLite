#pragma once
#include <GL/glew.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <vector>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <algorithm>
#include "world.h"

// ── Shader sources ────────────────────────────────────────────────────────────

static const char* kWaveVert = R"GLSL(
#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNorm;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNorm;
out vec3 vWorldPos;
void main() {
    vec4 wp   = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNorm     = mat3(transpose(inverse(uModel))) * aNorm;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)GLSL";

// Video-game quality ocean shader:
//   - CPU mesh provides physical wave shapes (from ASVLite SeaSurface)
//   - Animated procedural ripples for sub-metre surface detail
//   - Bright turquoise/cyan palette with whitecaps at crests
//   - Fresnel sky reflection, sharp specular sun glint
//   - Subsurface scatter hint in deep troughs
static const char* kWaveFrag = R"GLSL(
#version 330 core
in  vec3 vNorm;
in  vec3 vWorldPos;
out vec4 fragColor;

uniform vec3  uLightDir;
uniform vec3  uCamEye;
uniform float uZExag;
uniform float uTime;
uniform float uRippleStr;   // procedural ripple normal strength  (0=flat, 1=choppy)
uniform float uGlintPow;    // sun glint Blinn-Phong exponent     (high=sharp, low=broad)
uniform float uFoamAmt;     // whitecap/foam mix at crests        (0=none, 1=full)
uniform float uHs;          // significant wave height (m) — scales colour/foam to sea state

void main() {
    vec3 N = normalize(vNorm);

    // Procedural ripple detail — two crossed wave families, animated
    vec2  p  = vWorldPos.xy;
    float t  = uTime;
    float nx = sin(p.x * 0.52 + p.y * 0.31 + t * 1.9) * 0.24
             + sin(p.x * 0.94 - p.y * 0.57 + t * 2.7) * 0.13;
    float ny = sin(p.y * 0.48 - p.x * 0.39 + t * 1.5) * 0.24
             + sin(p.y * 0.82 + p.x * 0.51 + t * 2.1) * 0.13;
    N = normalize(N + vec3(nx, ny, 0.0) * uRippleStr);

    // Accurate per-pixel view direction (changes as user orbits)
    vec3  V   = normalize(uCamEye - vWorldPos);
    vec3  L   = normalize(uLightDir);
    vec3  H   = normalize(L + V);
    float NdL = max(dot(N, L), 0.0);
    float NdH = max(dot(N, H), 0.0);
    float NdV = max(dot(N, V), 0.0);

    // Water height normalised 0=trough 1=crest, scaled to sea state
    float h   = vWorldPos.z / uZExag;
    float t01 = clamp(h / max(uHs, 0.5) + 0.5, 0.0, 1.0);

    // Water colour: deep blue → mid turquoise → bright cyan
    vec3 deepCol  = vec3(0.02, 0.10, 0.36);
    vec3 midCol   = vec3(0.04, 0.44, 0.66);
    vec3 crestCol = vec3(0.10, 0.76, 0.84);
    vec3 baseCol  = mix(deepCol, mix(midCol, crestCol, t01 * t01), sqrt(t01));

    // Fresnel: glancing angles reflect sky
    float fresnel = pow(1.0 - NdV, 4.0);
    vec3  skyCol  = vec3(0.52, 0.76, 0.96);
    vec3  col     = mix(baseCol, skyCol, fresnel * 0.60);

    // Diffuse with generous ambient floor (no pure-black troughs)
    col = col * (0.48 + 0.52 * NdL);

    // Sharp sun glint (BlinnPhong)
    col += vec3(1.00, 0.97, 0.88) * pow(NdH, uGlintPow) * 2.2;

    // Distance to camera — used for both foam fade and fog
    float rawDist = length(uCamEye - vWorldPos);

    // Whitecaps: noise breaks up blocky mesh-resolution patches; fade with distance
    float fnoise = sin(p.x * 6.3 + t * 1.3) * sin(p.y * 4.9 - t * 0.8) * 0.06
                 + sin(p.x * 11.7 - p.y * 8.1 + t * 2.1) * 0.03;
    float foamFade = clamp(1.0 - rawDist / 150.0, 0.0, 1.0);
    float foam = smoothstep(0.68, 0.94, t01 + fnoise);
    col = mix(col, vec3(0.92, 0.97, 1.00), foam * uFoamAmt * foamFade);

    // Subsurface scatter: upward-facing troughs glow blue-green
    float upward = max(dot(N, vec3(0,0,1)), 0.0);
    col += vec3(0.00, 0.06, 0.15) * upward * (1.0 - t01) * 0.6;

    // Distance fog: fades finite grid edges seamlessly into sky
    float fogDist = max(0.0, rawDist - 80.0);  // first 80 m from camera stays clear
    float fogF    = exp(-fogDist * fogDist * 0.00001);
    vec3  fogCol  = vec3(0.20, 0.50, 0.75);    // horizon ocean — matches background plane
    fragColor = vec4(mix(fogCol, clamp(col, 0.0, 1.0), fogF), 1.0);
}
)GLSL";

static const char* kHullVert = R"GLSL(
#version 330 core
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); }
)GLSL";

static const char* kHullFrag = R"GLSL(
#version 330 core
uniform vec3 uColor;
out vec4 fragColor;
void main() { fragColor = vec4(uColor, 1.0); }
)GLSL";

// ── Helpers ───────────────────────────────────────────────────────────────────

static GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char buf[512]; glGetShaderInfoLog(s,512,nullptr,buf); fprintf(stderr,"Shader: %s\n",buf); }
    return s;
}
static GLuint linkProgram(const char* vert, const char* frag) {
    GLuint vs=compileShader(GL_VERTEX_SHADER,vert), fs=compileShader(GL_FRAGMENT_SHADER,frag);
    GLuint p=glCreateProgram();
    glAttachShader(p,vs); glAttachShader(p,fs); glLinkProgram(p);
    glDeleteShader(vs); glDeleteShader(fs);
    return p;
}

// ── WaveRenderer ──────────────────────────────────────────────────────────────

class WaveRenderer {
public:
    // Camera-aligned grid: wide perpendicular to view; depth scales with camera distance.
    static constexpr float kExtentRight = 500.0f;
    static constexpr float kExtentFwdMin = 200.0f;

    // Public knobs — change any of these between frames; mesh rebuilds automatically.
    int   meshN     = 128;    // grid vertices per side (32–256)
    float rippleStr = 0.40f;  // procedural ripple normal strength
    float glintPow  = 350.0f; // sun glint Blinn-Phong exponent
    float foamAmt   = 0.85f;  // whitecap mix at crests
    float hs        = 2.0f;   // significant wave height (m) — set from sea-state params

    WaveRenderer() = default;

    void init() {
        waveProg_ = linkProgram(kWaveVert, kWaveFrag);
        hullProg_ = linkProgram(kHullVert, kHullFrag);

        glGenVertexArrays(1, &waveVao_); glGenBuffers(1, &waveVbo_); glGenBuffers(1, &waveEbo_);
        glBindVertexArray(waveVao_);
        glBindBuffer(GL_ARRAY_BUFFER, waveVbo_);
        glBufferData(GL_ARRAY_BUFFER, 4, nullptr, GL_DYNAMIC_DRAW);       // placeholder
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, waveEbo_);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, 4, nullptr, GL_DYNAMIC_DRAW); // placeholder
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, (void*)0);  glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, (void*)12); glEnableVertexAttribArray(1);
        glBindVertexArray(0);
        rebuildMesh(meshN);  // upload real data

        glGenVertexArrays(1, &hullVao_); glGenBuffers(1, &hullVbo_);

        // Background ocean plane at z=0, ±2000 m — rendered depth-write-off
        static const float kBgPts[] = {
            -2000,-2000,0,  2000,-2000,0,  2000, 2000,0,
            -2000,-2000,0,  2000, 2000,0, -2000, 2000,0
        };
        glGenVertexArrays(1, &bgVao_); glGenBuffers(1, &bgVbo_);
        glBindVertexArray(bgVao_);
        glBindBuffer(GL_ARRAY_BUFFER, bgVbo_);
        glBufferData(GL_ARRAY_BUFFER, sizeof(kBgPts), kBgPts, GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, nullptr);
        glEnableVertexAttribArray(0);
        glBindVertexArray(0);

        initFbo(1280, 720);
    }

    void initFbo(int W, int H) {
        if (fbo_) {
            glDeleteFramebuffers(1,&fbo_);
            glDeleteTextures(1,&fboTex_);
            glDeleteRenderbuffers(1,&fboDepth_);
        }
        fboW_=W; fboH_=H;
        glGenFramebuffers(1,&fbo_);
        glBindFramebuffer(GL_FRAMEBUFFER,fbo_);
        glGenTextures(1,&fboTex_);
        glBindTexture(GL_TEXTURE_2D,fboTex_);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGB,W,H,0,GL_RGB,GL_UNSIGNED_BYTE,nullptr);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,fboTex_,0);
        glGenRenderbuffers(1,&fboDepth_);
        glBindRenderbuffer(GL_RENDERBUFFER,fboDepth_);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_DEPTH_COMPONENT24,W,H);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER,GL_DEPTH_ATTACHMENT,GL_RENDERBUFFER,fboDepth_);
        glBindFramebuffer(GL_FRAMEBUFFER,0);
    }

    void render(const WorldBase& world,
                glm::vec3 camEye, glm::vec3 camTarget,
                float zExag, int vpW, int vpH)
    {
        if (vpW != fboW_ || vpH != fboH_) initFbo(vpW, vpH);
        int N = std::clamp(meshN, 32, 256);
        if (N != meshN_) rebuildMesh(N);

        int   N1    = N + 1;
        // Extend grid depth to reach camera — prevents mesh vanishing at low elevation / far zoom
        float camHorizDist = glm::length(glm::vec2(camEye.x - camTarget.x, camEye.y - camTarget.y));
        float extFwd = std::max(kExtentFwdMin, camHorizDist * 1.15f);
        float stepR = 2.0f * kExtentRight / N;
        float stepF = 2.0f * extFwd       / N;

        // Camera azimuth from eye→target direction in XY plane
        float az  = std::atan2(camEye.x - camTarget.x, -(camEye.y - camTarget.y));
        float caz = std::cos(az), saz = std::sin(az);

        // Rebuild vertex heights on camera-aligned grid
        for (int r = 0; r < N1; ++r) {
            float v = -extFwd + r * stepF;
            for (int c = 0; c < N1; ++c) {
                float u  = -kExtentRight + c * stepR;
                float wx =  camTarget.x + u * caz - v * saz;
                float wy =  camTarget.y + u * saz + v * caz;
                int   b  = (r * N1 + c) * 6;
                verts_[b+0] = wx;
                verts_[b+1] = wy;
                verts_[b+2] = (float)world.elevation(wx, wy) * zExag;
            }
        }

        // Central-difference normals (world-space, accounts for camera orientation)
        for (int r = 0; r < N1; ++r)
            for (int c = 0; c < N1; ++c) {
                int cl = std::max(c-1,0), cr2 = std::min(c+1,N);
                int rl = std::max(r-1,0), rr  = std::min(r+1,N);
                float Dzc = (verts_[(r*N1+cr2)*6+2] - verts_[(r*N1+cl)*6+2]) / (cr2-cl);
                float Dzr = (verts_[(rr*N1+c)*6+2]  - verts_[(rl*N1+c)*6+2]) / (rr-rl);
                glm::vec3 n = glm::normalize(glm::vec3(
                     stepR * saz * Dzr - stepF * caz * Dzc,
                    -stepF * saz * Dzc - stepR * caz * Dzr,
                     stepR * stepF));
                int b = (r*N1+c)*6;
                verts_[b+3]=n.x; verts_[b+4]=n.y; verts_[b+5]=n.z;
            }

        glBindBuffer(GL_ARRAY_BUFFER, waveVbo_);
        glBufferSubData(GL_ARRAY_BUFFER, 0, verts_.size()*4, verts_.data());

        glm::mat4 view  = glm::lookAt(camEye, camTarget, glm::vec3(0,0,1));
        float     aspect= (float)vpW / vpH;
        glm::mat4 proj  = glm::perspective(glm::radians(55.0f), aspect, 0.5f, 2000.0f);
        glm::mat4 mvp   = proj * view;
        glm::mat4 mdl   = glm::mat4(1.0f);

        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glViewport(0, 0, vpW, vpH);
        glEnable(GL_DEPTH_TEST);
        glClearColor(0.20f, 0.50f, 0.75f, 1.0f);  // ocean horizon (matches bg plane + fog)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // Background ocean plane — depth-write disabled so wave troughs aren't occluded
        {
            glm::mat4 bgModel = glm::translate(glm::mat4(1.0f),
                                               glm::vec3(camTarget.x, camTarget.y, 0.0f));
            glm::mat4 bgMVP   = proj * view * bgModel;
            glm::vec3 bgCol{0.20f, 0.50f, 0.75f};
            glDepthMask(GL_FALSE);
            glUseProgram(hullProg_);
            glUniformMatrix4fv(glGetUniformLocation(hullProg_,"uMVP"),   1,GL_FALSE,glm::value_ptr(bgMVP));
            glUniform3fv      (glGetUniformLocation(hullProg_,"uColor"), 1,          glm::value_ptr(bgCol));
            glBindVertexArray(bgVao_);
            glDrawArrays(GL_TRIANGLES, 0, 6);
            glDepthMask(GL_TRUE);
        }

        // Wave mesh
        glm::vec3 lightDir = glm::normalize(glm::vec3(1.0f, 0.4f, 1.2f));
        glUseProgram(waveProg_);
        glUniformMatrix4fv(glGetUniformLocation(waveProg_,"uMVP"),   1,GL_FALSE,glm::value_ptr(mvp));
        glUniformMatrix4fv(glGetUniformLocation(waveProg_,"uModel"), 1,GL_FALSE,glm::value_ptr(mdl));
        glUniform3fv(glGetUniformLocation(waveProg_,"uLightDir"),  1, glm::value_ptr(lightDir));
        glUniform3fv(glGetUniformLocation(waveProg_,"uCamEye"),    1, glm::value_ptr(camEye));
        glUniform1f (glGetUniformLocation(waveProg_,"uZExag"),     zExag);
        glUniform1f (glGetUniformLocation(waveProg_,"uTime"),      (float)world.sim_time);
        glUniform1f (glGetUniformLocation(waveProg_,"uRippleStr"), rippleStr);
        glUniform1f (glGetUniformLocation(waveProg_,"uHs"),        hs);
        glUniform1f (glGetUniformLocation(waveProg_,"uGlintPow"),  glintPow);
        glUniform1f (glGetUniformLocation(waveProg_,"uFoamAmt"),   foamAmt);
        glBindVertexArray(waveVao_);
        glDrawElements(GL_TRIANGLES, (GLsizei)indices_.size(), GL_UNSIGNED_INT, nullptr);

        // ASV hulls — up to 4 ASVs: orange, blue, green, yellow
        static const glm::vec3 kHullCols[] = {
            {1.0f,0.44f,0.26f}, {0.26f,0.70f,1.0f},
            {0.35f,0.85f,0.40f}, {0.95f,0.80f,0.20f}
        };
        glUseProgram(hullProg_);
        glUniformMatrix4fv(glGetUniformLocation(hullProg_,"uMVP"), 1,GL_FALSE,glm::value_ptr(mvp));
        for (int i = 0; i < world.nAsvs(); ++i) {
            auto st = world.state(i);
            glm::vec3 hullCol = kHullCols[i % 4] * 0.65f;  // darker shade for hull disc
            float physR = (float)st.B_wl / 2.0f;
            float visR  = std::max(physR, 5.0f);  // visible minimum 5 m radius
            float cz    = (float)st.z * zExag;
            glUniform3fv(glGetUniformLocation(hullProg_,"uColor"), 1, glm::value_ptr(hullCol));
            drawHullDisc((float)st.x,(float)st.y, cz,
                         (float)st.yaw_N, visR, (float)(st.D-st.T)*zExag);
            // Vertical mast — bright white to stand out from both ocean and hull
            glm::vec3 mastCol{1.0f, 1.0f, 1.0f};
            glUniform3fv(glGetUniformLocation(hullProg_,"uColor"), 1, glm::value_ptr(mastCol));
            float mastPts[] = {
                (float)st.x, (float)st.y, cz,
                (float)st.x, (float)st.y, cz + 8.0f * zExag
            };
            glBindVertexArray(hullVao_);
            glBindBuffer(GL_ARRAY_BUFFER, hullVbo_);
            glBufferData(GL_ARRAY_BUFFER, sizeof(mastPts), mastPts, GL_STREAM_DRAW);
            glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,12,nullptr);
            glEnableVertexAttribArray(0);
            glLineWidth(2.5f);
            glDrawArrays(GL_LINES, 0, 2);
        }

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    GLuint fboTexture() const { return fboTex_; }
    int    fboW()       const { return fboW_;   }
    int    fboH()       const { return fboH_;   }

    // Save the wave FBO as a PPM file (no external dependencies).
    // Returns true on success.
    bool savePPM(const char* path) const {
        int W = fboW_, H = fboH_;
        std::vector<uint8_t> px(W * H * 3);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glReadPixels(0, 0, W, H, GL_RGB, GL_UNSIGNED_BYTE, px.data());
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        // OpenGL origin is bottom-left; flip vertically
        for (int y = 0; y < H / 2; ++y) {
            uint8_t* a = px.data() + y * W * 3;
            uint8_t* b = px.data() + (H - 1 - y) * W * 3;
            std::swap_ranges(a, a + W * 3, b);
        }
        FILE* f = std::fopen(path, "wb");
        if (!f) return false;
        std::fprintf(f, "P6\n%d %d\n255\n", W, H);
        std::fwrite(px.data(), 1, px.size(), f);
        std::fclose(f);
        return true;
    }

private:
    void rebuildMesh(int N) {
        meshN_ = N;
        int N1 = N + 1;
        verts_.assign(N1 * N1 * 6, 0.0f);
        indices_.clear();
        indices_.reserve(N * N * 6);
        for (int r = 0; r < N; ++r)
            for (int c = 0; c < N; ++c) {
                int i = r * N1 + c;
                indices_.push_back(i);       indices_.push_back(i+1);
                indices_.push_back(i+N1+1);
                indices_.push_back(i);       indices_.push_back(i+N1+1);
                indices_.push_back(i+N1);
            }
        glBindVertexArray(waveVao_);
        glBindBuffer(GL_ARRAY_BUFFER, waveVbo_);
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)verts_.size()*4, nullptr, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, waveEbo_);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)indices_.size()*4,
                     indices_.data(), GL_STATIC_DRAW);
        glBindVertexArray(0);
    }

    void drawHullDisc(float cx, float cy, float cz,
                      float yaw_N, float r, float dz)
    {
        static const int kSeg = 32;
        std::vector<float> pts; pts.reserve(kSeg*3);
        for (int i = 0; i < kSeg; ++i) {
            float ang = (float)i / kSeg * 2.0f * (float)M_PI;
            pts.push_back(cx + r*std::cos(ang));
            pts.push_back(cy + r*std::sin(ang));
            pts.push_back(cz);
        }
        glBindVertexArray(hullVao_);
        glBindBuffer(GL_ARRAY_BUFFER, hullVbo_);
        glBufferData(GL_ARRAY_BUFFER, pts.size()*4, pts.data(), GL_STREAM_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,12,nullptr);
        glEnableVertexAttribArray(0);
        glDrawArrays(GL_TRIANGLE_FAN, 0, kSeg);

        // Bow indicator
        float dot3[3] = { cx + r*std::sin(yaw_N),
                          cy + r*std::cos(yaw_N),
                          cz + std::max(dz, r*0.3f) + 0.05f };
        glBufferData(GL_ARRAY_BUFFER, sizeof(dot3), dot3, GL_STREAM_DRAW);
        glPointSize(8.0f);
        glDrawArrays(GL_POINTS, 0, 1);
    }

    int    meshN_   = 0;   // last mesh size uploaded to GPU
    GLuint waveProg_{}, hullProg_{};
    GLuint waveVao_{}, waveVbo_{}, waveEbo_{};
    GLuint hullVao_{}, hullVbo_{};
    GLuint bgVao_{},   bgVbo_{};
    GLuint fbo_{}, fboTex_{}, fboDepth_{};
    int    fboW_{}, fboH_{};
    std::vector<float>        verts_;
    std::vector<unsigned int> indices_;
};
