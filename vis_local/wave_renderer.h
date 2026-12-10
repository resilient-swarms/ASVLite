#pragma once
#include <GL/glew.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <vector>
#include <cmath>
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
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos  = wp.xyz;
    vNorm      = mat3(transpose(inverse(uModel))) * aNorm;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)GLSL";

static const char* kWaveFrag = R"GLSL(
#version 330 core
in vec3 vNorm;
in vec3 vWorldPos;
out vec4 fragColor;

uniform vec3  uLightDir;    // normalised, world space
uniform float uZExag;
uniform float uTime;

void main() {
    vec3 N = normalize(vNorm);
    // Blinn-Phong
    vec3  L   = normalize(uLightDir);
    float diff = max(dot(N, L), 0.0);
    vec3  V   = normalize(vec3(0.0, -1.0, 2.0));
    vec3  H   = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 64.0);

    // Water colour: deep blue-green, brightens at crests
    float h   = vWorldPos.z / uZExag;             // un-exaggerated height
    float t01 = clamp(h * 0.4 + 0.5, 0.0, 1.0);  // 0=trough, 1=crest
    vec3 deepCol  = vec3(0.02,  0.08, 0.20);
    vec3 crestCol = vec3(0.10,  0.45, 0.65);
    vec3 baseCol  = mix(deepCol, crestCol, t01);

    // Fresnel toward sky-blue at glancing angles
    float fres = pow(1.0 - max(dot(N, V), 0.0), 3.0);
    vec3  skyCol = vec3(0.45, 0.70, 0.90);
    vec3  col = mix(baseCol, skyCol, fres * 0.35);

    col = col * (0.4 + 0.6 * diff) + vec3(0.9) * spec * 0.35;
    fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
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
    if (!ok) {
        char buf[512]; glGetShaderInfoLog(s, 512, nullptr, buf);
        fprintf(stderr, "Shader error: %s\n", buf);
    }
    return s;
}

static GLuint linkProgram(const char* vert, const char* frag) {
    GLuint vs = compileShader(GL_VERTEX_SHADER, vert);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, frag);
    GLuint p  = glCreateProgram();
    glAttachShader(p, vs); glAttachShader(p, fs);
    glLinkProgram(p);
    glDeleteShader(vs); glDeleteShader(fs);
    return p;
}

// ── WaveRenderer ──────────────────────────────────────────────────────────────

class WaveRenderer {
public:
    // Grid resolution and half-extent (metres around camera target)
    static constexpr int    kGridN  = 128;
    static constexpr float  kExtent = 60.0f;  // ±60 m in close-up view

    WaveRenderer() = default;

    void init() {
        waveProg_ = linkProgram(kWaveVert, kWaveFrag);
        hullProg_ = linkProgram(kHullVert, kHullFrag);

        // Wave mesh — grid of (kGridN+1)² vertices, indexed as quads→triangles
        int N1 = kGridN + 1;
        verts_.resize(N1 * N1 * 6, 0.0f);  // x,y,z,nx,ny,nz per vertex
        // Indices
        for (int r = 0; r < kGridN; ++r)
            for (int c = 0; c < kGridN; ++c) {
                int i = r * N1 + c;
                indices_.push_back(i);       indices_.push_back(i+1);
                indices_.push_back(i+N1+1);
                indices_.push_back(i);       indices_.push_back(i+N1+1);
                indices_.push_back(i+N1);
            }

        glGenVertexArrays(1, &waveVao_);
        glGenBuffers(1, &waveVbo_);
        glGenBuffers(1, &waveEbo_);

        glBindVertexArray(waveVao_);
        glBindBuffer(GL_ARRAY_BUFFER, waveVbo_);
        glBufferData(GL_ARRAY_BUFFER, verts_.size()*4, nullptr, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, waveEbo_);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices_.size()*4, indices_.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, (void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, (void*)12);
        glEnableVertexAttribArray(1);
        glBindVertexArray(0);

        // Hull VAO (simple cylinder ring, rebuilt per frame)
        glGenVertexArrays(1, &hullVao_);
        glGenBuffers(1, &hullVbo_);

        initFbo(1280, 720);
    }

    void initFbo(int W, int H) {
        if (fbo_) { glDeleteFramebuffers(1, &fbo_); glDeleteTextures(1, &fboTex_); glDeleteRenderbuffers(1, &fboDepth_); }
        fboW_ = W; fboH_ = H;
        glGenFramebuffers(1, &fbo_);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glGenTextures(1, &fboTex_);
        glBindTexture(GL_TEXTURE_2D, fboTex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, W, H, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, fboTex_, 0);
        glGenRenderbuffers(1, &fboDepth_);
        glBindRenderbuffer(GL_RENDERBUFFER, fboDepth_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, W, H);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, fboDepth_);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    // Render the scene into the FBO. target = world (tx,ty) camera looks at.
    void render(const World& world, float tx, float ty, float zExag,
                int vpW, int vpH)
    {
        if (vpW != fboW_ || vpH != fboH_) initFbo(vpW, vpH);

        int N1 = kGridN + 1;
        float step = 2.0f * kExtent / kGridN;
        float ox = tx - kExtent, oy = ty - kExtent;

        // ── Rebuild vertex buffer ──
        for (int r = 0; r < N1; ++r) {
            for (int c = 0; c < N1; ++c) {
                float wx = ox + c * step;
                float wy = oy + r * step;
                float ez = (float)world.elevation(wx, wy) * zExag;
                int base = (r * N1 + c) * 6;
                verts_[base+0] = wx; verts_[base+1] = wy; verts_[base+2] = ez;
                // Normals via central differences (filled in second pass)
            }
        }
        // Central-difference normals
        for (int r = 0; r < N1; ++r) {
            for (int c = 0; c < N1; ++c) {
                int cl = std::max(c-1,0), cr2 = std::min(c+1, kGridN);
                int rl = std::max(r-1,0), rr  = std::min(r+1, kGridN);
                float dzdc = verts_[(r*N1+cr2)*6+2] - verts_[(r*N1+cl)*6+2];
                float dzdr = verts_[(rr*N1+c)*6+2]  - verts_[(rl*N1+c)*6+2];
                float dxdc = (cr2-cl)*step, dydr = (rr-rl)*step;
                // normal = (-dzdc/dxdc, -dzdr/dydr, 1) normalised
                glm::vec3 n{-dzdc/dxdc, -dzdr/dydr, 1.0f};
                n = glm::normalize(n);
                int base = (r*N1+c)*6;
                verts_[base+3]=n.x; verts_[base+4]=n.y; verts_[base+5]=n.z;
            }
        }

        glBindBuffer(GL_ARRAY_BUFFER, waveVbo_);
        glBufferSubData(GL_ARRAY_BUFFER, 0, verts_.size()*4, verts_.data());

        // ── Camera: shallow angle (~35° elevation) to see wave faces ──
        float camDist = kExtent * 1.8f;
        glm::vec3 eye{tx, ty - camDist * 0.85f, camDist * 0.6f};
        glm::vec3 centre{tx, ty, 0.0f};
        glm::mat4 view = glm::lookAt(eye, centre, glm::vec3(0,0,1));
        float aspect = (float)vpW / vpH;
        glm::mat4 proj = glm::perspective(glm::radians(45.0f), aspect, 0.1f, 1000.0f);
        glm::mat4 mvp  = proj * view;
        glm::mat4 mdl  = glm::mat4(1.0f);

        // ── Render into FBO ──
        glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
        glViewport(0, 0, vpW, vpH);
        glEnable(GL_DEPTH_TEST);
        glClearColor(0.05f, 0.07f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glUseProgram(waveProg_);
        glUniformMatrix4fv(glGetUniformLocation(waveProg_,"uMVP"),   1,GL_FALSE,glm::value_ptr(mvp));
        glUniformMatrix4fv(glGetUniformLocation(waveProg_,"uModel"), 1,GL_FALSE,glm::value_ptr(mdl));
        glm::vec3 lightDir = glm::normalize(glm::vec3(0.4f, 0.6f, 1.0f));
        glUniform3fv(glGetUniformLocation(waveProg_,"uLightDir"), 1, glm::value_ptr(lightDir));
        glUniform1f (glGetUniformLocation(waveProg_,"uZExag"), zExag);
        glUniform1f (glGetUniformLocation(waveProg_,"uTime"),  (float)world.sim_time);
        glBindVertexArray(waveVao_);
        glDrawElements(GL_TRIANGLES, (GLsizei)indices_.size(), GL_UNSIGNED_INT, nullptr);

        // ── Draw ASV hulls ──
        glUseProgram(hullProg_);
        glUniformMatrix4fv(glGetUniformLocation(hullProg_,"uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
        for (int i = 0; i < kNAsv; ++i) {
            auto st = world.state(i);
            glm::vec3 col = (i==0) ? glm::vec3(1.0f,0.44f,0.26f) : glm::vec3(0.26f,0.70f,1.0f);
            glUniform3fv(glGetUniformLocation(hullProg_,"uColor"), 1, glm::value_ptr(col));
            // Boost radius so ASV is always visible: min 2.5% of view extent
            float physR  = (float)st.B_wl / 2.0f;
            float visR   = std::max(physR, kExtent * 0.025f);
            drawHullDisc((float)st.x, (float)st.y, (float)st.z * zExag,
                         (float)st.yaw_N, visR, (float)(st.D-st.T)*zExag);
        }

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    GLuint fboTexture() const { return fboTex_; }
    int    fboW()       const { return fboW_;   }
    int    fboH()       const { return fboH_;   }

private:
    // Draw a filled circle (disc) + freeboard ring for one ASV
    void drawHullDisc(float cx, float cy, float cz,
                      float yaw_N, float r, float dz)
    {
        static const int kSeg = 32;
        std::vector<float> pts;
        pts.reserve(kSeg * 3);
        for (int i = 0; i < kSeg; ++i) {
            float ang = (float)i / kSeg * 2.0f * (float)M_PI;
            pts.push_back(cx + r * std::cos(ang));
            pts.push_back(cy + r * std::sin(ang));
            pts.push_back(cz);
        }
        // Top disc
        glBindVertexArray(hullVao_);
        glBindBuffer(GL_ARRAY_BUFFER, hullVbo_);
        glBufferData(GL_ARRAY_BUFFER, pts.size()*4, pts.data(), GL_STREAM_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, nullptr);
        glEnableVertexAttribArray(0);
        glDrawArrays(GL_TRIANGLE_FAN, 0, kSeg);

        // Bow indicator dot on the disc perimeter (white)
        float bx  = cx + r * std::sin(yaw_N);
        float by2 = cy + r * std::cos(yaw_N);
        float dot[3] = {bx, by2, cz + std::max(dz, r * 0.3f) + 0.05f};
        glBufferData(GL_ARRAY_BUFFER, sizeof(dot), dot, GL_STREAM_DRAW);
        glPointSize(8.0f);
        glDrawArrays(GL_POINTS, 0, 1);
    }

    GLuint waveProg_{}, hullProg_{};
    GLuint waveVao_{}, waveVbo_{}, waveEbo_{};
    GLuint hullVao_{}, hullVbo_{};
    GLuint fbo_{}, fboTex_{}, fboDepth_{};
    int    fboW_{}, fboH_{};
    std::vector<float>        verts_;
    std::vector<unsigned int> indices_;
};
