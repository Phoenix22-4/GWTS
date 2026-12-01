#include "gwts_mirror_renderer.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

SideMirrorRenderer::~SideMirrorRenderer() {
    release();
}

void SideMirrorRenderer::init() {
    release();
    glGenFramebuffers(1, &fboId_);
    glGenRenderbuffers(1, &depthRboId_);

    auto createTex = [](GLuint& texId) {
        glGenTextures(1, &texId);
        glBindTexture(GL_TEXTURE_2D, texId);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kMirrorW, kMirrorH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    };
    createTex(leftColorTex_);
    createTex(rightColorTex_);

    glBindRenderbuffer(GL_RENDERBUFFER, depthRboId_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kMirrorW, kMirrorH);

    glBindFramebuffer(GL_FRAMEBUFFER, fboId_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depthRboId_);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
}

void SideMirrorRenderer::release() {
    if (fboId_) { glDeleteFramebuffers(1, &fboId_); fboId_ = 0; }
    if (leftColorTex_) { glDeleteTextures(1, &leftColorTex_); leftColorTex_ = 0; }
    if (rightColorTex_) { glDeleteTextures(1, &rightColorTex_); rightColorTex_ = 0; }
    if (depthRboId_) { glDeleteRenderbuffers(1, &depthRboId_); depthRboId_ = 0; }
}

int SideMirrorRenderer::selectMirrorSideForFrame(int64_t frameIdx) const {
    if (!isActive()) return -1;
    if (qualityMode_ == 1 && (frameIdx % 2) != 0) return -1; // 30Hz alternating
    return static_cast<int>((frameIdx / (qualityMode_ == 1 ? 2 : 1)) & 1LL);
}

void SideMirrorRenderer::computeMirrorViewProj(int side, double /*playerX*/, double /*playerY*/, double /*playerZ*/,
                                             double playerYawRad, float outViewProj[16]) const {
    // Camera-relative rear-facing wide-angle convex frustum
    const double fwdX = std::cos(playerYawRad);
    const double fwdZ = -std::sin(playerYawRad);
    const double rightX = -fwdZ;
    const double rightZ = fwdX;
    const double sgn = (side == 0) ? -1.0 : 1.0;

    // Look backward + slightly outward along trailer flank
    const float lookX = static_cast<float>(-fwdX * 0.96 + rightX * (sgn * 0.24));
    const float lookY = -0.06f;
    const float lookZ = static_cast<float>(-fwdZ * 0.96 + rightZ * (sgn * 0.24));

    float view[16], proj[16];
    Mat4f::setLookAtOrigin(view, lookX, lookY, lookZ);
    Mat4f::setPerspective(proj, 54.0f, static_cast<float>(kMirrorW) / static_cast<float>(kMirrorH), 0.35f, 380.0f);
    Mat4f::multiply(outViewProj, proj, view);
}

void SideMirrorRenderer::beginMirrorCapture(int side) {
    if (!fboId_) return;
    const GLuint tex = (side == 0) ? leftColorTex_ : rightColorTex_;
    glBindFramebuffer(GL_FRAMEBUFFER, fboId_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    glViewport(0, 0, kMirrorW, kMirrorH);
}

void SideMirrorRenderer::invalidateDepthAndEndCapture() {
    if (!fboId_) return;
    const GLenum att = GL_DEPTH_ATTACHMENT;
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &att);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

} // namespace gwts
