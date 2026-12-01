#include "gwts_shadow_csm.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

CascadedShadowMap::~CascadedShadowMap() {
    release();
}

void CascadedShadowMap::init() {
    release();
    glGenFramebuffers(1, &fboId_);
    glGenTextures(1, &depthTexId_);

    glBindTexture(GL_TEXTURE_2D, depthTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kAtlasWidth, kAtlasHeight, 0,
                 GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindFramebuffer(GL_FRAMEBUFFER, fboId_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthTexId_, 0);
    const GLenum none = GL_NONE;
    glDrawBuffers(1, &none);
    glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void CascadedShadowMap::release() {
    if (fboId_) {
        glDeleteFramebuffers(1, &fboId_);
        fboId_ = 0;
    }
    if (depthTexId_) {
        glDeleteTextures(1, &depthTexId_);
        depthTexId_ = 0;
    }
}

void CascadedShadowMap::computeTexelSnappedOrtho(const float lightDir[3],
                                                 double centerX, double centerY, double centerZ,
                                                 float radiusM, int texSize,
                                                 float outViewProj[16], float* outTexelWorldSize) {
    // Direction from target toward light source
    double lx = lightDir[0], ly = std::max(0.08f, lightDir[1]), lz = lightDir[2];
    const double lLen = std::max(1e-6, std::sqrt(lx * lx + ly * ly + lz * lz));
    lx /= lLen; ly /= lLen; lz /= lLen;

    // Orthonormal light basis (forward = -lightDir, right, up)
    double upRefX = 0.0, upRefY = 1.0, upRefZ = 0.0;
    if (std::abs(ly) > 0.97) { upRefX = 0.0; upRefY = 0.0; upRefZ = 1.0; }

    double rx = upRefY * lz - upRefZ * ly;
    double ry = upRefZ * lx - upRefX * lz;
    double rz = upRefX * ly - upRefY * lx;
    const double rLen = std::max(1e-6, std::sqrt(rx * rx + ry * ry + rz * rz));
    rx /= rLen; ry /= rLen; rz /= rLen;

    const double ux = ly * rz - lz * ry;
    const double uy = lz * rx - lx * rz;
    const double uz = lx * ry - ly * rx;

    // Snap world center onto light-space texel grid so shadows never crawl as camera rotates/moves!
    const double worldUnitsPerTexel = (2.0 * static_cast<double>(radiusM)) / static_cast<double>(texSize);
    if (outTexelWorldSize) *outTexelWorldSize = static_cast<float>(worldUnitsPerTexel);

    const double projR = centerX * rx + centerY * ry + centerZ * rz;
    const double projU = centerX * ux + centerY * uy + centerZ * uz;
    const double snappedR = std::floor(projR / worldUnitsPerTexel) * worldUnitsPerTexel;
    const double snappedU = std::floor(projU / worldUnitsPerTexel) * worldUnitsPerTexel;

    const double deltaR = snappedR - projR;
    const double deltaU = snappedU - projU;

    // Eye relative to floating-origin cameraPos=(centerX, centerY, centerZ) sits at (deltaR*R + deltaU*U + L*280)
    const double relCenterX = deltaR * rx + deltaU * ux;
    const double relCenterY = deltaR * ry + deltaU * uy;
    const double relCenterZ = deltaR * rz + deltaU * uz;

    const double dist = 320.0;
    const float eyeX = static_cast<float>(relCenterX + lx * dist);
    const float eyeY = static_cast<float>(relCenterY + ly * dist);
    const float eyeZ = static_cast<float>(relCenterZ + lz * dist);

    // View matrix rows: right (r), up (u), backward (l)
    float view[16]{};
    view[0] = static_cast<float>(rx); view[4] = static_cast<float>(ry); view[8]  = static_cast<float>(rz);
    view[1] = static_cast<float>(ux); view[5] = static_cast<float>(uy); view[9]  = static_cast<float>(uz);
    view[2] = static_cast<float>(lx); view[6] = static_cast<float>(ly); view[10] = static_cast<float>(lz);
    view[12] = -(view[0] * eyeX + view[4] * eyeY + view[8]  * eyeZ);
    view[13] = -(view[1] * eyeX + view[5] * eyeY + view[9]  * eyeZ);
    view[14] = -(view[2] * eyeX + view[6] * eyeY + view[10] * eyeZ);
    view[15] = 1.0f;

    // Orthographic projection [-radius, +radius] x [-radius, +radius] x [10, 680]
    const float nearZ = 10.0f;
    const float farZ = 680.0f;
    float ortho[16]{};
    ortho[0] = 1.0f / radiusM;
    ortho[5] = 1.0f / radiusM;
    ortho[10] = -2.0f / (farZ - nearZ);
    ortho[14] = -(farZ + nearZ) / (farZ - nearZ);
    ortho[15] = 1.0f;

    Mat4f::multiply(outViewProj, ortho, view);
}

void CascadedShadowMap::updateLightMatrices(const float sunDir[3],
                                            double camWorldX, double camWorldY, double camWorldZ,
                                            float sunElevDeg) {
    // Fade shadows smoothly below 4 deg elevation so horizon shadows never stretch infinitely
    shadowStrength_ = std::clamp((sunElevDeg - 1.5f) / 6.5f, 0.0f, 1.0f);
    computeTexelSnappedOrtho(sunDir, camWorldX, camWorldY, camWorldZ, kCascade0RadiusM, kCascadeSize, viewProj_[0]);
    computeTexelSnappedOrtho(sunDir, camWorldX, camWorldY, camWorldZ, kCascade1RadiusM, kCascadeSize, viewProj_[1]);
}

void CascadedShadowMap::beginShadowPass(int cascadeIdx) {
    if (!fboId_ || cascadeIdx < 0 || cascadeIdx >= kCascadeCount) return;
    glBindFramebuffer(GL_FRAMEBUFFER, fboId_);
    glViewport(cascadeIdx * kCascadeSize, 0, kCascadeSize, kCascadeSize);
    glEnable(GL_SCISSOR_TEST);
    glScissor(cascadeIdx * kCascadeSize, 0, kCascadeSize, kCascadeSize);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glDepthMask(GL_TRUE);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.8f, 3.2f);
}

void CascadedShadowMap::endShadowPass() {
    glDisable(GL_POLYGON_OFFSET_FILL);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDisable(GL_SCISSOR_TEST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void CascadedShadowMap::bindShadowAtlas(GLuint textureUnit) const {
    if (!depthTexId_) return;
    glActiveTexture(GL_TEXTURE0 + textureUnit);
    glBindTexture(GL_TEXTURE_2D, depthTexId_);
}

} // namespace gwts
