#include "gwts_rhi_gles3.hpp"
#include <android/log.h>
#include <algorithm>
#include <cstring>

#define GWTS_SLOGE(...) __android_log_print(ANDROID_LOG_ERROR, "GwtsShaderCache", __VA_ARGS__)

namespace gwts {

namespace {

const char* kLightingPbrUboDecl = R"(
layout(std140) uniform PerFrameUBO {
    mat4 uViewProj;
    vec4 uSunDirAndTime;
    vec4 uFogColorAndDensity;
    vec4 uCamOffsetAndPass;
};
layout(std140) uniform LightingPbrUBO {
    mat4 uCascadeVP0;
    mat4 uCascadeVP1;
    vec4 uSunColorAndShadow;
    vec4 uSkyMoodAndCloud;
    vec4 uMoonDirAndIntensity;
    vec4 uWeatherFx;
    vec4 uUnderwaterAndFog;
    vec4 uProbeOriginAndSpan;
    vec4 uProbeVertAndLights;
    vec4 uSh9[9];
    vec4 uLights[24];
    vec4 uColorGrade;
    vec4 uWiperParams;
};
)";

const char* kPbrGiShadowHelpers = R"(
float evaluateCsmShadow(vec3 relPos, vec3 N, vec3 sunDir) {
    if (uCamOffsetAndPass.w > 1.5 || uSunColorAndShadow.w <= 0.01) return 1.0;
    float ndotl = max(dot(N, sunDir), 0.0);
    if (ndotl <= 0.002) return 0.0;

    float camDist = length(relPos);
    vec4 clip0 = uCascadeVP0 * vec4(relPos, 1.0);
    vec3 ndc0 = clip0.xyz / max(clip0.w, 1e-4);
    bool useC0 = (camDist < 42.0) &&
                 (abs(ndc0.x) < 0.94) && (abs(ndc0.y) < 0.94) &&
                 (ndc0.z > -0.98) && (ndc0.z < 0.98);

    vec3 ndc;
    float uMin, uMax;
    if (useC0) {
        ndc = ndc0;
        uMin = 0.001; uMax = 0.499;
    } else {
        vec4 clip1 = uCascadeVP1 * vec4(relPos, 1.0);
        ndc = clip1.xyz / max(clip1.w, 1e-4);
        if (abs(ndc.x) > 0.96 || abs(ndc.y) > 0.96 || ndc.z <= -0.98 || ndc.z >= 0.98) {
            return 1.0;
        }
        uMin = 0.501; uMax = 0.999;
    }

    vec2 uv;
    uv.x = useC0 ? (ndc.x * 0.25 + 0.25) : (ndc.x * 0.25 + 0.75);
    uv.y = ndc.y * 0.5 + 0.5;
    float refD = ndc.z * 0.5 + 0.5;
    float bias = (useC0 ? 0.0018 : 0.0038) + 0.0035 * (1.0 - ndotl);

    // 4-tap rotated Poisson PCF across shadow atlas texel footprint
    vec2 texel = vec2(1.0 / 2048.0, 1.0 / 1024.0) * (useC0 ? 1.25 : 1.50);
    vec2 offsets[4];
    offsets[0] = vec2(-0.65, -0.35);
    offsets[1] = vec2( 0.35, -0.65);
    offsets[2] = vec2( 0.65,  0.35);
    offsets[3] = vec2(-0.35,  0.65);

    float litSum = 0.0;
    for (int i = 0; i < 4; ++i) {
        vec2 suv = clamp(uv + offsets[i] * texel, vec2(uMin, 0.001), vec2(uMax, 0.999));
        float mapD = texture(uShadowAtlas, suv).r;
        litSum += (refD - bias <= mapD) ? 1.0 : 0.0;
    }
    float pcf = litSum * 0.25;
    float distFade = useC0 ? 1.0 : (1.0 - smoothstep(175.0, 210.0, camDist));
    return mix(1.0, pcf, uSunColorAndShadow.w * distFade);
}

vec3 evaluateSH9(vec3 N) {
    float x = N.x, y = N.y, z = N.z;
    vec3 res = uSh9[0].rgb * 0.28209479
             + uSh9[1].rgb * (0.48860251 * y)
             + uSh9[2].rgb * (0.48860251 * z)
             + uSh9[3].rgb * (0.48860251 * x)
             + uSh9[4].rgb * (1.09254843 * x * y)
             + uSh9[5].rgb * (1.09254843 * y * z)
             + uSh9[6].rgb * (0.31539157 * (3.0 * z * z - 1.0))
             + uSh9[7].rgb * (1.09254843 * x * z)
             + uSh9[8].rgb * (0.54627422 * (x * x - y * y));
    return max(res, vec3(0.015));
}

float D_GGX(float NdotH, float rough) {
    float a = max(rough * rough, 0.002);
    float a2 = a * a;
    float d = (NdotH * NdotH) * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * d * d, 1e-5);
}

float G_Smith(float NdotV, float NdotL, float rough) {
    float r = rough + 1.0;
    float k = (r * r) * 0.125;
    float gV = NdotV / max(NdotV * (1.0 - k) + k, 1e-4);
    float gL = NdotL / max(NdotL * (1.0 - k) + k, 1e-4);
    return gV * gL;
}

vec3 F_Schlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 evaluatePbrLight(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo, float metallic, float rough, float clearCoat) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0001) return vec3(0.0);
    float NdotV = max(dot(N, V), 0.001);
    vec3 H = normalize(V + L);
    float NdotH = max(dot(N, H), 0.0);
    float VdotH = max(dot(V, H), 0.0);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 F = F_Schlick(VdotH, F0);
    float D = D_GGX(NdotH, rough);
    float G = G_Smith(NdotV, NdotL, rough);

    vec3 spec = (D * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    if (clearCoat > 0.01) {
        float Dc = D_GGX(NdotH, 0.12);
        vec3 Fc = F_Schlick(VdotH, vec3(0.04));
        spec += Dc * Fc * (clearCoat * 0.45);
    }
    vec3 kD = (1.0 - F) * (1.0 - metallic);
    vec3 diff = kD * albedo * 0.31830989;
    return (diff + spec) * radiance * NdotL;
}

vec3 evaluateDynamicClusterLights(vec3 relPos, vec3 N, vec3 V, vec3 albedo, float metallic, float rough, float clearCoat) {
    int count = int(uProbeVertAndLights.y + 0.5);
    vec3 sum = vec3(0.0);
    for (int i = 0; i < 8; ++i) {
        if (i >= count) break;
        vec4 posRange = uLights[i * 3 + 0];
        vec4 dirSpot  = uLights[i * 3 + 1];
        vec4 colInt   = uLights[i * 3 + 2];

        vec3 toLight = posRange.xyz - relPos;
        float dist = length(toLight);
        float range = max(posRange.w, 1.0);
        if (dist >= range) continue;

        vec3 L = toLight / max(dist, 1e-4);
        float atten = 1.0 - (dist / range);
        atten = (atten * atten) / (1.0 + 0.018 * dist * dist);

        if (dirSpot.w > -0.5) {
            float cosAng = dot(-L, normalize(dirSpot.xyz));
            atten *= smoothstep(dirSpot.w - 0.09, dirSpot.w + 0.05, cosAng);
        }
        if (atten <= 0.001) continue;
        sum += evaluatePbrLight(N, V, L, colInt.rgb * (colInt.w * atten * 2.4), albedo, metallic, rough, clearCoat);
    }
    return sum;
}

float evaluateHeightFog(vec3 relPos, vec3 worldAbs, float baseDensity, float falloff) {
    float dist = length(relPos);
    float avgY = clamp((uCamOffsetAndPass.y + worldAbs.y) * 0.5, -20.0, 2800.0);
    float altScale = exp(-max(0.0, avgY - 25.0) * max(falloff, 0.0005));
    float optical = dist * baseDensity * (0.28 + 0.72 * altScale);
    return clamp(1.0 - exp(-optical), 0.0, 0.94);
}
)";

} // namespace

std::string NativeShaderCache::buildVertexSource(int32_t featureMask) {
    if ((featureMask & (ShaderFeatures::POST_ACES_BLIT | ShaderFeatures::MIRROR_BLIT)) != 0) {
        const bool isMirror = (featureMask & ShaderFeatures::MIRROR_BLIT) != 0;
        std::string s = "#version 300 es\nprecision highp float;\n"
                        "layout(location = 0) in vec3 aPos;\n"
                        "layout(location = 1) in vec3 aUvAndFlag;\n";
        if (isMirror) s += "uniform vec4 uMirrorRect;\n";
        s += "out vec2 vUv;\nvoid main() {\n"
             "    vUv = aUvAndFlag.xy;\n";
        if (isMirror) {
            s += "    vec2 ndc = uMirrorRect.xy + (aPos.xy * 0.5 + 0.5) * uMirrorRect.zw;\n"
                 "    gl_Position = vec4(ndc, 0.0, 1.0);\n";
        } else {
            s += "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n";
        }
        s += "}";
        return s;
    }

    if ((featureMask & ShaderFeatures::NATIVE_SLATE_UI) != 0) {
        return R"(#version 300 es
precision highp float;
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aColor;
layout(location = 3) in vec2 aModeParam;
uniform vec2 uViewportSize;
out vec2 vUv;
out vec4 vColor;
out vec2 vModeParam;
void main() {
    vUv = aUv;
    vColor = aColor;
    vModeParam = aModeParam;
    vec2 ndc = vec2((aPos.x / uViewportSize.x) * 2.0 - 1.0, 1.0 - (aPos.y / uViewportSize.y) * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
})";
    }

    if ((featureMask & ShaderFeatures::SKY_DOME) != 0) {
        return R"(#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aUvAndFlag;
out vec2 vClipPos;
void main() {
    vClipPos = aPos.xy;
    gl_Position = vec4(aPos.xy, 0.99999, 1.0);
})";
    }

    if ((featureMask & ShaderFeatures::WEATHER_PARTICLES) != 0) {
        return R"(#version 300 es
precision highp float;
layout(location = 0) in vec2 aCorner;
layout(location = 1) in vec4 aInstPosSizeX;
layout(location = 2) in vec4 aInstColorAlpha;
layout(location = 3) in vec2 aInstSizeYKind;
layout(std140) uniform PerFrameUBO {
    mat4 uViewProj;
    vec4 uSunDirAndTime;
    vec4 uFogColorAndDensity;
    vec4 uCamOffsetAndPass;
};
uniform vec3 uCamRight;
uniform vec3 uCamUp;
out vec2 vCorner;
out vec4 vColorAlpha;
out float vKind;
void main() {
    vCorner = aCorner * 2.0;
    vColorAlpha = aInstColorAlpha;
    vKind = aInstSizeYKind.y;
    vec3 upAxis = (vKind < 0.5) ? vec3(0.0, 1.0, 0.0) : uCamUp;
    vec3 worldRel = aInstPosSizeX.xyz
                  + uCamRight * (aCorner.x * aInstPosSizeX.w)
                  + upAxis    * (aCorner.y * aInstSizeYKind.x);
    gl_Position = uViewProj * vec4(worldRel, 1.0);
})";
    }

    const bool instanced = (featureMask & ShaderFeatures::INSTANCING) != 0;
    const bool isShadow = (featureMask & ShaderFeatures::SHADOW_DEPTH) != 0;
    const bool isFoliage = (featureMask & ShaderFeatures::FOLIAGE_WIND) != 0;
    if (isShadow) {
        std::string s = "#version 300 es\nprecision highp float;\n"
                        "layout(location = 0) in vec3 aPos;\n";
        if (instanced) {
            s += "layout(location = 2) in vec4 aModelCol0;\n"
                 "layout(location = 3) in vec4 aModelCol1;\n"
                 "layout(location = 4) in vec4 aModelCol2;\n"
                 "layout(location = 5) in vec4 aModelCol3;\n";
        } else {
            if (isFoliage) {
                s += "layout(location = 2) in vec4 aColorAndParam;\n"
                     "uniform vec4 uWindParams;\n";
            }
            s += "uniform mat4 uModel;\n";
        }
        s += "uniform mat4 uCascadeVP;\nvoid main() {\n";
        if (instanced) {
            s += "    mat4 model = mat4(aModelCol0, aModelCol1, aModelCol2, aModelCol3);\n";
        } else {
            s += "    mat4 model = uModel;\n";
        }
        s += "    vec3 localPos = aPos;\n";
        if (isFoliage && !instanced) {
            s += "    float windFlex = aColorAndParam.w;\n"
                 "    if (windFlex > 0.001) {\n"
                 "        float wt = uWindParams.w;\n"
                 "        float wSpd = max(uWindParams.z, 0.35);\n"
                 "        vec2 wDir = normalize(uWindParams.xy + vec2(1e-4, 0.0));\n"
                 "        vec2 pXZ = localPos.xz;\n"
                 "        float p1 = pXZ.x * 0.14 + pXZ.y * 0.11 + wt * (1.8 + wSpd * 0.9);\n"
                 "        float p2 = pXZ.x * 0.45 - pXZ.y * 0.37 + wt * (4.1 + wSpd * 1.4);\n"
                 "        float sway = (sin(p1) * 0.70 + sin(p2) * 0.30) * wSpd * windFlex;\n"
                 "        float crossSway = cos(p1 * 1.3 + p2 * 0.5) * 0.25 * wSpd * windFlex;\n"
                 "        localPos.x += wDir.x * sway - wDir.y * crossSway;\n"
                 "        localPos.z += wDir.y * sway + wDir.x * crossSway;\n"
                 "        localPos.y -= abs(sway) * 0.08;\n"
                 "    }\n";
        }
        s += "    gl_Position = uCascadeVP * (model * vec4(localPos, 1.0));\n}\n";
        return s;
    }

    const bool isWaterfall = (featureMask & ShaderFeatures::WATERFALL_FX) != 0;
    const bool isDecal = (featureMask & ShaderFeatures::DECAL_OVERLAY) != 0;
    const bool rich = isWaterfall || isFoliage || isDecal ||
                      (featureMask & (ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::SINGLE_LAYER_WATER | ShaderFeatures::ROAD_OR_RAIL)) != 0;
    const bool isWater = (featureMask & ShaderFeatures::SINGLE_LAYER_WATER) != 0;

    std::string s = "#version 300 es\nprecision highp float;\n"
                    "layout(location = 0) in vec3 aPos;\n"
                    "layout(location = 1) in vec3 aNormal;\n";
    if (instanced) {
        s += "layout(location = 2) in vec4 aModelCol0;\n"
             "layout(location = 3) in vec4 aModelCol1;\n"
             "layout(location = 4) in vec4 aModelCol2;\n"
             "layout(location = 5) in vec4 aModelCol3;\n"
             "layout(location = 6) in vec4 aInstanceColor;\n"
             "layout(location = 7) in vec4 aVirtualGeoMeta;\n";
    } else if (rich) {
        s += "layout(location = 2) in vec4 aColorAndParam;\nuniform mat4 uModel;\n";
    } else {
        s += "uniform mat4 uModel;\nuniform vec4 uColor;\n";
    }
    if (isFoliage) {
        s += "uniform vec4 uWindParams;\n";
    }
    s += "layout(std140) uniform PerFrameUBO {\n"
         "    mat4 uViewProj;\n    vec4 uSunDirAndTime;\n    vec4 uFogColorAndDensity;\n    vec4 uCamOffsetAndPass;\n"
         "};\n"
         "out vec3 vWorldRelPos;\nout vec3 vNormal;\nout vec4 vColor;\nout vec4 vVirtualGeoMeta;\n"
         "void main() {\n";
    if (instanced) {
        s += "    mat4 model = mat4(aModelCol0, aModelCol1, aModelCol2, aModelCol3);\n"
             "    vColor = aInstanceColor;\n    vVirtualGeoMeta = aVirtualGeoMeta;\n";
    } else if (rich) {
        s += "    mat4 model = uModel;\n    vColor = aColorAndParam;\n    vVirtualGeoMeta = vec4(0.0);\n";
    } else {
        s += "    mat4 model = uModel;\n    vColor = uColor;\n    vVirtualGeoMeta = vec4(0.0);\n";
    }
    s += "    vec3 localPos = aPos;\n";
    if (isWater) {
        s += "    float t = uSunDirAndTime.w;\n"
             "    vec4 wp = model * vec4(localPos, 1.0);\n"
             "    vec2 wXZ = wp.xz + uCamOffsetAndPass.xz;\n"
             "    float waveAmp = mix(0.04, 0.42, clamp(vColor.w * 0.08, 0.0, 1.0));\n"
             "    float w1 = sin(wXZ.x * 0.14 + t * 1.9) * cos(wXZ.y * 0.11 + t * 1.3);\n"
             "    float w2 = sin((wXZ.x + wXZ.y) * 0.27 - t * 2.4) * 0.45;\n"
             "    localPos.y += (w1 + w2) * waveAmp;\n";
    } else if (isFoliage && !instanced) {
        s += "    float windFlex = aColorAndParam.w;\n"
             "    if (windFlex > 0.001) {\n"
             "        float wt = uWindParams.w;\n"
             "        float wSpd = max(uWindParams.z, 0.35);\n"
             "        vec2 wDir = normalize(uWindParams.xy + vec2(1e-4, 0.0));\n"
             "        vec4 wp0 = model * vec4(localPos, 1.0);\n"
             "        vec2 wXZ = wp0.xz + uCamOffsetAndPass.xz;\n"
             "        float p1 = wXZ.x * 0.14 + wXZ.y * 0.11 + wt * (1.8 + wSpd * 0.9);\n"
             "        float p2 = wXZ.x * 0.45 - wXZ.y * 0.37 + wt * (4.1 + wSpd * 1.4);\n"
             "        float gust = 0.65 + 0.35 * sin(wXZ.x * 0.025 + wXZ.y * 0.02 + wt * 0.75);\n"
             "        float sway = (sin(p1) * 0.70 + sin(p2) * 0.30) * wSpd * gust * windFlex;\n"
             "        float crossSway = cos(p1 * 1.3 + p2 * 0.5) * 0.25 * wSpd * windFlex;\n"
             "        localPos.x += wDir.x * sway - wDir.y * crossSway;\n"
             "        localPos.z += wDir.y * sway + wDir.x * crossSway;\n"
             "        localPos.y -= abs(sway) * 0.08;\n"
             "    }\n";
    }
    s += "    vec4 relPos = model * vec4(localPos, 1.0);\n"
         "    vWorldRelPos = relPos.xyz;\n"
         "    vNormal = normalize(mat3(model) * aNormal);\n"
         "    gl_Position = uViewProj * relPos;\n"
         "}\n";
    return s;
}

std::string NativeShaderCache::buildFragmentSource(int32_t featureMask) {
    if ((featureMask & ShaderFeatures::SHADOW_DEPTH) != 0) {
        return R"(#version 300 es
precision highp float;
out vec4 fragColor;
void main() {
    fragColor = vec4(1.0);
})";
    }

    if ((featureMask & ShaderFeatures::MIRROR_BLIT) != 0) {
        return R"(#version 300 es
precision highp float;
uniform sampler2D uMirrorTex;
in vec2 vUv;
out vec4 fragColor;
void main() {
    vec2 c = vUv - 0.5;
    float r2 = dot(c, c);
    // Convex wing-mirror wide-angle curvature + horizontal flip
    vec2 mirrorUv = vec2(1.0 - (0.5 + c.x * (1.0 + 0.18 * r2)), 0.5 + c.y * (1.0 + 0.18 * r2));
    if (abs(c.x) > 0.44 || abs(c.y) > 0.45) {
        fragColor = vec4(0.10, 0.13, 0.17, 1.0);
        return;
    }
    vec3 col = texture(uMirrorTex, clamp(mirrorUv, 0.01, 0.99)).rgb;
    float edgeVign = 1.0 - smoothstep(0.16, 0.36, r2);
    fragColor = vec4(col * (0.78 + 0.22 * edgeVign), 1.0);
})";
    }

    if ((featureMask & ShaderFeatures::POST_ACES_BLIT) != 0) {
        std::string s = "#version 300 es\nprecision highp float;\nprecision highp sampler3D;\n"
                        "uniform sampler2D uSceneTex;\n";
        s += kLightingPbrUboDecl;
        s += R"(in vec2 vUv;
out vec4 fragColor;
vec3 acesFilm(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
void main() {
    vec2 texSize = vec2(textureSize(uSceneTex, 0));
    vec2 px = 1.0 / max(texSize, vec2(1.0));
    vec3 colM = texture(uSceneTex, vUv).rgb;
    vec3 colN = texture(uSceneTex, vUv + vec2(0.0, -px.y)).rgb;
    vec3 colS = texture(uSceneTex, vUv + vec2(0.0,  px.y)).rgb;
    vec3 colW = texture(uSceneTex, vUv + vec2(-px.x, 0.0)).rgb;
    vec3 colE = texture(uSceneTex, vUv + vec2( px.x, 0.0)).rgb;

    float lM = dot(colM, vec3(0.299, 0.587, 0.114));
    float lN = dot(colN, vec3(0.299, 0.587, 0.114));
    float lS = dot(colS, vec3(0.299, 0.587, 0.114));
    float lW = dot(colW, vec3(0.299, 0.587, 0.114));
    float lE = dot(colE, vec3(0.299, 0.587, 0.114));
    float lRange = max(max(lM, max(lN, lS)), max(lW, lE)) - min(min(lM, min(lN, lS)), min(lW, lE));
    vec3 col = mix(colM, (colN + colS + colW + colE) * 0.25, smoothstep(0.05, 0.28, lRange) * 0.52);

    // Subtle raindrop windshield refraction & radial wiper clear arc
    float rainMix = uWiperParams.y;
    if (rainMix > 0.06 && uWiperParams.z < 0.5) {
        vec2 piv = vUv - vec2(0.28, 0.0);
        float rDist = length(piv);
        float ang = atan(max(0.0, piv.y), piv.x);
        float cleared = (rDist > 0.14 && rDist < 0.86 && abs(ang - uWiperParams.x) < 0.30) ? 0.10 : 1.0;
        float dropSeed = fract(sin(dot(floor(vUv * vec2(44.0, 26.0)), vec2(127.1, 311.7))) * 43758.5453);
        vec2 localCell = fract(vUv * vec2(44.0, 26.0)) - 0.5;
        float droplet = smoothstep(0.26, 0.08, length(localCell)) * step(0.68, dropSeed) * cleared * rainMix;
        col = mix(col, col * 0.86 + vec3(0.16, 0.20, 0.25), droplet * 0.42);
    }

    // Submerged underwater shallow caustics tint -> abyss darkness
    if (uWiperParams.z > 0.5) {
        float t = uSunDirAndTime.w;
        float caust = pow(0.5 + 0.5 * sin(vUv.x * 26.0 + t * 2.2) * cos(vUv.y * 20.0 - t * 1.7), 3.0);
        col += vec3(0.14, 0.38, 0.42) * (caust * uUnderwaterAndFog.z * 0.42);
        vec3 deepTint = mix(vec3(0.06, 0.28, 0.38), vec3(0.008, 0.025, 0.075), uUnderwaterAndFog.w);
        col = mix(col, deepTint, clamp(0.28 + uUnderwaterAndFog.w * 0.70, 0.0, 0.96));
    }

    // ACES Narkowicz + Live Brightness/Exposure, Saturation, Contrast, Gamma Uniforms
    vec3 hdr = max(col * uColorGrade.x, vec3(0.0));
    vec3 mapped = acesFilm(hdr);
    float luma = dot(mapped, vec3(0.2126, 0.7152, 0.0722));
    mapped = mix(vec3(luma), mapped, uColorGrade.z);
    mapped = clamp((mapped - 0.5) * uColorGrade.y + 0.5, 0.0, 1.0);
    mapped = pow(mapped, vec3(uColorGrade.w));
    fragColor = vec4(clamp(mapped, 0.0, 1.0), 1.0);
})";
        return s;
    }

    if ((featureMask & ShaderFeatures::NATIVE_SLATE_UI) != 0) {
        return R"(#version 300 es
precision highp float;
uniform sampler2D uFontTex;
in vec2 vUv;
in vec4 vColor;
in vec2 vModeParam;
out vec4 fragColor;
void main() {
    float mode = vModeParam.x;
    float innerRatio = vModeParam.y;
    if (mode > 3.5) {
        float a = texture(uFontTex, vUv).a;
        if (a < 0.015) discard;
        fragColor = vec4(vColor.rgb, vColor.a * a);
        return;
    }
    if (mode > 2.5) {
        fragColor = texture(uFontTex, vUv) * vColor;
        return;
    }
    if (mode > 1.5 && mode < 2.5) {
        float dist = texture(uFontTex, vUv).a;
        float w = max(fwidth(dist) * 0.85, 0.045);
        float a = smoothstep(0.50 - w, 0.50 + w, dist);
        if (a < 0.02) discard;
        fragColor = vec4(vColor.rgb, vColor.a * a);
        return;
    }
    if (mode > 0.5 && mode < 1.5) {
        float d = length(vUv);
        float fw = max(fwidth(d), 0.015);
        if (d > 1.0 + fw) discard;
        if (innerRatio > 0.0 && d < innerRatio - fw) discard;
        float edge = 1.0 - smoothstep(1.0 - fw, 1.0 + fw, d);
        if (innerRatio > 0.0) edge *= smoothstep(innerRatio - fw, innerRatio + fw, d);
        if (edge < 0.01) discard;
        fragColor = vec4(vColor.rgb, vColor.a * edge);
        return;
    }
    fragColor = vColor;
})";
    }

    if ((featureMask & ShaderFeatures::WEATHER_PARTICLES) != 0) {
        return R"(#version 300 es
precision highp float;
in vec2 vCorner;
in vec4 vColorAlpha;
in float vKind;
out vec4 fragColor;
void main() {
    float alpha = vColorAlpha.a;
    if (vKind < 0.5) {
        float streak = (1.0 - abs(vCorner.x)) * (1.0 - abs(vCorner.y) * 0.55);
        alpha *= clamp(streak, 0.0, 1.0);
    } else {
        float r2 = dot(vCorner, vCorner);
        if (r2 > 1.0) discard;
        alpha *= pow(1.0 - r2, vKind > 1.5 ? 1.8 : 1.3);
    }
    if (alpha < 0.015) discard;
    fragColor = vec4(vColorAlpha.rgb, alpha);
})";
    }

    if ((featureMask & ShaderFeatures::SKY_DOME) != 0) {
        std::string s = "#version 300 es\nprecision highp float;\nprecision highp sampler3D;\n";
        s += kLightingPbrUboDecl;
        s += R"(uniform sampler2D uSkyViewLut;
uniform sampler2D uCloudNoiseTex;
uniform vec3 uSkyRight;
uniform vec3 uSkyUp;
uniform vec3 uSkyFwd;
in vec2 vClipPos;
out vec4 fragColor;
void main() {
    vec3 rayDir = normalize(uSkyFwd + vClipPos.x * uSkyRight + vClipPos.y * uSkyUp);
    vec3 sunDir = normalize(uSunDirAndTime.xyz);
    vec3 moonDir = normalize(uMoonDirAndIntensity.xyz);
    float az = atan(rayDir.x, -rayDir.z);
    float lutU = fract(az * 0.15915494 + 0.5);
    float elev = asin(clamp(rayDir.y, -1.0, 1.0));
    float normE = sqrt(abs(elev) * 0.63661977);
    float lutV = (elev >= 0.0) ? (0.5 + 0.5 * normE) : (0.5 - 0.5 * normE);

    vec3 skyCol = texture(uSkyViewLut, vec2(lutU, lutV)).rgb;

    // Night starfield + lunar disc
    float starVis = uSkyMoodAndCloud.x;
    if (starVis > 0.01 && rayDir.y > 0.02) {
        vec2 starCell = floor(vec2(az * 48.0, elev * 48.0));
        vec2 starFrac = fract(vec2(az * 48.0, elev * 48.0)) - 0.5;
        float h = fract(sin(dot(starCell, vec2(127.1, 311.7))) * 43758.5453);
        float starGlow = step(0.968, h) * smoothstep(0.28, 0.04, length(starFrac)) * smoothstep(0.02, 0.25, rayDir.y);
        skyCol += vec3(0.86, 0.92, 1.00) * (starGlow * starVis * 1.85);
    }
    float moonCos = dot(rayDir, moonDir);
    if (moonDir.y > -0.05) {
        float moonDisc = smoothstep(0.9992, 0.9996, moonCos) * 1.45;
        float moonHalo = pow(max(moonCos, 0.0), 42.0) * 0.12;
        skyCol += vec3(0.68, 0.78, 0.95) * ((moonDisc + moonHalo) * (0.25 + 0.75 * starVis));
    }

    // Sun solar disc + aureole when above horizon
    float sunCos = dot(rayDir, sunDir);
    float sunAbove = smoothstep(-0.04, 0.06, sunDir.y);
    float sunDisc = smoothstep(0.9991, 0.9997, sunCos) * 3.2 * sunAbove;
    skyCol += uSunColorAndShadow.rgb * (sunDisc + pow(max(sunCos, 0.0), 28.0) * 0.16 * sunAbove);

    // Dual-layer curved volumetric-style Worley-Perlin clouds (2.2km & 5.5km parallax)
    if (rayDir.y > 0.012) {
        vec2 windOff = uSkyMoodAndCloud.zw;
        float cov = uSkyMoodAndCloud.y;
        vec2 uvLow  = rayDir.xz / (rayDir.y + 0.15) * 0.22 + windOff;
        vec2 uvHigh = rayDir.xz / (rayDir.y + 0.24) * 0.11 + windOff * 0.55;
        vec4 nLow  = texture(uCloudNoiseTex, uvLow);
        vec4 nHigh = texture(uCloudNoiseTex, uvHigh);
        float dens = nLow.r * 0.65 + nHigh.g * 0.35;
        float threshold = mix(0.76, 0.26, clamp(cov, 0.0, 1.0));
        float cloudMask = smoothstep(threshold, threshold + 0.22, dens) * smoothstep(0.012, 0.20, rayDir.y);
        float sunForward = pow(max(sunCos, 0.0), 5.0) * 0.55 + 0.45 * clamp(sunDir.y + 0.2, 0.0, 1.0);
        vec3 cloudBase = mix(vec3(0.09, 0.12, 0.18), vec3(0.78, 0.84, 0.92), clamp(sunDir.y * 3.2 + 0.25, 0.0, 1.0));
        vec3 cloudLit = cloudBase + uSunColorAndShadow.rgb * (0.38 * sunForward * (1.0 - nLow.b * 0.35));
        skyCol = mix(skyCol, cloudLit, cloudMask * 0.84);
    }

    // Horizon aerial perspective blend
    float horizBlend = 1.0 - smoothstep(0.0, 0.16, abs(rayDir.y));
    skyCol = mix(skyCol, uFogColorAndDensity.rgb, horizBlend * clamp(0.32 + uFogColorAndDensity.w * 280.0, 0.28, 0.88));
    if (rayDir.y < 0.0) {
        skyCol = mix(uFogColorAndDensity.rgb, uFogColorAndDensity.rgb * 0.52, smoothstep(0.0, -0.35, rayDir.y));
    }
    fragColor = vec4(skyCol, 1.0);
})";
        return s;
    }

    if ((featureMask & ShaderFeatures::WATERFALL_FX) != 0) {
        std::string s = "#version 300 es\nprecision highp float;\nprecision highp sampler3D;\n";
        s += kLightingPbrUboDecl;
        s += R"(uniform sampler2D uCloudNoiseTex;
in vec3 vWorldRelPos;
in vec3 vNormal;
in vec4 vColor;
out vec4 fragColor;
void main() {
    float t = uSunDirAndTime.w;
    vec3 worldAbs = vWorldRelPos + uCamOffsetAndPass.xyz;
    vec2 uv = vColor.xy;
    float isPlunge = vColor.w;
    float foamPattern = 0.0;
    float alpha = 0.0;
    if (isPlunge > 0.5) {
        vec2 d = uv - 0.5;
        float r = length(d) * 2.0;
        float ring = sin(r * 16.0 - t * 4.5) * 0.5 + 0.5;
        float n = texture(uCloudNoiseTex, uv * 2.4 + vec2(t * 0.08, -t * 0.12)).r;
        foamPattern = clamp(ring * 0.55 + n * 0.65, 0.0, 1.0);
        alpha = (1.0 - smoothstep(0.45, 1.0, r)) * foamPattern * 0.82;
    } else {
        float scrollV = uv.y - t * 2.1;
        float n1 = texture(uCloudNoiseTex, vec2(uv.x * 1.6, scrollV * 0.38)).r;
        float n2 = texture(uCloudNoiseTex, vec2(uv.x * 2.8 + 0.3, scrollV * 0.72)).g;
        foamPattern = clamp(n1 * 0.6 + n2 * 0.6, 0.0, 1.0);
        float edgeMask = 1.0 - smoothstep(0.32, 0.50, abs(uv.x - 0.5));
        alpha = clamp(foamPattern * edgeMask * 1.15, 0.18, 0.94);
    }
    vec3 sunLit = max(uSunColorAndShadow.rgb, vec3(0.18, 0.24, 0.34));
    vec3 col = mix(vec3(0.46, 0.72, 0.82), vec3(0.95, 0.98, 1.00), foamPattern) * clamp(sunLit * 0.85 + vec3(0.28), vec3(0.22), vec3(1.6));
    float dist = length(vWorldRelPos);
    float fogAmount = clamp(1.0 - exp(-dist * uFogColorAndDensity.w * 0.45), 0.0, 0.90);
    fragColor = vec4(mix(col, uFogColorAndDensity.rgb, fogAmount), alpha);
})";
        return s;
    }

    const bool isTerrain = (featureMask & ShaderFeatures::TERRAIN_TRIPLANAR) != 0;
    const bool isWater   = (featureMask & ShaderFeatures::SINGLE_LAYER_WATER) != 0;
    const bool isRoad    = (featureMask & ShaderFeatures::ROAD_OR_RAIL) != 0;
    const bool isFoliage = (featureMask & ShaderFeatures::FOLIAGE_WIND) != 0;
    const bool isDecal   = (featureMask & ShaderFeatures::DECAL_OVERLAY) != 0;
    const bool farHaze   = (featureMask & ShaderFeatures::FAR_HORIZON_HAZE) != 0;
    const bool instanced = (featureMask & ShaderFeatures::INSTANCING) != 0;

    std::string s = "#version 300 es\nprecision highp float;\nprecision highp sampler3D;\n";
    s += kLightingPbrUboDecl;
    s += R"(uniform sampler2D uCloudNoiseTex;
uniform sampler2D uShadowAtlas;
uniform sampler3D uProbeVol3D;
uniform sampler2D uRippleTex;
in vec3 vWorldRelPos;
in vec3 vNormal;
in vec4 vColor;
in vec4 vVirtualGeoMeta;
out vec4 fragColor;
float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}
float valueNoise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash12(i), hash12(i + vec2(1.0, 0.0)), u.x),
               mix(hash12(i + vec2(0.0, 1.0)), hash12(i + vec2(1.0, 1.0)), u.x), u.y);
}
float fbmTerrain(vec2 p) {
    float sum = 0.0, amp = 0.5;
    for (int i = 0; i < 3; i++) { sum += amp * valueNoise(p); p = p * 2.07 + vec2(17.3, 9.1); amp *= 0.5; }
    return sum;
}
)";
    s += kPbrGiShadowHelpers;
    s += R"(void main() {
    vec3 N = normalize(vNormal);
    vec3 sunDir = normalize(uSunDirAndTime.xyz);
    vec3 moonDir = normalize(uMoonDirAndIntensity.xyz);
    vec3 V = normalize(-vWorldRelPos);
    vec3 worldAbs = vWorldRelPos + uCamOffsetAndPass.xyz;
)";

    if (instanced) {
        s += "    float morph = vVirtualGeoMeta.x;\n"
             "    if (morph > 0.92 && vVirtualGeoMeta.z < 2.5) {\n"
             "        int bx = int(mod(gl_FragCoord.x, 4.0)); int by = int(mod(gl_FragCoord.y, 4.0));\n"
             "        float bayer = float((bx * 3 + by * 5) & 15) / 16.0;\n"
             "        if (morph - 0.92 > bayer * 0.16 && vVirtualGeoMeta.z > 0.5) { /* geomorph band */ }\n"
             "    }\n";
    }

    if (isWater) {
        s += R"(    float t = uSunDirAndTime.w;
    float depthM = max(vColor.w, 0.05);
    float r1 = valueNoise(worldAbs.xz * 0.35 + vec2(t * 0.45, t * 0.32));
    float r2 = valueNoise(worldAbs.xz * 0.72 - vec2(t * 0.38, -t * 0.51));
    vec3 ripN = texture(uRippleTex, worldAbs.xz * 0.14 + vec2(uWeatherFx.z * 0.05, 0.0)).rgb - 0.5;
    vec3 wNorm = normalize(N + vec3((r1 - 0.5) * 0.24 + ripN.x * uWeatherFx.w * 0.28, 0.0, (r2 - 0.5) * 0.24 + ripN.y * uWeatherFx.w * 0.28));
    vec3 transmittance = exp(-depthM * vec3(0.28, 0.09, 0.045));
    vec3 waterBody = mix(vec3(0.012, 0.048, 0.12), vec3(0.08, 0.48, 0.50), transmittance);
    float ndotv = max(dot(wNorm, V), 0.0);
    float fresnel = 0.02 + 0.98 * pow(1.0 - ndotv, 5.0);
    vec3 skyAmb = evaluateSH9(wNorm);
    vec3 skyReflect = mix(skyAmb * 0.75, skyAmb * 1.45, 1.0 - ndotv);
    vec3 H = normalize(sunDir + V);
    float spec = pow(max(dot(wNorm, H), 0.0), 190.0) * 1.75 * max(sunDir.y * 2.5, 0.08);
    float caust = pow(0.5 + 0.5 * sin(worldAbs.x * 0.65 + t * 2.0) * cos(worldAbs.z * 0.65 - t * 1.6), 3.0);
    waterBody += vec3(0.12, 0.36, 0.38) * (caust * exp(-depthM * 0.16) * 0.35);
    float surfPhase = sin(depthM * 4.5 - t * 3.2) * 0.5 + 0.5;
    float shoreFoam = (1.0 - smoothstep(0.05, 2.1, depthM)) * (0.45 + 0.55 * surfPhase * r1);
    float foam = clamp(max(shoreFoam, vColor.r * 0.85), 0.0, 1.0);
    vec3 litWater = mix(waterBody, skyReflect, fresnel * 0.84) + uSunColorAndShadow.rgb * spec;
    vec3 finalWater = mix(litWater, vec3(0.90, 0.95, 0.98) * max(skyAmb, vec3(0.25)), foam);
    float fogAmount = evaluateHeightFog(vWorldRelPos, worldAbs, uFogColorAndDensity.w * 0.55, uUnderwaterAndFog.x);
    finalWater = mix(finalWater, uFogColorAndDensity.rgb, fogAmount);
    float alpha = clamp(0.66 + (1.0 - transmittance.r) * 0.32 + foam * 0.34, 0.66, 0.98);
    fragColor = vec4(finalWater, alpha);
}
)";
        return s;
    }

    if (isTerrain) {
        s += R"(    float nMacro = fbmTerrain(worldAbs.xz * 0.012);
    float nMed = fbmTerrain(worldAbs.xz * 0.065);
    float nMicro = valueNoise(worldAbs.xz * 0.42);
    float triXY = fbmTerrain(worldAbs.xy * 0.12);
    float triZY = fbmTerrain(worldAbs.zy * 0.12);
    vec3 blendW = abs(N);
    blendW = blendW / (blendW.x + blendW.y + blendW.z + 1e-4);
    float strata = sin(worldAbs.y * 0.35 + nMed * 3.2) * 0.5 + 0.5;
    float cliffDetail = (triZY * blendW.x + nMicro * blendW.y + triXY * blendW.z) * (0.78 + 0.36 * strata);
    float slopeRock = smoothstep(0.75, 0.44, N.y);

    vec3 grassCol = vec3(0.16, 0.33, 0.12) * (0.78 + 0.44 * nMacro);
    vec3 meadowCol = vec3(0.24, 0.36, 0.15) * (0.82 + 0.36 * nMed);
    vec3 soilCol = vec3(0.30, 0.22, 0.14) * (0.85 + 0.30 * nMicro);
    vec3 rockCol = vec3(0.31, 0.32, 0.35) * (0.72 + 0.52 * cliffDetail);
    vec3 screeCol = vec3(0.42, 0.41, 0.39) * (0.84 + 0.32 * nMicro);
    vec3 snowCol = vec3(0.91, 0.95, 0.99) * (0.94 + 0.06 * nMicro);
    vec3 sandCol = vec3(0.72, 0.64, 0.48) * (0.88 + 0.24 * nMicro);

    float alpineZone = smoothstep(1150.0, 1720.0, worldAbs.y);
    float snowMask = smoothstep(1660.0 - uWiperParams.w * 480.0, 1980.0 - uWiperParams.w * 480.0,
                                worldAbs.y + (nMacro - 0.5) * 140.0) * smoothstep(0.34, 0.64, N.y);
    float coastMask = 1.0 - smoothstep(-2.0, 6.0, worldAbs.y);
    float abyssMask = 1.0 - smoothstep(-18.0, -2.0, worldAbs.y);
    float furrowMask = step(0.07, vColor.r - vColor.b) * (1.0 - smoothstep(120.0, 220.0, worldAbs.y)) * (1.0 - slopeRock);
    float furrowShade = mix(1.0, 0.88 + 0.16 * sin((worldAbs.x + worldAbs.z * 0.35) * 1.45), furrowMask);

    vec3 baseAlbedo = mix(grassCol, meadowCol, smoothstep(0.35, 0.72, nMed));
    baseAlbedo = mix(baseAlbedo, soilCol, smoothstep(0.55, 0.85, nMacro) * 0.45);
    baseAlbedo = mix(baseAlbedo, vColor.rgb, 0.40);
    baseAlbedo *= furrowShade;
    baseAlbedo = mix(baseAlbedo, screeCol, alpineZone * 0.65);
    baseAlbedo = mix(baseAlbedo, sandCol, coastMask);
    baseAlbedo = mix(baseAlbedo, vec3(0.08, 0.13, 0.20), abyssMask);
    baseAlbedo = mix(baseAlbedo, rockCol, slopeRock);
    baseAlbedo = mix(baseAlbedo, snowCol, snowMask);
    float metallic = 0.02;
    float clearCoat = mix(0.0, 0.32, snowMask) + uWeatherFx.x * 0.18;
    float rough = mix(0.88, 0.48, snowMask);
    rough = mix(rough, 0.38, uWeatherFx.x * 0.55);
    float ao = clamp(0.48 + 0.52 * N.y, 0.32, 1.0);
)";
    } else if (isRoad) {
        s += R"(    float grainCoarse = valueNoise(worldAbs.xz * 2.4);
    float grainFine = valueNoise(worldAbs.xz * 9.5);
    float grain = grainCoarse * 0.65 + grainFine * 0.35;
    float luma = dot(vColor.rgb, vec3(0.299, 0.587, 0.114));
    float isAsphalt = step(luma, 0.26) * (1.0 - step(0.05, abs(vColor.r - vColor.b)));
    vec3 baseAlbedo = vColor.rgb * mix(0.92 + 0.16 * grain, 0.80 + 0.38 * grain, isAsphalt);
    float metallic = mix(0.08, 0.04, isAsphalt);
    float rough = mix(0.76, 0.44, isAsphalt);
    float clearCoat = 0.0;

    // Task 03.09 & 03.08: Wet asphalt puddles, rain-ripple normals & Alpine Black-Ice glaze
    vec4 rip = texture(uRippleTex, worldAbs.xz * 0.18 + vec2(uWeatherFx.z * 0.04, -uWeatherFx.z * 0.03));
    float puddleNoise = valueNoise(worldAbs.xz * 0.09);
    float puddleMask = smoothstep(0.46, 0.72, puddleNoise * 0.6 + rip.b * 0.4) * uWeatherFx.x * isAsphalt;
    N = normalize(N + vec3((rip.r - 0.5) * 0.16 * puddleMask * uWeatherFx.w, 0.0, (rip.g - 0.5) * 0.16 * puddleMask * uWeatherFx.w));
    baseAlbedo *= mix(1.0, 0.62, uWeatherFx.x * isAsphalt * 0.65);
    rough = mix(rough, 0.06, puddleMask);
    clearCoat = max(clearCoat, puddleMask * 0.85);

    float iceMask = uWeatherFx.y * isAsphalt;
    baseAlbedo = mix(baseAlbedo, vec3(0.52, 0.60, 0.72), iceMask * 0.42);
    rough = mix(rough, 0.05, iceMask);
    clearCoat = max(clearCoat, iceMask * 0.92);
    float ao = clamp(0.60 + 0.40 * abs(N.y), 0.50, 1.0);
)";
    } else if (isFoliage) {
        s += R"(    if (!gl_FrontFacing) N = -N;
    float leafVar = valueNoise(worldAbs.xz * 0.85);
    float isCanopy = step(0.01, vColor.w);
    vec3 baseAlbedo = vColor.rgb * mix(0.92, 0.84 + 0.34 * leafVar, isCanopy);
    float snowDust = smoothstep(0.28, 0.78, N.y) * clamp(uWiperParams.w * 1.1, 0.0, 0.85) * isCanopy;
    baseAlbedo = mix(baseAlbedo, vec3(0.91, 0.95, 0.99), snowDust * 0.65);
    float metallic = 0.02;
    float rough = mix(0.84, 0.45, snowDust);
    float clearCoat = uWeatherFx.x * 0.22;
    float ao = mix(0.55, 0.78 + 0.22 * max(N.y, 0.0), isCanopy);
)";
    } else if (isDecal) {
        s += R"(    float lumaD = dot(vColor.rgb, vec3(0.299, 0.587, 0.114));
    float isPaint = step(0.32, lumaD);
    vec3 baseAlbedo = vColor.rgb;
    float metallic = 0.04;
    float rough = mix(0.88, 0.40, isPaint);
    rough = mix(rough, 0.14, uWeatherFx.x * 0.65);
    float clearCoat = mix(0.10, 0.22, isPaint) + uWeatherFx.x * 0.55;
    float ao = 0.85;
)";
    } else {
        s += R"(    vec3 baseAlbedo = vColor.rgb;
    float metallic = 0.14;
    float rough = 0.58;
    float clearCoat = 0.16;
    float ao = clamp(0.55 + 0.45 * max(N.y, 0.0), 0.45, 1.0);
    float wallMask = 1.0 - step(0.45, abs(N.y));
    float isConcreteTower = step(0.38, min(vColor.r, min(vColor.g, vColor.b))) * wallMask;
    float floorBand = step(0.36, fract(worldAbs.y * 0.28));
    float winCol = step(0.34, fract((worldAbs.x + worldAbs.z) * 0.32));
    float windowMask = isConcreteTower * floorBand * winCol;
    baseAlbedo = mix(baseAlbedo, baseAlbedo * 0.36 + vec3(0.07, 0.14, 0.22), windowMask * 0.86);
    rough = mix(rough, 0.16, windowMask);
    metallic = mix(metallic, 0.65, windowMask * 0.45);
)";
    }

    s += R"(    // Task 03.05: GWTS-SkyBounce GI v2 (SH9 + 3D Irradiance Probe Volume + Bent-Normal Horizon AO)
    vec3 pUvw = clamp(vec3(
        (worldAbs.x - uProbeOriginAndSpan.x) / uProbeOriginAndSpan.w,
        (worldAbs.y - uProbeOriginAndSpan.y) / uProbeVertAndLights.x,
        (worldAbs.z - uProbeOriginAndSpan.z) / uProbeOriginAndSpan.w
    ), 0.01, 0.99);
    vec4 probe = texture(uProbeVol3D, pUvw);
    vec3 probeBounce = probe.rgb * 2.0;
    float skyVis = probe.a;
    vec3 sh9Irr = evaluateSH9(N) * probeBounce;

    // Task 03.03 + 03.04: CSM Shadow + Cook-Torrance GGX PBR (Sun + Moon + Cluster Lights)
    float csmShadow = evaluateCsmShadow(vWorldRelPos, N, sunDir);
    float cloudShadow = mix(1.0, 0.78 + 0.22 * texture(uCloudNoiseTex, worldAbs.xz * 0.00028 + uSkyMoodAndCloud.zw).r, uSkyMoodAndCloud.y);
    float sunAtten = csmShadow * cloudShadow * smoothstep(0.18, 0.62, skyVis);
    vec3 lit = sh9Irr * (baseAlbedo * ao * 0.95);
    lit += evaluatePbrLight(N, V, sunDir, uSunColorAndShadow.rgb * sunAtten, baseAlbedo, metallic, rough, clearCoat);
    if (uMoonDirAndIntensity.w > 0.01) {
        lit += evaluatePbrLight(N, V, moonDir, vec3(0.34, 0.48, 0.78) * (uMoonDirAndIntensity.w * skyVis), baseAlbedo, metallic, rough, clearCoat * 0.4);
    }
    lit += evaluateDynamicClusterLights(vWorldRelPos, N, V, baseAlbedo, metallic, rough, clearCoat);

    // Night lit building windows emissive boost
    float nightFactor = clamp(uSkyMoodAndCloud.x, 0.0, 1.0);
)";
    if (!isTerrain && !isRoad && !isFoliage && !isDecal) {
        s += "    lit += vec3(1.00, 0.84, 0.52) * (windowMask * nightFactor * 0.85);\n";
    } else if (isFoliage) {
        s += "    float leafSss = pow(max(dot(-V, sunDir), 0.0), 3.0) * step(0.01, vColor.w) * 0.35;\n"
             "    lit += baseAlbedo * uSunColorAndShadow.rgb * (leafSss * sunAtten);\n";
    }
    s += R"(    // Task 03.07: Dynamic Height Fog + Mie Sun In-Scattering
    float fogScale = )";
    s += farHaze ? "1.0" : "0.48";
    s += R"(;
    float fogAmount = evaluateHeightFog(vWorldRelPos, worldAbs, uFogColorAndDensity.w * fogScale, uUnderwaterAndFog.x);
    float mieScatter = pow(max(dot(-V, sunDir), 0.0), 8.0) * uUnderwaterAndFog.y * clamp(sunDir.y * 3.0 + 0.1, 0.0, 1.0);
    vec3 fogRgb = uFogColorAndDensity.rgb + uSunColorAndShadow.rgb * (mieScatter * 0.22);
    vec3 finalRgb = mix(lit, fogRgb, fogAmount);
)";
    if (isDecal) {
        s += "    fragColor = vec4(finalRgb, clamp(vColor.w, 0.05, 1.0));\n}\n";
    } else {
        s += "    fragColor = vec4(finalRgb, 1.0);\n}\n";
    }
    return s;
}

GLuint NativeShaderCache::compileShader(GLenum type, const std::string& src) {
    GLuint sh = glCreateShader(type);
    const char* cstr = src.c_str();
    glShaderSource(sh, 1, &cstr, nullptr);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char logBuf[1024];
        glGetShaderInfoLog(sh, sizeof(logBuf), nullptr, logBuf);
        GWTS_SLOGE("Shader compile error: %s", logBuf);
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

GLuint NativeShaderCache::compileFromSource(int32_t featureMask) {
    const std::string vsSrc = buildVertexSource(featureMask);
    const std::string fsSrc = buildFragmentSource(featureMask);
    const GLuint vs = compileShader(GL_VERTEX_SHADER, vsSrc);
    const GLuint fs = compileShader(GL_FRAGMENT_SHADER, fsSrc);
    if (!vs || !fs) return 0;

    const GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint linked = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &linked);
    if (!linked) {
        char logBuf[1024];
        glGetProgramInfoLog(prog, sizeof(logBuf), nullptr, logBuf);
        GWTS_SLOGE("Link error (%d): %s", featureMask, logBuf);
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

void NativeShaderCache::ensureUniformBuffers() {
    if (perFrameUboId_ == 0) {
        glGenBuffers(1, &perFrameUboId_);
        glBindBuffer(GL_UNIFORM_BUFFER, perFrameUboId_);
        glBufferData(GL_UNIFORM_BUFFER, kPerFrameUboFloats * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_UNIFORM_BUFFER, kPerFrameUboBinding, perFrameUboId_);
    }
    if (lightingPbrUboId_ == 0) {
        glGenBuffers(1, &lightingPbrUboId_);
        glBindBuffer(GL_UNIFORM_BUFFER, lightingPbrUboId_);
        glBufferData(GL_UNIFORM_BUFFER, sizeof(LightingPbrUboData), nullptr, GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_UNIFORM_BUFFER, kLightingPbrUboBinding, lightingPbrUboId_);
    }
    glBindBuffer(GL_UNIFORM_BUFFER, 0);
}

void NativeShaderCache::precacheBootFrame1() {
    ensureUniformBuffers();

    // Only compile the 2 minimal boot shaders synchronously so Frame 1 completes well within Android's 1000ms SurfaceSyncGroup deadline.
    const int32_t bootMasks[] = {
        ShaderFeatures::POST_ACES_BLIT,
        ShaderFeatures::NATIVE_SLATE_UI
    };
    for (int32_t m : bootMasks) getOrCompile(m);

    // Popped from back -> front (1 shader compiled per frame starting at Frame 2)
    secondaryPrewarmQueue_ = {
        ShaderFeatures::MIRROR_BLIT,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::INSTANCING,
        ShaderFeatures::SHADOW_DEPTH,
        ShaderFeatures::WATERFALL_FX,
        ShaderFeatures::WEATHER_PARTICLES,
        ShaderFeatures::DECAL_OVERLAY,
        ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::SINGLE_LAYER_WATER,
        ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::INSTANCING,
        ShaderFeatures::ROAD_OR_RAIL,
        ShaderFeatures::TERRAIN_TRIPLANAR,
        ShaderFeatures::SKY_DOME
    };
}

void NativeShaderCache::precacheCoreFrame1() {
    precacheBootFrame1();
}

bool NativeShaderCache::prewarmOneSecondary() {
    if (secondaryPrewarmQueue_.empty()) return false;
    const int32_t mask = secondaryPrewarmQueue_.back();
    secondaryPrewarmQueue_.pop_back();
    getOrCompile(mask);
    return true;
}

void NativeShaderCache::precacheAll() {
    ensureUniformBuffers();

    const int32_t masks[] = {
        ShaderFeatures::INSTANCING,
        ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::TERRAIN_TRIPLANAR,
        ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::SINGLE_LAYER_WATER,
        ShaderFeatures::ROAD_OR_RAIL,
        ShaderFeatures::SKY_DOME,
        ShaderFeatures::POST_ACES_BLIT,
        ShaderFeatures::NATIVE_SLATE_UI,
        ShaderFeatures::SHADOW_DEPTH,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::INSTANCING,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::DECAL_OVERLAY,
        ShaderFeatures::WEATHER_PARTICLES,
        ShaderFeatures::WATERFALL_FX,
        ShaderFeatures::MIRROR_BLIT
    };
    for (int32_t m : masks) getOrCompile(m);
    secondaryPrewarmQueue_.clear();
}

GLuint NativeShaderCache::getIfCompiled(int32_t featureMask) const {
    auto it = programs_.find(featureMask);
    return (it != programs_.end()) ? it->second : 0;
}

GLuint NativeShaderCache::getOrCompile(int32_t featureMask) {
    auto it = programs_.find(featureMask);
    if (it != programs_.end() && it->second != 0) return it->second;
    const GLuint prog = compileFromSource(featureMask);
    if (prog != 0) {
        const GLuint ubo0 = glGetUniformBlockIndex(prog, "PerFrameUBO");
        if (ubo0 != GL_INVALID_INDEX) {
            glUniformBlockBinding(prog, ubo0, kPerFrameUboBinding);
        }
        const GLuint ubo1 = glGetUniformBlockIndex(prog, "LightingPbrUBO");
        if (ubo1 != GL_INVALID_INDEX) {
            glUniformBlockBinding(prog, ubo1, kLightingPbrUboBinding);
        }
        // Static sampler unit assignments across all Phase 03 programs
        glUseProgram(prog);
        const GLint sSky = glGetUniformLocation(prog, "uSkyViewLut");
        const GLint sCloud = glGetUniformLocation(prog, "uCloudNoiseTex");
        const GLint sShadow = glGetUniformLocation(prog, "uShadowAtlas");
        const GLint sProbe = glGetUniformLocation(prog, "uProbeVol3D");
        const GLint sRipple = glGetUniformLocation(prog, "uRippleTex");
        if (sSky >= 0)    glUniform1i(sSky, 0);
        if (sCloud >= 0)  glUniform1i(sCloud, 1);
        if (sShadow >= 0) glUniform1i(sShadow, 2);
        if (sProbe >= 0)  glUniform1i(sProbe, 3);
        if (sRipple >= 0) glUniform1i(sRipple, 4);
        glUseProgram(0);
        programs_[featureMask] = prog;
    }
    return prog;
}

void NativeShaderCache::updatePerFrameUbo(const float* vp16,
                                          float sunX, float sunY, float sunZ, float simTimeSec,
                                          float fogR, float fogG, float fogB, float fogDensity,
                                          float camOffX, float camOffY, float camOffZ, float passIndex) {
    if (!perFrameUboId_) return;
    std::memcpy(uboScratch_, vp16, 16 * sizeof(float));
    uboScratch_[16] = sunX; uboScratch_[17] = sunY; uboScratch_[18] = sunZ; uboScratch_[19] = simTimeSec;
    uboScratch_[20] = fogR; uboScratch_[21] = fogG; uboScratch_[22] = fogB; uboScratch_[23] = fogDensity;
    uboScratch_[24] = camOffX; uboScratch_[25] = camOffY; uboScratch_[26] = camOffZ; uboScratch_[27] = passIndex;

    glBindBuffer(GL_UNIFORM_BUFFER, perFrameUboId_);
    glBufferSubData(GL_UNIFORM_BUFFER, 0, kPerFrameUboFloats * sizeof(float), uboScratch_);
    glBindBufferBase(GL_UNIFORM_BUFFER, kPerFrameUboBinding, perFrameUboId_);
}

void NativeShaderCache::updateLightingPbrUbo(const LightingPbrUboData& data) {
    if (!lightingPbrUboId_) return;
    glBindBuffer(GL_UNIFORM_BUFFER, lightingPbrUboId_);
    glBufferSubData(GL_UNIFORM_BUFFER, 0, sizeof(LightingPbrUboData), &data);
    glBindBufferBase(GL_UNIFORM_BUFFER, kLightingPbrUboBinding, lightingPbrUboId_);
}

void NativeShaderCache::release() {
    for (auto& kv : programs_) {
        if (kv.second) glDeleteProgram(kv.second);
    }
    programs_.clear();
    secondaryPrewarmQueue_.clear();
    if (perFrameUboId_) { glDeleteBuffers(1, &perFrameUboId_); perFrameUboId_ = 0; }
    if (lightingPbrUboId_) { glDeleteBuffers(1, &lightingPbrUboId_); lightingPbrUboId_ = 0; }
}

} // namespace gwts
