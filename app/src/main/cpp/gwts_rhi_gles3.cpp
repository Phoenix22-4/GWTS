#include "gwts_rhi_gles3.hpp"
#include <android/log.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

#define GWTS_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "GwtsCppEngine", __VA_ARGS__)
#define GWTS_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "GwtsCppEngine", __VA_ARGS__)

namespace gwts {

namespace {
int64_t nowNanos() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

struct MeshBuilder {
    std::vector<float> verts;
    std::vector<uint16_t> inds;

    void addTri(float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2) {
        const float ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
        const float bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
        float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        const float len = std::max(1e-6f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= len; ny /= len; nz /= len;
        const uint16_t base = static_cast<uint16_t>(verts.size() / 6);
        verts.insert(verts.end(), {x0,y0,z0,nx,ny,nz, x1,y1,z1,nx,ny,nz, x2,y2,z2,nx,ny,nz});
        inds.push_back(base); inds.push_back(base + 1); inds.push_back(base + 2);
    }

    void addQuad(float x0, float y0, float z0, float x1, float y1, float z1,
                 float x2, float y2, float z2, float x3, float y3, float z3) {
        addTri(x0,y0,z0, x1,y1,z1, x2,y2,z2);
        addTri(x0,y0,z0, x2,y2,z2, x3,y3,z3);
    }

    void addBox(float xMin, float yMin, float zMin, float xMax, float yMax, float zMax) {
        addQuad(xMin,yMin,zMax, xMax,yMin,zMax, xMax,yMax,zMax, xMin,yMax,zMax);
        addQuad(xMax,yMin,zMin, xMin,yMin,zMin, xMin,yMax,zMin, xMax,yMax,zMin);
        addQuad(xMin,yMax,zMax, xMax,yMax,zMax, xMax,yMax,zMin, xMin,yMax,zMin);
        addQuad(xMin,yMin,zMin, xMax,yMin,zMin, xMax,yMin,zMax, xMin,yMin,zMax);
        addQuad(xMax,yMin,zMax, xMax,yMin,zMin, xMax,yMax,zMin, xMax,yMax,zMax);
        addQuad(xMin,yMin,zMin, xMin,yMin,zMax, xMin,yMax,zMax, xMin,yMax,zMin);
    }

    void addCone(int sides, float baseY, float topY, float radius) {
        const double step = (2.0 * kPi) / sides;
        for (int i = 0; i < sides; ++i) {
            const double a0 = i * step, a1 = (i + 1) * step;
            const float x0 = static_cast<float>(std::cos(a0) * radius);
            const float z0 = static_cast<float>(std::sin(a0) * radius);
            const float x1 = static_cast<float>(std::cos(a1) * radius);
            const float z1 = static_cast<float>(std::sin(a1) * radius);
            addTri(x1, baseY, z1, x0, baseY, z0, 0.0f, topY, 0.0f);
        }
    }
};
} // namespace

// =========================================================================
// NativeShaderCache (UnrealEngineSkyAtmosphere + Filament TBDR ACES + Water)
// =========================================================================
std::string NativeShaderCache::buildVertexSource(int32_t featureMask) {
    if ((featureMask & ShaderFeatures::POST_ACES_BLIT) != 0) {
        return R"(#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aUvAndFlag;
out vec2 vUv;
void main() {
    vUv = aUvAndFlag.xy;
    gl_Position = vec4(aPos.xy, 0.0, 1.0);
})";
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

    const bool instanced = (featureMask & ShaderFeatures::INSTANCING) != 0;
    const bool rich = (featureMask & (ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::SINGLE_LAYER_WATER | ShaderFeatures::ROAD_OR_RAIL)) != 0;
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
    }
    s += "    vec4 relPos = model * vec4(localPos, 1.0);\n"
         "    vWorldRelPos = relPos.xyz;\n"
         "    vNormal = normalize(mat3(model) * aNormal);\n"
         "    gl_Position = uViewProj * relPos;\n"
         "}\n";
    return s;
}

std::string NativeShaderCache::buildFragmentSource(int32_t featureMask) {
    if ((featureMask & ShaderFeatures::POST_ACES_BLIT) != 0) {
        return R"(#version 300 es
precision highp float;
uniform sampler2D uSceneTex;
in vec2 vUv;
out vec4 fragColor;
vec3 acesFilm(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
void main() {
    vec3 col = texture(uSceneTex, vUv).rgb;
    fragColor = vec4(acesFilm(col * 1.15), 1.0);
})";
    }

    if ((featureMask & ShaderFeatures::NATIVE_SLATE_UI) != 0) {
        return R"(#version 300 es
precision highp float;
in vec2 vUv;
in vec4 vColor;
in vec2 vModeParam;
out vec4 fragColor;
void main() {
    float mode = vModeParam.x;
    float innerRatio = vModeParam.y;
    if (mode > 0.5 && mode < 1.5) {
        float d = length(vUv);
        if (d > 1.0) discard;
        if (innerRatio > 0.0 && d < innerRatio) discard;
        float edge = smoothstep(1.0, 0.94, d);
        if (innerRatio > 0.0) edge *= smoothstep(innerRatio, innerRatio + 0.06, d);
        fragColor = vec4(vColor.rgb, vColor.a * edge);
        return;
    }
    fragColor = vColor;
})";
    }

    if ((featureMask & ShaderFeatures::SKY_DOME) != 0) {
        // Based on Hillaire 2020 (sebh/UnrealEngineSkyAtmosphere): Rayleigh phase + Cornette-Shanks Mie + Ozone + Cirrus FBM
        return R"(#version 300 es
precision highp float;
layout(std140) uniform PerFrameUBO {
    mat4 uViewProj;
    vec4 uSunDirAndTime;
    vec4 uFogColorAndDensity;
    vec4 uCamOffsetAndPass;
};
uniform vec3 uSkyRight;
uniform vec3 uSkyUp;
uniform vec3 uSkyFwd;
in vec2 vClipPos;
out vec4 fragColor;
float skyHash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}
float skyNoise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(skyHash12(i), skyHash12(i + vec2(1.0, 0.0)), u.x),
               mix(skyHash12(i + vec2(0.0, 1.0)), skyHash12(i + vec2(1.0, 1.0)), u.x), u.y);
}
float skyFbm(vec2 p) {
    float s = 0.0, a = 0.5;
    for (int i = 0; i < 3; i++) { s += a * skyNoise(p); p = p * 2.04 + vec2(13.7, 7.3); a *= 0.5; }
    return s;
}
void main() {
    vec3 rayDir = normalize(uSkyFwd + vClipPos.x * uSkyRight + vClipPos.y * uSkyUp);
    vec3 sunDir = normalize(uSunDirAndTime.xyz);
    float t = uSunDirAndTime.w;
    float elev = clamp(rayDir.y, 0.0, 1.0);
    float sunCos = dot(rayDir, sunDir);

    // Rayleigh phase P_R(cosTheta) = 3/(16pi)*(1+cos^2), Cornette-Shanks Mie phase (g=0.76)
    float phaseR = 0.0596831 * (1.0 + sunCos * sunCos);
    float g = 0.76;
    float g2 = g * g;
    float denom = max(1e-3, 1.0 + g2 - 2.0 * g * sunCos);
    float phaseM = 0.119366 * ((1.0 - g2) * (1.0 + sunCos * sunCos)) / ((2.0 + g2) * pow(denom, 1.5));

    // Analytic optical depth sky gradient with ozone horizon tint
    vec3 rayleighCol = mix(vec3(0.55, 0.73, 0.94), vec3(0.08, 0.23, 0.58), smoothstep(0.0, 0.75, elev));
    vec3 skyCol = rayleighCol * (0.85 + 2.4 * phaseR) * 0.85;
    skyCol = mix(uFogColorAndDensity.rgb * 1.05, skyCol, smoothstep(0.0, 0.22, elev));
    skyCol += vec3(1.0, 0.86, 0.65) * (phaseM * 0.085);
    float sunDisc = smoothstep(0.9991, 0.9997, sunCos) * 2.8;
    skyCol += vec3(1.0, 0.96, 0.86) * sunDisc;

    if (rayDir.y > 0.015) {
        vec2 cloudUv = rayDir.xz / (rayDir.y + 0.16);
        float cDens = skyFbm(cloudUv * 0.45 + vec2(t * 0.008, t * 0.003));
        float cloudMask = smoothstep(0.49, 0.78, cDens) * smoothstep(0.015, 0.22, rayDir.y);
        vec3 cloudLit = mix(vec3(0.76, 0.82, 0.90), vec3(1.02, 0.98, 0.92), 0.5 + 0.5 * max(sunCos, 0.0));
        skyCol = mix(skyCol, cloudLit, cloudMask * 0.72);
    }
    if (rayDir.y < 0.0) {
        skyCol = mix(uFogColorAndDensity.rgb * 1.05, uFogColorAndDensity.rgb * 0.62, smoothstep(0.0, -0.35, rayDir.y));
    }
    fragColor = vec4(skyCol, 1.0);
})";
    }

    const bool isTerrain = (featureMask & ShaderFeatures::TERRAIN_TRIPLANAR) != 0;
    const bool isWater   = (featureMask & ShaderFeatures::SINGLE_LAYER_WATER) != 0;
    const bool isRoad    = (featureMask & ShaderFeatures::ROAD_OR_RAIL) != 0;
    const bool farHaze   = (featureMask & ShaderFeatures::FAR_HORIZON_HAZE) != 0;
    const bool instanced = (featureMask & ShaderFeatures::INSTANCING) != 0;

    std::string s = R"(#version 300 es
precision highp float;
layout(std140) uniform PerFrameUBO {
    mat4 uViewProj;
    vec4 uSunDirAndTime;
    vec4 uFogColorAndDensity;
    vec4 uCamOffsetAndPass;
};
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
void main() {
    vec3 N = normalize(vNormal);
    vec3 sunDir = normalize(uSunDirAndTime.xyz);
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
    vec3 wNorm = normalize(N + vec3((r1 - 0.5) * 0.24, 0.0, (r2 - 0.5) * 0.24));
    vec3 transmittance = exp(-depthM * vec3(0.28, 0.09, 0.045));
    vec3 waterBody = mix(vec3(0.012, 0.048, 0.12), vec3(0.08, 0.48, 0.50), transmittance);
    float ndotv = max(dot(wNorm, V), 0.0);
    float fresnel = 0.02 + 0.98 * pow(1.0 - ndotv, 5.0);
    vec3 skyReflect = mix(vec3(0.22, 0.45, 0.72), vec3(0.68, 0.84, 0.97), 1.0 - ndotv);
    vec3 H = normalize(sunDir + V);
    float spec = pow(max(dot(wNorm, H), 0.0), 180.0) * 1.6;
    float surfPhase = sin(depthM * 4.5 - t * 3.2) * 0.5 + 0.5;
    float shoreFoam = (1.0 - smoothstep(0.05, 2.1, depthM)) * (0.45 + 0.55 * surfPhase * r1);
    float foam = clamp(max(shoreFoam, vColor.r * 0.85), 0.0, 1.0);
    vec3 litWater = mix(waterBody, skyReflect, fresnel * 0.82) + vec3(1.0, 0.95, 0.84) * spec;
    vec3 finalWater = mix(litWater, vec3(0.92, 0.96, 0.98), foam);
    float dist = length(vWorldRelPos);
    float fogAmount = 1.0 - exp(-dist * uFogColorAndDensity.w * 0.50);
    finalWater = mix(finalWater, uFogColorAndDensity.rgb, clamp(fogAmount, 0.0, 0.90));
    float alpha = clamp(0.65 + (1.0 - transmittance.r) * 0.34 + foam * 0.35, 0.65, 0.98);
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
    float snowMask = smoothstep(1660.0, 1980.0, worldAbs.y + (nMacro - 0.5) * 140.0) * smoothstep(0.34, 0.64, N.y);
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
    float rough = mix(0.88, 0.48, snowMask);
    float ao = clamp(0.48 + 0.52 * N.y, 0.32, 1.0);
)";
    } else if (isRoad) {
        s += R"(    float grainCoarse = valueNoise(worldAbs.xz * 2.4);
    float grainFine = valueNoise(worldAbs.xz * 9.5);
    float grain = grainCoarse * 0.65 + grainFine * 0.35;
    float luma = dot(vColor.rgb, vec3(0.299, 0.587, 0.114));
    float isAsphalt = step(luma, 0.26) * (1.0 - step(0.05, abs(vColor.r - vColor.b)));
    vec3 baseAlbedo = vColor.rgb * mix(0.92 + 0.16 * grain, 0.80 + 0.38 * grain, isAsphalt);
    float rough = mix(0.76, 0.44, isAsphalt);
    float ao = clamp(0.60 + 0.40 * abs(N.y), 0.50, 1.0);
)";
    } else {
        s += R"(    vec3 baseAlbedo = vColor.rgb;
    float rough = 0.64;
    float ao = clamp(0.55 + 0.45 * max(N.y, 0.0), 0.45, 1.0);
    float wallMask = 1.0 - step(0.45, abs(N.y));
    float isConcreteTower = step(0.38, min(vColor.r, min(vColor.g, vColor.b))) * wallMask;
    float floorBand = step(0.36, fract(worldAbs.y * 0.28));
    float winCol = step(0.34, fract((worldAbs.x + worldAbs.z) * 0.32));
    float windowMask = isConcreteTower * floorBand * winCol;
    baseAlbedo = mix(baseAlbedo, baseAlbedo * 0.36 + vec3(0.07, 0.14, 0.22), windowMask * 0.86);
    rough = mix(rough, 0.18, windowMask);
)";
    }

    s += R"(    float ndotl = max(dot(N, sunDir), 0.0);
    vec3 H = normalize(sunDir + V);
    float specPower = mix(96.0, 12.0, rough);
    float spec = pow(max(dot(N, H), 0.0), specPower) * (1.0 - rough) * 0.48;
    float fresnelRim = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.07;
    vec3 skyBounce = mix(vec3(0.13, 0.14, 0.16), vec3(0.24, 0.37, 0.56), N.y * 0.5 + 0.5) * ao;
    vec3 lit = baseAlbedo * (skyBounce + vec3(1.36, 1.22, 1.04) * ndotl) + vec3(1.0, 0.96, 0.88) * spec + vec3(0.55, 0.72, 0.95) * fresnelRim;
    float dist = length(vWorldRelPos);
)";
    s += farHaze ? "    float fogAmount = 1.0 - exp(-dist * uFogColorAndDensity.w * 1.0);\n"
                 : "    float fogAmount = 1.0 - exp(-dist * uFogColorAndDensity.w * 0.42);\n";
    s += "    vec3 finalRgb = mix(lit, uFogColorAndDensity.rgb, clamp(fogAmount, 0.0, 0.90));\n"
         "    fragColor = vec4(finalRgb, 1.0);\n}\n";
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
        char logBuf[512];
        glGetShaderInfoLog(sh, sizeof(logBuf), nullptr, logBuf);
        GWTS_LOGE("Shader compile error: %s", logBuf);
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
        char logBuf[512];
        glGetProgramInfoLog(prog, sizeof(logBuf), nullptr, logBuf);
        GWTS_LOGE("Link error (%d): %s", featureMask, logBuf);
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

void NativeShaderCache::precacheAll() {
    glGenBuffers(1, &perFrameUboId_);
    glBindBuffer(GL_UNIFORM_BUFFER, perFrameUboId_);
    glBufferData(GL_UNIFORM_BUFFER, kPerFrameUboFloats * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_UNIFORM_BUFFER, kPerFrameUboBinding, perFrameUboId_);
    glBindBuffer(GL_UNIFORM_BUFFER, 0);

    const int32_t masks[] = {
        0,
        ShaderFeatures::INSTANCING,
        ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::TERRAIN_TRIPLANAR,
        ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::SINGLE_LAYER_WATER,
        ShaderFeatures::ROAD_OR_RAIL,
        ShaderFeatures::SKY_DOME,
        ShaderFeatures::POST_ACES_BLIT,
        ShaderFeatures::NATIVE_SLATE_UI
    };
    for (int32_t m : masks) getOrCompile(m);
}

GLuint NativeShaderCache::getOrCompile(int32_t featureMask) {
    auto it = programs_.find(featureMask);
    if (it != programs_.end() && it->second != 0) return it->second;
    const GLuint prog = compileFromSource(featureMask);
    if (prog != 0) {
        const GLuint uboIdx = glGetUniformBlockIndex(prog, "PerFrameUBO");
        if (uboIdx != GL_INVALID_INDEX) {
            glUniformBlockBinding(prog, uboIdx, kPerFrameUboBinding);
        }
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

void NativeShaderCache::release() {
    for (auto& kv : programs_) {
        if (kv.second) glDeleteProgram(kv.second);
    }
    programs_.clear();
    if (perFrameUboId_) { glDeleteBuffers(1, &perFrameUboId_); perFrameUboId_ = 0; }
}

// =========================================================================
// NativeTbdrOffscreenTarget & NativeGpuMesh
// =========================================================================
void NativeTbdrOffscreenTarget::ensureSize(int32_t targetW, int32_t targetH) {
    const int32_t w = std::max(320, targetW);
    const int32_t h = std::max(240, targetH);
    if (fboId != 0 && width == w && height == h) return;
    release();
    width = w; height = h;
    glGenFramebuffers(1, &fboId);
    glGenTextures(1, &colorTexId);
    glGenRenderbuffers(1, &depthRboId);

    glBindTexture(GL_TEXTURE_2D, colorTexId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindRenderbuffer(GL_RENDERBUFFER, depthRboId);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);

    glBindFramebuffer(GL_FRAMEBUFFER, fboId);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colorTexId, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depthRboId);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
}

void NativeTbdrOffscreenTarget::bindForScene() {
    glBindFramebuffer(GL_FRAMEBUFFER, fboId);
    glViewport(0, 0, width, height);
}

void NativeTbdrOffscreenTarget::invalidateDepthAndUnbind() {
    const GLenum att = GL_DEPTH_ATTACHMENT;
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &att);
    invalidateCount++;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void NativeTbdrOffscreenTarget::release() {
    if (fboId) { glDeleteFramebuffers(1, &fboId); fboId = 0; }
    if (colorTexId) { glDeleteTextures(1, &colorTexId); colorTexId = 0; }
    if (depthRboId) { glDeleteRenderbuffers(1, &depthRboId); depthRboId = 0; }
}

void NativeGpuMesh::uploadIndexedUnitMesh(const float* vertices6, int32_t vertexCount,
                                          const uint16_t* indices, int32_t idxCount, int32_t maxInstances) {
    release();
    indexCount = idxCount;
    triangleCount = idxCount / 3;
    useIntIndices = false;

    glGenVertexArrays(1, &vaoId);
    glGenBuffers(1, &vboId);
    glGenBuffers(1, &iboId);
    if (maxInstances > 0) glGenBuffers(1, &instanceVboId);

    glBindVertexArray(vaoId);
    glBindBuffer(GL_ARRAY_BUFFER, vboId);
    glBufferData(GL_ARRAY_BUFFER, vertexCount * 6 * sizeof(float), vertices6, GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, idxCount * sizeof(uint16_t), indices, GL_STATIC_DRAW);

    const GLsizei stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));

    if (maxInstances > 0 && instanceVboId) {
        const GLsizei instStride = InstanceBatcher::kFloatsPerInstance * sizeof(float);
        glBindBuffer(GL_ARRAY_BUFFER, instanceVboId);
        glBufferData(GL_ARRAY_BUFFER, maxInstances * instStride, nullptr, GL_DYNAMIC_DRAW);
        for (int loc = 0; loc < 6; ++loc) {
            glEnableVertexAttribArray(2 + loc);
            glVertexAttribPointer(2 + loc, 4, GL_FLOAT, GL_FALSE, instStride, reinterpret_cast<void*>(loc * 16));
            glVertexAttribDivisor(2 + loc, 1);
        }
    }
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void NativeGpuMesh::uploadRichMesh(const RichMeshData& mesh) {
    release();
    if (mesh.empty()) return;
    indexCount = mesh.indexCount;
    triangleCount = mesh.indexCount / 3;
    useIntIndices = true;

    glGenVertexArrays(1, &vaoId);
    glGenBuffers(1, &vboId);
    glGenBuffers(1, &iboId);
    glBindVertexArray(vaoId);

    glBindBuffer(GL_ARRAY_BUFFER, vboId);
    glBufferData(GL_ARRAY_BUFFER, mesh.vertexCount * 10 * sizeof(float), mesh.vertices10.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indexCount * sizeof(int32_t), mesh.indices.data(), GL_STATIC_DRAW);

    const GLsizei stride = 10 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(6 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void NativeGpuMesh::updateInstancesAndDraw(const InstanceBatcher& batcher) {
    if (!vaoId || !instanceVboId || batcher.instanceCount() <= 0) return;
    glBindBuffer(GL_ARRAY_BUFFER, instanceVboId);
    glBufferSubData(GL_ARRAY_BUFFER, 0, batcher.instanceCount() * InstanceBatcher::kFloatsPerInstance * sizeof(float), batcher.data());
    glBindVertexArray(vaoId);
    glDrawElementsInstanced(GL_TRIANGLES, indexCount, GL_UNSIGNED_SHORT, nullptr, batcher.instanceCount());
    glBindVertexArray(0);
}

void NativeGpuMesh::drawSingle() {
    if (!vaoId || indexCount <= 0) return;
    glBindVertexArray(vaoId);
    glDrawElements(GL_TRIANGLES, indexCount, useIntIndices ? GL_UNSIGNED_INT : GL_UNSIGNED_SHORT, nullptr);
    glBindVertexArray(0);
}

void NativeGpuMesh::release() {
    if (vaoId) { glDeleteVertexArrays(1, &vaoId); vaoId = 0; }
    if (vboId) { glDeleteBuffers(1, &vboId); vboId = 0; }
    if (iboId) { glDeleteBuffers(1, &iboId); iboId = 0; }
    if (instanceVboId) { glDeleteBuffers(1, &instanceVboId); instanceVboId = 0; }
    indexCount = triangleCount = 0;
}

// =========================================================================
// NativeSlateBatcher (In-Engine C++ UI / Slate Canvas Renderer)
// =========================================================================
NativeSlateBatcher::NativeSlateBatcher() {
    vertices_.reserve(kMaxVertices);
}

NativeSlateBatcher::~NativeSlateBatcher() {
    release();
}

void NativeSlateBatcher::init() {
    release();
    glGenVertexArrays(1, &vaoId_);
    glGenBuffers(1, &vboId_);

    glBindVertexArray(vaoId_);
    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferData(GL_ARRAY_BUFFER, kMaxVertices * sizeof(NativeSlateVertex), nullptr, GL_DYNAMIC_DRAW);

    const GLsizei stride = sizeof(NativeSlateVertex);
    // aPos (location = 0, vec2)
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    // aUv (location = 1, vec2)
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(2 * sizeof(float)));
    // aColor (location = 2, vec4)
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(4 * sizeof(float)));
    // aModeParam (location = 3, vec2)
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(8 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void NativeSlateBatcher::release() {
    if (vaoId_) { glDeleteVertexArrays(1, &vaoId_); vaoId_ = 0; }
    if (vboId_) { glDeleteBuffers(1, &vboId_); vboId_ = 0; }
    vertices_.clear();
}

void NativeSlateBatcher::begin(int32_t viewportW, int32_t viewportH) {
    viewportW_ = std::max(1, viewportW);
    viewportH_ = std::max(1, viewportH);
    vertices_.clear();
}

void NativeSlateBatcher::pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2) {
    if (vertices_.size() + 3 > kMaxVertices) return;
    vertices_.push_back(v0);
    vertices_.push_back(v1);
    vertices_.push_back(v2);
}

void NativeSlateBatcher::pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3) {
    if (vertices_.size() + 6 > kMaxVertices) return;
    pushTri(v0, v1, v2);
    pushTri(v0, v2, v3);
}

void NativeSlateBatcher::addRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    const NativeSlateVertex v0 = {x, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x + w, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x + w, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v3 = {x, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a) {
    const float cr = std::clamp(cornerRadius, 0.0f, std::min(w, h) * 0.5f);
    if (cr <= 1.0f) {
        addRect(x, y, w, h, r, g, b, a);
        return;
    }
    addRect(x + cr, y, w - 2.0f * cr, h, r, g, b, a);
    addRect(x, y + cr, cr, h - 2.0f * cr, r, g, b, a);
    addRect(x + w - cr, y + cr, cr, h - 2.0f * cr, r, g, b, a);
    addCircle(x + cr, y + cr, cr, r, g, b, a, 0.0f);
    addCircle(x + w - cr, y + cr, cr, r, g, b, a, 0.0f);
    addCircle(x + w - cr, y + h - cr, cr, r, g, b, a, 0.0f);
    addCircle(x + cr, y + h - cr, cr, r, g, b, a, 0.0f);
}

void NativeSlateBatcher::addCircle(float cx, float cy, float radius, float r, float g, float b, float a, float innerRadius) {
    const float innerRatio = (innerRadius > 0.0f && innerRadius < radius) ? (innerRadius / radius) : 0.0f;
    const NativeSlateVertex v0 = {cx - radius, cy - radius, -1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v1 = {cx + radius, cy - radius,  1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v2 = {cx + radius, cy + radius,  1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v3 = {cx - radius, cy + radius, -1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::addLine(float x0, float y0, float x1, float y1, float thickness, float r, float g, float b, float a) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float nx = -dy / len * (thickness * 0.5f);
    const float ny =  dx / len * (thickness * 0.5f);

    const NativeSlateVertex v0 = {x0 + nx, y0 + ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x1 + nx, y1 + ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x1 - nx, y1 - ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v3 = {x0 - nx, y0 - ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::flush(GLuint prog, GLint locViewportSize) {
    if (!vaoId_ || vertices_.empty()) return;

    glUseProgram(prog);
    if (locViewportSize >= 0) {
        glUniform2f(locViewportSize, static_cast<float>(viewportW_), static_cast<float>(viewportH_));
    }

    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferSubData(GL_ARRAY_BUFFER, 0, vertices_.size() * sizeof(NativeSlateVertex), vertices_.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    glBindVertexArray(vaoId_);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices_.size()));
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
}

void GwtsNativeEngine::CellGpuBundle::release() {
    terrainMesh.release(); hasTerrain = false;
    waterMesh.release(); hasWater = false;
    roadMesh.release(); hasRoad = false;
    railMesh.release(); hasRail = false;
    structMesh.release(); hasStruct = false;
    airportMesh.release(); hasAirport = false;
    seaportMesh.release(); hasSeaport = false;
    cellKey = -1;
}

// =========================================================================
// GwtsNativeEngine
// =========================================================================
GwtsNativeEngine::GwtsNativeEngine() {
    engineLoop_.configure(60, 4);
    world_.populateGroundedWorldProps(worldProps_);
    spatialGrid_.clear();
    for (const auto& p : worldProps_) {
        const double px = p.transform.position.x, py = p.transform.position.y, pz = p.transform.position.z;
        const double hx = p.transform.scaleX * 0.5, hy = p.transform.scaleY * 0.5, hz = p.transform.scaleZ * 0.5;
        spatialGrid_.addCollider(px - hx, py - hy, pz - hz, px + hx, py + hy, pz + hz, CollisionLayer::BUILDING, 1);
    }
    world_.sampleGroundSurface(targetX_, targetZ_, std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::ALL_WITH_WATER, groundHit_);
    targetY_ = groundHit_.hitY;
    worldPartition_.teleportAndBarrier(targetX_, targetZ_, 0);
    GWTS_LOGI("Native C++20 GWTS Engine initialized: %zu props, %.1f km roads, %.1f km rail",
              worldProps_.size(), world_.roadNetwork.totalLaneKm, world_.railNetwork.totalTrackKm);
}

GwtsNativeEngine::~GwtsNativeEngine() {
    for (auto& c : cellBundles_) c.release();
    for (auto& m : propMeshes_) m.release();
    fullscreenQuadMesh_.release();
    farContinentMesh_.release();
    tbdrTarget_.release();
    shaderCache_.release();
    slateBatcher_.release();
}

void GwtsNativeEngine::buildPropUnitMeshes() {
    MeshBuilder towerB;
    towerB.addBox(-0.50f,-0.50f,-0.50f, 0.50f,-0.22f,0.50f);
    towerB.addBox(-0.42f,-0.22f,-0.42f, 0.42f,0.36f,0.42f);
    towerB.addBox(-0.26f,0.36f,-0.26f, 0.26f,0.50f,0.26f);
    propMeshes_[0].uploadIndexedUnitMesh(towerB.verts.data(), static_cast<int32_t>(towerB.verts.size() / 6), towerB.inds.data(), static_cast<int32_t>(towerB.inds.size()), 1024);

    MeshBuilder barnB;
    barnB.addBox(-0.48f,-0.50f,-0.50f, 0.48f,0.14f,0.50f);
    barnB.addQuad(-0.54f,0.12f,0.52f, 0.0f,0.50f,0.52f, 0.0f,0.50f,-0.52f, -0.54f,0.12f,-0.52f);
    barnB.addQuad(0.0f,0.50f,0.52f, 0.54f,0.12f,0.52f, 0.54f,0.12f,-0.52f, 0.0f,0.50f,-0.52f);
    barnB.addTri(-0.48f,0.14f,0.50f, 0.48f,0.14f,0.50f, 0.0f,0.50f,0.50f);
    barnB.addTri(0.48f,0.14f,-0.50f, -0.48f,0.14f,-0.50f, 0.0f,0.50f,-0.50f);
    propMeshes_[1].uploadIndexedUnitMesh(barnB.verts.data(), static_cast<int32_t>(barnB.verts.size() / 6), barnB.inds.data(), static_cast<int32_t>(barnB.inds.size()), 1024);

    MeshBuilder treeB;
    treeB.addBox(-0.11f,-0.50f,-0.11f, 0.11f,-0.22f,0.11f);
    treeB.addCone(6, -0.26f, 0.12f, 0.50f);
    treeB.addCone(6, -0.02f, 0.34f, 0.39f);
    treeB.addCone(6,  0.20f, 0.50f, 0.26f);
    propMeshes_[2].uploadIndexedUnitMesh(treeB.verts.data(), static_cast<int32_t>(treeB.verts.size() / 6), treeB.inds.data(), static_cast<int32_t>(treeB.inds.size()), 1024);

    MeshBuilder boxB;
    boxB.addBox(-0.50f,-0.50f,-0.50f, 0.50f,0.50f,0.50f);
    propMeshes_[3].uploadIndexedUnitMesh(boxB.verts.data(), static_cast<int32_t>(boxB.verts.size() / 6), boxB.inds.data(), static_cast<int32_t>(boxB.inds.size()), 1024);

    const float fsVerts[] = {
        -1.0f,-1.0f,0.0f, 0.0f,0.0f,1.0f,
         1.0f,-1.0f,0.0f, 1.0f,0.0f,1.0f,
         1.0f, 1.0f,0.0f, 1.0f,1.0f,1.0f,
        -1.0f, 1.0f,0.0f, 0.0f,1.0f,1.0f
    };
    const uint16_t fsInds[] = {0, 1, 2, 0, 2, 3};
    fullscreenQuadMesh_.uploadIndexedUnitMesh(fsVerts, 4, fsInds, 6, 0);
}

void GwtsNativeEngine::onSurfaceCreated(const std::string& gpuRendererName, int64_t totalRamMb) {
    for (auto& b : cellBundles_) b.release();
    shaderCache_.release();

    if (totalRamMb >= 7500) {
        worldPartition_.configure(12, 56);
        lodBias_ = 1.15f;
        gpuLabel_ = "Native C++20 Flagship 60FPS";
    } else if (totalRamMb < 4500) {
        worldPartition_.configure(9, 28);
        lodBias_ = 0.78f;
        renderScale_ = 0.67f;
        gpuLabel_ = "Native C++20 Eco 30/60";
    } else {
        worldPartition_.configure(9, 40);
        lodBias_ = 1.0f;
        renderScale_ = 0.85f;
        gpuLabel_ = "Native C++20 " + gpuRendererName.substr(0, std::min<size_t>(18, gpuRendererName.size()));
    }

    worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
    shaderCache_.precacheAll();

    locPostSceneTex_ = glGetUniformLocation(shaderCache_.getOrCompile(ShaderFeatures::POST_ACES_BLIT), "uSceneTex");
    const GLuint skyProg = shaderCache_.getOrCompile(ShaderFeatures::SKY_DOME);
    locSkyRight_ = glGetUniformLocation(skyProg, "uSkyRight");
    locSkyUp_    = glGetUniformLocation(skyProg, "uSkyUp");
    locSkyFwd_   = glGetUniformLocation(skyProg, "uSkyFwd");

    locFarModel_     = glGetUniformLocation(shaderCache_.getOrCompile(ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE), "uModel");
    locTerrainModel_ = glGetUniformLocation(shaderCache_.getOrCompile(ShaderFeatures::TERRAIN_TRIPLANAR), "uModel");
    locRoadModel_    = glGetUniformLocation(shaderCache_.getOrCompile(ShaderFeatures::ROAD_OR_RAIL), "uModel");
    locWaterModel_   = glGetUniformLocation(shaderCache_.getOrCompile(ShaderFeatures::SINGLE_LAYER_WATER), "uModel");

    slateBatcher_.init();
    const GLuint slateProg = shaderCache_.getOrCompile(ShaderFeatures::NATIVE_SLATE_UI);
    locSlateViewport_ = glGetUniformLocation(slateProg, "uViewportSize");

    buildPropUnitMeshes();

    RichMeshData farMesh;
    world_.buildFarContinentalTerrainMesh(farMesh);
    farContinentMesh_.uploadRichMesh(farMesh);

    updateActiveCellsAndUpload(targetX_, targetZ_, frameCounter_, 9);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    engineLoop_.resume(nowNanos());
}

void GwtsNativeEngine::onSurfaceChanged(int32_t width, int32_t height) {
    viewportWidth_ = std::max(1, width);
    viewportHeight_ = std::max(1, height);
    touchStickOriginX_ = 140.0f;
    touchStickOriginY_ = static_cast<float>(viewportHeight_ - 140);
    touchStickKnobX_ = touchStickOriginX_;
    touchStickKnobY_ = touchStickOriginY_;
    tbdrTarget_.ensureSize(static_cast<int32_t>(viewportWidth_ * renderScale_), static_cast<int32_t>(viewportHeight_ * renderScale_));
    glViewport(0, 0, viewportWidth_, viewportHeight_);
}

void GwtsNativeEngine::buildAndUploadCell(CellGpuBundle& b, int cx, int cz, int64_t key, int64_t frameStamp) {
    b.release();
    const double ox = -10000.0 + cx * 500.0, oz = -10000.0 + cz * 500.0;
    b.cellKey = key; b.cellOriginX = ox; b.cellOriginZ = oz; b.lastUsedFrame = frameStamp;

    TerrainCellPackage pkg;
    world_.buildQuantizedTerrainCellMesh(ox, oz, 500.0, 10.0, pkg);
    if (!pkg.mesh.empty()) { b.terrainMesh.uploadRichMesh(pkg.mesh); b.hasTerrain = true; }

    RichMeshData mesh;
    if (world_.hydrology.buildCellWaterMesh(ox, oz, 500.0, 10.0, world_, mesh)) {
        b.waterMesh.uploadRichMesh(mesh); b.hasWater = true;
    }
    if (world_.roadNetwork.buildCellRoadMesh(ox, oz, 500.0, mesh)) {
        b.roadMesh.uploadRichMesh(mesh); b.hasRoad = true;
    }
    if (world_.railNetwork.buildCellRailMesh(ox, oz, 500.0, world_, mesh)) {
        b.railMesh.uploadRichMesh(mesh); b.hasRail = true;
    }
    if (world_.tunnelBridgeManager.buildStructuralMeshes(ox, oz, 500.0, world_, mesh)) {
        b.structMesh.uploadRichMesh(mesh); b.hasStruct = true;
    }
    if (HubAirport::buildAirportCellMesh(ox, oz, 500.0, mesh)) {
        b.airportMesh.uploadRichMesh(mesh); b.hasAirport = true;
    }
    if (HubSeaport::buildSeaportCellMesh(ox, oz, 500.0, mesh)) {
        b.seaportMesh.uploadRichMesh(mesh); b.hasSeaport = true;
    }
}

void GwtsNativeEngine::updateActiveCellsAndUpload(double camX, double camZ, int64_t frameStamp, int maxUploads) {
    const int centerCx = std::clamp(static_cast<int>(std::floor((camX + 10000.0) / 500.0)), 0, 39);
    const int centerCz = std::clamp(static_cast<int>(std::floor((camZ + 10000.0) / 500.0)), 0, 39);
    int uploads = 0;

    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const int cx = std::clamp(centerCx + dx, 0, 39), cz = std::clamp(centerCz + dz, 0, 39);
            const int64_t key = (static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx);
            CellGpuBundle* found = nullptr;
            for (auto& b : cellBundles_) { if (b.cellKey == key) { found = &b; break; } }
            if (found) {
                found->lastUsedFrame = frameStamp;
            } else if (uploads < maxUploads) {
                CellGpuBundle* slot = nullptr;
                for (auto& b : cellBundles_) { if (b.cellKey < 0) { slot = &b; break; } }
                if (!slot) {
                    slot = &cellBundles_[0];
                    for (int i = 1; i < kMaxResidentGpuCells; ++i) {
                        if (cellBundles_[i].lastUsedFrame < slot->lastUsedFrame) slot = &cellBundles_[i];
                    }
                }
                buildAndUploadCell(*slot, cx, cz, key, frameStamp);
                uploads++;
            }
        }
    }
}

void GwtsNativeEngine::renderFarPass(int32_t* outStats) {
    const GLuint prog = shaderCache_.getOrCompile(ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE);
    glUseProgram(prog);
    float modelM[16];
    Mat4f::setIdentity(modelM);
    modelM[12] = static_cast<float>(-floatingOrigin_.cameraWorldPos.x);
    modelM[13] = static_cast<float>(-floatingOrigin_.cameraWorldPos.y);
    modelM[14] = static_cast<float>(-floatingOrigin_.cameraWorldPos.z);
    glUniformMatrix4fv(locFarModel_, 1, GL_FALSE, modelM);
    farContinentMesh_.drawSingle();
    outStats[0] += 1;
    outStats[1] += farContinentMesh_.triangleCount;
}

void GwtsNativeEngine::renderNearPass(int64_t frameStamp, int32_t* outStats) {
    float modelM[16];
    auto setCellModel = [&](double ox, double oz) {
        Mat4f::setIdentity(modelM);
        modelM[12] = static_cast<float>(ox - floatingOrigin_.cameraWorldPos.x);
        modelM[13] = static_cast<float>(-floatingOrigin_.cameraWorldPos.y);
        modelM[14] = static_cast<float>(oz - floatingOrigin_.cameraWorldPos.z);
    };

    glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::TERRAIN_TRIPLANAR));
    for (auto& b : cellBundles_) {
        if (b.cellKey < 0 || !b.hasTerrain || frameStamp - b.lastUsedFrame > 16) continue;
        setCellModel(b.cellOriginX, b.cellOriginZ);
        glUniformMatrix4fv(locTerrainModel_, 1, GL_FALSE, modelM);
        b.terrainMesh.drawSingle();
        outStats[0] += 1; outStats[1] += b.terrainMesh.triangleCount;
    }

    glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::ROAD_OR_RAIL));
    for (auto& b : cellBundles_) {
        if (b.cellKey < 0 || frameStamp - b.lastUsedFrame > 16) continue;
        setCellModel(b.cellOriginX, b.cellOriginZ);
        glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
        if (b.hasRoad)    { b.roadMesh.drawSingle();    outStats[0]++; outStats[1] += b.roadMesh.triangleCount; }
        if (b.hasRail)    { b.railMesh.drawSingle();    outStats[0]++; outStats[1] += b.railMesh.triangleCount; }
        if (b.hasStruct)  { b.structMesh.drawSingle();  outStats[0]++; outStats[1] += b.structMesh.triangleCount; }
        if (b.hasAirport) { b.airportMesh.drawSingle(); outStats[0]++; outStats[1] += b.airportMesh.triangleCount; }
        if (b.hasSeaport) { b.seaportMesh.drawSingle(); outStats[0]++; outStats[1] += b.seaportMesh.triangleCount; }
    }

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::SINGLE_LAYER_WATER));
    for (auto& b : cellBundles_) {
        if (b.cellKey < 0 || !b.hasWater || frameStamp - b.lastUsedFrame > 16) continue;
        setCellModel(b.cellOriginX, b.cellOriginZ);
        glUniformMatrix4fv(locWaterModel_, 1, GL_FALSE, modelM);
        b.waterMesh.drawSingle();
        outStats[0] += 1; outStats[1] += b.waterMesh.triangleCount;
    }
    glDisable(GL_BLEND);
}

void GwtsNativeEngine::evaluateGroundedProps(float projY) {
    for (auto& b : nearBatchers_) b.beginBatch();
    for (auto& b : farBatchers_) b.beginBatch();

    for (auto& c : worldProps_) {
        const int idx = static_cast<int>(c.meshKind);
        switch (virtualGeo_.evaluateCluster(c, floatingOrigin_.cameraWorldPos.x, floatingOrigin_.cameraWorldPos.y, floatingOrigin_.cameraWorldPos.z, projY, lodBias_)) {
            case LodTier::LOD0_NEAR:
            case LodTier::LOD1_MID:
                nearBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::LOD2_FAR:
                nearBatchers_[idx].pushInstance(floatingOrigin_, c);
                farBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::LOD3_HLOD:
                farBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::CULLED:
                break;
        }
    }
}

void GwtsNativeEngine::onDrawFrame(float thermalHeadroom) {
    const int64_t frameStartNs = nowNanos();
    frameCounter_++;
    bool didTeleport = false;

    inputRing_.drainAll([&](const NativeInputEvent& ev) {
        switch (ev.type) {
            case InputActionType::TOUCH_DOWN:
                handleTouchDown(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::TOUCH_MOVE:
                handleTouchMove(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::TOUCH_UP:
                handleTouchUp(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::ORBIT_DELTA:
                playerHasInteracted_ = true;
                orbitYawRad_ += ev.arg0 * 0.0055;
                orbitPitchRad_ = std::clamp(orbitPitchRad_ + ev.arg1 * 0.0045, 0.05, 1.32);
                break;
            case InputActionType::ZOOM_DELTA:
                playerHasInteracted_ = true;
                orbitDistM_ = std::clamp(orbitDistM_ + ev.arg0, 10.0, 420.0);
                break;
            case InputActionType::MOVE_INPUT:
                playerHasInteracted_ = true;
                moveStrafe_ = std::clamp(ev.arg0, -1.0, 1.0);
                moveForward_ = std::clamp(ev.arg1, -1.0, 1.0);
                break;
            case InputActionType::TELEPORT:
                targetX_ = ev.arg0;
                targetZ_ = ev.arg2;
                world_.sampleGroundSurface(targetX_, targetZ_, ev.arg1 > -999.0 ? ev.arg1 + 2.0 : std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::ALL_WITH_WATER, groundHit_);
                targetY_ = groundHit_.hitY;
                speedMps_ = 0.0;
                worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
                didTeleport = true;
                break;
            case InputActionType::TOGGLE_PAUSE:
                if (engineLoop_.isPaused) engineLoop_.resume(frameStartNs);
                else engineLoop_.pause();
                break;
            case InputActionType::SET_CAMERA_PASS_MODE:
                cameraPassMode_ = std::clamp(ev.intArg, 0, 2);
                break;
            case InputActionType::SET_TARGET_FPS_MODE:
                targetFpsMode_ = std::clamp(ev.intArg, 0, 2);
                effectiveFpsMode_ = targetFpsMode_;
                break;
            default:
                break;
        }
    });

    const int64_t physStartNs = nowNanos();
    engineLoop_.tickWallClock(frameStartNs, [&](double fixedDt) {
        if (!playerHasInteracted_) orbitYawRad_ += 0.008 * fixedDt;
        const double mag = std::sqrt(moveStrafe_ * moveStrafe_ + moveForward_ * moveForward_);
        if (mag > 0.04) {
            const double fwdX = -std::cos(orbitYawRad_), fwdZ = -std::sin(orbitYawRad_);
            const double rightX = std::sin(orbitYawRad_), rightZ = -std::cos(orbitYawRad_);
            const double dirX = (fwdX * moveForward_ + rightX * moveStrafe_) / mag;
            const double dirZ = (fwdZ * moveForward_ + rightZ * moveStrafe_) / mag;
            const double targetSpd = kMaxRoamSpeedMps * std::min(1.0, mag);
            speedMps_ += (targetSpd - speedMps_) * std::min(1.0, fixedDt * 5.0);
            targetX_ = std::clamp(targetX_ + dirX * speedMps_ * fixedDt, -9900.0, 9900.0);
            targetZ_ = std::clamp(targetZ_ + dirZ * speedMps_ * fixedDt, -9900.0, 9900.0);
        } else {
            speedMps_ *= (1.0 - std::min(1.0, fixedDt * 6.0));
            if (speedMps_ < 0.05) speedMps_ = 0.0;
        }
    });
    world_.sampleGroundSurface(targetX_, targetZ_, targetY_ + 1.8, GroundLayerMask::ALL_WITH_WATER, groundHit_);
    targetY_ = groundHit_.hitY;
    const float physMs = static_cast<float>(nowNanos() - physStartNs) * 1e-6f;

    const double cosP = std::cos(orbitPitchRad_);
    const double camX = targetX_ + std::cos(orbitYawRad_) * cosP * orbitDistM_;
    const double camZ = targetZ_ + std::sin(orbitYawRad_) * cosP * orbitDistM_;
    const double camGround = world_.sampleTerrainHeight(camX, camZ);
    const double camY = std::max(targetY_ + 3.2 + std::sin(orbitPitchRad_) * orbitDistM_, camGround + 2.5);
    floatingOrigin_.updateCamera(camX, camY, camZ);

    const float lookX = static_cast<float>(targetX_ - camX);
    const float lookY = static_cast<float>(targetY_ + 2.5 - camY);
    const float lookZ = static_cast<float>(targetZ_ - camZ);

    const int64_t streamStartNs = nowNanos();
    worldPartition_.updateStreaming(targetX_, targetZ_, frameCounter_, 4);
    updateActiveCellsAndUpload(targetX_, targetZ_, frameCounter_, didTeleport ? 9 : 2);
    const float streamMs = static_cast<float>(nowNanos() - streamStartNs) * 1e-6f;

    spatialGrid_.raycast(camX, camY, camZ, lookX, lookY, lookZ, 500.0, CollisionLayer::ALL, raycastHit_);

    const int64_t cullStartNs = nowNanos();
    const float aspect = static_cast<float>(viewportWidth_) / static_cast<float>(viewportHeight_);
    dualCam_.update(60.0f, aspect, lookX, lookY, lookZ);
    virtualGeo_.resetFrameCounts();
    virtualGeo_.extractFrustumPlanes(dualCam_.viewProjNear, dualCam_.viewProjFar);
    evaluateGroundedProps(dualCam_.projNear[5]);
    const float cullMs = static_cast<float>(nowNanos() - cullStartNs) * 1e-6f;

    // Thermal + Dynamic Render Scale
    if (thermalHeadroom >= 0.95f) {
        if (++thermalOverCount_ >= 45) {
            thermalThrottled_ = true;
            effectiveFpsMode_ = std::max(0, targetFpsMode_ - 1);
        }
        thermalCoolCount_ = 0;
    } else if (thermalHeadroom <= 0.80f) {
        thermalOverCount_ = 0;
        if (thermalThrottled_ && ++thermalCoolCount_ >= 120) {
            thermalThrottled_ = false;
            effectiveFpsMode_ = targetFpsMode_;
        }
    }
    const float minS = (effectiveFpsMode_ == 0) ? 0.50f : ((effectiveFpsMode_ == 1) ? 0.72f : 0.85f);
    const float maxS = (effectiveFpsMode_ == 0) ? 0.67f : ((effectiveFpsMode_ == 1) ? 0.92f : 1.00f);
    renderScale_ = std::clamp(renderScale_, minS, maxS);

    const int64_t renderStartNs = nowNanos();
    int32_t stats[2] = {0, 0};
    tbdrTarget_.ensureSize(static_cast<int32_t>(viewportWidth_ * renderScale_), static_cast<int32_t>(viewportHeight_ * renderScale_));
    tbdrTarget_.bindForScene();

    glEnable(GL_DEPTH_TEST);
    glClearColor(0.58f, 0.72f, 0.88f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float simTime = static_cast<float>(engineLoop_.totalSimTimeSec);
    const float offX = static_cast<float>(floatingOrigin_.cameraWorldPos.x);
    const float offY = static_cast<float>(floatingOrigin_.cameraWorldPos.y);
    const float offZ = static_cast<float>(floatingOrigin_.cameraWorldPos.z);

    // Sky Dome
    const GLuint skyProg = shaderCache_.getOrCompile(ShaderFeatures::SKY_DOME);
    if (skyProg) {
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjFar, 0.62f, 0.56f, 0.55f, simTime, 0.58f, 0.72f, 0.88f, 0.00008f, offX, offY, offZ, 1.0f);
        const float* vm = dualCam_.viewMatrix;
        const float invX = 1.0f / std::max(1e-4f, dualCam_.projNear[0]);
        const float invY = 1.0f / std::max(1e-4f, dualCam_.projNear[5]);
        glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDepthMask(GL_FALSE);
        glUseProgram(skyProg);
        glUniform3f(locSkyRight_, vm[0] * invX, vm[4] * invX, vm[8] * invX);
        glUniform3f(locSkyUp_,    vm[1] * invY, vm[5] * invY, vm[9] * invY);
        glUniform3f(locSkyFwd_,  -vm[2], -vm[6], -vm[10]);
        fullscreenQuadMesh_.drawSingle();
        stats[0]++; stats[1] += fullscreenQuadMesh_.triangleCount;
        glDepthMask(GL_TRUE); glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
    }

    if (cameraPassMode_ == 0 || cameraPassMode_ == 2) {
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjFar, 0.62f, 0.56f, 0.55f, simTime, 0.58f, 0.72f, 0.88f, 0.00008f, offX, offY, offZ, 1.0f);
        renderFarPass(stats);
        glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE));
        for (size_t k = 0; k < 4; ++k) {
            if (farBatchers_[k].instanceCount() > 0) {
                propMeshes_[k].updateInstancesAndDraw(farBatchers_[k]);
                stats[0]++; stats[1] += propMeshes_[k].triangleCount * farBatchers_[k].instanceCount();
            }
        }
    }

    if (cameraPassMode_ == 0) glClear(GL_DEPTH_BUFFER_BIT);

    if (cameraPassMode_ == 0 || cameraPassMode_ == 1) {
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjNear, 0.62f, 0.56f, 0.55f, simTime, 0.58f, 0.72f, 0.88f, 0.00040f, offX, offY, offZ, 0.0f);
        renderNearPass(frameCounter_, stats);
        glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::INSTANCING));
        for (size_t k = 0; k < 4; ++k) {
            if (nearBatchers_[k].instanceCount() > 0) {
                propMeshes_[k].updateInstancesAndDraw(nearBatchers_[k]);
                stats[0]++; stats[1] += propMeshes_[k].triangleCount * nearBatchers_[k].instanceCount();
            }
        }
    }

    tbdrTarget_.invalidateDepthAndUnbind();
    glViewport(0, 0, viewportWidth_, viewportHeight_);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(shaderCache_.getOrCompile(ShaderFeatures::POST_ACES_BLIT));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tbdrTarget_.colorTexId);
    glUniform1i(locPostSceneTex_, 0);
    fullscreenQuadMesh_.drawSingle();
    stats[0]++; stats[1] += fullscreenQuadMesh_.triangleCount;

    // Render Native C++ Slate UI / In-Engine HUD
    renderNativeSlateHud();
    glEnable(GL_DEPTH_TEST);

    const float renderCpuMs = static_cast<float>(nowNanos() - renderStartNs) * 1e-6f;
    const float workMs = static_cast<float>(nowNanos() - frameStartNs) * 1e-6f;
    const float budgetMs = (effectiveFpsMode_ == 0) ? 33.33f : ((effectiveFpsMode_ == 1) ? 16.67f : 8.33f);
    if (workMs > budgetMs * 0.94f) renderScale_ = std::max(minS, renderScale_ - 0.02f);
    else if (workMs < budgetMs * 0.72f && !thermalThrottled_) renderScale_ = std::min(maxS, renderScale_ + 0.01f);

    // Hybrid pacer sleep
    const int64_t intervalNs = (effectiveFpsMode_ == 0) ? 33333333LL : ((effectiveFpsMode_ == 1) ? 16666667LL : 8333333LL);
    const int64_t nowEnd = nowNanos();
    if (prevPaceEndNs_ != 0) {
        const int64_t remNs = (prevPaceEndNs_ + intervalNs) - nowEnd;
        if (remNs > 1500000LL) {
            std::this_thread::sleep_for(std::chrono::nanoseconds(remNs - 600000LL));
        }
    }
    prevPaceEndNs_ = nowNanos();

    const float totalMs = static_cast<float>(prevPaceEndNs_ - frameStartNs) * 1e-6f;
    frameTimesMs_[frameTimeCursor_] = std::clamp(totalMs, 0.5f, 200.0f);
    frameTimeCursor_ = (frameTimeCursor_ + 1) % 120;
    if (frameTimeCount_ < 120) frameTimeCount_++;

    if (frameCounter_ == 1 || frameCounter_ % 4 == 0) {
        publishTelemetry(physMs, cullMs, renderCpuMs, streamMs, totalMs, stats[0], stats[1]);
    }
}

void GwtsNativeEngine::publishTelemetry(float physMs, float cullMs, float renderCpuMs, float streamMs, float /*totalMs*/, int32_t draws, int32_t tris) {
    float sorted[120];
    const int n = std::max(1, frameTimeCount_);
    for (int i = 0; i < n; ++i) sorted[i] = frameTimesMs_[i];
    std::sort(sorted, sorted + n);
    const float p50 = sorted[std::clamp((n * 50) / 100, 0, n - 1)];
    const float p95 = sorted[std::clamp((n * 95) / 100, 0, n - 1)];
    const float p99 = sorted[std::clamp((n * 99) / 100, 0, n - 1)];

    const int writeIdx = 1 - activeTelemetryIdx_.load(std::memory_order_relaxed);
    NativeTelemetrySnapshot& snap = telemetryBuffers_[writeIdx];
    snap.fps = p50 > 0.1f ? std::min(120.0f, 1000.0f / p50) : 60.0f;
    snap.targetFpsMode = targetFpsMode_;
    snap.effectiveFpsMode = effectiveFpsMode_;
    snap.p50Ms = p50; snap.p95Ms = p95; snap.p99Ms = p99;
    snap.physicsMs = physMs; snap.cullMs = cullMs; snap.renderCpuMs = renderCpuMs; snap.streamMs = streamMs;
    snap.drawCalls = draws; snap.activeTriangles = tris;
    snap.pssMb = 96;
    snap.camWorldX = targetX_; snap.camWorldY = targetY_; snap.camWorldZ = targetZ_;
    snap.originTileX = floatingOrigin_.originTileX; snap.originTileZ = floatingOrigin_.originTileZ;
    snap.activeFullCells = worldPartition_.activeFullCount;
    snap.activeHlodCells = worldPartition_.activeHlodCount;
    snap.renderScale = renderScale_;
    snap.thermalThrottled = thermalThrottled_;
    snap.cameraPassMode = cameraPassMode_;
    snap.raycastProbeDistM = raycastHit_.hit ? static_cast<float>(raycastHit_.distance) : -1.0f;
    snap.lod0Count = virtualGeo_.lod0Count; snap.lod1Count = virtualGeo_.lod1Count;
    snap.lod2Count = virtualGeo_.lod2Count; snap.lod3Count = virtualGeo_.lod3Count;
    snap.coneCulledCount = virtualGeo_.coneCulledCount;
    snap.frustumCulledCount = virtualGeo_.frustumCulledCount;
    snap.groundY = static_cast<float>(groundHit_.hitY);
    snap.waterDepthM = groundHit_.waterDepthM;

    const double lookX = targetX_ - floatingOrigin_.cameraWorldPos.x;
    const double lookZ = targetZ_ - floatingOrigin_.cameraWorldPos.z;
    const double deg = std::fmod(std::atan2(lookX, -lookZ) * (180.0 / kPi) + 360.0, 360.0);
    snap.headingDeg = static_cast<float>(deg);
    snap.speedKmh = static_cast<float>(speedMps_ * 3.6);
    snap.isPaused = engineLoop_.isPaused;

    std::snprintf(snap.surfaceName, sizeof(snap.surfaceName), "%s", surfaceTypeName(groundHit_.surfaceType));
    std::snprintf(snap.regionName, sizeof(snap.regionName), "%s", resolveRegionName(targetX_, targetZ_, groundHit_.inTunnel, groundHit_.onBridge));
    std::snprintf(snap.qualityTierLabel, sizeof(snap.qualityTierLabel), "%s", gpuLabel_.c_str());

    activeTelemetryIdx_.store(writeIdx, std::memory_order_release);
}

const char* GwtsNativeEngine::resolveRegionName(double x, double z, bool inTunnel, bool onBridge) {
    if (inTunnel) return "Alpine Tunnel (1.2 km)";
    if (onBridge) return "River Viaduct";
    if (x < -5800.0 && z >= -900.0 && z <= 900.0) return "West Seaport";
    if (x < -6400.0) return "Atlantic Ocean";
    if (x >= -3900.0 && x <= -1100.0 && z >= -4000.0 && z <= -2800.0) return "Regional Airport";
    if (x >= -1100.0 && x <= 1100.0 && z >= -1100.0 && z <= 1100.0) return "Metro Central";
    if (x > 3400.0 || z > 4200.0) return "High Alps";
    if (z >= 1300.0 && z <= 2600.0 && x >= -4800.0 && x <= 3400.0) return "River Basin";
    return "Countryside";
}

void GwtsNativeEngine::handleTouchDown(int32_t pointerId, float x, float y) {
    playerHasInteracted_ = true;

    // Check action buttons in top-right
    if (y >= 10.0f && y <= 58.0f) {
        if (x >= viewportWidth_ - 96 && x <= viewportWidth_ - 16) {
            showNativeFastTravel_ = !showNativeFastTravel_;
            if (showNativeFastTravel_) showNativeProfiler_ = false;
            return;
        }
        if (x >= viewportWidth_ - 186 && x <= viewportWidth_ - 104) {
            showNativeProfiler_ = !showNativeProfiler_;
            if (showNativeProfiler_) showNativeFastTravel_ = false;
            return;
        }
        if (x >= viewportWidth_ - 266 && x <= viewportWidth_ - 194) {
            targetFpsMode_ = (targetFpsMode_ + 1) % 3;
            effectiveFpsMode_ = targetFpsMode_;
            return;
        }
    }

    // Check fast travel menu options
    if (showNativeFastTravel_) {
        const float sheetX = viewportWidth_ - 300.0f;
        const float sheetW = 284.0f;
        if (x >= sheetX && x <= sheetX + sheetW && y >= 64.0f && y <= 364.0f) {
            const int itemIdx = static_cast<int>((y - 64.0f) / 50.0f);
            switch (itemIdx) {
                case 0: // Metro Central
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), 0.0, 14.0, 140.0, 0);
                    break;
                case 1: // High Alps Summit
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), 6500.0, 2800.0, 6800.0, 0);
                    break;
                case 2: // River Basin
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), -1200.0, 45.0, 2100.0, 0);
                    break;
                case 3: // Regional Airport
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), -2500.0, 18.0, -3400.0, 0);
                    break;
                case 4: // West Seaport
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), -6200.0, 2.4, 0.0, 0);
                    break;
                case 5: // Alpine Tunnel
                    pushInput(static_cast<int32_t>(InputActionType::TELEPORT), 4200.0, 420.0, 4700.0, 0);
                    break;
            }
            showNativeFastTravel_ = false;
            return;
        }
    }

    // Left 42% screen: Virtual Thumbstick
    if (x < viewportWidth_ * 0.42f) {
        if (!touchStickActive_) {
            touchStickActive_ = true;
            touchStickPointerId_ = pointerId;
            touchStickOriginX_ = x;
            touchStickOriginY_ = y;
            touchStickKnobX_ = x;
            touchStickKnobY_ = y;
            moveStrafe_ = 0.0;
            moveForward_ = 0.0;
        }
    } else {
        // Right side: Camera Orbit & Pitch
        if (!touchOrbitActive_) {
            touchOrbitActive_ = true;
            touchOrbitPointerId_ = pointerId;
            touchLastOrbitX_ = x;
            touchLastOrbitY_ = y;
        }
    }
}

void GwtsNativeEngine::handleTouchMove(int32_t pointerId, float x, float y) {
    if (touchStickActive_ && pointerId == touchStickPointerId_) {
        const float dx = x - touchStickOriginX_;
        const float dy = y - touchStickOriginY_;
        const float maxR = 75.0f;
        const float dist = std::sqrt(dx * dx + dy * dy);
        if (dist > maxR) {
            touchStickKnobX_ = touchStickOriginX_ + (dx / dist) * maxR;
            touchStickKnobY_ = touchStickOriginY_ + (dy / dist) * maxR;
        } else {
            touchStickKnobX_ = x;
            touchStickKnobY_ = y;
        }
        moveStrafe_ = std::clamp(static_cast<double>((touchStickKnobX_ - touchStickOriginX_) / maxR), -1.0, 1.0);
        moveForward_ = std::clamp(static_cast<double>(-(touchStickKnobY_ - touchStickOriginY_) / maxR), -1.0, 1.0);
        playerHasInteracted_ = true;
    } else if (touchOrbitActive_ && pointerId == touchOrbitPointerId_) {
        const float dx = x - touchLastOrbitX_;
        const float dy = y - touchLastOrbitY_;
        orbitYawRad_ += dx * 0.0055;
        orbitPitchRad_ = std::clamp(orbitPitchRad_ + dy * 0.0045, 0.05, 1.32);
        touchLastOrbitX_ = x;
        touchLastOrbitY_ = y;
        playerHasInteracted_ = true;
    }
}

void GwtsNativeEngine::handleTouchUp(int32_t pointerId, float /*x*/, float /*y*/) {
    if (touchStickActive_ && (pointerId == touchStickPointerId_ || pointerId == -1)) {
        touchStickActive_ = false;
        touchStickPointerId_ = -1;
        touchStickKnobX_ = touchStickOriginX_;
        touchStickKnobY_ = touchStickOriginY_;
        moveStrafe_ = 0.0;
        moveForward_ = 0.0;
    }
    if (touchOrbitActive_ && (pointerId == touchOrbitPointerId_ || pointerId == -1)) {
        touchOrbitActive_ = false;
        touchOrbitPointerId_ = -1;
    }
}

void GwtsNativeEngine::renderNativeSlateHud() {
    slateBatcher_.begin(viewportWidth_, viewportHeight_);

    // 1. Top Bar: Location & Region Badge
    slateBatcher_.addRoundedRect(16.0f, 16.0f, 260.0f, 48.0f, 10.0f, 0.07f, 0.10f, 0.15f, 0.82f);
    slateBatcher_.addLine(20.0f, 22.0f, 20.0f, 58.0f, 3.5f, 0.22f, 0.65f, 0.98f, 0.95f);
    // Speed Bar under location badge
    const float speedRatio = static_cast<float>(std::min(1.0, (speedMps_ * 3.6) / 120.0));
    slateBatcher_.addRect(28.0f, 52.0f, 240.0f, 4.0f, 0.15f, 0.20f, 0.28f, 0.60f);
    if (speedRatio > 0.01f) {
        slateBatcher_.addRect(28.0f, 52.0f, 240.0f * speedRatio, 4.0f, 0.20f, 0.85f, 0.45f, 0.95f);
    }

    // 2. Center Top: Compass Tape
    const float cx = viewportWidth_ * 0.5f;
    slateBatcher_.addRoundedRect(cx - 110.0f, 16.0f, 220.0f, 38.0f, 10.0f, 0.07f, 0.10f, 0.15f, 0.82f);
    // Heading center arrow
    slateBatcher_.addLine(cx, 18.0f, cx, 32.0f, 2.5f, 1.0f, 0.32f, 0.22f, 1.0f);
    // Cardinal / Ordinal Ticks
    slateBatcher_.addLine(cx - 60.0f, 22.0f, cx - 60.0f, 30.0f, 1.5f, 0.7f, 0.8f, 0.9f, 0.65f);
    slateBatcher_.addLine(cx - 30.0f, 24.0f, cx - 30.0f, 30.0f, 1.0f, 0.7f, 0.8f, 0.9f, 0.45f);
    slateBatcher_.addLine(cx + 30.0f, 24.0f, cx + 30.0f, 30.0f, 1.0f, 0.7f, 0.8f, 0.9f, 0.45f);
    slateBatcher_.addLine(cx + 60.0f, 22.0f, cx + 60.0f, 30.0f, 1.5f, 0.7f, 0.8f, 0.9f, 0.65f);

    // 3. Top Right Action Buttons (FPS, STATS, MAP) - Larger and Ergonomic
    // FPS toggle (30/60/120)
    const float fpsBtnX = viewportWidth_ - 310.0f;
    slateBatcher_.addRoundedRect(fpsBtnX, 14.0f, 92.0f, 48.0f, 10.0f, 0.12f, 0.18f, 0.26f, 0.90f);
    const float fpsRatio = (targetFpsMode_ == 0) ? 0.33f : ((targetFpsMode_ == 1) ? 0.66f : 1.0f);
    slateBatcher_.addRect(fpsBtnX + 10.0f, 54.0f, 72.0f * fpsRatio, 4.0f, 0.35f, 0.75f, 1.0f, 0.95f);

    // Stats / Profiler button
    const float profBtnX = viewportWidth_ - 208.0f;
    slateBatcher_.addRoundedRect(profBtnX, 14.0f, 94.0f, 48.0f, 10.0f,
                                showNativeProfiler_ ? 0.25f : 0.12f,
                                showNativeProfiler_ ? 0.48f : 0.18f,
                                showNativeProfiler_ ? 0.36f : 0.26f, 0.90f);
    slateBatcher_.addRect(profBtnX + 20.0f, 44.0f, 8.0f, 12.0f, 0.9f, 0.9f, 0.9f, 0.90f);
    slateBatcher_.addRect(profBtnX + 32.0f, 34.0f, 8.0f, 22.0f, 0.9f, 0.9f, 0.9f, 0.90f);
    slateBatcher_.addRect(profBtnX + 44.0f, 26.0f, 8.0f, 30.0f, 0.9f, 0.9f, 0.9f, 0.90f);

    // Fast Travel / Map button
    const float mapBtnX = viewportWidth_ - 104.0f;
    slateBatcher_.addRoundedRect(mapBtnX, 14.0f, 90.0f, 48.0f, 10.0f,
                                showNativeFastTravel_ ? 0.40f : 0.12f,
                                showNativeFastTravel_ ? 0.28f : 0.18f,
                                showNativeFastTravel_ ? 0.55f : 0.26f, 0.90f);
    slateBatcher_.addCircle(mapBtnX + 45.0f, 38.0f, 8.0f, 0.95f, 0.75f, 0.25f, 0.95f, 0.0f);

    // 4. Center Reticle & Horizon Indicator
    const float cy = viewportHeight_ * 0.5f;
    slateBatcher_.addCircle(cx, cy, 6.0f, 1.0f, 1.0f, 1.0f, 0.45f, 4.5f);
    slateBatcher_.addLine(cx - 16.0f, cy, cx - 8.0f, cy, 1.5f, 1.0f, 1.0f, 1.0f, 0.45f);
    slateBatcher_.addLine(cx + 8.0f, cy, cx + 16.0f, cy, 1.5f, 1.0f, 1.0f, 1.0f, 0.45f);
    slateBatcher_.addLine(cx, cy - 16.0f, cx, cy - 8.0f, 1.5f, 1.0f, 1.0f, 1.0f, 0.45f);
    slateBatcher_.addLine(cx, cy + 8.0f, cx, cy + 16.0f, 1.5f, 1.0f, 1.0f, 1.0f, 0.45f);

    // 5. Large Virtual Analog Thumbstick (Bottom-Left)
    slateBatcher_.addCircle(touchStickOriginX_, touchStickOriginY_, 95.0f, 0.15f, 0.22f, 0.35f, 0.55f, 90.0f);
    slateBatcher_.addCircle(touchStickOriginX_, touchStickOriginY_, 90.0f, 0.05f, 0.08f, 0.14f, 0.35f, 0.0f);
    // Cross accents on thumbstick base
    slateBatcher_.addLine(touchStickOriginX_ - 72.0f, touchStickOriginY_, touchStickOriginX_ - 58.0f, touchStickOriginY_, 2.5f, 0.35f, 0.55f, 0.85f, 0.65f);
    slateBatcher_.addLine(touchStickOriginX_ + 58.0f, touchStickOriginY_, touchStickOriginX_ + 72.0f, touchStickOriginY_, 2.5f, 0.35f, 0.55f, 0.85f, 0.65f);
    slateBatcher_.addLine(touchStickOriginX_, touchStickOriginY_ - 72.0f, touchStickOriginX_, touchStickOriginY_ - 58.0f, 2.5f, 0.35f, 0.55f, 0.85f, 0.65f);
    slateBatcher_.addLine(touchStickOriginX_, touchStickOriginY_ + 58.0f, touchStickOriginX_, touchStickOriginY_ + 72.0f, 2.5f, 0.35f, 0.55f, 0.85f, 0.65f);
    // Inner active Knob (Larger and easier to drag)
    slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, 42.0f, 0.22f, 0.58f, 0.92f, touchStickActive_ ? 0.95f : 0.75f, 0.0f);
    slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, 42.0f, 0.75f, 0.92f, 1.00f, 0.95f, 38.0f);
    slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, 12.0f, 1.0f, 1.0f, 1.0f, 0.90f, 0.0f);

    // 6. Profiler Overlay Modal
    if (showNativeProfiler_) {
        slateBatcher_.addRoundedRect(16.0f, 72.0f, 320.0f, 260.0f, 12.0f, 0.04f, 0.07f, 0.11f, 0.92f);
        slateBatcher_.addLine(24.0f, 102.0f, 328.0f, 102.0f, 1.5f, 0.25f, 0.35f, 0.50f, 0.5f);
        // Telemetry visual bars
        // Physics bar
        slateBatcher_.addRect(24.0f, 114.0f, 80.0f, 6.0f, 0.22f, 0.75f, 0.45f, 0.9f);
        // Culling bar
        slateBatcher_.addRect(24.0f, 134.0f, 120.0f, 6.0f, 0.35f, 0.65f, 1.0f, 0.9f);
        // VirtualGeo LOD Breakdown bars
        slateBatcher_.addRect(24.0f, 160.0f, 60.0f, 8.0f, 0.15f, 0.85f, 0.35f, 0.95f); // LOD0
        slateBatcher_.addRect(90.0f, 160.0f, 50.0f, 8.0f, 0.25f, 0.70f, 1.00f, 0.95f); // LOD1
        slateBatcher_.addRect(146.0f, 160.0f, 40.0f, 8.0f, 0.95f, 0.75f, 0.20f, 0.95f); // LOD2
        slateBatcher_.addRect(192.0f, 160.0f, 30.0f, 8.0f, 0.95f, 0.45f, 0.20f, 0.95f); // LOD3 HLOD
        // Cone culled & Frustum culled bars
        slateBatcher_.addRect(24.0f, 190.0f, 140.0f, 6.0f, 0.65f, 0.35f, 0.95f, 0.85f);
        slateBatcher_.addRect(24.0f, 210.0f, 160.0f, 6.0f, 0.95f, 0.30f, 0.30f, 0.85f);
        // TBDR Render Scale indicator bar
        slateBatcher_.addRect(24.0f, 240.0f, 280.0f * renderScale_, 8.0f,
                              thermalThrottled_ ? 0.95f : 0.25f,
                              thermalThrottled_ ? 0.40f : 0.85f, 0.45f, 0.95f);
    }

    // 7. Fast Travel Overlay Modal
    if (showNativeFastTravel_) {
        const float sheetX = viewportWidth_ - 300.0f;
        slateBatcher_.addRoundedRect(sheetX, 60.0f, 284.0f, 316.0f, 12.0f, 0.05f, 0.08f, 0.13f, 0.94f);
        const float itemColors[6][3] = {
            {0.25f, 0.65f, 1.00f}, // Metro Central (Blue)
            {0.90f, 0.95f, 1.00f}, // High Alps (Glacier White)
            {0.25f, 0.85f, 0.45f}, // River Basin (Green)
            {0.98f, 0.65f, 0.22f}, // Regional Airport (Orange)
            {0.20f, 0.45f, 0.85f}, // West Seaport (Deep Sea)
            {0.92f, 0.45f, 0.35f}  // Alpine Tunnel (Amber)
        };
        for (int i = 0; i < 6; ++i) {
            const float itemY = 68.0f + i * 50.0f;
            slateBatcher_.addRoundedRect(sheetX + 8.0f, itemY, 268.0f, 44.0f, 8.0f, 0.10f, 0.15f, 0.22f, 0.88f);
            slateBatcher_.addCircle(sheetX + 26.0f, itemY + 22.0f, 6.0f, itemColors[i][0], itemColors[i][1], itemColors[i][2], 0.95f, 0.0f);
            slateBatcher_.addLine(sheetX + 44.0f, itemY + 22.0f, sheetX + 160.0f, itemY + 22.0f, 2.5f, 0.85f, 0.90f, 0.95f, 0.85f);
        }
    }

    slateBatcher_.flush(shaderCache_.getOrCompile(ShaderFeatures::NATIVE_SLATE_UI), locSlateViewport_);
}

void GwtsNativeEngine::onHostPause() { engineLoop_.pause(); }
void GwtsNativeEngine::onHostResume() { engineLoop_.resume(nowNanos()); }

bool GwtsNativeEngine::pushInput(int32_t type, double arg0, double arg1, double arg2, int32_t intArg) {
    return inputRing_.tryPush(type, arg0, arg1, arg2, intArg);
}

NativeTelemetrySnapshot GwtsNativeEngine::readTelemetry() const {
    return telemetryBuffers_[activeTelemetryIdx_.load(std::memory_order_acquire)];
}

} // namespace gwts
