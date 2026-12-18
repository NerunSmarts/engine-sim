#include <metal_stdlib>
using namespace metal;

struct ScreenVariables {
    float4x4 cameraView;
    float4x4 projection;
    float4 cameraEye;
    float4 fogColor;
    float fogNear;
    float fogFar;
};

struct ObjectVariables {
    float4x4 transform;
    float2 texOffset;
    float2 texScale;
    float4 scale;
    float4 baseColor;
    float4 emission;
    float specularMix;
    float diffuseMix;
    float metallic;
    float diffuseRoughness;
    float specularPower;
    float incidentSpecular;
    int colorReplace;
    int lit;
};

struct Light {
    float4 position;
    float4 color;
    float4 direction;
    float attenuation0;
    float attenuation1;
    int falloffEnabled;
    int active;
};

struct Lighting {
    Light lights[32];
    float4 ambient;
};

struct EngineVertex {
    float4 position [[attribute(0)]];
    float2 texCoord [[attribute(1)]];
    float4 normal [[attribute(2)]];
};

struct SkinnedVertex {
    float4 position [[attribute(0)]];
    float2 texCoord [[attribute(1)]];
    float4 normal [[attribute(2)]];
    uint4 boneIndices [[attribute(3)]];
    float4 boneWeights [[attribute(4)]];
};

struct EngineVaryings {
    float4 position [[position]];
    float4 worldPosition;
    float2 texCoord;
    float3 normal;
};

float4 metalClipPosition(float4 position) {
    // The original renderer uses the OpenGL clip depth range of -w to w.
    position.z = 0.5 * (position.z + position.w);
    return position;
}

EngineVaryings transformVertex(float4 position, float2 texCoord, float4 normal,
                               constant ScreenVariables &screen,
                               constant ObjectVariables &object) {
    float4 worldPosition = float4(position.xyz * object.scale.xyz, 1.0) * object.transform;
    return {metalClipPosition(worldPosition * screen.cameraView * screen.projection),
            worldPosition, texCoord, (normal * object.transform).xyz};
}

vertex EngineVaryings engineVertex(EngineVertex in [[stage_in]],
                                   constant ScreenVariables &screen [[buffer(0)]],
                                   constant ObjectVariables &object [[buffer(1)]]) {
    return transformVertex(in.position, in.texCoord, float4(in.normal.xyz, 0.0), screen, object);
}

vertex EngineVaryings skinnedVertex(SkinnedVertex in [[stage_in]],
                                    constant ScreenVariables &screen [[buffer(0)]],
                                    constant ObjectVariables &object [[buffer(1)]],
                                    constant float4x4 *bones [[buffer(2)]]) {
    float4 position = float4(0.0);
    float4 normal = float4(0.0);
    for (uint index = 0; index < 4; ++index) {
        float4x4 bone = bones[in.boneIndices[index]];
        position += (float4(in.position.xyz, 1.0) * bone) * in.boneWeights[index];
        normal += (float4(in.normal.xyz, 0.0) * bone) * in.boneWeights[index];
    }
    return transformVertex(position, in.texCoord, normal, screen, object);
}

float3 linearToSrgb(float3 value) {
    return select(1.055 * pow(max(value, 0.0), 1.0 / 2.4) - 0.055,
                  12.92 * value, value < 0.0031308);
}

float3 srgbToLinear(float3 value) {
    return select(pow((value + 0.055) / 1.055, 2.4), value / 12.92, value < 0.04045);
}

float diffuse(float3 incoming, float3 outgoing, float3 halfway, float3 normal,
              float power, float roughness) {
    float hDotI = dot(halfway, incoming);
    float f90 = 0.5 + 2.0 * hDotI * hDotI * roughness;
    float cosIn = dot(incoming, normal);
    float cosOut = dot(outgoing, normal);
    float fresnel = (1.0 + (f90 - 1.0) * powr(1.0 - cosIn, 5.0))
                  * (1.0 + (f90 - 1.0) * powr(1.0 - cosOut, 5.0));
    return saturate(fresnel * power * cosIn);
}

float fresnelSpecular(float cosAngle, float reflectance) {
    float base = 0.08 * reflectance;
    return base + (1.0 - base) * powr(max(1.0 - cosAngle, 0.0), 5.0);
}

fragment float4 engineFragment(EngineVaryings in [[stage_in]],
                                constant ScreenVariables &screen [[buffer(0)]],
                                constant ObjectVariables &object [[buffer(1)]],
                                constant Lighting &lighting [[buffer(3)]],
                                texture2d<float> diffuseTexture [[texture(0)]]) {
    constexpr sampler linearSampler(coord::normalized, address::clamp_to_edge, filter::linear);
    float4 color = object.baseColor;
    if (object.colorReplace == 0) {
        float4 sample = diffuseTexture.sample(linearSampler, in.texCoord);
        color *= float4(srgbToLinear(sample.rgb), sample.a);
    }

    float3 result = color.rgb;
    if (object.lit == 1) {
        float3 normal = normalize(in.normal);
        float3 view = normalize(screen.cameraEye.xyz - in.worldPosition.xyz);
        float cosView = dot(view, normal);
        float specular = saturate(fresnelSpecular(cosView, object.incidentSpecular) * object.specularMix);
        float ambientDiffuse = diffuse(view, view, view, normal, object.diffuseMix, object.diffuseRoughness);
        float3 ambientMetallic = saturate(fresnelSpecular(cosView, 12.5)) * color.rgb;
        result = mix(specular + ambientDiffuse * color.rgb, ambientMetallic, object.metallic)
            * lighting.ambient.rgb + object.emission.rgb;

        for (uint index = 0; index < 32; ++index) {
            constant Light &light = lighting.lights[index];
            if (!light.active) continue;
            float3 delta = light.position.xyz - in.worldPosition.xyz;
            float inverseDistance = rsqrt(max(dot(delta, delta), 1e-12));
            float3 incoming = delta * inverseDistance;
            float3 halfway = normalize(incoming + view);
            float directDiffuse = diffuse(incoming, view, halfway, normal,
                                          object.diffuseMix, object.diffuseRoughness);
            float reflection = max(dot(-reflect(incoming, normal), view), 0.0);
            float highlight = powr(reflection, object.specularPower)
                * fresnelSpecular(dot(view, halfway), object.incidentSpecular) * object.specularMix;
            float metallic = powr(reflection, object.specularPower)
                * fresnelSpecular(dot(view, halfway), 12.5);
            float spot = -dot(incoming, light.direction.xyz);
            float range = light.attenuation0 - light.attenuation1;
            float attenuation = range > 0.0 ? saturate((spot - light.attenuation1) / range)
                                            : step(light.attenuation1, spot);
            float falloff = light.falloffEnabled ? inverseDistance * inverseDistance : 1.0;
            result += mix(directDiffuse * color.rgb + saturate(highlight),
                          saturate(metallic) * color.rgb, object.metallic)
                * light.color.rgb * falloff * attenuation * attenuation * attenuation;
        }
    }

    float distance = length(screen.cameraEye.xyz - in.worldPosition.xyz);
    float fog = saturate((distance - screen.fogNear) / (screen.fogFar - screen.fogNear));
    return float4(linearToSrgb(mix(result, screen.fogColor.rgb, fog)), color.a);
}

struct ConsoleObject {
    float4 color;
    float2 texOffset;
    float2 texScale;
};

struct ConsoleVertex {
    float2 position [[attribute(0)]];
    float2 texCoord [[attribute(1)]];
    float4 color [[attribute(2)]];
};

struct ConsoleVaryings {
    float4 position [[position]];
    float2 texCoord;
    float4 color;
};

vertex ConsoleVaryings consoleVertex(ConsoleVertex in [[stage_in]],
                                      constant ScreenVariables &screen [[buffer(0)]],
                                      constant ConsoleObject &object [[buffer(1)]]) {
    float4 position = float4(in.position, -1.0, 1.0) * screen.cameraView * screen.projection;
    return {metalClipPosition(position), in.texCoord * object.texScale + object.texOffset, in.color};
}

fragment float4 consoleFragment(ConsoleVaryings in [[stage_in]],
                                constant ConsoleObject &object [[buffer(1)]],
                                texture2d<float> font [[texture(0)]]) {
    constexpr sampler linearSampler(coord::normalized, address::clamp_to_edge, filter::linear);
    return float4(1.0, 1.0, 1.0, font.sample(linearSampler, in.texCoord).r) * object.color * in.color;
}

struct ScreenQuadVaryings {
    float4 position [[position]];
    float2 texCoord;
};

vertex ScreenQuadVaryings screenQuadVertex(EngineVertex in [[stage_in]]) {
    return {float4(in.position.xy, 0.0, 1.0), float2(in.texCoord.x, 1.0 - in.texCoord.y)};
}

fragment float4 screenQuadFragment(ScreenQuadVaryings in [[stage_in]],
                                    texture2d<float> layer0 [[texture(0)]],
                                    texture2d<float> layer1 [[texture(1)]]) {
    constexpr sampler linearSampler(coord::normalized, address::clamp_to_edge, filter::linear);
    float4 background = layer0.sample(linearSampler, in.texCoord);
    float4 foreground = layer1.sample(linearSampler, in.texCoord);
    return mix(background, foreground, foreground.a);
}
