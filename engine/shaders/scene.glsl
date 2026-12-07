// Shared by the scene shaders (scene.vert, shadow.vert, prepass.frag, shadow.frag, pbr.frag): what the scene renderer hands every pass.
// The C++ side of these structures is in engine/src/render/scenerenderer.cpp (FrameConstants, DrawData); the
// layouts are std140 and std430 with members that need no padding.

#define MAX_LIGHTS 16
// Shadow maps: layers 0 .. MAX_CASCADES - 1 of the shadow map array are the cascades of the directional light,
// the next MAX_SPOT_SHADOWS layers the maps of spot lights.
#define MAX_CASCADES 4
#define MAX_SPOT_SHADOWS 4

#define LIGHT_DIRECTIONAL 0u
#define LIGHT_POINT 1u
#define LIGHT_SPOT 2u

// DrawData.Flags.x
#define DRAW_ALPHA_MASK 1u
#define DRAW_ALPHA_BLEND 2u
#define DRAW_DOUBLE_SIDED 4u
#define DRAW_NORMAL_MAP 8u

// FrameConstants.Counts.w
#define FRAME_AMBIENT_OCCLUSION 1u

// A draw's index in the draw buffer arrives as the instance index. The shadow pass puts the layer it draws into
// the bits above (shadow.vert).
#define DRAW_INDEX_MASK 0xffffffu
#define SHADOW_LAYER_SHIFT 24u

struct LightData
{
    vec4 PositionType;    // xyz: world position; w: LIGHT_*
    vec4 DirectionRange;  // xyz: the direction the light shines in (unit); w: range, 0 for none
    vec4 Radiance;        // rgb: color times intensity
    vec4 Spot;            // x: angle scale, y: angle offset (see spotAttenuation in shading.glsl); z: 0 no shadow,
                          // 1 the cascades (directional), 1 + index of the spot shadow map (spot); w: directional:
                          // tangent of the half angle the source is seen under; spot: radius of the source
};

layout(set = 0, binding = 0, std140) uniform FrameConstants
{
    mat4 ViewProjection;
    mat4 View;
    vec4 CameraPosition;       // xyz: world position of the eye; w: 1 perspective, 0 orthographic
    vec4 ViewDirection;        // xyz: the direction the camera looks in (unit)
    vec4 Environment;          // rgb: factor on the environment's radiance; w: last mip level of the prefiltered map
    vec4 EnvironmentRotation;  // x, y: cosine and sine of the environment's rotation about +Y
    uvec4 Counts;              // x: lights; y: cascades; z: spot shadow maps; w: FRAME_* bits
    vec4 ShadowSettings;       // x: 1 / size of a shadow map; y: depth bias, z: normal offset, w: smallest filter
                               // radius, all three in texels of the map
    vec4 ShadowSampling;       // x: taps of the blocker search; y: taps of the filter; z: part of a cascade over
                               // which it blends into the next; w: largest search and filter radius in texels
    vec4 CascadeSplits;        // distance along the view direction at which each cascade ends
    vec4 LightAxisX;           // xyz: world direction of +u of the cascades
    vec4 LightAxisY;           // xyz: world direction of -v of the cascades
    mat4 CascadeMatrices[MAX_CASCADES];   // world -> (u, v, depth) of the cascade, all in [0, 1]; v grows downwards
    vec4 CascadeParams[MAX_CASCADES];     // x: world width of the map; y: world length of the depth range
    mat4 SpotMatrices[MAX_SPOT_SHADOWS];  // world -> clip space of the spot light (w: distance along its axis)
    vec4 SpotParams[MAX_SPOT_SHADOWS];    // x: near; y: far; z: world width of the map at distance 1; w: unused
    vec4 SpotAxisX[MAX_SPOT_SHADOWS];     // xyz: world direction of +u of the map
    vec4 SpotAxisY[MAX_SPOT_SHADOWS];     // xyz: world direction of -v of the map
    LightData Lights[MAX_LIGHTS];
} frame;

struct DrawData
{
    mat4 Model;
    mat4 NormalMatrix;      // inverse transpose of Model's upper 3x3
    vec4 BaseColor;
    vec4 EmissiveRoughness; // rgb: emissive color times strength; a: roughness
    vec4 Parameters;        // x: metallic, y: normal scale, z: occlusion strength, w: alpha cutoff
    uvec4 Flags;            // x: DRAW_* bits; y: the entity (for the picking buffer of the editor); z: 1 if the
                            // entity is highlighted (the outline of the editor's selection)
};

layout(set = 0, binding = 1, std430) readonly buffer DrawBuffer
{
    DrawData draws[];
};
