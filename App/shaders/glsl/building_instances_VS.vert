// Generated from the matching HLSL entry point by chore/generate_linux_shaders.py.
// Buildings of one model share packed vertices; each slot reads its own matrix and paint variant.
#version 410

layout(std140) uniform BuildingInstances
{
    mat4 g_instanceWorld[64];
    vec4 g_instanceTints[64];
} _26;

layout(std140, row_major) uniform VSPerView
{
    mat4 g_worldToProjected;
} _48;

layout(location = 0) in vec4 input_position;
layout(location = 1) in vec3 input_normal;
layout(location = 2) in vec2 input_uv;
layout(location = 0) out vec3 _entryPointOutput_worldPosition;
layout(location = 1) out vec2 _entryPointOutput_uv;
layout(location = 2) out vec3 _entryPointOutput_normal;

void main()
{
    uint slot = uint(input_uv.x * 0.5);
    float u = min(input_uv.x - float(slot) * 2.0, 0.9999);
    vec4 position = _26.g_instanceWorld[slot] * input_position;
    gl_Position = _48.g_worldToProjected * position;
    _entryPointOutput_worldPosition = position.xyz;
    _entryPointOutput_uv = vec2(_26.g_instanceTints[slot].x + u, input_uv.y);
    _entryPointOutput_normal = mat3(_26.g_instanceWorld[slot][0].xyz, _26.g_instanceWorld[slot][1].xyz, _26.g_instanceWorld[slot][2].xyz) * input_normal;
}
