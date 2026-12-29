// Buildings of one model share packed vertices; each slot reads its own matrix and paint variant.
cbuffer VSPerView : register(b1) { row_major float4x4 g_worldToProjected; }
cbuffer BuildingInstances : register(b4) { row_major float4x4 g_instanceWorld[64]; float4 g_instanceTints[64]; }
struct VSInput { float4 position : POSITION; float3 normal : NORMAL; float2 uv : TEXCOORD0; };
struct PSInput { float4 position : SV_POSITION; float3 worldPosition : TEXCOORD0; float2 uv : TEXCOORD1; float3 normal : TEXCOORD2; float4 house : TEXCOORD3; };
PSInput VS(VSInput input)
{
    // U holds slot*2 + u. The variant returns to the integer part that Building_PS already reads.
    uint slot = (uint)(input.uv.x * .5);
    float u = min(input.uv.x - slot * 2.0, .9999);
    row_major float4x4 world = g_instanceWorld[slot];
    float4 position = mul(input.position, world);
    PSInput output;
    output.position = mul(position, g_worldToProjected);
    output.worldPosition = position.xyz;
    output.uv = float2(g_instanceTints[slot].x + u, input.uv.y);
    output.normal = mul(input.normal, (float3x3)world);
    // The same room keeps its light level as the camera moves or the model changes LOD.
    output.house = float4(input.position.xyz, frac(dot(world[3].xz, float2(.0317, .0733))));
    return output;
}
