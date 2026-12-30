struct PSInput { float4 position:SV_POSITION; float3 WorldPosition:TEXCOORD0; float2 UV:TEXCOORD1; float3 Normal:TEXCOORD2; };
cbuffer PSPerFrame:register(b0) { float3 ambientColor; float3 sunColor; float3 sunDirection; };
cbuffer PSPerView:register(b1) { float3 eyePosition; };
cbuffer WaterVisualParams:register(b5) { float4 parameters; };
// CityLighting supplies a reverse-Z light projection and the same static and moving casters as on land.
Texture2D shadowMap:register(t1);
Texture2D movingShadowMap:register(t3);
SamplerState shadowSampler:register(s1);
cbuffer CityParameters:register(b4)
{
    row_major float4x4 worldToShadow;
    float4 shadowParameters;
    float4 fogColorDensity;
    float4 dynamicShadow;
    float4 altitudeBands;
    float4 terrainVariation;
    float4 cover;
    float4 night;
    float4 atmosphere;
};
float waterVisibility(float3 position)
{
    if(shadowParameters.w<=0) return 1;
    float4 projected=mul(float4(position,1),worldToShadow);
    float3 ndc=projected.xyz/projected.w;
    float2 uv=ndc.xy*float2(.5,-.5)+.5;
    if(any(uv<.002)||any(uv>.998)||ndc.z<0||ndc.z>1) return 1;
    float lit=0;
    [unroll] for(int y=0;y<2;++y)
    [unroll] for(int x=0;x<2;++x)
    {
        float2 coord=uv+(float2(x,y)-.5)*shadowParameters.xy;
        float depth=shadowMap.SampleLevel(shadowSampler,coord,0).r;
        if(dynamicShadow.x>.5) depth=max(depth,movingShadowMap.SampleLevel(shadowSampler,coord,0).r);
        lit+=(ndc.z+shadowParameters.z*1.5>=depth)?1:0;
    }
    float border=saturate(min(min(uv.x,uv.y),min(1-uv.x,1-uv.y))*24);
    return lerp(1,lit*.25,shadowParameters.w*border);
}
float hash(float2 p)
{
    float3 h=frac(p.xyx*float3(.1031,.1030,.0973));
    h+=dot(h,h.yzx+33.33);
    return frac((h.x+h.y)*h.z);
}
float noise(float2 p) { float2 i=floor(p),f=frac(p); f=f*f*(3.0-2.0*f); return lerp(lerp(hash(i),hash(i+float2(1,0)),f.x),lerp(hash(i+float2(0,1)),hash(i+float2(1,1)),f.x),f.y); }
// The paired samples elongate broad surface detail in the downstream direction.
float2 streamDetail(float2 q,float2 flow)
{
    float upstream=noise(q+flow*0.85);
    float downstream=noise(q-flow*0.85);
    return float2((upstream+downstream)*0.5,upstream-downstream);
}
// 海面の反射は日の出・日没にも追従する。沖の海と波のある近景で同じ空を使う。
float3 waterSky(float3 direction, float3 horizon, float4 weather)
{
	float height = sin(weather.x);
	float3 sun = normalize(float3(cos(weather.x), height * .72, .45));
	float3 top = lerp(float3(.001,.003,.009), float3(.12,.28,.43), weather.y);
	float3 sky = lerp(.72 * horizon, top, saturate(direction.y * 1.45));
	float toward = saturate(dot(sun,direction));
	float reflection = smoothstep(-.05,.045,height) * (1. - weather.z);
	float3 sunTint = lerp(float3(1.,.38,.12), float3(1.,.94,.81), weather.y);
	return sky + sunTint * reflection * (.16 * pow(toward, 24.) + .82 * pow(toward, 660.));
}

float4 WaterPS(PSInput input):SV_TARGET
{
    float depth=max(input.UV.x,0.0);
    float edgeWidth=max(0.04,fwidth(input.UV.x)*1.15);
    if(depth<0.002) discard;
    float2 p=input.WorldPosition.xz;
    float t=parameters.x;
    float river=input.UV.y>4.0 ? 1.0 : 0.0;
    float flowLength=length(input.Normal.xz);
    float2 flow=flowLength>0.001 ? input.Normal.xz/flowLength : float2(0.8,0.6);
    float2 across=float2(-flow.y,flow.x);
    float speed=river*clamp(input.Normal.y-1.0,0.0,4.0);
    float3 baseNormal=river>0.5 ? float3(0.0,1.0,0.0) : normalize(input.Normal);

    float2 detail=float2(0.5,0.0);
    float2 ripples=float2(0.5,0.0);
    if(river>0.5)
    {
        // Visual time is in game minutes; river speeds are metres per physical second.
        float flowTime=t*60.0;
        // Two bounded phases hide each reset and prevent long-running flow gradients from stretching the surface.
        float phase0=frac(flowTime/24.0);
        float phase1=frac(phase0+0.5);
        float phaseBlend=smoothstep(0.0,1.0,abs(phase0*2.0-1.0));
        float2 q0=(p-flow*(phase0*24.0)*speed)*0.08;
        float2 q1=(p-flow*(phase1*24.0)*speed)*0.08;
        detail=lerp(streamDetail(q0,flow),streamDetail(q1,flow),phaseBlend);
        // Blend short displacements too: flow directions differ abruptly at confluences.
        float smallPhase=frac(t*.63);
        float2 ripple0=p*1.15-flow*(smallPhase-.5)*1.9;
        float2 ripple1=p*1.15-flow*(frac(smallPhase+.5)-.5)*1.9;
        ripples=lerp(streamDetail(ripple0,flow*.48),streamDetail(ripple1,flow*.48),
            smoothstep(0,1,abs(smallPhase*2-1)));
    }
    float ribbon=detail.x;
    float2 current=flow*(ribbon-0.5)*.027+across*detail.y*.019;
    current+=(flow*(ripples.x-.5)+across*ripples.y)*.066*(1-smoothstep(.3,1.6,length(fwidth(p))));
    float seaAlong=dot(p,float2(0.8,0.6));
    float seaSide=dot(p,float2(-0.6,0.8));
    float swell=sin(seaAlong*0.023-t*0.45)*0.014;
    float ripple=cos(seaAlong*0.083+seaSide*0.027-t*0.85)*0.006;
    float2 seaWave=float2(0.8,0.6)*(swell+ripple);
    float foam=0;
    // Static sea vertices carry a negative tag, including the submerged shelf below a river mouth.
    [branch] if(input.UV.y<0)
    {
        float2 wind=float2(.53,.28)*t;
        float wave=noise(p*.069-wind*.35);
        float chop=noise(p*.43+wind);
        float fine=noise(p*1.43-wind*1.9);
        seaWave+=float2(wave-.5,chop-.5)*.067+float2(1.,-.8)*(fine-.5)*.027;
        float shoal=depth+.24*(wave-.5)+.098*(chop-.5);
        float crest=sin(shoal*11.+t*1.8+noise(p*.019)*2.);
        float swellEdge=smoothstep(.52,.99,crest)*(1.-smoothstep(.21,1.55,depth));
        float wash=1.-smoothstep(.015,.17,shoal);
        float suds=smoothstep(.25,.74,.48*chop+.34*fine+.18*wave);
        foam=max(wash*.84,swellEdge)*suds*smoothstep(.002,.032,depth)*smoothstep(.12,.91,-input.UV.y);
    }
    float detailFade=1.0/(1.0+length(fwidth(p))*0.2);
    float2 perturbation=lerp(seaWave,current,river)*detailFade;
    float3 n=normalize(baseNormal+float3(perturbation.x,0.0,perturbation.y));
    float3 v=normalize(eyePosition-input.WorldPosition);
    float fresnel=0.025+0.975*pow(1.0-max(dot(v,n),0.0),5.0);
    float3 reflected=reflect(-v,n);
    float3 sky=waterSky(reflected,fogColorDensity.rgb,atmosphere);

    // Visible riverbed warms the shallows; deeper water settles into subdued blue-green.
    float3 transmittance=exp(-float3(0.90,0.65,0.48)*depth);
    float3 waterColor=lerp(float3(0.025,0.12,0.15),float3(0.30,0.34,0.23),transmittance);
    if(river>0.5)
    {
        // Deeper channels absorb the warm bed colour. Broad variations follow the current.
        float pool=streamDetail(p*.026,flow*.42).x;
        float3 deep=lerp(float3(.019,.058,.062),float3(.038,.097,.103),pool);
        float shoal=noise(p*.082+noise(p*.025)*1.4)*.64+noise(p*.31)*.36;
        float3 gravel=lerp(float3(.119,.125,.090),float3(.221,.210,.153),shoal);
        waterColor=lerp(gravel,deep,smoothstep(.02,.95,depth+.46*(.5-shoal)));
    }
    float3 sun=normalize(sunDirection);
    float3 h=normalize(v+sun);
    float specular=pow(max(dot(n,h),0.0),64.0)*lerp(0.12,0.075,river);
    float3 color=waterColor+float3(1.0,0.95,0.82)*specular*atmosphere.y;
    float streak=smoothstep(0.54,0.76,ribbon)*river*smoothstep(0.08,0.6,depth)*smoothstep(0.02,0.5,speed)*detailFade;
    color+=float3(.017,.032,.030)*streak;
    float visibility=waterVisibility(input.WorldPosition);
    float roughness=(noise(p*.53)-.5)*.135+(ripples.x-.5)*.225;
    color*=1+roughness*river*detailFade;
    // Fade inward from the signed shoreline instead of painting an opaque rim over dry ground.
    float alpha=(0.15+0.68*(1.0-exp(-depth*0.9))+fresnel*0.10)*smoothstep(0.002,0.002+edgeWidth,depth);
    // The coarse bed stays visible only in the shallows. Retain sea transparency and the signed edge.
    float absorption=smoothstep(.02,.86,depth);
    alpha=lerp(alpha,.955,river*absorption);
    float3 litColor=color*(ambientColor+sunColor*(.60*visibility));
    litColor=lerp(litColor,sky*(.57+.43*visibility),clamp(.03+fresnel*.80,0.,.85));
    litColor=lerp(litColor,float3(.74,.81,.81)*(ambientColor+sunColor*(.64*visibility)),foam);
    alpha=max(alpha,saturate(foam*1.3));
    // Over the submerged delta, fade the current into the sea independently of the simulation cell boundary.
    if(river>.5)
    {
        float head=input.WorldPosition.y-.01;
        float mouth=smoothstep(.0,1.25,head+.33*head*(noise(p*.041)-.5));
        alpha*=max(mouth,smoothstep(-.55,0.,head-depth));
    }
    float fog=1-exp(-fogColorDensity.w*length(input.WorldPosition-eyePosition));
    return float4(lerp(litColor,fogColorDensity.rgb,saturate(fog)),clamp(alpha,0.0,0.96));
}
