cbuffer Camera : register(b0) {
    float4 eye;    // horizontal focal scale in w
    float4 front;  // vertical focal scale in w
    float4 rightAxis;
    float4 down;
};

struct Fragment {
    float4 clip : SV_Position;
    float3 world : TEXCOORD;
    float4 color : COLOR;
};

Fragment vs(float3 position : POSITION, float4 color : COLOR) {
    Fragment f;
    f.world = position;
    f.color = color;
    if (color.a == 0) {
        f.clip = float4(position.xy, 1, 1);
        f.world = front.xyz + position.x * rightAxis.xyz / eye.w
                            - position.y * down.xyz / front.w;
    } else {
        float3 rel = position - eye.xyz;
        float depth = dot(rel, front.xyz);
        f.clip = float4(dot(rel, rightAxis.xyz)*eye.w,
                        -dot(rel, down.xyz)*front.w, depth - .035, depth);
    }
    return f;
}

float hash(float2 p) {
    float3 v = frac(p.xyx * .1031);
    v += dot(v, v.yzx + 33.33);
    return frac((v.x+v.y)*v.z);
}
float noise(float2 p) {
    float2 a = floor(p), f = frac(p);
    f = f*f*(3-2*f);
    return lerp(lerp(hash(a),hash(a+float2(1,0)),f.x),
                lerp(hash(a+float2(0,1)),hash(a+1),f.x),f.y);
}
float layered(float2 p) {
    return .56*noise(p)+.26*noise(p*2.28)+.12*noise(p*5.6)+.06*noise(p*13.8);
}
float3 sky(float3 v) {
    float h = -v.z;
    float3 haze = float3(.87,.90,.87);
    float3 c = lerp(haze,float3(.10,.40,.68),smoothstep(-.08,.65,h));
    float sun = saturate(dot(v,normalize(float3(.88,-.42,-.34))));
    if (h > 0) {
        float2 q = v.xy / (h+.025);
        float cloud = layered(q * float2(1.6,2.8));
        c = lerp(c, float3(1,.985,.94),smoothstep(.52,.77,cloud)*smoothstep(0,.19,h)*.8);
    }
    c += float3(1,.8,.48) * (.5*pow(sun,12)+.58*pow(sun,400)+step(.9997,sun));
    float2 bearing = normalize(v.xy+.00001);
    float ridge = layered(4*bearing)*.28 + .018*noise(bearing*82);
    float nearRidge = layered(8*bearing+23)*.15;
    if (h<ridge) {
        float rock = layered(22*bearing + h*float2(13,7)) + .25*noise(float2(bearing.y*62,h*95));
        float3 mountain = lerp(float3(.45,.56,.63),float3(.64,.69,.74),rock);
        c = lerp(mountain,haze,.35*smoothstep(0,.2,ridge-h));
        c += .19*smoothstep(.135,.23,h+.07*(rock-.5));
    }
    if (h < nearRidge) c = float3(.34,.46,.47)+.09*noise(bearing*60+h*14);
    return lerp(float3(.61,.69,.64),c,smoothstep(-.01,.06,h));
}
float4 ps(Fragment f) : SV_Target {
    if (f.color.a == 0) return float4(sky(normalize(f.world)),1);
    float3 c = f.color.rgb;
    float dist = distance(eye.xyz,f.world);
    if (f.color.a > 1.5) {
        float2 p = f.world.xy;
        float detail = noise(p*17) * (1-smoothstep(4,30,dist));
        float mixAmount = layered(p*.15)*.83 + .16*detail;
        c = lerp(float3(.19,.32,.17),float3(.67,.68,.37),mixAmount);
        c += .032 * smoothstep(-.3,.3,sin(p.y*1.28));
        float track = abs(p.y-3.7*sin(p.x*.088));
        c += float3(.09,.04,.014)*(1-smoothstep(.5,1.65,track));
        float pad = length(p);
        if (pad<2.5) {
            c = float3(.18,.22,.24)+detail*.09;
            if (abs(pad-2.18)<.06 || (abs(p.x)<.65 && abs(abs(p.y)-.50)<.10)
                || (abs(p.x)<.1 && abs(p.y)<.5)) c=float3(.96,.93,.8);
        }
        if (f.color.a > 2.5) c *= float3(.54,.61,.69);
        c *= 1-.55*(1-smoothstep(.05,.24+.04*abs(eye.z),
                length(p-eye.xy-eye.z*float2(1.35,-.6))))*saturate(1+eye.z/12);
    } else {
        c *= .97+.06*noise((f.world.xy+f.world.zz)*9);
    }
    return float4(lerp(c,float3(.70,.77,.77),1-exp(-.0032*dist)),1);
}
