#version 430 core
layout(binding=1) uniform sampler2D sky;
uniform mat4 inverseVP;
uniform bool probe;
uniform vec3 eye,sun;
in vec2 uv;
out vec4 frag;
void main(){
    vec4 far=inverseVP*vec4(uv*2.-1.,1,1);
    vec3 d=normalize(far.xyz/far.w-eye);
    vec2 st=vec2((atan(d.x,d.z)-atan(sun.x,sun.z))*.159155+.595,.5-asin(d.y)*.31831);
    vec3 c=textureLod(sky,st,0.).rgb*.48;
    c=mix(vec3(.56,.68,.78),c,smoothstep(.0,.32,d.y));
    if(probe){ frag=vec4(c,1); return; }
    c*=.78;
    frag=vec4(pow(clamp((c*(2.51*c+.03))/(c*(2.43*c+.59)+.14),0.,1.),vec3(.4545)),1);
}
