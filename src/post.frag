#version 430 core
layout(binding=0) uniform sampler2D rgb;
layout(binding=1) uniform sampler2D depth;
in vec2 uv;
out vec4 frag;
float luma(vec3 x){return dot(x,vec3(.25,.65,.1));}
float z(vec2 p){return .08/(1.-texture(depth,p).x*(1.-.08/285.));}
void main(){
    vec2 pixel=1./vec2(textureSize(rgb,0));
    vec3 c=texture(rgb,uv).rgb;
    vec3 a=textureOffset(rgb,uv,ivec2(-1,0)).rgb,b=textureOffset(rgb,uv,ivec2(1,0)).rgb;
    vec3 e=textureOffset(rgb,uv,ivec2(0,-1)).rgb,f=textureOffset(rgb,uv,ivec2(0,1)).rgb;
    vec2 grad=vec2(luma(b-a),luma(f-e));
    float edge=length(grad);
    if(edge>.09){
        vec2 t=vec2(-grad.y,grad.x)*pixel/edge;
        vec3 along=(texture(rgb,uv+t*.77).rgb+texture(rgb,uv-t*.77).rgb)*.5;
        c=mix(c,mix(along,(a+b+e+f)*.25,.25),.56*smoothstep(.08,.33,edge));
    }else c+=.13*(c-(a+b+e+f)*.25);
    float h=z(uv),occ=0.;
    if(h<55.){
        float r=clamp(310./h,3.,48.);
        vec2 dir=vec2(.701,.713);
        for(int i=0;i<6;i++){
            vec2 q=dir*r*pixel*(.10+float(i)*.163);
            float diff1=h-z(uv+q),diff2=h-z(uv-q);
            float w=.035+float(i)*.039;
            occ+=clamp((diff1+diff2-.004)/w,0.,1.)*(1.-smoothstep(.33,1.45,max(abs(diff1),abs(diff2))));
            dir=mat2(.362,-.932,.932,.362)*dir;
        }
    }
    c*=1.-occ*.061;
    vec2 v=uv-.5;
    c*=1.-.17*dot(v,v);
    frag=vec4(c,1);
}
