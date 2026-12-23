#version 430 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 tint;
layout(location=3) in float kind;
uniform mat4 model;
uniform mat4 vp;
uniform float time;
uniform float stepSize;
layout(binding=16) uniform sampler2D field;
layout(binding=19) uniform sampler2D valley;
uniform vec2 origin;
// The toroidal cache uses integer world metres at texel centres.
vec4 land(vec2 p){return textureLod(valley,(p+0.5)/vec2(textureSize(valley,0)),0.);}
vec4 displaced(vec2 p,vec2 span){
    vec2 st=(p-origin)/span+0.5;
    return all(lessThanEqual(abs(st-0.5),vec2(0.499))) ? textureLod(field,st,0.) : vec4(0.);
}
out vec3 P,N,C,localPos;
out float K;
out vec2 uv;
void main(){
    uv=vec2(0.);
    C=tint;K=kind;localPos=position;
    P=(model*vec4(position,1)).xyz;
    N=normalize(transpose(inverse(mat3(model)))*normal);
    vec2 grid=vec2(textureSize(field,0));
    if(kind==5. || kind==5.25){
        P.xz+=origin;
        vec4 cover=land(P.xz);
        C=vec3(cover.yz,0.);
        if(kind==5.){
            P.y=cover.x;
            float dx=land(P.xz-vec2(1,0)).x-land(P.xz+vec2(1,0)).x;
            float dz=land(P.xz-vec2(0,1)).x-land(P.xz+vec2(0,1)).x;
            N=normalize(vec3(dx,2.,dz));
            uv.y=cover.a;
        }
    }
    if(kind==5.25){
        vec2 st=position.xz/(stepSize*grid)+.5;
        vec4 state=textureLod(field,st,0.);
        P.y=state.x;
        uv=state.wz;
        vec2 d=1./grid;
        // A cut next to a fill can cross the original level. Reuse the
        // normal samples so this crossing does not draw a ribbon of turf.
        vec2 west=textureLod(field,st-vec2(d.x,0),0.).xw;
        vec2 east=textureLod(field,st+vec2(d.x,0),0.).xw;
        vec2 north=textureLod(field,st-vec2(0,d.y),0.).xw;
        vec2 south=textureLod(field,st+vec2(0,d.y),0.).xw;
        N=normalize(vec3(west.x-east.x,2.*stepSize,north.x-south.x));
        float nearby=max(max(abs(west.y),abs(east.y)),max(abs(north.y),abs(south.y)));
        float worked=smoothstep(.009,.077,max(abs(state.w),.52*nearby));
        C.z=max(worked,smoothstep(.025,.43,state.z));
        float soil=state.x-state.y;
        C.y=1.-mix(smoothstep(.05,.24,soil),smoothstep(.006,.060,soil),C.z);
    }
    if(kind==8.){
        vec4 state=displaced(C.xy,stepSize*grid);
        // Existing rocks are covered by a deposit; they do not rise on top.
        float buried=max(smoothstep(.02,.20,abs(state.w)),smoothstep(.03,.55,state.z));
        P.y+=min(state.w,0.)-.24*buried;
        C=vec3(C.z);K=6.;
    }
    if(kind==8.5){
        vec2 anchor=tint.xy;
        vec4 state=textureLod(field,anchor/(stepSize*grid)+.5,0.);
        float amount=smoothstep(.024,.146,abs(state.w))*(1.-smoothstep(.015,.38,state.z));
        amount*=smoothstep(.018,.127,state.x-state.y);
        if(amount==0.){
            gl_Position=vec4(0.,0.,2.,1.);
            return;
        }
        // Every rim point follows the same diagonal interpolation as the
        // physical terrain, including on the downhill side of a fresh cut.
        P.xz=anchor+position.xz*amount;
        vec2 cell=P.xz/stepSize+(grid-1.)*.5;
        ivec2 ij=ivec2(floor(cell));
        vec2 f=fract(cell);
        float h=texelFetch(field,ij,0).x;
        float east=texelFetch(field,ij+ivec2(1,0),0).x;
        float south=texelFetch(field,ij+ivec2(0,1),0).x;
        float corner=texelFetch(field,ij+ivec2(1,1),0).x;
        P.y=h+dot(vec2(east-h,south-h),f)+(h+corner-east-south)*max(0.,f.x+f.y-1.);
        P.xz+=origin;
        // A low crest embedded in the bank. Pack the vertical profile
        // faster than the footprint as tracks press loose clods flat.
        float relief=position.y>0. ? .34*amount : .60;
        P.y+=position.y*amount*relief;
        C=vec3(tint.z*(state.w<0.?.92:1.04));
        K=6.375;
    }
    if(kind==11.5){
        vec4 state=displaced(P.xz,stepSize*grid);
        float crushed=max(smoothstep(.009,.086,abs(state.w)),smoothstep(.025,.42,state.z));
        P.y+=min(state.w,0.)-crushed*1.03;
    }
    if(kind>11.8 && kind<18.5){
        uv=vec2(kind-(kind>15.?16.:12.),normal.z);
        if(normal.x>2.){
            float signY=normal.x>6.?-1.:1.;
            vec2 xz=normal.xy-vec2(signY<0.?8.:4.,0.);
            N=vec3(xz.x,signY*sqrt(max(0.,1.-dot(xz,xz))),xz.y);
        }else N=normalize(vec3(normal.x,.67,normal.y));
        if(kind<15. && normal.x<=2.)P.x+=uv.x*uv.x*.065*sin(time*1.6+P.z*.64+P.x*.2);
    }
    if(kind>=20.){
        uv=normal.xy;
    }
    gl_Position=vp*vec4(P,1);
}
