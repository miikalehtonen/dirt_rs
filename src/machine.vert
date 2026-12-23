#version 430 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 tint;
layout(location=3) in vec4 surface;
layout(location=4) in vec3 shoe;
uniform ivec2 steps;
uniform mat4 model, vp;
out vec3 P, N, C, objectPos, objectNormal;
out vec2 masks;
flat out int kind, part;
void main(){
    P=(model*vec4(position,1)).xyz;
    N=normalize(transpose(inverse(mat3(model)))*normal);
    C=tint;
    objectPos=position;
    objectNormal=normal;
    masks=surface.yz/255.;
    kind=int(surface.x);
    part=int(surface.w);
    if(shoe.z>0.){
        // Adjacent shoes exchange geometry when travel wraps by one pitch.
        // Shift the material index by the same amount, including in reverse.
        int offset=part<7?steps.x:steps.y;
        float id=float((int(shoe.z)+47-offset)%48);
        vec2 st=shoe.xy/16384.+fract(vec2(.381966,.7173)*id)*1.9;
        objectPos=vec3(st,0.);
        objectNormal=vec3(0.,0.,1.);
    }
    gl_Position=vp*vec4(P,1);
}
