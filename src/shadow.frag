#version 430 core
in float K;
in vec2 uv;
layout(binding=9) uniform sampler2D branch;
layout(binding=10) uniform sampler2D crown;
void main(){
    if(K>11.8 && (K>15.?texture(crown,uv):texture(branch,uv,-.75)).a<.32)discard;
}
