#version 430 core
layout(binding=0) uniform sampler2DShadow depthMap;
layout(binding=1) uniform sampler2D sky;
layout(binding=2) uniform sampler2D sand;
layout(binding=3) uniform sampler2D sandN;
layout(binding=4) uniform sampler2D grass;
layout(binding=5) uniform sampler2D grassN;
layout(binding=6) uniform sampler2D rock;
layout(binding=7) uniform sampler2D rockN;
layout(binding=8) uniform sampler2D bark;
layout(binding=9) uniform sampler2D branch;
layout(binding=10) uniform sampler2D crown;
layout(binding=11) uniform sampler2D mud;
layout(binding=12) uniform sampler2D mudN;
layout(binding=13) uniform sampler2D rockARM;
layout(binding=14) uniform sampler2D mudARM;
layout(binding=20) uniform sampler2D groundRelief;
uniform mat4 lightVP;
uniform bool probe;
uniform mat4 toChassis;
uniform vec2 trackOffsets;
uniform vec3 eye;
uniform float clearDistance;
uniform vec3 viewDirection;
uniform vec3 sun;
in vec3 P,N,C,localPos;
in vec2 uv;
in float K;
out vec4 frag;
float hash(vec2 p){
    vec3 h=fract(p.xyx*vec3(.1031,.1030,.0973));
    h+=dot(h,h.yzx+33.33);
    return fract((h.x+h.y)*h.z);
}
float noise(vec2 p){
    vec2 i=floor(p),u=fract(p);u=u*u*(3.-2.*u);
    return mix(mix(hash(i),hash(i+vec2(1,0)),u.x),mix(hash(i+vec2(0,1)),hash(i+1.),u.x),u.y);
}
vec3 environment(vec3 d,float level){
    vec2 st=vec2((atan(d.x,d.z)-atan(sun.x,sun.z))*.159155+.595,.5-asin(clamp(d.y,-1.,1.))*.31831);
    return mix(vec3(.24,.206,.16),textureLod(sky,st,level).rgb*.58,smoothstep(-.12,.03,d.y));
}
float shadow(vec3 n){
    vec3 p=(lightVP*vec4(P+n*.012,1.)).xyz*.5+.5;
    float f=max(abs(p.x-.5),abs(p.y-.5));
    if(f>=.499||p.z>=1.||p.z<=0.)return 1.;
    p.z-=.00017+.00036*(1.-abs(dot(n,sun)));
    float a=0.;
    const vec2 d=vec2(.00039,.000145);
    a+=texture(depthMap,p+vec3(d,0));a+=texture(depthMap,p-vec3(d,0));
    a+=texture(depthMap,p+vec3(-d.y,d.x,0));a+=texture(depthMap,p+vec3(d.y,-d.x,0));
    return mix(a*.25,1.,smoothstep(.44,.499,f));
}
vec3 tonemap(vec3 c){
    c=max(c,vec3(0));
    return pow(clamp((c*(2.51*c+.03))/(c*(2.43*c+.59)+.14),0.,1.),vec3(.4545));
}
vec3 triplanar(sampler2D tex,vec3 p,vec3 n){
    vec3 w=n*n;w*=w;w/=dot(w,vec3(1));
    return w.x*texture(tex,p.zy).rgb+w.y*texture(tex,p.xz).rgb+w.z*texture(tex,p.xy).rgb;
}
void main(){
    vec3 n=normalize(N),V=normalize(eye-P);
    vec3 color=C;
    float alpha=1.,rough=.35,metal=.12,ao=1.;
    float dist=length(P-eye);
    bool tree=K>9.5 && K<19.;
    // In orbit only, fade foliage between the lens and the subject.
    // Shadows, reflections, grass and first-person visibility stay intact.
    if(K>11.8 && K<15. && !probe && dist<clearDistance) {
        // Preserve tree sides that do not obstruct the subject.
        float depth=dot(P-eye,viewDirection);
        float lateral=length(P-eye-depth*viewDirection);
        float radius=.10+depth*.095;
        float opacity=max(smoothstep(clearDistance-1.6,clearDistance,dist),
                          smoothstep(radius,radius+.25,lateral));
        if(opacity<=hash(gl_FragCoord.xy))discard;
    }
    if(K>19.5){
        vec2 st=uv*2.-1.;
        float density=1.-smoothstep(.08,1.,dot(st,st)+.32*(noise(uv*6.+P.xz)-.5)+.2*(noise(uv*14.)-.5));
        frag=vec4(C,density*max(K-20.,0.));return;
    }else if(K>11.8){
        vec4 t=K>15.?texture(crown,uv):texture(branch,uv,-.75);
        if(t.a<.32)discard;alpha=smoothstep(.22,.62,t.a);
        color*=t.rgb;
        if(dot(n,V)<0.)n=-n;
        rough=.98;metal=0.;
    }else if(K>10.5){
        rough=.97;metal=0.;
    }else if(K>9.5){
        vec3 t=triplanar(bark,P*.45,n);
        color*=t*2.7; rough=.92;metal=0.;
    }else if(K>6.5){
        rough=.16;metal=.43;
    }else if(K>6.1){
        if(K>6.31) {
            vec3 face=normalize(cross(dFdx(P),dFdy(P)));
            // Static clods have a shallow, rounded crest.
            n=normalize(mix(vec3(n.x*.4,n.y,n.z*.4),face,.74));
            ao=.84+.16*clamp(n.y,0.,1.);
        }
        if(dot(n,V)<0.)n=-n;
        vec3 compact=triplanar(mud,P*.97,n)*vec3(1.45,1.42,1.46);
        vec3 fines=triplanar(sand,P*1.35,n)*vec3(.84,.80,.77);
        color=mix(compact,fines,.38)*(color.r*1.85);
        vec3 grit=triplanar(mudN,P*1.12,n)*2.-1.;
        vec3 tangent=normalize(cross(n,abs(n.z)<.94?vec3(0,0,1):vec3(0,1,0)));
        n=normalize(n+(K>6.31?.27:.46)*(grit.x*tangent+grit.y*cross(n,tangent)));
        rough=.88;metal=0.;
    }else if(K>4.5){
        vec2 xz=P.xz;
        float macro=noise(xz*.31)*.52+noise(xz*1.33)*.33+noise(xz*4.4)*.15;
        float bend=P.z+4.+sin(P.x*.039)*4.1+sin(P.x*.014)*9.;
        float sideRoad=mod(P.x+57.+sin(P.z*.036)*6.,158.)-79.;
        float lines=abs(min(abs(bend),abs(sideRoad))-1.1);
        float road=(1.-smoothstep(.20,.46,lines))*.62;
        float tracks=smoothstep(.025,.73,uv.y);
        float worked=smoothstep(.015,.14,abs(uv.x));
        float disturbed=max(max(tracks,worked),C.z);
        float meadow=clamp(C.x*1.45+macro*.52-.44,0.,1.)*(1.-disturbed);
        // Steep, fresh cuts expose soil until the actual bed is reached.
        float stone=max(C.y,(1.-disturbed)*(1.-smoothstep(.52,.87,n.y)));
        if(K>5.5)stone=1.;
        float earth=max(worked,C.z*(1.-tracks))*(1.-stone);
        float cut=earth*(1.-smoothstep(-.075,.035,uv.x));
        float loose=earth*(1.-cut)*(1.-tracks);
        float closeUp=probe?0.:(1.-smoothstep(6.,15.,dist))*(1.-stone)*(1.-meadow);
        // Independent, world-anchored scans. Rotating the finer layer and
        // varying its cover breaks up repeated impressions in the mud.
        const mat2 rotation=mat2(.819,.574,-.574,.819);
        vec2 warp=vec2(noise(xz*.72),noise(xz*.83+26.1))-.5;
        vec2 st=xz*.427+warp*.10;
        vec2 uv2=rotation*(xz*.784-warp*.19);
        vec2 dsx=dFdx(st),dsy=dFdy(st);
        vec2 dmx=dFdx(uv2),dmy=dFdy(uv2);
        // R = gravel height, G = mud height, B = gravel occlusion.
        // Centre each displacement around the mean of its own scan.
        // One bounded offset per layer, no iterative ray march. Keep
        // the original pixel footprint when sampling the shifted maps.
        const mat2 turn=mat2(.485,-.875,.875,.485);
        vec2 patchUV=turn*uv2*1.24;
        vec2 px=turn*dmx*1.24,py=turn*dmy*1.24;
        float relief=closeUp*smoothstep(.52,.90,n.y)*(1.-.7*tracks);
        if(relief>.001){
            vec2 viewSlope=(V-n*dot(n,V)).xz/max(.48,dot(n,V));
            float hs=textureGrad(groundRelief,st,dsx,dsy).r-.2225;
            float hm=textureGrad(groundRelief,uv2,dmx,dmy).g-.528;
            float hp=textureGrad(groundRelief,patchUV,px,py).g-.528;
            st+=viewSlope*clamp(hs,-.06,.10)*(.040*relief);
            uv2+=rotation*viewSlope*hm*(.018*relief);
            patchUV+=turn*rotation*viewSlope*hp*(.018*relief);
        }
        vec3 b=textureGrad(sand,st,dsx,dsy).rgb*vec3(.839,.855,.88);
        vec3 s=textureGrad(sandN,st,dsx,dsy).xyz*2.-1.;
        vec3 soil=textureGrad(mud,uv2,dmx,dmy).rgb*vec3(1.46,1.49,1.52);
        vec3 m=textureGrad(mudN,uv2,dmx,dmy).rgb*2.-1.;
        // The GL green channel points against the row direction of
        // these top-down maps. Transform its slope back to the ground.
        m.xy=rotation*m.xy;
        vec2 arm=textureGrad(mudARM,uv2,dmx,dmy).rg;
        float cover=smoothstep(.35,.76,macro)*.88+road;
        cover=mix(cover,.47+.22*cut+1.12*(macro-.5),earth);
        cover=mix(cover,.89,tracks);
        float sandAO=1.;
        float dirt=clamp(cover,0.,1.);
        if(closeUp>.001){
            vec2 gravel=textureGrad(groundRelief,st,dsx,dsy).rb;
            float clay=textureGrad(groundRelief,uv2,dmx,dmy).g;
            // Erode repeated impressions with a second, rotated scan.
            // The same raised patch must win for colour, slope and AO.
            float ridge=textureGrad(groundRelief,patchUV,px,py).g;
            float patchBias=noise(xz*2.35)-.5+.32*warp.x;
            float patchWeight=closeUp*smoothstep(-.16,.16,patchBias+.35*(ridge-clay));
            clay=mix(clay,ridge,patchWeight);
            soil=mix(soil,textureGrad(mud,patchUV,px,py).rgb*vec3(1.46,1.49,1.52),patchWeight);
            vec3 patchNormal=textureGrad(mudN,patchUV,px,py).rgb*2.-1.;
            patchNormal.xy=rotation*turn*patchNormal.xy;
            m=mix(m,patchNormal,patchWeight);
            arm=mix(arm,textureGrad(mudARM,patchUV,px,py).rg,patchWeight);
            // Keep individual stones and raised clay clumps intact at
            // boundaries instead of superimposing the two photographs.
            float high=clamp((gravel.x-.2225)*6.5,-.35,.55);
            float mask=cover+.88*(clay-.528)-high;
            dirt=mix(dirt,smoothstep(.24,.74,mask),closeUp);
            sandAO=mix(1.,gravel.y,closeUp);
            b*=1.+high*.24;
        }
        color=mix(b,soil,dirt)*(1.-.13*cut);
        vec3 detail=mix(s,m,dirt);
        ao=mix(sandAO,mix(1.,arm.x,.86),dirt);
        rough=mix(.87,clamp(arm.y+.14-.11*tracks,.35,.93),dirt);
        rough=mix(rough,.91,loose*.76);
        if(earth>.005 && n.y<.80){
            // Preserve grain scale on nearly vertical cuts.
            float bank=earth*(1.-smoothstep(.42,.80,n.y));
            vec3 clods=triplanar(mud,P*.97,n)*vec3(1.45,1.42,1.46);
            vec3 grit=triplanar(sand,P*1.35,n)*vec3(.84,.80,.77);
            color=mix(color,mix(clods,grit,.38)*(1.-.12*cut),bank);
            detail=mix(detail,triplanar(mudN,P*.97,n)*2.-1.,bank);
        }
        // At arm's length resolve quartz grains in the fines. Remove
        // the mean of the colour map so the fade has no exposure change.
        vec2 fines=vec2(xz.x+xz.y,xz.y-xz.x)*1.23+P.y*vec2(.36,.43);
        vec2 fx=dFdx(fines),fy=dFdy(fines);
        float micro=closeUp*(1.-smoothstep(2.,6.,dist));
        if(micro>.001){
            vec3 grains=textureGrad(sand,fines,fx,fy).rgb;
            vec2 slope=textureGrad(sandN,fines,fx,fy).xy*2.-1.;
            float lightness=dot(grains,vec3(.26,.64,.10))-.46;
            color*=1.+clamp(lightness,-.18,.27)*micro*(.9+.38*loose);
            slope=vec2(slope.x+slope.y,slope.y-slope.x)*.7071;
            detail.xy+=slope*micro*(.56-.30*tracks);
        }
        if(meadow>.01){
            color=mix(color,textureGrad(grass,st*.81,dsx*.81,dsy*.81).rgb*vec3(.91,.97,.87),meadow);
            detail=mix(detail,textureGrad(grassN,st*.81,dsx*.81,dsy*.81).rgb*2.-1.,meadow);
        }
        if(stone>.015){
            vec3 t=triplanar(rock,P*.32,n);
            vec3 arms=triplanar(rockARM,P*.32,n);
            vec3 dn=triplanar(rockN,P*.32,n)*2.-1.;
            color=mix(color,t*vec3(.97,1.,1.07),stone);
            detail=mix(detail,dn,stone);
            ao=mix(ao,arms.r,stone*.55);
            rough=mix(rough,arms.g,stone);
        }
        color*=mix(.82,1.13,noise(xz*.71))*(1.-.16*tracks);
        if(K>5.5)color*=C;
        vec3 T;
        T=normalize(vec3(1,0,0)-n*n.x+vec3(0,0,.001));
        float strength=.79+closeUp*(.20+.13*loose)-.33*tracks;
        n=normalize(n+(T*detail.x+cross(n,T)*detail.y)*strength);
        // The large, low chassis blocks ambient skylight between the tracks.
        // Fade when the ground falls away, including excavated depressions.
        if(!probe && K<5.5){
            vec3 q=abs((toChassis*vec4(P,1.)).xyz);
            vec2 side=max(vec2(q.x,abs(q.z-trackOffsets.y))-vec2(trackOffsets.x,.317),0.);
            float rail=1.-smoothstep(.0,.145,dot(side,side)+q.y*q.y);
            float hull=1.-smoothstep(.18,1.3,length(max(q.xz-vec2(1.25,1.03),vec2(0)))+q.y);
            ao*=1.-.49*rail-.32*hull;
        }
        metal=0.;
    }else{
        if(dot(n,V)<0.)n=-n;
        if(K>3.5){frag=vec4(color,1);return;}
        if(K>2.5){rough=.085;metal=.36;alpha=.60;}
        else if(K>1.5){rough=.8;metal=0.;}
        else if(K>.5){rough=.24;metal=.82;}
        else{
            vec2 grain=localPos.xz+localPos.yy*vec2(.223,.832);
            float film=noise(grain*13.)*.55+.45*noise(grain*67.);
            float dust=(1.-smoothstep(.16,1.42,P.y))*(.15+.56*film);
            color=mix(color,vec3(.39,.30,.21),dust*.60); color*=.89+.14*film;
            rough=.27+.08*film+.4*dust;
        }
    }
    vec3 base=pow(max(color,vec3(.001)),vec3(2.2));
    float ndv=clamp(dot(n,V),.01,1.);
    float ndl=max(dot(n,sun),0.);
    float visibility=shadow(n);
    vec3 H=normalize(V+sun);
    float h=max(dot(n,H),0.);
    float a2=max(pow(rough,4.),.0008);
    float d=h*h*(a2-1.)+1.;
    float D=a2/(3.14159*d*d);
    float k=(rough+1.)*(rough+1.)*.125;
    float G=1./max(.01,4.*mix(ndv,1.,k)*mix(ndl,1.,k));
    vec3 f0=mix(vec3(.04),base,metal);
    vec3 fres=f0+(1.-f0)*pow(1.-clamp(dot(H,V),0.,1.),5.);
    vec3 spec=D*G*fres;
    vec3 diffuse=base*(1.-metal);
    vec3 bounce=mix(vec3(.20,.15,.105),vec3(.33,.41,.58),n.y*.5+.5);
    vec3 direct=vec3(1.43,1.30,1.13)*visibility;
    if(tree)ndl=max(ndl,.25*max(0.,-dot(n,sun)));
    vec3 light=(diffuse*bounce*ao + (diffuse+spec*3.14159)*direct*ndl);
    if(rough<.72 && !tree){
        vec3 F=f0+(max(vec3(1.-rough),f0)-f0)*pow(1.-ndv,5.);
        light+=F*environment(reflect(-V,n),rough*8.)*(1.-rough*.79);
    }
    float air=1.-exp(-.0029*max(dist-5.,0.)*max(dist/85.,.55));
    light=mix(light,vec3(.56,.68,.78),air);
    frag=vec4(probe ? light : tonemap(light*.78),alpha);
}
