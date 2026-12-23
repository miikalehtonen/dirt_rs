#version 430 core
layout(binding=0) uniform sampler2DShadow depthMap;
layout(binding=11) uniform sampler2D dirt;
layout(binding=12) uniform sampler2D dirtNormals;
layout(binding=17) uniform sampler2D patina;
layout(binding=18) uniform samplerCube worksite;
uniform mat4 lightVP, model;
uniform vec3 eye, sun;
uniform vec2 armLength;
uniform bool inside;
in vec3 P, N, C, objectPos, objectNormal;
in vec2 masks;
flat in int kind, part;
out vec4 frag;

const int PAINT=0, STEEL=1, RUBBER=2, WINDOW=3, LAMP=4, TRACK=5, GROUSER=6,
          BUCKET=7, LIP=8, PISTON=9, MIRROR=10, LENS=11, GRILLE=12;

float sat(float v){return clamp(v,0.,1.);}
float fifth(float x){float y=x*x;return y*y*x;}
vec3 display(vec3 c){
    c=max(c,vec3(0))*.78;
    return pow(clamp((c*(2.51*c+.03))/(c*(2.43*c+.59)+.14),0.,1.),vec3(.4545));
}
float visibility(vec3 n){
    vec3 q=(lightVP*vec4(P+n*.009,1.)).xyz*.5+.5;
    q.z-=.00012+.00033*(1.-abs(dot(n,sun)));
    vec3 a=vec3(.00031,.00013,0.), b=vec3(-a.y,a.x,0.);
    return .25*(texture(depthMap,q+a)+texture(depthMap,q-a)
               +texture(depthMap,q+b)+texture(depthMap,q-b));
}
// Height-correlated Smith visibility times GGX distribution, including pi.
// Use a width floor so subpixel highlights don't sparkle when the arm swings.
float lobe(float nh,float nv,float nl,float roughness){
    float a=roughness*roughness;
    float a2=max(a*a,.00032);
    float d=nh*nh*(a2-1.)+1.;
    float gv=nl*sqrt(nv*nv*(1.-a2)+a2);
    float gl=nv*sqrt(nl*nl*(1.-a2)+a2);
    return .5*a2/(d*d*max(gv+gl,.002));
}
vec3 environment(vec3 r,float rough){
    return textureLod(worksite,r,clamp(rough*rough*8.+rough*1.65,0.,8.)).rgb;
}
void main(){
    vec3 v=normalize(eye-P), n=normalize(N);
    vec3 p=objectPos, axes=abs(objectNormal);
    // In the part's own frame, the grain, scratches and oil move with the pins.
    bool end=axes.x>max(axes.y,axes.z), top=axes.y>max(axes.z,axes.x);
    vec2 uv=end?p.zy:(top?p.xz:p.xy);
    uv+=vec2(dot(p,vec3(.101,.032,.17)),dot(p,vec3(.016,.14,.006)));
    vec4 film=texture(patina,uv*.714286);
    vec4 macro=texture(patina,uv*.263+vec2(.31,.53));
    vec4 grain=texture(patina,uv*2.83);
    float patchiness=film.r*.56+macro.r*.44;
    float specks=grain.b-.5;
    float grime=sat((patchiness-.32)*2.1+film.a*.44);
    float edge=masks.y;
    float ao=1.-masks.x;
    float face=dot(n,v);
    if(kind==WINDOW){
        // Only one pane contributes even where both side windows overlap.
        if((face>0.)==inside) discard;
        float f=fifth(1.-abs(face));
        float haze=film.a*.3+smoothstep(.59,.93,patchiness)*.45;
        vec3 r=reflect(-v,n);
        vec3 reflection=environment(r,.066+haze*.24);
        vec3 sky=reflection*vec3(.40,.81,1.21);
        vec3 tint=vec3(.006,.026,.048)+sky*(.86+f*.79);
        tint=mix(tint,vec3(.18,.15,.113),haze*.38);
        // Keep the operator's line of sight unobstructed.
        float opacity=inside?.045+haze*.082:.646+f*.31+haze*.1;
        frag=vec4(display(tint),sat(opacity));
        return;
    }
    if(face<0.) n=-n;
    float nl=max(dot(n,sun),0.);
    float vis=visibility(n);
    vec3 tint=C;
    float rough=.43, metal=0., coat=0., mud=0., bump=.013;
    vec3 emission=vec3(0.);
    if(kind==PAINT){
        bool yellow=C.r>.70 && C.g>.39 && C.b<.27;
        if(yellow) tint*=vec3(.987,.901,.79);
        // Grime climbs from the track frame and collects around grease nipples.
        float oil=0.;
        if(part==14 || part==15){
            float len=part==14?armLength.x:armLength.y;
            float radius=part==14?.145:.1;
            float d=length(vec2(min(abs(p.x),abs(len-p.x)),p.y));
            oil=1.-smoothstep(radius*.75,radius*1.94,d*(1.12-.33*film.r));
        }
        float road=part<=12?1.:(part==13?1.-smoothstep(1.05,1.75,p.y):0.);
        float dust=sat(.09+grime*.22+film.a*.13+road*.32+.36*masks.x+.13*max(n.y,0.));
        mud=road*.43*grime;
        float chips=sat(film.g*(.19+grime*.56)+edge*(.5+grime*1.85));
        tint*=1.014-.19*grime+.044*specks;
        tint=mix(tint,vec3(.46,.367,.26),dust*.62);
        tint=mix(tint,vec3(.28,.244,.203)+.15*film.b,chips);
        tint*=1.-.52*oil;
        rough=.269+.21*dust+.105*grime+.069*specks-.075*oil;
        metal=chips*.83;
        coat=(1.-chips)*(.78-.55*dust);
    }else if(kind==STEEL || kind==PISTON || kind==MIRROR){
        bool polished=kind!=STEEL;
        rough=polished?.086+film.b*.05:.275+grime*.24+.09*specks;
        metal=polished?.999:.84;
        bump=polished?.00095:.027;
        if(kind==PISTON){
            float seal=1.-smoothstep(.0,.076,p.x);
            tint=mix(vec3(.86,.895,.922),vec3(.33,.255,.19),seal*.8);
            rough+=.12*seal;
            metal=.907;
        }else if(kind==STEEL){
            tint=mix(tint,vec3(.29,.215,.16),grime*.23);
            if(part<=12) mud=.38*grime;
        }
    }else if(kind==TRACK || kind==GROUSER || kind==BUCKET || kind==LIP){
        bool track=kind==TRACK || kind==GROUSER;
        bool rubbed=kind==GROUSER || kind==LIP;
        // Parallel scours in the direction in which soil leaves the bucket.
        vec2 st=track?uv:vec2(p.x,p.y*.82+.59*p.z);
        vec4 scuff=texture(patina,st*vec2(.45,6.45));
        float stria=(scuff.r-.5)*.81+(scuff.b-.5)*.64;
        float cutting=track?0.:smoothstep(.58,1.49,p.x);
        float polish=sat((rubbed?.56:.053)+cutting*.41+stria*.6+
                         edge*.92+film.g*.59-grime*.29);
        tint=mix(C*vec3(.94,.899,.856),vec3(.73,.705,.672)+.22*stria,polish);
        float soil=sat(.095+grime*.72+.17*stria+.5*masks.x+.22*max(n.y,0.));
        mud=soil*(1.-polish)*(track?.94:.82);
        metal=mix(.53,.778,polish);
        rough=.65-.257*polish+specks*.105;
        bump=.088-.054*polish;
    }else if(kind==RUBBER){
        rough=.69+film.b*.135;
        tint*=.83+.35*film.r;
        tint+=.049*grime;
        bump=.036;
    }else if(kind==GRILLE){
        vec2 grid=uv*vec2(155.,185.);
        float aa=sat(1.3-max(fwidth(grid.x),fwidth(grid.y)));
        float holes=length(fract(grid)-.5);
        tint*=mix(.67,.25+smoothstep(.23,.44,holes),aa);
        metal=.43; rough=.5; ao*=.52;
    }else if(kind==LENS || kind==LAMP){
        vec2 lens=uv*198.;
        float facets=sin(lens.x)*sin(lens.y);
        rough=.19; coat=.97;
        tint*=.91+.08*facets;
        emission=C*C*(kind==LAMP?1.76:.17)*(.9+.13*facets);
    }
    if(mud>.002){
        vec3 earth=texture(dirt,uv*.91).rgb*vec3(1.55,1.55,1.53);
        vec2 grit=texture(dirtNormals,uv*.91).xy*2.-1.;
        n=normalize(n+mat3(model)*(end?vec3(0.,grit.yx):top?vec3(grit.x,0.,grit.y):vec3(grit,0.))*(mud*.82));
        tint=mix(tint,earth,mud);
        rough=mix(rough,.84,mud);
        metal*=1.-mud;
        coat*=1.-mud;
    }
    // Dimpled paint and shot-blasted steel break up long reflected lines.
    n=normalize(n+mat3(model)*vec3(grain.b-.5,film.b-.5,macro.b-.5)*bump);
    vec3 halfV=normalize(v+sun);
    float nv=clamp(dot(n,v),.018,1.), nh=sat(dot(n,halfV));
    nl=sat(dot(n,sun));
    float grazing=fifth(1.-sat(dot(v,halfV)));
    float rim=fifth(1.-nv);
    vec3 base=pow(max(tint,vec3(.001)),vec3(2.2));
    vec3 f0=mix(vec3(.038),base,metal);
    vec3 spec=mix(f0,vec3(1.),grazing)*lobe(nh,nv,nl,rough);
    vec3 diffuse=base*(1.-metal)*(1.-f0);
    float coatRough=.17+grime*.11;
    float lacquer=coat*(.04+.96*grazing);
    vec3 direct=(diffuse+spec)*(1.-lacquer)+lacquer*lobe(nh,nv,nl,coatRough);
    vec3 bounce=mix(vec3(.201,.145,.099),vec3(.31,.407,.54),n.y*.5+.5);
    vec3 r=reflect(-v,n);
    vec3 fres=mix(f0,max(f0,vec3(1.-rough)),rim);
    vec3 refl=environment(r,rough)*fres*(1.-.75*rough);
    if(kind==LIP || kind==GROUSER || kind==BUCKET) {
        float luma=dot(refl,vec3(.2126,.7152,.0722));
        refl=mix(vec3(luma),refl,.35)+base*metal*vec3(.114,.112,.108);
    }
    if(coat>.01){
        float fc=coat*(.04+.96*rim);
        refl=mix(refl,environment(r,coatRough),fc);
    }
    vec3 light=(diffuse*bounce+refl)*ao+direct*vec3(1.43,1.30,1.13)*vis*nl+emission;
    if(kind==PISTON) {
        // The curved polished rod picks up a broad band of the open sky.
        light+=vec3(.113,.14,.17)*(.41+.59*max(r.y,0.))*(1.-rough);
    }
    float air=1.-exp(-.00159*max(length(P-eye)-5.,0.));
    frag=vec4(display(mix(light,vec3(.56,.68,.78),air)),1.);
}
