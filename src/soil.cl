// blade.lo = [centre x,z, cutting height, projected face height]
// blade.hi = [unit tangent x,z, crossfall, projected half width]
// Project the reinforced end plates behind the lip. The widest part
// of the steel cheek runs back 0.54 m (dozer.rs, moldboard).
#define CHEEK 0.54f
// The two endpoints visit a crossing in the same donor-to-receiver
// order, including a diagonal that hits the lip exactly on a grid node.
inline float2 relative_to_blade(int k, int n, float spacing, float2 centre) {
    return convert_float2((int2)(k % n, k / n) - n / 2) * spacing - centre;
}
inline float blocked_depth(int donor, int receiver, float top, float bottom,
                           int n, float spacing, float8 blade) {
    float2 normal = (float2)(blade.s5, -blade.s4);
    float2 a = relative_to_blade(donor, n, spacing, blade.s01);
    float2 b = relative_to_blade(receiver, n, spacing, blade.s01);
    float da = dot(a,normal), db = dot(b,normal);
    float za = dot(a, blade.s45), zb = dot(b, blade.s45);
    float across = 0.f;
    int hit = 0;
    if ((da < 0.f) != (db < 0.f)) {
        across = mix(za, zb, da / (da-db));
        hit = fabs(across) <= blade.s7;
    }
    // A diagonal can also enter from the side behind the cutting
    // edge. Let material flow along the outside of each cheek.
    float top_edge = blade.s3;
    if (!hit && (fabs(za) <= blade.s7) != (fabs(zb) <= blade.s7)) {
        across = copysign(blade.s7, za + zb);
        float back = -mix(da, db, (across - za) / (zb - za));
        if (back >= 0.f && back <= CHEEK) {
            hit = 1;
            top_edge -= 1.1f * max(0.f, back - 0.2f);
        }
    }
    if (!hit) return 0.f;
    float lip = blade.s2 + across * blade.s6;
    // Leave open the gap under the cutting edge and any overflow
    // above the moldboard. Only the overlapping depth is supported.
    return max(0.f, min(top, lip + top_edge) - max(bottom, lip));
}

// Both endpoints of an edge evaluate the same donor, slip limit and flux.
// src = [surface, bedrock], ground = [undisturbed surface, resistance].
inline float flux(__global const float2 *src, __global const float2 *ground,
                  int i, int j, float distance, float weight,
                  int near_edge, int n, float spacing, float8 blade) {
    float diff = src[j].x - src[i].x;
    int donor = diff > 0.f ? j : i;
    int receiver = diff > 0.f ? i : j;
    float2 bank = ground[donor];
    // Preserve the original bank until undercut. Loose fill and unsupported
    // soil slide according to the donor site, including on diagonal edges.
    float limit = distance * (.557f + .62f * bank.y);
    float rest = max(limit, bank.x - ground[receiver].x);
    // A natural slope may be steeper than repose, but a loose cover
    // on that slope still slides. Never strip native material this way.
    float loose = max(0.f, src[donor].x - bank.x);
    float excess = max(fabs(diff)-rest, min(loose, fabs(diff)-limit));
    if (excess <= 0.f) return 0.f;
    float free = max(0.f,src[donor].x-src[donor].y);
    if (near_edge) {
        float low = max(src[donor].y, src[receiver].x);
        float blocked = blocked_depth(donor, receiver, src[donor].x, low, n, spacing, blade);
        free = min(free, max(0.f, src[donor].x - low - blocked));
    }
    // Four cardinal and four diagonal weights sum to less than one.
    float transfer = weight * min(free, excess * (.91f - .55f * bank.y));
    return copysign(floor(transfer*65536.f)*(1.f/65536.f), diff);
}
__kernel void settle(__global const float2 *src, __global float2 *dst,
                     __global const float2 *ground, float spacing, float8 blade) {
    int x=get_global_id(0), y=get_global_id(1), n=get_global_size(0), i=y*n+x;
    float2 a=src[i];
    float q=0;
    if(x>1 && y>1 && x<n-2 && y<n-2) {
        float diag=spacing*1.41421356f;
        float2 offset = convert_float2((int2)(x,y) - n / 2) * spacing - blade.s01;
        int near_edge = blade.s7 > 0.f &&
            fabs(dot(offset, (float2)(blade.s5,-blade.s4)) + 0.5f * CHEEK) <= spacing * 1.5f + 0.5f * CHEEK &&
            fabs(dot(offset, blade.s45)) <= blade.s7 + spacing * 1.5f;
        if(x>2) q+=flux(src,ground,i,i-1,spacing,.15625f, near_edge,n,spacing,blade);
        if(y>2) q+=flux(src,ground,i,i-n,spacing,.15625f, near_edge,n,spacing,blade);
        if(x<n-3) q+=flux(src,ground,i,i+1,spacing,.15625f, near_edge,n,spacing,blade);
        if(y<n-3) q+=flux(src,ground,i,i+n,spacing,.15625f, near_edge,n,spacing,blade);
        if(x>2 && y>2) q+=flux(src,ground,i,i-n-1,diag,.0859375f, near_edge,n,spacing,blade);
        if(x<n-3 && y>2) q+=flux(src,ground,i,i-n+1,diag,.0859375f, near_edge,n,spacing,blade);
        if(x>2 && y<n-3) q+=flux(src,ground,i,i+n-1,diag,.0859375f, near_edge,n,spacing,blade);
        if(x<n-3 && y<n-3) q+=flux(src,ground,i,i+n+1,diag,.0859375f, near_edge,n,spacing,blade);
    }
    dst[i]=(float2)(max(a.x+q,a.y),a.y);
}
