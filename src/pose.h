// Matemática das poses (sem dependência do jogo, testável no PC).
// Espaço do modelo: X = direita, Y = frente, Z = cima.
#pragma once
#include <math.h>

struct V3 { float x, y, z; };
inline V3 operator+(V3 a, V3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
inline float Dot(V3 a, V3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline float Len(V3 a) { return sqrtf(Dot(a, a)); }
inline V3 Norm(V3 a) { float l = Len(a); return l > 1e-6f ? a*(1.f/l) : V3{0,0,0}; }
inline float Clamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float Smooth(float a, float b, float v) { float t = Clamp((v-a)/(b-a), 0, 1); return t*t*(3-2*t); }

struct Q { float x, y, z, w; };
inline Q Mul(Q a, Q b) {
    return { a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
             a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
             a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
             a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z };
}
inline Q Inv(Q q) { return {-q.x, -q.y, -q.z, q.w}; }
inline Q NormQ(Q q) { float l = sqrtf(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w); return {q.x/l, q.y/l, q.z/l, q.w/l}; }
inline V3 Rot(Q q, V3 v) { V3 u{q.x,q.y,q.z}; V3 t = Cross(u, v)*2.f; return v + t*q.w + Cross(u, t); }
inline Q Axis(V3 a, float rad) { a = Norm(a); float s = sinf(rad*.5f); return {a.x*s, a.y*s, a.z*s, cosf(rad*.5f)}; }

enum { MAXN = 64 };
struct Skel {
    int n = 0;
    int id[MAXN], parent[MAXN];
    Q q[MAXN]; V3 t[MAXN];   // local (o que o jogo anima)
    Q gq[MAXN]; V3 gp[MAXN]; // calculado, no espaço do modelo
    int Find(int boneId) const { for (int i=0;i<n;++i) if (id[i]==boneId) return i; return -1; }
    void FK() {
        for (int i=0;i<n;++i) {
            int p = parent[i];
            if (p < 0) { gq[i] = q[i]; gp[i] = t[i]; }
            else { gq[i] = NormQ(Mul(gq[p], q[i])); gp[i] = gp[p] + Rot(gq[p], t[i]); }
        }
    }
    // gira o osso (e os filhos) em torno de um eixo do espaço do modelo
    void Turn(int i, Q r) {
        if (i < 0) return;
        Q p = parent[i] < 0 ? Q{0,0,0,1} : gq[parent[i]];
        q[i] = NormQ(Mul(Mul(Mul(Inv(p), r), p), q[i]));
        FK();
    }
    void Move(int i, V3 d) {
        if (i < 0) return;
        t[i] = t[i] + (parent[i] < 0 ? d : Rot(Inv(gq[parent[i]]), d));
        FK();
    }
    // IK de 2 ossos: leva a ponta (mão/pé) até o alvo
    void IK(int a, int b, int c, V3 target) {
        if (a < 0 || b < 0 || c < 0) return;
        V3 ab = gp[b]-gp[a], bc = gp[c]-gp[b];
        float l1 = Len(ab), l2 = Len(bc);
        if (l1 < 1e-4f || l2 < 1e-4f) return;
        float d = Clamp(Len(target-gp[a]), fabsf(l1-l2)+.005f, (l1+l2)*.995f);
        V3 axis = Cross(ab, bc);
        if (Len(axis) < 1e-5f) axis = Cross(ab, V3{0,0,1});
        float now  = acosf(Clamp(Dot(ab, bc)/(l1*l2), -1, 1));
        float want = acosf(Clamp((d*d - l1*l1 - l2*l2)/(2*l1*l2), -1, 1));
        Turn(b, Axis(axis, want - now));
        V3 from = Norm(gp[c]-gp[a]), to = Norm(target-gp[a]);
        V3 ax = Cross(from, to);
        if (Len(ax) > 1e-5f) Turn(a, Axis(ax, atan2f(Len(ax), Dot(from, to))));
    }
};

// Estado suavizado da pilotagem
struct Ride {
    float fwd = 0;    // inclinação do tronco p/ frente (graus, negativo = para trás)
    float side = 0;   // + = direita (graus)
    float grau = 0;   // 0..1
    float hang = 1;   // lado do pendurado: -1 esquerda, +1 direita (suavizado)
    float land = 0;   // amortecimento da aterrissagem 0..1
    float bob = 0;    // oscilação de equilíbrio (graus)
};

struct Tune {
    float hangShift = .22f, hangDrop = .08f, hangBack = .12f; // metros
    float grauBack = 30, grauRoll = 22, legLift = .28f;
};

// ids de ossos do GTA SA
enum { B_PELVIS=1, B_SPINE=2, B_SPINE1=3, B_NECK=4, B_HEAD=5,
       B_RARM=22, B_RFORE=23, B_RHAND=24, B_LARM=32, B_LFORE=33, B_LHAND=34,
       B_LTHIGH=41, B_LCALF=42, B_LFOOT=43, B_RTHIGH=51, B_RCALF=52, B_RFOOT=53 };

inline void ApplyPose(Skel& s, const Ride& r, const Tune& c) {
    const float D = 0.0174532925f;
    s.FK();
    int pelvis=s.Find(B_PELVIS), sp=s.Find(B_SPINE), sp1=s.Find(B_SPINE1), neck=s.Find(B_NECK), head=s.Find(B_HEAD);
    int la=s.Find(B_LARM), lf=s.Find(B_LFORE), lh=s.Find(B_LHAND), ra=s.Find(B_RARM), rf=s.Find(B_RFORE), rh=s.Find(B_RHAND);
    int lt=s.Find(B_LTHIGH), lc=s.Find(B_LCALF), lft=s.Find(B_LFOOT), rt=s.Find(B_RTHIGH), rc=s.Find(B_RCALF), rft=s.Find(B_RFOOT);
    if (sp < 0 || pelvis < 0) return;

    // alvos = onde a animação original pôs mãos (guidão) e pés (pedaleiras)
    V3 hl = lh>=0 ? s.gp[lh] : V3{0,0,0}, hr = rh>=0 ? s.gp[rh] : V3{0,0,0};
    V3 fl = lft>=0 ? s.gp[lft] : V3{0,0,0}, fr = rft>=0 ? s.gp[rft] : V3{0,0,0};

    float g = r.grau, side = r.hang; // side passa por 0 ao trocar de lado
    V3 shift{ side*c.hangShift*g, -c.hangBack*g, -c.hangDrop*g - .05f*r.land };
    s.Move(pelvis, shift);
    // a coluna pode não ser filha da pélvis: move junto nesse caso
    bool under = false;
    for (int p = s.parent[sp]; p >= 0; p = s.parent[p]) if (p == pelvis) under = true;
    if (!under) s.Move(sp, shift);

    float back  = -r.fwd + c.grauBack*g - 18.f*r.land + r.bob; // + = para trás
    float roll  = r.side + side*c.grauRoll*g;
    s.Turn(sp,  Mul(Axis({0,1,0}, roll*.55f*D), Axis({1,0,0}, back*.55f*D)));
    s.Turn(sp1, Mul(Axis({0,1,0}, roll*.45f*D), Axis({1,0,0}, back*.45f*D)));
    // cabeça compensa para continuar olhando a pista
    Q look = Mul(Axis({0,1,0}, -roll*.35f*D), Axis({1,0,0}, -back*.35f*D));
    s.Turn(neck, look); s.Turn(head, look);

    // braços não esticam: se o guidão ficou longe, o corpo volta o necessário
    for (int it = 0; it < 8; ++it) {
        V3 fix{0,0,0};
        auto need = [&](int a, int b, int h, V3 target) {
            if (a < 0 || b < 0 || h < 0) return;
            float reach = (Len(s.gp[b]-s.gp[a]) + Len(s.gp[h]-s.gp[b])) * .99f;
            V3 d = target - s.gp[a]; float over = Len(d) - reach;
            if (over > 0) fix = fix + Norm(d) * (over * .7f);
        };
        need(la, lf, lh, hl); need(ra, rf, rh, hr);
        if (Len(fix) < .002f) break;
        s.Move(pelvis, fix);
        if (!under) s.Move(sp, fix);
    }
    s.IK(la, lf, lh, hl);
    s.IK(ra, rf, rh, hr);

    // no grau, a perna do lado oposto sobe e vai à frente
    float liftL = g * Clamp( side, 0, 1), liftR = g * Clamp(-side, 0, 1);
    s.IK(lt, lc, lft, fl + V3{ .06f*liftL, .22f*liftL, c.legLift*liftL });
    s.IK(rt, rc, rft, fr + V3{-.06f*liftR, .22f*liftR, c.legLift*liftR });
}
