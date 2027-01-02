// MaosGuidao - os braços seguem o guidão o tempo todo (AML, GTA SA 2.10 arm64)
#include <mod/amlmod.h>
#include <mod/logger.h>
#include <mod/config.h>
#include <stdint.h>
#include <string.h>
#include "pose.h"

MYMODCFG(com.maosguidao.sa, MaosGuidao, 1.0, MaosGuidao)
NEEDGAME(com.rockstargames.gtasa)

struct FrameData { uint32_t flags; float bonePos[3]; float* iframe; uint32_t nodeId; };
struct NodeInfo  { int id, index, flags; void* frame; };

static void*      (*FindPlayerPed)(int);
static void*      (*FindPlayerVehicle)(int, bool);
static void*      (*GetHierarchy)(void* clump);
static FrameData* (*FindBone)(void* clump, unsigned int id);
static void*      (*FrameByName)(void* clump, const char* name);
static float*     (*GetLTM)(void* frame);
static float*     pTimeStep;
static uint32_t*  pFrame;
static uintptr_t  vtBike;
static bool       cfgLog, cfgHands;
static float      adjUp, adjFwd, adjSide;   // ajuste das mãos, em metros

// matriz do RenderWare: direita, frente, cima e posição
struct Mat { V3 r, f, u, p; };
static Mat Read(const float* m) {
    return { Norm({m[0],m[1],m[2]}), Norm({m[4],m[5],m[6]}), Norm({m[8],m[9],m[10]}), {m[12],m[13],m[14]} };
}
static V3 Dir(const Mat& m, V3 v)     { return m.r*v.x + m.f*v.y + m.u*v.z; }
static V3 Point(const Mat& m, V3 v)   { return Dir(m, v) + m.p; }
static V3 InvDir(const Mat& m, V3 v)  { return { Dot(v,m.r), Dot(v,m.f), Dot(v,m.u) }; }
static V3 InvPoint(const Mat& m, V3 v){ return InvDir(m, v - m.p); }

// calibração: onde cada mão fica no guidão
static void*    curVeh = nullptr;
static float    onBike = 0;
static int      samples = 0;
static uint32_t lastFrame = 0xFFFFFFFF;
static V3       grip[2];
static Q        handQ[2];
static void Reset(void* veh) { curVeh = veh; onBike = 0; samples = 0; }

static void Hands(Skel& s, const Mat& body, const Mat& car, const Mat& bar) {
    const int ids[2][3] = { {B_LARM, B_LFORE, B_LHAND}, {B_RARM, B_RFORE, B_RHAND} };
    V3 barRight = InvDir(car, bar.r);
    float steer = atan2f(barRight.y, barRight.x);   // 0 = guidão reto

    if (samples < 20) { // grava a pegada com o guidão reto
        if (onBike < 1.f || fabsf(steer) > .04f) return;
        for (int h = 0; h < 2; ++h) {
            int hand = s.Find(ids[h][2]);
            if (hand < 0) return;
            V3 local = InvPoint(bar, Point(body, s.gp[hand]));
            if (Len(local) > .9f) return;           // mão longe do guidão: espera
            grip[h] = samples ? grip[h] + (local - grip[h]) * (1.f/(samples+1)) : local;
            handQ[h] = s.gq[hand];
        }
        if (++samples == 20 && cfgLog) logger->Info("Guidao calibrado.");
        return;
    }

    int spine = s.Find(B_SPINE1);
    V3 target[2];
    for (int h = 0; h < 2; ++h) {
        float out = h == 0 ? -adjSide : adjSide;    // 0 = esquerda, 1 = direita
        V3 adj = bar.u*adjUp + bar.f*adjFwd + bar.r*out;
        target[h] = InvPoint(body, Point(bar, grip[h]) + adj);
    }

    // se o braço não alcança, o tronco acompanha um pouco
    for (int it = 0; it < 6 && spine >= 0; ++it) {
        for (int h = 0; h < 2; ++h) {
            int a = s.Find(ids[h][0]), b = s.Find(ids[h][1]), c = s.Find(ids[h][2]);
            if (a < 0 || b < 0 || c < 0) return;
            float reach = (Len(s.gp[b]-s.gp[a]) + Len(s.gp[c]-s.gp[b])) * .98f;
            float over = Len(target[h] - s.gp[a]) - reach;
            if (over <= .002f) continue;
            V3 arm = s.gp[a] - s.gp[spine];
            V3 axis = Cross(arm, target[h] - s.gp[a]);
            if (Len(axis) < 1e-5f || Len(arm) < 1e-3f) continue;
            s.Turn(spine, Axis(axis, Clamp(over / Len(arm), 0, .15f)));
        }
    }

    for (int h = 0; h < 2; ++h) {
        int a = s.Find(ids[h][0]), b = s.Find(ids[h][1]), c = s.Find(ids[h][2]);
        if (a < 0 || b < 0 || c < 0) return;
        s.IK(a, b, c, target[h]);
        if (cfgHands) { // a mão gira junto com o guidão
            Q want = Mul(Axis({0,0,1}, steer), handQ[h]);
            s.Turn(c, NormQ(Mul(want, Inv(s.gq[c]))));
        }
    }
}

DECL_HOOKv(UpdateMatrices, void* hier)
{
    void* ped = FindPlayerPed(-1);
    void* clump = ped ? *(void**)((char*)ped + 0x20) : nullptr;
    if (!clump || GetHierarchy(clump) != hier) { UpdateMatrices(hier); return; }

    void* veh = FindPlayerVehicle(-1, false);
    if (!veh || *(uintptr_t*)veh != vtBike) { Reset(nullptr); UpdateMatrices(hier); return; }
    if (veh != curVeh) Reset(veh);

    if (*pFrame != lastFrame) { lastFrame = *pFrame; onBike += Clamp(*pTimeStep / 50.f, 0, .1f); }

    void* vclump = *(void**)((char*)veh + 0x20);
    void* bar = vclump ? FrameByName(vclump, "handlebars") : nullptr;
    if (vclump && !bar) bar = FrameByName(vclump, "forks_front");
    void* root  = vclump ? *(void**)((char*)vclump + 8) : nullptr;
    void* pedFr = *(void**)((char*)clump + 8);
    int count = *(int*)((char*)hier + 4);
    const NodeInfo* nodes = *(NodeInfo**)((char*)hier + 24);
    if (!bar || !root || !pedFr || count < 20 || count > MAXN || !nodes) { UpdateMatrices(hier); return; }

    static Skel s; float* ptr[MAXN]; float saved[MAXN][7]; int stack[MAXN]; int top = 0, parent = -1;
    s.n = count;
    for (int i = 0; i < count; ++i) {
        FrameData* fd = FindBone(clump, (unsigned)nodes[i].id);
        if (!fd || !fd->iframe) { UpdateMatrices(hier); return; }
        float* f = ptr[i] = fd->iframe;
        float len = f[0]*f[0] + f[1]*f[1] + f[2]*f[2] + f[3]*f[3];
        if (!(len > .8f && len < 1.2f)) { UpdateMatrices(hier); return; }
        memcpy(saved[i], f, sizeof(saved[i]));
        s.id[i] = nodes[i].id; s.parent[i] = parent;
        s.q[i] = { f[0], f[1], f[2], f[3] };
        s.t[i] = { f[4], f[5], f[6] };
        if (nodes[i].flags & 2) stack[top++] = parent;
        parent = i;
        if (nodes[i].flags & 1) parent = top > 0 ? stack[--top] : -1;
    }
    s.FK();

    Hands(s, Read(GetLTM(pedFr)), Read(GetLTM(root)), Read(GetLTM(bar)));

    for (int i = 0; i < count; ++i) {
        float out[4] = { s.q[i].x, s.q[i].y, s.q[i].z, s.q[i].w };
        memcpy(ptr[i], out, sizeof(out));
    }
    UpdateMatrices(hier);
    for (int i = 0; i < count; ++i) memcpy(ptr[i], saved[i], sizeof(saved[i])); // não acumula
}

// ---------- alavanca do grau ----------
struct Rect { float x1, y1, x2, y2; };
struct RGBA { uint8_t r, g, b, a; };
static void  (*DrawRect)(const Rect&, const RGBA&);
static void  (*TurnForce)(void* veh, V3 force, V3 point);
static void*  rsGlobal;
static float  levX, levY, levW, levH, maxAngle, force;
static float  lever = 0, lastPitch = 0, sum = 0;
static int    finger = -1;
static bool   onScreen = false, controlling = false;

static Rect LeverArea() { // posições em fração da tela
    float sw = *(int*)((char*)rsGlobal + 8), sh = *(int*)((char*)rsGlobal + 12);
    return { sw*levX, sh*levY, sw*levX + sh*levW, sh*levY + sh*levH };
}
static bool Riding(void*& veh) {
    veh = FindPlayerVehicle(-1, false);
    return veh && *(uintptr_t*)veh == vtBike;
}

DECL_HOOKv(HudDraw)
{
    HudDraw();
    void* veh;
    onScreen = Riding(veh);
    if (!onScreen) { lever = 0; finger = -1; return; }
    Rect a = LeverArea();
    float w = a.x2 - a.x1, knob = w * .6f;
    float y = a.y2 - knob - lever * (a.y2 - a.y1 - knob);
    DrawRect({a.x1, a.y1, a.x2, a.y2}, {255,255,255,200});                 // borda
    DrawRect({a.x1+5, a.y1+5, a.x2-5, a.y2-5}, {35,35,35,220});            // trilho
    DrawRect({a.x1+w*.4f, y+knob*.5f, a.x2-w*.4f, a.y2-8}, {255,170,0,220});// nível
    DrawRect({a.x1+3, y, a.x2-3, y+knob}, {245,245,245,255});              // botão
}

DECL_HOOKv(TouchEvent, int type, int id, int x, int y)  // 1 solta, 2 aperta, 3 arrasta
{
    if (onScreen) {
        Rect a = LeverArea();
        bool grab = type == 2 && finger < 0 && x >= a.x1 && x <= a.x2 && y >= a.y1 && y <= a.y2;
        if (grab) finger = id;
        if (id == finger) {
            if (type == 1) { finger = -1; lever = 0; }   // soltou: a moto desce
            else lever = Clamp((a.y2 - y) / (a.y2 - a.y1), 0, 1);
            return;                                      // o jogo não recebe este toque
        }
    }
    TouchEvent(type, id, x, y);
}

DECL_HOOKv(BikeControl, void* bike)
{
    BikeControl(bike);
    void* veh;
    if (!Riding(veh) || veh != bike) return;
    const float* m = *(const float**)((char*)bike + 0x18);
    float dt = *pTimeStep;
    if (!m || dt < .01f) return;
    V3 fwd{m[4], m[5], m[6]};
    float pitch = asinf(Clamp(fwd.z, -1, 1));
    float rate = (pitch - lastPitch) / dt;
    lastPitch = pitch;
    if (lever < .03f) { sum = 0; controlling = false; return; }
    if (!controlling) { controlling = true; return; }    // 1º quadro só mede
    float want = lever * maxAngle * .0174532925f;
    float err = Clamp((want - pitch) * .06f, -.03f, .03f) - Clamp(rate, -.1f, .1f);
    sum = Clamp(sum + (want - pitch) * .002f * dt, -.02f, .04f);
    TurnForce(bike, V3{0, 0, (err * .5f + sum) * force * dt}, Norm(fwd));
}

template<class T> static bool Sym(void* h, T& out, const char* name) {
    out = (T)aml->GetSym(h, name);
    if (!out) logger->Error("Simbolo nao encontrado: %s", name);
    return !!out;
}

extern "C" void OnModLoad()
{
    logger->SetTag("MaosGuidao");
    bool on  = cfg->Bind("Ativado", true, "Geral")->GetBool();
    cfgLog   = cfg->Bind("Log", false, "Geral")->GetBool();
    cfgHands = cfg->Bind("GirarMaos", true, "Geral")->GetBool();
    adjUp    = cfg->Bind("AlturaMao", -0.12f, "Ajuste")->GetFloat();
    adjFwd   = cfg->Bind("FrenteMao", 0.0f, "Ajuste")->GetFloat();
    adjSide  = cfg->Bind("LarguraMao", 0.0f, "Ajuste")->GetFloat();
    levX     = cfg->Bind("PosicaoX", 0.70f, "Alavanca")->GetFloat();
    levY     = cfg->Bind("PosicaoY", 0.28f, "Alavanca")->GetFloat();
    levW     = cfg->Bind("Largura", 0.13f, "Alavanca")->GetFloat();
    levH     = cfg->Bind("Altura", 0.42f, "Alavanca")->GetFloat();
    maxAngle = cfg->Bind("AnguloMaximo", 65.0f, "Alavanca")->GetFloat();
    force    = cfg->Bind("Forca", 120.0f, "Alavanca")->GetFloat();
    cfg->Save();
    if (!on) return;

    void* h = aml->GetLibHandle("libGTASA.so");
    if (!h) { logger->Error("libGTASA.so nao encontrada"); return; }
    void* upd = nullptr; uintptr_t vt = 0;
    bool ok = Sym(h, FindPlayerPed,     "_Z13FindPlayerPedi");
    ok &= Sym(h, FindPlayerVehicle, "_Z17FindPlayerVehicleib");
    ok &= Sym(h, GetHierarchy,      "_Z29GetAnimHierarchyFromSkinClumpP7RpClump");
    ok &= Sym(h, FindBone,          "_Z24RpAnimBlendClumpFindBoneP7RpClumpj");
    ok &= Sym(h, FrameByName,       "_ZN15CClumpModelInfo16GetFrameFromNameEP7RpClumpPKc");
    ok &= Sym(h, GetLTM,            "_Z13RwFrameGetLTMP7RwFrame");
    ok &= Sym(h, pTimeStep,         "_ZN6CTimer12ms_fTimeStepE");
    ok &= Sym(h, pFrame,            "_ZN6CTimer14m_FrameCounterE");
    ok &= Sym(h, vt,                "_ZTV5CBike");
    ok &= Sym(h, upd,               "_Z30RpHAnimHierarchyUpdateMatricesP16RpHAnimHierarchy");
    if (!ok) { logger->Error("Versao incompativel: nenhum hook instalado."); return; }
    vtBike = vt + 2 * sizeof(void*);
    HOOK(UpdateMatrices, upd);
    logger->Info("MaosGuidao carregado.");

    // alavanca: se algo faltar, as mãos continuam funcionando
    bool lev = Sym(h, DrawRect, "_ZN9CSprite2d8DrawRectERK5CRectRK5CRGBA");
    lev &= Sym(h, TurnForce, "_ZN9CPhysical14ApplyTurnForceE7CVectorS0_");
    lev &= Sym(h, rsGlobal,  "RsGlobal");
    void *hud = nullptr, *touch = nullptr, *ctrl = nullptr;
    lev &= Sym(h, hud,   "_ZN4CHud4DrawEv");
    lev &= Sym(h, touch, "_Z14AND_TouchEventiiii");
    lev &= Sym(h, ctrl,  "_ZN5CBike14ProcessControlEv");
    if (!lev) return;
    HOOK(HudDraw, hud);
    HOOK(TouchEvent, touch);
    HOOK(BikeControl, ctrl);
}
