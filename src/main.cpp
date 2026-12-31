// MotoGrau - animações procedurais de moto (AML, GTA SA 2.10 arm64)
#include <mod/amlmod.h>
#include <mod/logger.h>
#include <mod/config.h>
#include <stdint.h>
#include <string.h>
#include "pose.h"

MYMODCFG(com.motograu.sa, MotoGrau, 1.0, MotoGrau)
NEEDGAME(com.rockstargames.gtasa)

struct FrameData { uint32_t flags; float bonePos[3]; float* iframe; uint32_t nodeId; };
struct NodeInfo  { int id, index, flags; void* frame; };

static void*     (*FindPlayerPed)(int);
static void*     (*FindPlayerVehicle)(int, bool);
static void*     (*GetHierarchy)(void* clump);
static FrameData*(*FindBone)(void* clump, unsigned int id);
static float*    pTimeStep;
static uint32_t* pFrame;
static uintptr_t vtBike;

static bool  cfgOn, cfgConj, cfgTestGrau, cfgLog, cfgHang;
static float kSpeed, kAccel, kBrake, kTurn, kBob, kSmooth, grauStart, grauFull, hiSpeed;
static Tune  tune;

static Ride  ride;
static bool  havePrev = false, broken = false;
static V3    prevPos, vel;
static float prevYaw, accel, yawRate, vAccel, hangSide = 1, hangT = 1, prevAngle, airTime, clockS;
static uint32_t lastFrame = 0xFFFFFFFF;

static float Approach(float cur, float target, float speed, float dt) {
    return cur + (target - cur) * (1.f - expf(-speed * dt));
}
static void ResetState() { havePrev = false; ride = Ride(); vel = {0,0,0}; accel = yawRate = vAccel = 0; airTime = 0; }

static void Telemetry(const float* m, float dt) {
    V3 fwd{m[4], m[5], m[6]}, pos{m[12], m[13], m[14]};
    float yaw = atan2f(-fwd.x, fwd.y);
    if (!havePrev || Len(pos - prevPos) > 120.f * dt + 2.f) { // entrou na moto ou teleporte
        ResetState(); havePrev = true; prevPos = pos; prevYaw = yaw; return;
    }
    V3 raw = (pos - prevPos) * (1.f/dt);
    V3 old = vel;
    vel = { Approach(vel.x, raw.x, 12, dt), Approach(vel.y, raw.y, 12, dt), Approach(vel.z, raw.z, 12, dt) };
    V3 flat = Norm({fwd.x, fwd.y, 0});
    float spd = Dot(vel, flat);                       // m/s, negativo de ré
    accel  = Approach(accel, (spd - Dot(old, flat))/dt, 6, dt);
    vAccel = Approach(vAccel, (vel.z - old.z)/dt, 8, dt);
    float dy = remainderf(yaw - prevYaw, 6.2831853f);
    yawRate = Approach(yawRate, dy/dt, 8, dt);        // + = esquerda
    prevPos = pos; prevYaw = yaw;

    float pitch = asinf(Clamp(fwd.z, -1, 1)) * 57.29578f;
    float hs = sqrtf(vel.x*vel.x + vel.y*vel.y);
    float slope = hs > 3 ? atan2f(vel.z, hs) * 57.29578f * (spd < 0 ? -1.f : 1.f) : 0;
    bool air = vAccel < -6.f;
    airTime = air ? airTime + dt : 0;
    float angle = airTime > .15f ? 0 : pitch - slope; // ignora ladeira e salto

    float kmh = fabsf(spd) * 3.6f;
    float target = kSpeed * Smooth(20, hiSpeed, kmh)
                 + Clamp( accel * kAccel, 0, 14)       // acelerando: frente
                 - Clamp(-accel * kBrake, 0, 24);      // freando: trás
    float turn = -yawRate * kmh * .25f * kTurn;        // + = direita
    float grau = Smooth(grauStart, grauFull, angle);
    if (cfgTestGrau) grau = 1;

    if (prevAngle > grauStart + 8 && angle < grauStart && !air) ride.land = 1; // aterrissou
    prevAngle = angle;

    if (cfgHang && fabsf(yawRate) > .18f) hangSide = yawRate > 0 ? -1.f : 1.f;
    hangT = Approach(hangT, cfgHang ? hangSide : 0, 3.5f, dt);

    clockS += dt;
    ride.fwd  = Approach(ride.fwd,  target * (1 - grau), kSmooth, dt);
    ride.side = Approach(ride.side, Clamp(turn, -22, 22), kSmooth, dt);
    ride.grau = Approach(ride.grau, grau, kSmooth * .8f, dt);
    ride.hang = hangT;
    ride.land = Approach(ride.land, 0, 5, dt);
    ride.bob  = sinf(clockS * 5.3f) * kBob * (ride.grau + .25f * Smooth(30, hiSpeed, kmh));

    if (cfgLog && pFrame && (*pFrame % 60) == 0)
        logger->Info("km/h=%.0f angulo=%.1f grau=%.2f acel=%.1f curva=%.2f", kmh, angle, ride.grau, accel, yawRate);
}

DECL_HOOKv(UpdateMatrices, void* hier)
{
    void* ped = broken ? nullptr : FindPlayerPed(-1);
    void* clump = ped ? *(void**)((char*)ped + 0x20) : nullptr;
    if (!clump || GetHierarchy(clump) != hier) { UpdateMatrices(hier); return; }

    void* veh = FindPlayerVehicle(-1, false);
    const float* m = *(const float**)((char*)ped + 0x18);
    if (!veh || !m || *(uintptr_t*)veh != vtBike) { ResetState(); UpdateMatrices(hier); return; }

    float dt = *pTimeStep / 50.f;
    if (*pFrame != lastFrame && dt > 1e-4f) { lastFrame = *pFrame; Telemetry(m, Clamp(dt, .001f, .1f)); }

    int count = *(int*)((char*)hier + 4);
    const NodeInfo* nodes = *(NodeInfo**)((char*)hier + 24);
    if (count < 20 || count > MAXN || !nodes) {
        broken = true; logger->Error("Esqueleto inesperado (%d ossos). Mod desativado.", count);
        UpdateMatrices(hier); return;
    }

    static Skel s; float* ptr[MAXN]; float saved[MAXN][7]; int stack[MAXN]; int top = 0, parent = -1;
    s.n = count;
    for (int i = 0; i < count; ++i) {
        FrameData* fd = FindBone(clump, (unsigned)nodes[i].id);
        if (!fd || !fd->iframe) { UpdateMatrices(hier); return; }
        float* f = ptr[i] = fd->iframe;
        float len = f[0]*f[0] + f[1]*f[1] + f[2]*f[2] + f[3]*f[3];
        if (!(len > .8f && len < 1.2f)) {
            broken = true; logger->Error("Quaternion invalido no osso %d. Mod desativado.", nodes[i].id);
            UpdateMatrices(hier); return;
        }
        memcpy(saved[i], f, sizeof(saved[i]));
        s.id[i] = nodes[i].id; s.parent[i] = parent;
        s.q[i] = { f[0], f[1], f[2], f[3] }; if (cfgConj) s.q[i] = Inv(s.q[i]);
        s.t[i] = { f[4], f[5], f[6] };
        // pilha push/pop do RenderWare (1 = pop, 2 = push)
        if (nodes[i].flags & 2) stack[top++] = parent;
        parent = i;
        if (nodes[i].flags & 1) parent = top > 0 ? stack[--top] : -1;
    }

    ApplyPose(s, ride, tune);

    for (int i = 0; i < count; ++i) {
        Q q = cfgConj ? Inv(s.q[i]) : s.q[i];
        float out[7] = { q.x, q.y, q.z, q.w, s.t[i].x, s.t[i].y, s.t[i].z };
        memcpy(ptr[i], out, sizeof(out));
    }
    UpdateMatrices(hier);
    for (int i = 0; i < count; ++i) memcpy(ptr[i], saved[i], sizeof(saved[i])); // não acumula
}

static float F(const char* k, float def, const char* sec) { return cfg->Bind(k, def, sec)->GetFloat(); }
static bool  B(const char* k, bool def, const char* sec)  { return cfg->Bind(k, def, sec)->GetBool(); }

template<class T> static bool Sym(void* h, T& out, const char* name) {
    out = (T)aml->GetSym(h, name);
    if (!out) logger->Error("Simbolo nao encontrado: %s", name);
    return !!out;
}

extern "C" void OnModLoad()
{
    logger->SetTag("MotoGrau");
    cfgOn       = B("Ativado", true, "Geral");
    cfgLog      = B("Log", false, "Geral");
    cfgTestGrau = B("TesteGrau", false, "Geral");
    cfgConj     = B("InverterRotacoes", false, "Geral");
    kSpeed      = F("InclinacaoVelocidade", 20, "Intensidade");
    hiSpeed     = F("VelocidadeAlta", 120, "Intensidade");
    kAccel      = F("Aceleracao", 1.4f, "Intensidade");
    kBrake      = F("Freio", 1.8f, "Intensidade");
    kTurn       = F("Curva", 1.0f, "Intensidade");
    kBob        = F("Equilibrio", 2.0f, "Intensidade");
    kSmooth     = F("Suavidade", 7, "Intensidade");
    cfgHang     = B("PendurarDeLado", true, "Grau");
    grauStart   = F("AnguloInicio", 12, "Grau");
    grauFull    = F("AnguloTotal", 40, "Grau");
    tune.grauBack  = F("TroncoParaTras", 30, "Grau");
    tune.grauRoll  = F("TroncoDeLado", 22, "Grau");
    tune.hangShift = F("QuadrilDeLado", .22f, "Grau");
    tune.hangDrop  = F("QuadrilAbaixo", .08f, "Grau");
    tune.hangBack  = F("QuadrilAtras", .12f, "Grau");
    tune.legLift   = F("LevantarPerna", .28f, "Grau");
    cfg->Save();
    if (grauFull <= grauStart) grauFull = grauStart + 1;
    if (hiSpeed <= 21) hiSpeed = 21;
    if (!cfgOn) return;

    void* h = aml->GetLibHandle("libGTASA.so");
    if (!h) { logger->Error("libGTASA.so nao encontrada"); return; }
    void* upd = nullptr; uintptr_t vt = 0;
    bool ok = Sym(h, FindPlayerPed,     "_Z13FindPlayerPedi");
    ok &= Sym(h, FindPlayerVehicle, "_Z17FindPlayerVehicleib");
    ok &= Sym(h, GetHierarchy,      "_Z29GetAnimHierarchyFromSkinClumpP7RpClump");
    ok &= Sym(h, FindBone,          "_Z24RpAnimBlendClumpFindBoneP7RpClumpj");
    ok &= Sym(h, pTimeStep,         "_ZN6CTimer12ms_fTimeStepE");
    ok &= Sym(h, pFrame,            "_ZN6CTimer14m_FrameCounterE");
    ok &= Sym(h, vt,                "_ZTV5CBike");
    ok &= Sym(h, upd,               "_Z30RpHAnimHierarchyUpdateMatricesP16RpHAnimHierarchy");
    if (!ok) { logger->Error("Versao incompativel: nenhum hook instalado."); return; }
    vtBike = vt + 2 * sizeof(void*);
    HOOK(UpdateMatrices, upd);
    logger->Info("MotoGrau carregado.");
}
