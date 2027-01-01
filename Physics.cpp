#include "CKAll.h"

#include "CKPhysicsManager.h"

#ifdef CK_LIB
#define InitInstance _Physics_InitInstance
#define g_PluginInfo g_Physics_PluginInfo
#define RegisterBehaviorDeclarations Register_Physics_BehaviorDeclarations
#define CKGetPluginInfoCount CKGet_Physics_PluginInfoCount
#define CKGetPluginInfo CKGet_Physics_PluginInfo
#endif

static void RegisterPhysicsFlags(CKParameterManager *pm, CKGUID g, CKSTRING name, CKSTRING data,
                                 bool enumeration = false)
{
    if (enumeration)
        pm->RegisterNewEnum(g, name, data);
    else
        pm->RegisterNewFlags(g, name, data);
    if (CKParameterTypeDesc *d = pm->GetParameterTypeDescription(g))
        d->dwFlags |= CKPARAMETERTYPE_HIDDEN;
}
CKERROR InitInstance(CKContext *ctx)
{
    CKParameterManager *pm = ctx->GetParameterManager();
    new CKPhysicsManager(ctx);
    RegisterPhysicsFlags(pm, CKGUID(0x1BFE0232, 0x0BB72866), "",
                         "2 pos instead of dir=1,Constant Force=2,Apply at Center=4");
    RegisterPhysicsFlags(pm, CKGUID(0x3C845723, 0x13DE4E34), "", "Constant Force=1");
    RegisterPhysicsFlags(pm, CKGUID(0x10CC773A, 0x7F6B2523), "",
                         "Fixed=1,Friction=2,Elasticity=4,Mass=8,Collision_Group=16,Enable Different X "
                         "Friction=32,Different X Friction=64");
    RegisterPhysicsFlags(pm, CKGUID(0x10691859, 0x50002BC4), "Collision Filter",
                         "Single Object=1,A Group of Objects=2,Every Objects=3", true);
    RegisterPhysicsFlags(pm, CKGUID(0x63AF548A, 0x54C16065), "",
                         "Use Ball=1,Auto Mass Center=2,Rebuild Surface=4,Use Convex Hull=8");
    RegisterPhysicsFlags(pm, CKGUID(0x134544E7, 0x54EF55DC), "", "Physics Springs=1,Physics Surfaces=2");
    RegisterPhysicsFlags(pm, CKGUID(0x47596A91, 0x0CA417C6), "Car_OFF_Flags", "Body=1,Wheels=2");
    RegisterPhysicsFlags(pm, CKGUID(0x397420A8, 0x2AD81BD4), "Car_Settings_Flags",
                         "Analogical Inputs=1,Raycast Car=2,Ackerman Steering=4,Manual Gearbox=8");
    return CK_OK;
}

CKPluginInfo g_PluginInfo[2];

PLUGIN_EXPORT int CKGetPluginInfoCount()
{
    return 2;
}

PLUGIN_EXPORT CKPluginInfo *CKGetPluginInfo(int Index)
{
    if (Index < 0 || Index >= 2)
        return NULL;

    g_PluginInfo[0].m_Author = "Virtools";
    g_PluginInfo[0].m_Description = "Physics Building Blocks";
    g_PluginInfo[0].m_Extension = "";
    g_PluginInfo[0].m_Type = CKPLUGIN_BEHAVIOR_DLL;
    g_PluginInfo[0].m_Version = 0x000001;
    g_PluginInfo[0].m_InitInstanceFct = NULL;
    g_PluginInfo[0].m_ExitInstanceFct = NULL;
    g_PluginInfo[0].m_GUID = CKGUID(0x21992370, 0x63737f6e);
    g_PluginInfo[0].m_Summary = "Physics";

    g_PluginInfo[1].m_Author = "Virtools";
    g_PluginInfo[1].m_Description = "Ipion Physics Manager";
    g_PluginInfo[1].m_Extension = "";
    g_PluginInfo[1].m_Type = CKPLUGIN_MANAGER_DLL;
    g_PluginInfo[1].m_Version = 0x000001;
    g_PluginInfo[1].m_InitInstanceFct = InitInstance;
    g_PluginInfo[1].m_ExitInstanceFct = NULL;
    g_PluginInfo[1].m_GUID = PHYSICS_MANAGER_GUID;
    g_PluginInfo[1].m_Summary = "Physics Manager";

    return &g_PluginInfo[Index];
}

PLUGIN_EXPORT void RegisterBehaviorDeclarations(XObjectDeclarationArray *reg);

void RegisterBehaviorDeclarations(XObjectDeclarationArray *reg)
{
    RegisterBehavior(reg, FillBehaviorPhysicsCarDecl);
    RegisterBehavior(reg, FillBehaviorPhysicalizeDecl);
    RegisterBehavior(reg, FillBehaviorSetPhysicsSpringDecl);
    RegisterBehavior(reg, FillBehaviorSetPhysicsBallJointDecl);
    RegisterBehavior(reg, FillBehaviorSetPhysicsHingeDecl);
    RegisterBehavior(reg, FillBehaviorPhysicsImpulseDecl);
    RegisterBehavior(reg, FillBehaviorPhysicsTorqueDecl);
    RegisterBehavior(reg, FillBehaviorMotionControllerDecl);
    RegisterBehavior(reg, FillBehaviorModifyPhysicsGlobalsDecl);
    RegisterBehavior(reg, FillBehaviorUnPhysicalizeDecl);
    RegisterBehavior(reg, FillBehaviorModifyPhysicsPropertiesDecl);
    RegisterBehavior(reg, FillBehaviorModifyPhysicsSpringDecl);
    RegisterBehavior(reg, FillBehaviorModifyPhysicsMotorDecl);
    RegisterBehavior(reg, FillBehaviorDestroyPhysicsSpringDecl);
    RegisterBehavior(reg, FillBehaviorDestroyPhysicsConstraintDecl);
    RegisterBehavior(reg, FillBehaviorDestroyPhysicsMotorDecl);
    RegisterBehavior(reg, FillBehaviorSetPhysicsConstraintDecl);
    RegisterBehavior(reg, FillBehaviorConvertToBuoyancyDecl);
    RegisterBehavior(reg, FillBehaviorConvertToForceFieldDecl);
    RegisterBehavior(reg, FillBehaviorConvertToPhantomDecl);
    RegisterBehavior(reg, FillBehaviorPhysicsCollisionEventDecl);
    RegisterBehavior(reg, FillBehaviorPhantomEventDecl);
    RegisterBehavior(reg, FillBehaviorPhysicsIsContactDecl);
    RegisterBehavior(reg, FillBehaviorSetPhysicsMotorDecl);
    RegisterBehavior(reg, FillBehaviorGetPhysicsPropertiesDecl);
    RegisterBehavior(reg, FillBehaviorGetPhysicsSpeedDecl);
    RegisterBehavior(reg, FillBehaviorBeamPhysicsObjectDecl);
    RegisterBehavior(reg, FillBehaviorPhysicsDebugRenderingDecl);
    RegisterBehavior(reg, FillBehaviorIsInsidePhantomDecl);
}

#ifndef CK_LIB
#if defined(_MSC_VER) && defined(_M_IX86)
// Original exports receive the manager in ECX. Reserve EDX so remaining arguments stay on the stack.
#pragma comment(linker, "/EXPORT:GetSurfaceByName=@PhysicsGetSurface@16")
#pragma comment(linker, "/EXPORT:DeleteStoredSurface=@PhysicsDeleteSurface@12")
extern "C" IVP_SurfaceManager *__fastcall PhysicsGetSurface(CKPhysicsManager *w, void *, const char *name,
                                                            CKBOOL rebuild)
{
#else
PLUGIN_EXPORT IVP_SurfaceManager *GetSurfaceByName(CKPhysicsManager *w, const char *name, CKBOOL rebuild)
{
#endif
    return w ? w->GetSurfaceByName(name, rebuild) : NULL;
}
#if defined(_MSC_VER) && defined(_M_IX86)
extern "C" void __fastcall PhysicsDeleteSurface(CKPhysicsManager *w, void *, const char *name)
{
#else
PLUGIN_EXPORT void DeleteStoredSurface(CKPhysicsManager *w, const char *name)
{
#endif
    if (w)
        w->DeleteStoredSurface(name);
}
#endif
