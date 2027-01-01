/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Debug Rendering
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorPhysicsDebugRenderingDecl();
CKERROR CreatePhysicsDebugRenderingProto(CKBehaviorPrototype **pproto);
int PhysicsDebugRendering(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsDebugRenderingDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Debug Rendering");
    od->SetDescription("Enables/Disables the rendering of physics stuffs");
    od->SetCategory("Physics/Special");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x5EAB4916, 0x440E3E54));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicsDebugRenderingProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreatePhysicsDebugRenderingProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Debug Rendering");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Show", CKGUID(0x134544E7, 0x54EF55DC), "Physics Springs,Physics Surfaces");
    proto->DeclareInParameter("Physics Surfaces Rendering Material", CKGUID(0x55AB12CD, 0x22AE6A8B));

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsDebugRendering);

    *pproto = proto;
    return CK_OK;
}

#define SHOW 0
#define RENDER_MATERIAL 1

int PhysicsDebugRendering(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    int show = 3;
    beh->GetInputParameterValue(SHOW, &show);

    man->m_Debug = show;
    CKObject *material = beh->GetInputParameterObject(RENDER_MATERIAL);
    man->m_DebugMaterial = material ? material->GetID() : 0;

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
