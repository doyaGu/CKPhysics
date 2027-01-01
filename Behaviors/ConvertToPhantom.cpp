/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Convert To Phantom
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorConvertToPhantomDecl();
CKERROR CreateConvertToPhantomProto(CKBehaviorPrototype **pproto);
int ConvertToPhantom(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorConvertToPhantomDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Convert To Phantom");
    od->SetDescription("Converts a physics objects to Phantom volume...");
    od->SetCategory("Physics/Special");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x70E3704A, 0x71F3624A));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateConvertToPhantomProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateConvertToPhantomProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Convert To Phantom");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Extra Exit Radius", CKPGUID_FLOAT, "0.5");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ConvertToPhantom);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define EXTRA_RADIUS 0

int ConvertToPhantom(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OWNERERROR;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    float extraRadius = 0.5f;
    beh->GetInputParameterValue(EXTRA_RADIUS, &extraRadius);

    IVP_Real_Object *o = man->GetBody(ent);
    if (!o || o->get_controller_phantom())
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    IVP_Template_Phantom ph;
    ph.manage_intruding_objects = IVP_TRUE;
    ph.manage_intruding_cores = IVP_TRUE;
    ph.exit_policy_extra_radius = extraRadius;
    o->convert_to_phantom(&ph);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
