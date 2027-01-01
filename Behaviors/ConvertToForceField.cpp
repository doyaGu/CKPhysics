/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Convert To ForceField
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorConvertToForceFieldDecl();
CKERROR CreateConvertToForceFieldProto(CKBehaviorPrototype **pproto);
int ConvertToForceField(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorConvertToForceFieldDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Convert To ForceField");
    od->SetDescription("Converts a physics objects to ForceField volume...");
    od->SetCategory("Physics/Special");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x1F58746A, 0x2CC96EAC));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateConvertToForceFieldProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateConvertToForceFieldProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Convert To ForceField");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Force Field Direction", CKPGUID_VECTOR, "0,1,0");
    proto->DeclareInParameter("Force Field Direction Ref", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Force Field Strength (m/s)", CKPGUID_FLOAT, "20.0");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ConvertToForceField);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define DIRECTION 0
#define DIRECTION_REF 1
#define STRENGTH 2

int ConvertToForceField(const CKBehaviorContext &behcontext)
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

    float strength = 20.0f;
    beh->GetInputParameterValue(STRENGTH, &strength);

    VxVector direction(0, 0, 0);
    beh->GetInputParameterValue(DIRECTION, &direction);
    CK3dEntity *directionRef = (CK3dEntity *)beh->GetInputParameterObject(DIRECTION_REF);
    VxVector worldDirection = direction;
    if (directionRef)
        directionRef->TransformVector(&worldDirection, &direction);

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
    o->convert_to_phantom(&ph);
    man->m_Fields[ent->GetID()] = worldDirection * strength;

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
