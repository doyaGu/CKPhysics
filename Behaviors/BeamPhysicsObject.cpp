/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Beam Physics Object
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorBeamPhysicsObjectDecl();
CKERROR CreateBeamPhysicsObjectProto(CKBehaviorPrototype **pproto);
int BeamPhysicsObject(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorBeamPhysicsObjectDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Beam Physics Object");
    od->SetDescription("Beam a physics object to a new position/orientation");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x6C0034AF, 0x1BED746E));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateBeamPhysicsObjectProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateBeamPhysicsObjectProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Beam Physics Object");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Optimize for several beaming", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Keep Translation Speed", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Keep Rotation Speed", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(BeamPhysicsObject);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define OPTIMIZE 0
#define KEEP_TRANSLATION 1
#define KEEP_ROTATION 2

int BeamPhysicsObject(const CKBehaviorContext &behcontext)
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

    CKBOOL optimize = FALSE;
    beh->GetInputParameterValue(OPTIMIZE, &optimize);

    CKBOOL keepTranslation = FALSE;
    beh->GetInputParameterValue(KEEP_TRANSLATION, &keepTranslation);

    CKBOOL keepRotation = FALSE;
    beh->GetInputParameterValue(KEEP_ROTATION, &keepRotation);

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();

    IVP_U_Quat q = PhysicsOrientation(ent);
    IVP_U_Point p = PhysicsPoint(PhysicsPosition(ent));
    obj->beam_object_to_new_position(&q, &p, optimize ? IVP_TRUE : IVP_FALSE);
    if (!keepTranslation)
        core->speed.set_to_zero();
    if (!keepRotation)
        core->rot_speed.set_to_zero();

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
