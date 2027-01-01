/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Get Physics Speed
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorGetPhysicsSpeedDecl();
CKERROR CreateGetPhysicsSpeedProto(CKBehaviorPrototype **pproto);
int GetPhysicsSpeed(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorGetPhysicsSpeedDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Get Physics Speed");
    od->SetDescription("Get the speed of the physicallized object");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x1D8247D7, 0x337C720B));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateGetPhysicsSpeedProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateGetPhysicsSpeedProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Get Physics Speed");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareOutParameter("Speed Vector", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Speed Value", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Local Rot Speed Angles (rad/s)", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Rot Speed", CKGUID(0x11262CF5, 0x30B0233A));
    proto->DeclareOutParameter("Rot Axis", CKPGUID_VECTOR);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(GetPhysicsSpeed);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

int GetPhysicsSpeed(const CKBehaviorContext &behcontext)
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

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();

    VxVector v = PhysicsVector(core->speed), r = PhysicsVector(core->rot_speed);
    beh->SetOutputParameterValue(0, &v);
    float speedValue = float(core->current_speed);
    beh->SetOutputParameterValue(1, &speedValue);
    beh->SetOutputParameterValue(2, &r);
    float rotSpeedValue = float(core->max_surface_rot_speed);
    beh->SetOutputParameterValue(3, &rotSpeedValue);
    VxVector rotAxis = PhysicsVector(core->rotation_axis_world_space);
    beh->SetOutputParameterValue(4, &rotAxis);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
