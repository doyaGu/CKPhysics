/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Torque
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorPhysicsTorqueDecl();
CKERROR CreatePhysicsTorqueProto(CKBehaviorPrototype **pproto);
int PhysicsTorque(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsTorqueDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Torque");
    od->SetDescription("Gives an rotation impulse (or apply a constant rotation impulse) to the object");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x6970424E, 0x7A3E2C54));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicsTorqueProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreatePhysicsTorqueProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Torque");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Rotation Values", CKPGUID_VECTOR, "0,0,10");
    proto->DeclareInParameter("Referential", CKPGUID_3DENTITY);

    proto->DeclareSetting("Physics Torque Settings:", CKGUID(0x3C845723, 0x13DE4E34));

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsTorque);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define ROTATION 0
#define REFERENTIAL 1

int PhysicsTorque(const CKBehaviorContext &behcontext)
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

    int settings = 0;
    beh->GetLocalParameterValue(0, &settings);

    VxVector rotation = VxVector(0, 0, 10);
    beh->GetInputParameterValue(ROTATION, &rotation);

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();

    if (core->physical_unmoveable)
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    VxVector v = rotation;
    if (settings & 1)
        v *= man->m_PhysicsDeltaTime;
    VxVector local = v;
    if ((CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL) != ent)
        ent->InverseTransformVector(&local, &v, (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL));
    IVP_U_Float_Point d(local.x, local.y, local.z);
    obj->ensure_in_simulation();
    obj->async_add_rot_speed_object_cs(&d);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
