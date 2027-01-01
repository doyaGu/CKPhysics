/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Impulse
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorPhysicsImpulseDecl();
CKERROR CreatePhysicsImpulseProto(CKBehaviorPrototype **pproto);
int PhysicsImpulse(const CKBehaviorContext &behcontext);
CKERROR PhysicsImpulseCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsImpulseDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Impulse");
    od->SetDescription("Gives an impulse (or apply a constant force) to a physics object");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x6FD01A14, 0x5B700E34));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicsImpulseProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreatePhysicsImpulseProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Impulse");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Position", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Position Ref", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Direction", CKPGUID_VECTOR, "0,0,1");
    proto->DeclareInParameter("Direction Ref", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Impulse", CKPGUID_FLOAT, "10");

    proto->DeclareSetting("Physics Impulse Settings:", CKGUID(0x1BFE0232, 0x0BB72866));

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsImpulse);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS));
    proto->SetBehaviorCallbackFct(PhysicsImpulseCallBack);

    *pproto = proto;
    return CK_OK;
}

#define POSITION 0
#define REFERENTIAL 1
#define DIRECTION 2
#define DIRECTION_REF 3
#define IMPULSE 4

int PhysicsImpulse(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OWNERERROR;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    int settings = 0;
    beh->GetLocalParameterValue(0, &settings);
    VxVector position(0, 0, 0), direction(0, 0, 0);
    CK3dEntity *referential = NULL;
    if ((settings & 1) || !(settings & 4))
    {
        beh->GetInputParameterValue(POSITION, &position);
        referential = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL);
    }
    beh->GetInputParameterValue(DIRECTION, &direction);
    CK3dEntity *directionRef = (CK3dEntity *)beh->GetInputParameterObject(DIRECTION_REF);
    float impulse = 10.0f;
    beh->GetInputParameterValue(IMPULSE, &impulse);
    if (settings & 2)
        impulse *= man->m_PhysicsDeltaTime;

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();
    VxVector pos = position, vec = direction;
    if (referential)
        referential->Transform(&pos, &position);
    IVP_U_Point point(pos.x, pos.y, pos.z);
    if (settings & 1)
    {
        if (directionRef)
            directionRef->Transform(&vec, &direction);
    }
    else if (directionRef)
        directionRef->TransformVector(&vec, &direction);
    IVP_U_Point dir(vec.x, vec.y, vec.z);
    if (settings & 1)
        dir.subtract(&point);
    if (!core->physical_unmoveable && dir.quad_length() > 0.0)
    {
        dir.normize();
        dir.mult(impulse);
        IVP_U_Float_Point push(&dir);
        obj->ensure_in_simulation();
        if (settings & 4)
            obj->async_add_speed_object_ws(&push);
        else
            obj->async_push_object_ws(&point, &push);
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR PhysicsImpulseCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;

    CKBehavior *beh = behcontext.Behavior;
    int settings = 0;
    beh->GetLocalParameterValue(0, &settings);

    CKBOOL twoPositions = (settings & 1) != 0;
    CKParameterIn *direction = beh->GetInputParameter(DIRECTION);
    if (direction && direction->GetName() && twoPositions == (strcmp(direction->GetName(), "Direction") == 0))
    {
        beh->GetInputParameter(POSITION)->SetGUID(CKPGUID_VECTOR, TRUE, twoPositions ? "Position 1" : "Position");
        beh->GetInputParameter(REFERENTIAL)->SetGUID(CKPGUID_3DENTITY, TRUE, twoPositions ? "Referential 1" : "Position Ref");
        direction->SetGUID(CKPGUID_VECTOR, TRUE, twoPositions ? "Position 2" : "Direction");
        beh->GetInputParameter(DIRECTION_REF)->SetGUID(CKPGUID_3DENTITY, TRUE, twoPositions ? "Referential 2" : "Direction Ref");
        return CK_OK;
    }
    CKBOOL enable = twoPositions || !(settings & 4);
    beh->EnableInputParameter(POSITION, enable);
    beh->EnableInputParameter(REFERENTIAL, enable);
    return CK_OK;
}
