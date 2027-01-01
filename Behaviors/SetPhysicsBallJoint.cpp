/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Set Physics Ball Joint
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorSetPhysicsBallJointDecl();
CKERROR CreateSetPhysicsBallJointProto(CKBehaviorPrototype **pproto);
int SetPhysicsBallJoint(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsBallJointCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsBallJointDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Ball Joint");
    od->SetDescription("Creates a Ball and Socket joint betwen two objects");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x378B5544, 0x6C320AB3));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateSetPhysicsBallJointProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateSetPhysicsBallJointProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Ball Joint");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Position 1", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Referential 1", CKPGUID_3DENTITY);

    proto->DeclareSetting("Specify 2 Points", CKPGUID_BOOL, "FALSE");
    proto->DeclareSetting("Retrieve Constraint", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsBallJoint);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS |
                                                CKBEHAVIOR_INTERNALLYCREATEDOUTPUTPARAMS));
    proto->SetBehaviorCallbackFct(SetPhysicsBallJointCallBack);

    *pproto = proto;
    return CK_OK;
}

#define OBJECT2 0
#define POSITION1 1
#define REFERENTIAL1 2
#define POSITION2 3
#define REFERENTIAL2 4

int SetPhysicsBallJoint(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
    IVP_Real_Object *o = man->GetBody(ent, FALSE, TRUE);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;
    CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
    IVP_Real_Object *second = man->GetBody(other, FALSE, TRUE);
    if (!second)
        return CKBR_ACTIVATENEXTFRAME;

    PhysicsLink link = {PHYSICS_CONSTRAINT, ent ? ent->GetID() : 0, other ? other->GetID() : 0, NULL, false,
                        VxVector(0, 0, 0), VxVector(0, 0, 0)};

    int twoPoints = 0;
    beh->GetLocalParameterValue(0, &twoPoints);

    VxVector position(0, 0, 0);
    beh->GetInputParameterValue(POSITION1, &position);
    CK3dEntity *ref = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL1);
    IVP_Template_Constraint t;
    if (twoPoints)
    {
        // The two-point branch in 2.1 never assigns either object to the template.
        VxVector position2(0, 0, 0);
        beh->GetInputParameterValue(POSITION2, &position2);
        CK3dEntity *ref2 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL2);
        if (ref)
            ref->Transform(&link.localA, &position, ent);
        else if (ent)
            ent->InverseTransform(&link.localA, &position);
        PhysicsObject *object = man->GetPhysicsObject(ent);
        if (object)
            for (int i = 0; i < 3; ++i)
                link.localA[i] *= object->m_WorldScale[i];
        if (ref2)
            ref2->Transform(&link.localB, &position2, other);
        else if (other)
            other->InverseTransform(&link.localB, &position2);
    }
    else
    {
        VxVector world = position;
        if (ref)
            ref->Transform(&world, &position);
        IVP_U_Point p = PhysicsPoint(world);
        t.set_ballsocket_ws(o, &p, second);
    }
    link.ptr = man->CreateConstraint(&t);

    man->StoreLink(beh, link);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsBallJointCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage != CKM_BEHAVIORATTACH && behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;

    CKBehavior *beh = behcontext.Behavior;
    int count = beh->GetInputParameterCount();
    CKBOOL twoPoints = FALSE;
    beh->GetLocalParameterValue(0, &twoPoints);
    if (twoPoints)
    {
        if (count == 3)
        {
            beh->CreateInputParameter("Position 2", CKPGUID_VECTOR);
            beh->CreateInputParameter("Referential 2", CKPGUID_3DENTITY);
        }
    }
    else
    {
        while (count > 3)
            CKDestroyObject(beh->RemoveInputParameter(--count));
    }
    return CKPhysicsManager::RetrieveLink(beh, 1);
}
