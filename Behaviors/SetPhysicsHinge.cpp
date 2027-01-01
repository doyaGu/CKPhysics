/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Set Physics Hinge
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorSetPhysicsHingeDecl();
CKERROR CreateSetPhysicsHingeProto(CKBehaviorPrototype **pproto);
int SetPhysicsHinge(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsHingeCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsHingeDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Hinge");
    od->SetDescription("Creates a Hinge joint betwen two objects");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x251C02D5, 0x7C1F6232));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateSetPhysicsHingeProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateSetPhysicsHingeProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Hinge");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Joint Referential", CKPGUID_3DENTITY);

    proto->DeclareSetting("Retrieve Constraint", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsHinge);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDOUTPUTPARAMS));
    proto->SetBehaviorCallbackFct(SetPhysicsHingeCallBack);

    *pproto = proto;
    return CK_OK;
}

#define OBJECT2 0
#define JOINT_REFERENTIAL 1

int SetPhysicsHinge(const CKBehaviorContext &behcontext)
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

    IVP_Template_Constraint t;

    CK3dEntity *r = (CK3dEntity *)beh->GetInputParameterObject(JOINT_REFERENTIAL);
    VxVector position(0, 0, 0), dir(0, 0, 1), up;
    if (r)
    {
        r->GetOrientation(&dir, &up);
        r->GetPosition(&position);
    }
    IVP_U_Point p = PhysicsPoint(position), axis = PhysicsPoint(dir);
    t.set_hinge_ws(o, &p, &axis, second);

    link.ptr = man->CreateConstraint(&t);

    man->StoreLink(beh, link);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsHingeCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage != CKM_BEHAVIORATTACH && behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;
    return CKPhysicsManager::RetrieveLink(behcontext.Behavior, 0);
}
