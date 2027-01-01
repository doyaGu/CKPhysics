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

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OWNERERROR;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    IVP_Real_Object *o = man->GetBody(ent);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;
    PhysicsLink link = {PHYSICS_CONSTRAINT, 0, ent->GetID(), 0, NULL, false, VxVector(0, 0, 0), VxVector(0, 0, 0)};
    CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
    IVP_Real_Object *second = man->GetBody(other);
    if (!second || second == o)
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    link.second = other->GetID();
    IVP_Template_Constraint t;

    CK3dEntity *r = (CK3dEntity *)beh->GetInputParameterObject(JOINT_REFERENTIAL);
    if (!r)
        r = ent;
    VxVector dir, up;
    r->GetOrientation(&dir, &up);
    IVP_U_Point p = PhysicsPoint(PhysicsPosition(r)), axis = PhysicsPoint(dir);
    t.set_hinge_ws(o, &p, &axis, second);

    link.ptr = man->CreateConstraint(&t);

    if (beh->GetOutputParameterCount())
        link.output = beh->GetOutputParameter(0)->GetID();
    if (link.ptr)
        man->m_Links[++man->m_Serial] = link;
    if (link.output)
    {
        int handle = link.ptr ? man->m_Serial : 0;
        beh->SetOutputParameterValue(0, &handle);
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsHingeCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int retrieveHandle = 0;
    beh->GetLocalParameterValue(0, &retrieveHandle);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORATTACH)
        return CK_OK;
    if (retrieveHandle)
    {
        if (!beh->GetOutputParameterCount())
            beh->CreateOutputParameter("Constraint", PhysicsConstraintGuid());
    }
    else if (beh->GetOutputParameterCount())
        CKDestroyObject(beh->RemoveOutputParameter(0));
    return CK_OK;
}
