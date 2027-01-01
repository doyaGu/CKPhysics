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

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OWNERERROR;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    int twoPoints = 0;
    beh->GetLocalParameterValue(0, &twoPoints);

    VxVector position1(0, 0, 0);
    beh->GetInputParameterValue(POSITION1, &position1);
    CK3dEntity *referential1 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL1);
    VxVector worldPosition1 = position1;
    if (referential1)
        referential1->Transform(&worldPosition1, &position1);

    VxVector position2(0, 0, 0);
    beh->GetInputParameterValue(POSITION2, &position2);
    CK3dEntity *referential2 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL2);
    VxVector worldPosition2 = position2;
    if (referential2)
        referential2->Transform(&worldPosition2, &position2);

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

    VxVector v = worldPosition1;
    IVP_U_Point p = PhysicsPoint(v);
    if (twoPoints)
    {
        IVP_U_Matrix m;
        o->get_m_world_f_object_AT(&m);
        IVP_U_Point local, diff;
        IVP_U_Point d = PhysicsPoint(worldPosition2 - v);
        m.vimult4(&p, &local);
        m.vimult3(&d, &diff);
        t.set_ballsocket_tense_Ros(o, &local, second, &diff);
    }
    else
        t.set_ballsocket_ws(o, &p, second);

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

static void RemoveInputParameters(CKBehavior *beh, int count)
{
    while (beh->GetInputParameterCount() > count)
        CKDestroyObject(beh->RemoveInputParameter(beh->GetInputParameterCount() - 1));
}

static void SetInputParameter(CKBehavior *beh, int i, CKSTRING name, CKGUID guid)
{
    if (i >= beh->GetInputParameterCount())
        beh->CreateInputParameter(name, guid);
    else if (CKParameterIn *p = beh->GetInputParameter(i))
        p->SetGUID(guid, TRUE, name);
}

CKERROR SetPhysicsBallJointCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int twoPoints = 0;
    beh->GetLocalParameterValue(0, &twoPoints);

    int retrieveConstraint = 0;
    beh->GetLocalParameterValue(1, &retrieveConstraint);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORATTACH)
        return CK_OK;
    if (behcontext.CallbackMessage == CKM_BEHAVIORSETTINGSEDITED)
    {
        if (twoPoints)
        {
            SetInputParameter(beh, 3, "Position 2", CKPGUID_VECTOR);
            SetInputParameter(beh, 4, "Referential 2", CKPGUID_3DENTITY);
        }
        else
            RemoveInputParameters(beh, 3);
    }
    if (retrieveConstraint)
    {
        if (!beh->GetOutputParameterCount())
            beh->CreateOutputParameter("Constraint", PhysicsConstraintGuid());
    }
    else if (beh->GetOutputParameterCount())
        CKDestroyObject(beh->RemoveOutputParameter(0));
    return CK_OK;
}
