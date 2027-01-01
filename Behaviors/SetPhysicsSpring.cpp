/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Set Physics Spring
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"
#include "ivp_controller_stiff_spring.hxx"
#include "ivp_actuator.hxx"
#define OBJECT2 0
#define POSITION1 1
#define REFERENTIAL1 2
#define POSITION2 3
#define REFERENTIAL2 4
#define LENGTH 5
#define SPRING_CONSTANT 6
#define LINEAR_DAMPENING 7
#define GLOBAL_DAMPENING 8

template <class T> static void SetupPhysicsSpring(T &t, CKBehavior *beh, IVP_Template_Anchor &x, IVP_Template_Anchor &y)
{

    float length = 1.0f;
    beh->GetInputParameterValue(LENGTH, &length);

    float springConstant = 0.002f;
    beh->GetInputParameterValue(SPRING_CONSTANT, &springConstant);

    float linearDampening = 0.1f;
    beh->GetInputParameterValue(LINEAR_DAMPENING, &linearDampening);

    t.anchors[0] = &x;
    t.anchors[1] = &y;
    t.spring_len = length;
    t.spring_constant = springConstant;
    t.spring_damp = linearDampening;
}

CKObjectDeclaration *FillBehaviorSetPhysicsSpringDecl();
CKERROR CreateSetPhysicsSpringProto(CKBehaviorPrototype **pproto);
int SetPhysicsSpring(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsSpringCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsSpringDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Spring");
    od->SetDescription("Creates a Physics Springs between two objects");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x243D2287, 0x09C21271));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateSetPhysicsSpringProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateSetPhysicsSpringProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Spring");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Position 1", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Referential 1", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Position 2", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Referential 2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Length", CKPGUID_FLOAT, "1");
    proto->DeclareInParameter("Constant", CKPGUID_FLOAT, "0.002");
    proto->DeclareInParameter("Linear Dampening", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Global Dampening", CKPGUID_FLOAT, "0.1");

    proto->DeclareSetting("Retrieve Spring", CKPGUID_BOOL, "FALSE");
    proto->DeclareSetting("Use Stiff Spring", CKPGUID_BOOL, "TRUE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsSpring);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDOUTPUTPARAMS));
    proto->SetBehaviorCallbackFct(SetPhysicsSpringCallBack);

    *pproto = proto;
    return CK_OK;
}

int SetPhysicsSpring(const CKBehaviorContext &behcontext)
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

    int stiffSpring = 1;
    beh->GetLocalParameterValue(1, &stiffSpring);

    float globalDampening = 0.1f;
    beh->GetInputParameterValue(GLOBAL_DAMPENING, &globalDampening);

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
    PhysicsLink link = {PHYSICS_SPRING, 0, ent->GetID(), 0, NULL, false, VxVector(0, 0, 0), VxVector(0, 0, 0)};
    CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
    IVP_Real_Object *second = man->GetBody(other);
    if (!second || second == o)
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    link.second = other->GetID();

    VxVector start = worldPosition1, end = worldPosition2;
    ent->InverseTransform(&link.localA, &start);
    other->InverseTransform(&link.localB, &end);
    IVP_U_Point p = PhysicsPoint(start), q = PhysicsPoint(end);
    IVP_Template_Anchor x, y;
    x.set_anchor_position_ws(o, &p);
    y.set_anchor_position_ws(second, &q);

    link.stiff = stiffSpring != 0;
    if (link.stiff)
    {
        IVP_Template_Stiff_Spring t;
        SetupPhysicsSpring(t, beh, x, y);
        link.ptr = new IVP_Controller_Stiff_Spring(man->GetEnvironment(), &t);
    }
    else
    {
        IVP_Template_Spring t;
        SetupPhysicsSpring(t, beh, x, y);
        t.rel_pos_damp = globalDampening;
        link.ptr = man->CreateSpring(&t);
    }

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

CKERROR SetPhysicsSpringCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int retrieveSpring = 0;
    beh->GetLocalParameterValue(0, &retrieveSpring);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORATTACH)
        return CK_OK;
    if (retrieveSpring)
    {
        if (!beh->GetOutputParameterCount())
            beh->CreateOutputParameter("Spring", PhysicsSpringGuid());
    }
    else if (beh->GetOutputParameterCount())
        CKDestroyObject(beh->RemoveOutputParameter(0));
    return CK_OK;
}
