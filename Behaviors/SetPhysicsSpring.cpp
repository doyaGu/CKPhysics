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

class PhysicsStiffSpring : public IVP_Controller_Stiff_Spring
{
public:
    PhysicsStiffSpring(CKPhysicsManager *man, IVP_Template_Stiff_Spring *tmpl)
        : IVP_Controller_Stiff_Spring(man->GetEnvironment(), tmpl), m_Manager(man)
    {
        man->AddSpring(this, tmpl);
    }

    virtual ~PhysicsStiffSpring() { m_Manager->m_Springs.Remove(this); }

    CKPhysicsManager *m_Manager;
};

class PhysicsSpring : public IVP_Actuator_Spring
{
public:
    PhysicsSpring(CKPhysicsManager *man, IVP_Template_Spring *tmpl)
        : IVP_Actuator_Spring(man->GetEnvironment(), tmpl, IVP_ACTUATOR_TYPE_SPRING), m_Manager(man)
    {
        man->AddSpring(this, tmpl);
    }

    virtual ~PhysicsSpring() { m_Manager->m_Springs.Remove(this); }

    CKPhysicsManager *m_Manager;
};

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

#define OBJECT2 0
#define POSITION1 1
#define REFERENTIAL1 2
#define POSITION2 3
#define REFERENTIAL2 4
#define LENGTH 5
#define SPRING_CONSTANT 6
#define LINEAR_DAMPENING 7
#define GLOBAL_DAMPENING 8

int SetPhysicsSpring(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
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

    VxVector position1(0, 0, 0);
    beh->GetInputParameterValue(POSITION1, &position1);
    CK3dEntity *referential1 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL1);
    VxVector position2(0, 0, 0);
    beh->GetInputParameterValue(POSITION2, &position2);
    CK3dEntity *referential2 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL2);

    float length = 1.0f;
    beh->GetInputParameterValue(LENGTH, &length);

    float springConstant = 0.002f;
    beh->GetInputParameterValue(SPRING_CONSTANT, &springConstant);

    float linearDampening = 0.1f;
    beh->GetInputParameterValue(LINEAR_DAMPENING, &linearDampening);

    VxVector start = position1, end = position2;
    if (referential1)
        referential1->Transform(&start, &position1);
    if (referential2)
        referential2->Transform(&end, &position2);
    IVP_U_Point p = PhysicsPoint(start), q = PhysicsPoint(end);
    IVP_Template_Anchor x, y;
    x.set_anchor_position_ws(o, &p);
    y.set_anchor_position_ws(second, &q);

    CKBOOL stiffSpring = TRUE;
    beh->GetLocalParameterValue(1, &stiffSpring);
    IVP_Actuator_Two_Point *spring;
    if (stiffSpring)
    {
        IVP_Template_Stiff_Spring t;
        t.anchors[0] = &x;
        t.anchors[1] = &y;
        t.spring_len = length;
        t.spring_constant = springConstant;
        t.spring_damp = linearDampening;
        spring = new PhysicsStiffSpring(man, &t);
    }
    else
    {
        float globalDampening = 0.1f;
        beh->GetInputParameterValue(GLOBAL_DAMPENING, &globalDampening);

        IVP_Template_Spring t;
        t.anchors[0] = &x;
        t.anchors[1] = &y;
        t.spring_len = length;
        t.spring_constant = springConstant;
        t.spring_damp = linearDampening;
        t.rel_pos_damp = globalDampening;
        spring = new PhysicsSpring(man, &t);
    }

    if (beh->GetOutputParameterCount())
        beh->SetOutputParameterValue(0, &spring, sizeof(spring));

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsSpringCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage != CKM_BEHAVIORATTACH && behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;
    return CKPhysicsManager::RetrieveLink(behcontext.Behavior, 0);
}
