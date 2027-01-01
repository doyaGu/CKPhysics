/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Set Physics Motor
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"
#include "ivp_controller_stiff_spring.hxx"
#include "ivp_actuator.hxx"

CKObjectDeclaration *FillBehaviorSetPhysicsMotorDecl();
CKERROR CreateSetPhysicsMotorProto(CKBehaviorPrototype **pproto);
int SetPhysicsMotor(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsMotorCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsMotorDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Motor");
    od->SetDescription("Creates a Physics Motor on an object (doesn't create any constraint)");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x12957109, 0x0E683EEB));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateSetPhysicsMotorProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateSetPhysicsMotorProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Motor");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Axle", CKPGUID_VECTOR, "0,0,1");
    proto->DeclareInParameter("Axle Referential", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Max Rotation Speed (angle/sec)", CKGUID(0x11262CF5, 0x30B0233A), "10:0");
    proto->DeclareInParameter("Power", CKPGUID_FLOAT, "400");
    proto->DeclareInParameter("Max Torque", CKPGUID_FLOAT, "30");

    proto->DeclareSetting("Retrieve Motor", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsMotor);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDOUTPUTPARAMS));
    proto->SetBehaviorCallbackFct(SetPhysicsMotorCallBack);

    *pproto = proto;
    return CK_OK;
}

#define AXLE 0
#define AXLE_REF 1
#define MAX_ROTATION_SPEED 2
#define POWER 3
#define MAX_TORQUE 4

int SetPhysicsMotor(const CKBehaviorContext &behcontext)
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

    float maxRotationSpeed = 10.0f;
    beh->GetInputParameterValue(MAX_ROTATION_SPEED, &maxRotationSpeed);

    float power = 400.0f;
    beh->GetInputParameterValue(POWER, &power);

    float maxTorque = 30.0f;
    beh->GetInputParameterValue(MAX_TORQUE, &maxTorque);

    VxVector axle(0, 0, 0);
    beh->GetInputParameterValue(AXLE, &axle);
    CK3dEntity *axleRef = (CK3dEntity *)beh->GetInputParameterObject(AXLE_REF);
    VxVector worldAxle = axle;
    if (axleRef)
        axleRef->TransformVector(&worldAxle, &axle);

    IVP_Real_Object *o = man->GetBody(ent);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;
    PhysicsLink link = {PHYSICS_MOTOR, 0, ent->GetID(), 0, NULL, false, VxVector(0, 0, 0), VxVector(0, 0, 0)};

    IVP_Template_Rot_Mot t;
    VxVector origin(0, 0, 0), axis = worldAxle;
    if ((CK3dEntity *)beh->GetInputParameterObject(AXLE_REF))
        origin = PhysicsPosition((CK3dEntity *)beh->GetInputParameterObject(AXLE_REF));
    IVP_U_Point p = PhysicsPoint(origin - axis), q = PhysicsPoint(origin + axis);
    IVP_Template_Anchor x, y;
    x.set_anchor_position_ws(o, &p);
    y.set_anchor_position_ws(o, &q);
    t.anchors[0] = &x;
    t.anchors[1] = &y;
    t.max_rotation_speed = maxRotationSpeed;
    t.power = power;
    t.max_torque = maxTorque;
    link.ptr = IVP_Controller_Factory::create_rotmot(man->GetEnvironment(), &t);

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

CKERROR SetPhysicsMotorCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int retrieveHandle = 0;
    beh->GetLocalParameterValue(0, &retrieveHandle);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORATTACH)
        return CK_OK;
    if (retrieveHandle)
    {
        if (!beh->GetOutputParameterCount())
            beh->CreateOutputParameter("Motor", PhysicsMotorGuid());
    }
    else if (beh->GetOutputParameterCount())
        CKDestroyObject(beh->RemoveOutputParameter(0));
    return CK_OK;
}
