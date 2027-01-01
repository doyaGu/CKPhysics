/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Modify Physics Motor
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "ivp_controller_stiff_spring.hxx"
#include "ivp_actuator.hxx"

CKObjectDeclaration *FillBehaviorModifyPhysicsMotorDecl();
CKERROR CreateModifyPhysicsMotorProto(CKBehaviorPrototype **pproto);
int ModifyPhysicsMotor(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorModifyPhysicsMotorDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Modify Physics Motor");
    od->SetDescription("Change the properties of the given physics motor...");
    od->SetCategory("Physics/Modification");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x243F77D4, 0x04142877));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateModifyPhysicsMotorProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateModifyPhysicsMotorProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Modify Physics Motor");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Motor", CKGUID(0x177C7CEF, 0x21E81173));
    proto->DeclareInParameter("Max Rotation Speed", CKPGUID_FLOAT, "40");
    proto->DeclareInParameter("Power", CKPGUID_FLOAT, "400");
    proto->DeclareInParameter("Max Torque", CKPGUID_FLOAT, "30");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ModifyPhysicsMotor);

    *pproto = proto;
    return CK_OK;
}

#define MOTOR_HANDLE 0
#define MAX_ROTATION_SPEED 1
#define POWER 2
#define MAX_TORQUE 3

int ModifyPhysicsMotor(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    int motorHandle = 0;
    beh->GetInputParameterValue(MOTOR_HANDLE, &motorHandle);

    float maxRotationSpeed = 40.0f;
    beh->GetInputParameterValue(MAX_ROTATION_SPEED, &maxRotationSpeed);

    float power = 400.0f;
    beh->GetInputParameterValue(POWER, &power);

    float maxTorque = 30.0f;
    beh->GetInputParameterValue(MAX_TORQUE, &maxTorque);

    PhysicsLinkTable::Iterator it = man->m_Links.Find(motorHandle);
    if (it != man->m_Links.End() && (*it).kind == PHYSICS_MOTOR)
    {
        PhysicsLink &l = *it;

        IVP_Actuator_Rot_Mot *m = (IVP_Actuator_Rot_Mot *)(l.ptr);
        m->set_max_rotation_speed(maxRotationSpeed);
        m->set_power(power);
        m->set_max_torque(maxTorque);
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
