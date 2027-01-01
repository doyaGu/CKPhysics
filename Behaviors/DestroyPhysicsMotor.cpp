/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Destroy Physics Motor
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorDestroyPhysicsMotorDecl();
CKERROR CreateDestroyPhysicsMotorProto(CKBehaviorPrototype **pproto);
int DestroyPhysicsMotor(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorDestroyPhysicsMotorDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Destroy Physics Motor");
    od->SetDescription("Destroy the given physics motor");
    od->SetCategory("Physics/Destruction");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x0BE872B0, 0x0B294E5A));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateDestroyPhysicsMotorProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateDestroyPhysicsMotorProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Destroy Physics Motor");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Motor", CKGUID(0x177C7CEF, 0x21E81173));

    proto->DeclareSetting("Update Motors Parameters", CKPGUID_BOOL, "TRUE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(DestroyPhysicsMotor);

    *pproto = proto;
    return CK_OK;
}

#define MOTOR_HANDLE 0

int DestroyPhysicsMotor(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    int updateParameters = 1;
    beh->GetLocalParameterValue(0, &updateParameters);

    int motorHandle = 0;
    beh->GetInputParameterValue(MOTOR_HANDLE, &motorHandle);

    man->DestroyLink(motorHandle, PHYSICS_MOTOR, updateParameters);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
