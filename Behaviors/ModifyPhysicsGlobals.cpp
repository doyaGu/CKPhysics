/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Modify Physics Globals
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorModifyPhysicsGlobalsDecl();
CKERROR CreateModifyPhysicsGlobalsProto(CKBehaviorPrototype **pproto);
int ModifyPhysicsGlobals(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorModifyPhysicsGlobalsDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Modify Physics Globals");
    od->SetDescription("Modifies globals settings of the physics world");
    od->SetCategory("Physics/Modification");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x38A15C52, 0x581B7B9E));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateModifyPhysicsGlobalsProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateModifyPhysicsGlobalsProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Modify Physics Globals");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Gravity", CKPGUID_VECTOR, "0,-9.81,0");
    proto->DeclareInParameter("Physics Time Factor", CKPGUID_FLOAT, "1");
    proto->DeclareInParameter("Simulation Rate [10-200]", CKPGUID_FLOAT, "66");
    proto->DeclareInParameter("Stop Storing Debug Info", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ModifyPhysicsGlobals);

    *pproto = proto;
    return CK_OK;
}

#define GRAVITY 0
#define PHYSICS_TIME_FACTOR 1
#define SIMULATION_RATE 2
#define STOP_DEBUG 3

int ModifyPhysicsGlobals(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    VxVector gravity = VxVector(0, -9.81f, 0);
    beh->GetInputParameterValue(GRAVITY, &gravity);

    float physicsTimeFactor = 1.0f;
    beh->GetInputParameterValue(PHYSICS_TIME_FACTOR, &physicsTimeFactor);

    float simulationRate = 66.0f;
    beh->GetInputParameterValue(SIMULATION_RATE, &simulationRate);

    CKBOOL stopDebug = FALSE;
    beh->GetInputParameterValue(STOP_DEBUG, &stopDebug);

    man->SetTimeFactor(physicsTimeFactor);
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;
    man->SetGravity(gravity);
    float step = 1.0f / simulationRate;
    man->SetSimulationTimeStep(step < .005f ? .005f : (step > .1f ? .1f : step));
    man->m_CollectDebug = !stopDebug;

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
