/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Car
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "PhysicsVehicle.h"

CKObjectDeclaration *FillBehaviorPhysicsCarDecl();
CKERROR CreatePhysicsCarProto(CKBehaviorPrototype **pproto);
int PhysicsCar(const CKBehaviorContext &behcontext);
CKERROR PhysicsCarCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsCarDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Car");
    od->SetDescription("Creates a physics car system");
    od->SetCategory("Physics/Special");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x1B744037, 0x7F455BFF));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00030000);
    od->SetCreationFunction(CreatePhysicsCarProto);
    od->SetCompatibleClassId(CKCID_3DOBJECT);
    return od;
}

CKERROR CreatePhysicsCarProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Car");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("On");
    proto->DeclareInput("Off");
    proto->DeclareInput("Forward");
    proto->DeclareInput("Backward");
    proto->DeclareInput("Turn Left");
    proto->DeclareInput("Turn Right");
    proto->DeclareInput("Handbrake");
    proto->DeclareInput("Booster");

    proto->DeclareOutput("Exit On");
    proto->DeclareOutput("Exit Off");
    proto->DeclareOutput("Gear Up");
    proto->DeclareOutput("Gear Down");

    proto->DeclareInParameter("BODY Parameters", CKPGUID_DATAARRAY);
    proto->DeclareInParameter("WHEEL - SUSPENSION Parameters", CKPGUID_DATAARRAY);
    proto->DeclareInParameter("ENGINE - STEERING Parameters", CKPGUID_DATAARRAY);
    proto->DeclareInParameter("When Car is OFF, Unphysicalize", CKGUID(0x47596A91, 0x0CA417C6), "Body,Wheels");
    proto->DeclareInParameter("SKIDDING OUTPUT INFO", CKPGUID_DATAARRAY);

    proto->DeclareOutParameter("Speed", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Current Gear", CKPGUID_INT);
    proto->DeclareOutParameter("Estimated RPM", CKPGUID_FLOAT);

    proto->DeclareLocalParameter("", CKPGUID_VOIDBUF);

    proto->DeclareSetting("Use", CKGUID(0x397420A8, 0x2AD81BD4));

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsCar);
    proto->SetBehaviorCallbackFct(PhysicsCarCallBack);

    *pproto = proto;
    return CK_OK;
}

int PhysicsCar(const CKBehaviorContext &behcontext)
{
    CKParameterLocal *state = behcontext.Behavior->GetLocalParameter(0);
    if (!state || state->GetDataSize() != sizeof(PhysicsVehicle *))
        return CKBR_OWNERERROR;

    PhysicsVehicle *car = NULL;
    state->GetValue(&car);
    if (!car)
        return CKBR_OWNERERROR;
    return car->Execute(behcontext);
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

CKERROR PhysicsCarCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int carSettings = 0;
    beh->GetLocalParameterValue(1, &carSettings);

    CKPhysicsManager *man = CKPhysicsManager::GetManager(behcontext.Context);
    if (!man)
        return CK_OK;

    CK_ID id = beh->GetID();
    PhysicsVehicleTable::Iterator it = man->m_Cars.Find(id);
    PhysicsVehicle *car = it == man->m_Cars.End() ? NULL : *it;
    switch (behcontext.CallbackMessage)
    {
    case CKM_BEHAVIORATTACH:
    case CKM_BEHAVIORLOAD:
        if (!car)
        {
            car = new PhysicsVehicle;
            man->m_Cars.Insert(id, car);
        }
        beh->SetLocalParameterValue(0, &car, sizeof(car));
        return CK_OK;
    case CKM_BEHAVIORDETACH:
        man->StopCars(id);
        car = NULL;
        beh->SetLocalParameterValue(0, &car, sizeof(car));
        return CK_OK;
    case CKM_BEHAVIORRESET:
        if (car)
            car->Reset();
        return CK_OK;
    case CKM_BEHAVIORSETTINGSEDITED:
        break;
    default:
        return CK_OK;
    }
    const int use = carSettings;
    const int base = (use & 1) ? 4 : 8;

    while (beh->GetInputCount() > 2)
        beh->DeleteInput(beh->GetInputCount() - 1);
    if (base == 8)
    {
        beh->CreateInput("Forward");
        beh->CreateInput("Backward");
        beh->CreateInput("Turn Left");
        beh->CreateInput("Turn Right");
        RemoveInputParameters(beh, 5);
    }
    else
    {
        const CKGUID analog(0xf3c84b4e, 0xffacc34);
        SetInputParameter(beh, 5, "Forward/Backward", analog);
        SetInputParameter(beh, 6, "Left/Right", analog);
    }
    beh->CreateInput("Handbrake");
    beh->CreateInput("Booster");
    if (use & 8)
    {
        beh->CreateInput("Gear Up");
        beh->CreateInput("Gear Down");
    }

    return CK_OK;
}
