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

CKERROR PhysicsCarCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    PhysicsVehicle *car = NULL;
    switch (behcontext.CallbackMessage)
    {
    case CKM_BEHAVIORATTACH:
    case CKM_BEHAVIORLOAD:
        car = new PhysicsVehicle;
        beh->SetLocalParameterValue(0, &car, sizeof(car));
        return CK_OK;
    case CKM_BEHAVIORDETACH:
        beh->GetLocalParameterValue(0, &car);
        delete car;
        car = NULL;
        beh->SetLocalParameterValue(0, &car, sizeof(car));
        return CK_OK;
    case CKM_BEHAVIORRESET:
        beh->GetLocalParameterValue(0, &car);
        if (car)
            car->Reset();
        return CK_OK;
    case CKM_BEHAVIORSETTINGSEDITED:
        break;
    default:
        return CK_OK;
    }

    int carSettings = 0;
    beh->GetLocalParameterValue(1, &carSettings);
    beh->GetLocalParameterValue(0, &car);
    if (!car)
        return CK_OK;

    CKBOOL manual = beh->GetVersion() > 0x10000;
    CKBOOL analog = carSettings & 1;
    if (analog != car->m_Analog)
    {
        car->m_Analog = analog;
        for (int i = beh->GetInputCount() - 1; i >= 2; --i)
            beh->DeleteInput(i);
        if (!analog)
        {
            beh->AddInput("Forward");
            beh->AddInput("Backward");
            beh->AddInput("Turn Left");
            beh->AddInput("Turn Right");
        }
        beh->AddInput("Handbrake");
        beh->AddInput("Booster");
        if (manual && car->m_Manual)
        {
            beh->AddInput("Gear Up");
            beh->AddInput("Gear Down");
        }
        if (analog)
        {
            const CKGUID guid(0xF3C84B4E, 0x0FFACC34);
            beh->CreateInputParameter("Forward/Backward", guid);
            beh->CreateInputParameter("Left/Right", guid);
        }
        else
        {
            CKDestroyObject(beh->RemoveInputParameter(5));
            CKDestroyObject(beh->RemoveInputParameter(4));
        }
    }
    if (manual)
    {
        if ((carSettings & 8) && !car->m_Manual)
        {
            car->m_Manual = TRUE;
            beh->AddInput("Gear Up");
            beh->AddInput("Gear Down");
        }
        else if (!(carSettings & 8) && car->m_Manual)
        {
            car->m_Manual = FALSE;
            int index = analog ? 4 : 8;
            beh->DeleteInput(index + 1);
            beh->DeleteInput(index);
        }
    }
    return CK_OK;
}
