/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Collision Event
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "CKTimeManager.h"
#include "Convert.h"
#include "VxScalar.h"

CKObjectDeclaration *FillBehaviorPhysicsCollisionEventDecl();
CKERROR CreatePhysicsCollisionEventProto(CKBehaviorPrototype **pproto);
int PhysicsCollisionEvent(const CKBehaviorContext &behcontext);
CKERROR PhysicsCollisionEventCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsCollisionEventDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Collision Event");
    od->SetDescription("Reacts on a collision between one object and some other...");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x655645E2, 0x003F6620));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicsCollisionEventProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreatePhysicsCollisionEventProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Collision Event");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");
    proto->DeclareInput("Next Collision");

    proto->DeclareOutput("No Collision");
    proto->DeclareOutput("Collision");

    proto->DeclareInParameter("Object1", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Min Frontal Shock Value", CKPGUID_FLOAT, "1");

    proto->DeclareOutParameter("Object1", CKPGUID_3DENTITY);
    proto->DeclareOutParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareOutParameter("Normal", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Speed", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Contact Point", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Frontal Shock Value", CKPGUID_FLOAT);

    proto->DeclareLocalParameter("", CKPGUID_POINTER);

    proto->DeclareSetting("Collision Between", CKGUID(0x10691859, 0x50002BC4), "Single Object");
    proto->DeclareSetting("and", CKGUID(0x10691859, 0x50002BC4), "Single Object");
    proto->DeclareSetting("Inside Group Collision", CKPGUID_BOOL, "TRUE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsCollisionEvent);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS));
    proto->SetBehaviorCallbackFct(PhysicsCollisionEventCallBack);

    *pproto = proto;
    return CK_OK;
}

struct CollisionEventData
{
    int Index;
    int First;
    int Second;
    CKBOOL Reversed;

    CollisionEventData() : Index(0), First(1), Second(0), Reversed(TRUE) {}
};

static bool MatchPhysicsObject(CKObject *filter, int type, CK3dEntity *object)
{
    switch (type)
    {
    case 1:
        return object == filter;
    case 2:
        return filter && CKIsChildClassOf(filter, CKCID_GROUP) && object->IsInGroup((CKGroup *)filter);
    }
    return true;
}

static CKBOOL OutputCollision(CKBehavior *beh, CollisionEventData *data, const PhysicsCollision &collision,
                              CK3dEntity *first, CK3dEntity *second, CKBOOL reverse, float minShock)
{
    VxVector normal = PhysicsVector(collision.m_Normal);
    VxVector speed = PhysicsVector(collision.m_Speed);
    const VxScalarContext math;
    VxScalar dot = math.Load(normal.x) * speed.x + math.Load(normal.y) * speed.y + math.Load(normal.z) * speed.z;
    if (dot < 0.0f)
        speed = -speed;
    float shock = dot.Absolute().ToFloat();
    if (dot.Absolute() < minShock)
        return FALSE;

    beh->SetOutputParameterObject(data->First, first);
    beh->SetOutputParameterObject(data->Second, second);
    if (reverse != data->Reversed)
    {
        normal = -normal;
        speed = -speed;
    }
    beh->SetOutputParameterValue(2, &normal);
    beh->SetOutputParameterValue(3, &speed);
    VxVector position = PhysicsVector(collision.m_Position);
    beh->SetOutputParameterValue(4, &position);
    beh->SetOutputParameterValue(5, &shock);
    beh->ActivateOutput(1, TRUE);
    return TRUE;
}

int PhysicsCollisionEvent(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;
    CollisionEventData *data = NULL;
    beh->GetLocalParameterValue(0, &data);
    if (!data)
        return CKBR_GENERICERROR;

    if (beh->IsInputActive(0))
    {
        beh->ActivateInput(0, FALSE);
        data->Index = 0;
    }
    if (beh->IsInputActive(1))
        beh->ActivateInput(1, FALSE);

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    if (!man->m_Listener)
    {
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }

    float minShock = 1.0f;
    int first = 1, second = 1;
    CKBOOL insideGroup = TRUE;
    beh->GetInputParameterValue(2, &minShock);
    beh->GetLocalParameterValue(data->First + 1, &first);
    beh->GetLocalParameterValue(data->Second + 1, &second);
    beh->GetLocalParameterValue(3, &insideGroup);
    CKObject *a = first == 3 ? NULL : beh->GetInputParameterObject(data->First);
    CKObject *b = second == 3 ? NULL : beh->GetInputParameterObject(data->Second);

    PhysicsObject *object = NULL;
    if (first == 1)
    {
        object = man->GetPhysicsObject((CK3dEntity *)a);
        if (!object || object->m_LastTick != context->GetTimeManager()->GetMainTickCount())
        {
            beh->ActivateOutput(0, TRUE);
            return CKBR_OK;
        }
    }
    if (second == 1 && b && !man->GetPhysicsObject((CK3dEntity *)b))
    {
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }

    int count = object ? object->m_Collisions.Size() : man->m_Listener->m_Collisions.Size();
    while (data->Index < count)
    {
        int index = object ? object->m_Collisions[data->Index] : data->Index;
        ++data->Index;
        if (index >= man->m_Listener->m_Collisions.Size())
            continue;
        const PhysicsCollision &collision = man->m_Listener->m_Collisions[index];
        if (!man->IsBodyInWorld(collision.m_Objects[0]) || !man->IsBodyInWorld(collision.m_Objects[1]))
            continue;
        CK3dEntity *x = (CK3dEntity *)collision.m_Objects[0]->client_data;
        CK3dEntity *y = (CK3dEntity *)collision.m_Objects[1]->client_data;
        if (!x || !y)
            continue;

        CKBOOL reverse = FALSE;
        if (!MatchPhysicsObject(a, first, x) || !MatchPhysicsObject(b, second, y))
        {
            if (!MatchPhysicsObject(a, first, y) || !MatchPhysicsObject(b, second, x))
                continue;
            XSwap(x, y);
            reverse = TRUE;
        }
        if (first == 2 && second == 3 && !insideGroup && MatchPhysicsObject(a, first, y))
            continue;

        if (OutputCollision(beh, data, collision, x, y, reverse, minShock))
            return CKBR_OK;
    }
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

static void SetInputParameter(CKBehavior *beh, int i, CKSTRING name, CKGUID guid)
{
    if (i >= beh->GetInputParameterCount())
        beh->CreateInputParameter(name, guid);
    else if (CKParameterIn *p = beh->GetInputParameter(i))
        p->SetGUID(guid, TRUE, name);
}

CKERROR PhysicsCollisionEventCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    CollisionEventData *data = NULL;
    switch (behcontext.CallbackMessage)
    {
    case CKM_BEHAVIORDETACH:
    case CKM_BEHAVIORDELETE:
        beh->GetLocalParameterValue(0, &data);
        delete data;
        data = NULL;
        beh->SetLocalParameterValue(0, &data, sizeof(data));
        return CK_OK;
    case CKM_BEHAVIORATTACH:
    case CKM_BEHAVIORLOAD:
        data = new CollisionEventData;
        beh->SetLocalParameterValue(0, &data, sizeof(data));
        if (behcontext.CallbackMessage == CKM_BEHAVIORATTACH)
            return CK_OK;
        break;
    case CKM_BEHAVIORSETTINGSEDITED:
        beh->GetLocalParameterValue(0, &data);
        break;
    default:
        return CK_OK;
    }

    int kind[2] = {1, 1};
    for (int i = 0; i < 2; ++i)
    {
        beh->GetLocalParameterValue(i + 1, &kind[i]);
        if (kind[i] == 1)
            SetInputParameter(beh, i, i ? "Object 2" : "Object 1", CKPGUID_3DENTITY);
        if (kind[i] == 2)
            SetInputParameter(beh, i, i ? "Group 2" : "Group 1", CKPGUID_GROUP);
        if (CKParameterIn *p = beh->GetInputParameter(i))
            p->Enable(kind[i] != 3);
    }
    if (data)
    {
        data->Reversed = kind[0] > kind[1];
        data->First = data->Reversed ? 1 : 0;
        data->Second = 1 - data->First;
    }
    return CK_OK;
}
