/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Phantom Event
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorPhantomEventDecl();
CKERROR CreatePhantomEventProto(CKBehaviorPrototype **pproto);
int PhantomEvent(const CKBehaviorContext &behcontext);
CKERROR PhantomEventCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhantomEventDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Phantom Event");
    od->SetDescription("Reacts each time a physics objects penetrate the phantom object.");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x45D81EAC, 0x00330159));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhantomEventProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreatePhantomEventProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Phantom Event");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");
    proto->DeclareInput("Next Event");

    proto->DeclareOutput("No Event");
    proto->DeclareOutput("Entering Object");
    proto->DeclareOutput("Leaving Object");

    proto->DeclareOutParameter("Object", CKPGUID_3DENTITY);

    proto->DeclareLocalParameter("", CKPGUID_POINTER);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhantomEvent);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));
    proto->SetBehaviorCallbackFct(PhantomEventCallBack);

    *pproto = proto;
    return CK_OK;
}

static void StoreIntruders(PhysicsObject *object, IVP_U_Set_Active<IVP_Real_Object> *set, int *index, CKDWORD tick)
{
    *index = set->len() - 1;
    while (*index >= 0)
    {
        IVP_Real_Object *other = (IVP_Real_Object *)set->element_at((*index)--);
        if (other)
            object->m_Contacts.PushBack(other);
    }
    object->m_LastTick = tick + 1;
}

int PhantomEvent(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    int *index = NULL;
    beh->GetLocalParameterValue(0, &index);
    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
    PhysicsObject *object = man && index ? man->GetPhysicsObject(ent, TRUE) : NULL;
    IVP_Controller_Phantom *phantom = object ? object->m_RealObject->get_controller_phantom() : NULL;
    IVP_U_Set_Active<IVP_Real_Object> *set = phantom ? phantom->get_intruding_objects() : NULL;
    if (!set)
    {
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }

    CKDWORD tick = context->GetTimeManager()->GetMainTickCount();
    XList<IVP_Real_Object *> &inside = object->m_Contacts;
    if (beh->IsInputActive(0))
    {
        beh->ActivateInput(0, FALSE);
        *index = set->len() - 1;
        if (object->m_LastTick != tick)
        {
            inside.Clear();
            StoreIntruders(object, set, index, tick);
            beh->ActivateOutput(0, TRUE);
            return CKBR_OK;
        }
    }
    if (beh->IsInputActive(1))
        beh->ActivateInput(1, FALSE);

    while (*index >= 0 && *index < set->len())
    {
        IVP_Real_Object *other = (IVP_Real_Object *)set->element_at((*index)--);
        if (!man->IsBodyInWorld(other))
            continue;
        if (!inside.Remove(other))
        {
            beh->SetOutputParameterObject(0, (CK3dEntity *)other->client_data);
            beh->ActivateOutput(1, TRUE);
            return CKBR_OK;
        }
    }
    while (inside.Size())
    {
        IVP_Real_Object *other = inside.Front();
        inside.PopFront();
        if (!man->IsBodyInWorld(other))
            continue;
        beh->SetOutputParameterObject(0, (CK3dEntity *)other->client_data);
        beh->ActivateOutput(2, TRUE);
        return CKBR_OK;
    }
    StoreIntruders(object, set, index, tick);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR PhantomEventCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    int *index = NULL;
    beh->GetLocalParameterValue(0, &index);
    switch (behcontext.CallbackMessage)
    {
    case CKM_BEHAVIORATTACH:
    case CKM_BEHAVIORLOAD:
        if (!index)
            index = new int;
        *index = -1;
        beh->SetLocalParameterValue(0, &index, sizeof(index));
        break;
    case CKM_BEHAVIORDELETE:
    case CKM_BEHAVIORDETACH:
        delete index;
        index = NULL;
        beh->SetLocalParameterValue(0, &index, sizeof(index));
        break;
    }
    return CK_OK;
}
