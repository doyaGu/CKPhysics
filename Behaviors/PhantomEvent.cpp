/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Phantom Event
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
static CK_ID PhysicsObjectID(IVP_Real_Object *o)
{
    CK3dEntity *e = (CK3dEntity *)(o->client_data);
    return e ? e->GetID() : 0;
}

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

int PhantomEvent(const CKBehaviorContext &behcontext)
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

    IVP_Real_Object *o = man->GetBody(ent);
    IVP_Controller_Phantom *ph = o ? o->get_controller_phantom() : NULL;
    IVP_U_Set_Active<IVP_Real_Object> *set = ph ? ph->get_intruding_objects() : NULL;
    PhysicsCursor &c = man->m_Cursors[beh->GetID()];
    if (beh->IsInputActive(0))
    {
        c.events.Clear();
        c.index = 0;
        XArray<CK_ID> now;
        if (set)
        {
            IVP_U_Set_Enumerator<IVP_Real_Object> it(set);
            while (IVP_Real_Object *obj = it.get_next_element(set))
                if (PhysicsObjectID(obj))
                    now.PushBack(PhysicsObjectID(obj));
        }
        for (int i = 0; i < now.Size(); ++i)
            if (c.inside.Find(now[i]) == c.inside.End())
                c.events.PushBack(PhysicsPhantomEvent(now[i], 1));
        for (int j = 0; j < c.inside.Size(); ++j)
            if (now.Find(c.inside[j]) == now.End())
                c.events.PushBack(PhysicsPhantomEvent(c.inside[j], 2));
        c.inside = now;
    }
    if (c.index >= c.events.Size())
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateInput(1, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    PhysicsPhantomEvent entry = c.events[c.index++];
    beh->SetOutputParameterObject(0, behcontext.Context->GetObject(entry.object));

    beh->ActivateInput(0, FALSE);
    beh->ActivateInput(1, FALSE);
    beh->ActivateOutput(entry.output, TRUE);
    return CKBR_OK;
}

CKERROR PhantomEventCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    if (behcontext.CallbackMessage == CKM_BEHAVIORRESET || behcontext.CallbackMessage == CKM_BEHAVIORDETACH)
    {
        CKPhysicsManager *man = CKPhysicsManager::GetManager(behcontext.Context);
        if (man)
            man->m_Cursors.Remove(beh->GetID());
    }
    return CK_OK;
}
