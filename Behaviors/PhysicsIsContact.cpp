/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physics Is Contact
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorPhysicsIsContactDecl();
CKERROR CreatePhysicsIsContactProto(CKBehaviorPrototype **pproto);
int PhysicsIsContact(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsIsContactDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physics Is Contact");
    od->SetDescription("TRUE if Object 1 is in contact with Object 2");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x469200FE, 0x63BC7EF0));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicsIsContactProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreatePhysicsIsContactProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physics Is Contact");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("True");
    proto->DeclareOutput("False");

    proto->DeclareInParameter("Object 2", CKPGUID_3DENTITY);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsIsContact);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define OBJECT2 0

int PhysicsIsContact(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    beh->ActivateInput(0, FALSE);
    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    PhysicsObject *object = man->GetPhysicsObject(ent);
    CKBOOL yes = object && object->m_Contacts.Size();
    if (yes)
    {
        CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
        if (other)
        {
            IVP_Real_Object *body = man->GetBody(other);
            yes = body && object->m_Contacts.IsHere(body);
        }
    }
    beh->ActivateOutput(yes ? 0 : 1, TRUE);
    return CKBR_OK;
}
