/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Is Inside Phantom
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorIsInsidePhantomDecl();
CKERROR CreateIsInsidePhantomProto(CKBehaviorPrototype **pproto);
int IsInsidePhantom(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorIsInsidePhantomDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Is Inside Phantom");
    od->SetDescription("TRUE if Object is inside Phantom");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x70B950B6, 0x5025770E));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateIsInsidePhantomProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateIsInsidePhantomProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Is Inside Phantom");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("True");
    proto->DeclareOutput("False");

    proto->DeclareInParameter("Object", CKPGUID_3DENTITY);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(IsInsidePhantom);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define OBJECT 0

int IsInsidePhantom(const CKBehaviorContext &behcontext)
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

    IVP_Real_Object *other = man->GetBody((CK3dEntity *)beh->GetInputParameterObject(OBJECT));

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(set && other && set->find_element(other) ? 0 : 1, TRUE);
    return CKBR_OK;
}
