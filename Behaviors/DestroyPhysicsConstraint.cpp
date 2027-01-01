/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Destroy Physics Constraint
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorDestroyPhysicsConstraintDecl();
CKERROR CreateDestroyPhysicsConstraintProto(CKBehaviorPrototype **pproto);
int DestroyPhysicsConstraint(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorDestroyPhysicsConstraintDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Destroy Physics Constraint");
    od->SetDescription("Destroy the given physics constraint");
    od->SetCategory("Physics/Destruction");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x119B5AED, 0x5C56662C));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateDestroyPhysicsConstraintProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateDestroyPhysicsConstraintProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Destroy Physics Constraint");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Constraint", CKGUID(0x7C3440F1, 0x6BCC2467));

    proto->DeclareSetting("Update Constraint Parameters", CKPGUID_BOOL, "TRUE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(DestroyPhysicsConstraint);

    *pproto = proto;
    return CK_OK;
}

int DestroyPhysicsConstraint(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    IVP_Controller *controller = man->ReleaseController(beh);
    if (!controller)
        return CKBR_OWNERERROR;
    delete controller;

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
