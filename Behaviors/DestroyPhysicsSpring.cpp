/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Destroy Physics Spring
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorDestroyPhysicsSpringDecl();
CKERROR CreateDestroyPhysicsSpringProto(CKBehaviorPrototype **pproto);
int DestroyPhysicsSpring(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorDestroyPhysicsSpringDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Destroy Physics Spring");
    od->SetDescription("Destroy the given physics spring");
    od->SetCategory("Physics/Destruction");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x02B43613, 0x69EC5545));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateDestroyPhysicsSpringProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateDestroyPhysicsSpringProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Destroy Physics Spring");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Spring", CKGUID(0x51DE00D5, 0x2FD06A67));

    proto->DeclareSetting("Update Spring Parameters", CKPGUID_BOOL, "TRUE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(DestroyPhysicsSpring);

    *pproto = proto;
    return CK_OK;
}

int DestroyPhysicsSpring(const CKBehaviorContext &behcontext)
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
