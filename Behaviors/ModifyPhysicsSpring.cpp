/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Modify Physics Spring
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "ivp_controller_stiff_spring.hxx"
#include "ivp_actuator.hxx"
#define SPRING_HANDLE 0
#define LENGTH 1
#define SPRING_CONSTANT 2
#define LINEAR_DAMPENING 3
#define GLOBAL_DAMPENING 4

template <class T> static void ModifyPhysicsSpring(T *s, CKBehavior *beh)
{

    float length = 1.0f;
    beh->GetInputParameterValue(LENGTH, &length);

    float springConstant = 0.002f;
    beh->GetInputParameterValue(SPRING_CONSTANT, &springConstant);

    float linearDampening = 0.1f;
    beh->GetInputParameterValue(LINEAR_DAMPENING, &linearDampening);

    s->set_len(length);
    s->set_constant(springConstant);
    s->set_damp(linearDampening);
}

CKObjectDeclaration *FillBehaviorModifyPhysicsSpringDecl();
CKERROR CreateModifyPhysicsSpringProto(CKBehaviorPrototype **pproto);
int ModifyPhysicsSpring(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorModifyPhysicsSpringDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Modify Physics Spring");
    od->SetDescription("Change dynamically the properties of the given physics spring");
    od->SetCategory("Physics/Modification");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x4FDE04BA, 0x0D32133D));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateModifyPhysicsSpringProto);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    return od;
}

CKERROR CreateModifyPhysicsSpringProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Modify Physics Spring");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Spring", CKGUID(0x51DE00D5, 0x2FD06A67));
    proto->DeclareInParameter("Length", CKPGUID_FLOAT, "1");
    proto->DeclareInParameter("Constant", CKPGUID_FLOAT, "0.002");
    proto->DeclareInParameter("Linear Dampening", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Global Dampening", CKPGUID_FLOAT, "0.1");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ModifyPhysicsSpring);

    *pproto = proto;
    return CK_OK;
}

int ModifyPhysicsSpring(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    int springHandle = 0;
    beh->GetInputParameterValue(SPRING_HANDLE, &springHandle);

    float globalDampening = 0.1f;
    beh->GetInputParameterValue(GLOBAL_DAMPENING, &globalDampening);

    PhysicsLinkTable::Iterator it = man->m_Links.Find(springHandle);
    if (it != man->m_Links.End() && (*it).kind == PHYSICS_SPRING)
    {
        PhysicsLink &l = *it;

        if (l.stiff)
            ModifyPhysicsSpring((IVP_Controller_Stiff_Spring *)(l.ptr), beh);
        else
        {
            IVP_Actuator_Spring *s = (IVP_Actuator_Spring *)(l.ptr);
            ModifyPhysicsSpring(s, beh);
            s->set_rel_pos_damp(globalDampening);
        }
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
