/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Get Physics Properties
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorGetPhysicsPropertiesDecl();
CKERROR CreateGetPhysicsPropertiesProto(CKBehaviorPrototype **pproto);
int GetPhysicsProperties(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorGetPhysicsPropertiesDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Get Physics Properties");
    od->SetDescription("Get dynamic properties of the physicallized object");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x19C263A9, 0x60D524CD));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateGetPhysicsPropertiesProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateGetPhysicsPropertiesProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Get Physics Properties");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareOutParameter("Fixed", CKPGUID_BOOL);
    proto->DeclareOutParameter("Friction", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Elasticity", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Mass", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Collision Group", CKPGUID_STRING);
    proto->DeclareOutParameter("Mass Center", CKPGUID_VECTOR);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(GetPhysicsProperties);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

int GetPhysicsProperties(const CKBehaviorContext &behcontext)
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

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();
    IVP_Material_Simple *mat = (IVP_Material_Simple *)(obj->l_default_material);

    CKBOOL fixed = int(core->physical_unmoveable);
    beh->SetOutputParameterValue(0, &fixed);
    float friction = float(mat->get_friction_factor());
    beh->SetOutputParameterValue(1, &friction);
    float elasticity = float(mat->get_elasticity());
    beh->SetOutputParameterValue(2, &elasticity);
    float mass = float(core->get_mass());
    beh->SetOutputParameterValue(3, &mass);
    beh->SetOutputParameterValue(4, obj->nocoll_group_ident, int(strlen(obj->nocoll_group_ident)) + 1);
    VxVector center, worldCenter = PhysicsVector(core->m_world_f_core_last_psi.vv);
    ent->InverseTransform(&center, &worldCenter);
    beh->SetOutputParameterValue(5, &center);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
