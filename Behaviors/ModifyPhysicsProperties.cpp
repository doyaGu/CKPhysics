/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Modify Physics Properties
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorModifyPhysicsPropertiesDecl();
CKERROR CreateModifyPhysicsPropertiesProto(CKBehaviorPrototype **pproto);
int ModifyPhysicsProperties(const CKBehaviorContext &behcontext);
CKERROR ModifyPhysicsPropertiesCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorModifyPhysicsPropertiesDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Modify Physics Properties");
    od->SetDescription("Change dynamic properties of the physicallized object");
    od->SetCategory("Physics/Modification");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x5C5F42AA, 0x13264894));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateModifyPhysicsPropertiesProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateModifyPhysicsPropertiesProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Modify Physics Properties");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Fixed", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Friction", CKPGUID_FLOAT, "0.7");
    proto->DeclareInParameter("Elasticity", CKPGUID_FLOAT, "0.4");
    proto->DeclareInParameter("Mass", CKPGUID_FLOAT, "1.0");
    proto->DeclareInParameter("Collision Group", CKPGUID_STRING);
    proto->DeclareInParameter("Enable Diff X Friction", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Different X Friction", CKPGUID_FLOAT, "0.0");

    proto->DeclareSetting(
        "Just Change", CKGUID(0x10CC773A, 0x7F6B2523),
        "Fixed,Friction,Elasticity,Mass,Collision_Group,Enable Different X Friction,Different X Friction");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ModifyPhysicsProperties);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));
    proto->SetBehaviorCallbackFct(ModifyPhysicsPropertiesCallBack);

    *pproto = proto;
    return CK_OK;
}

#define FIXED 0
#define FRICTION 1
#define ELASTICITY 2
#define MASS 3
#define COLLISION_GROUP 4
#define ENABLE_XFRICTION 5
#define X_FRICTION 6

int ModifyPhysicsProperties(const CKBehaviorContext &behcontext)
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

    int changeMask = 127;
    beh->GetLocalParameterValue(0, &changeMask);

    CKBOOL fixed = FALSE;
    beh->GetInputParameterValue(FIXED, &fixed);

    float friction = 0.7f;
    beh->GetInputParameterValue(FRICTION, &friction);

    float elasticity = 0.4f;
    beh->GetInputParameterValue(ELASTICITY, &elasticity);

    float mass = 1.0f;
    beh->GetInputParameterValue(MASS, &mass);

    CKBOOL enableXFriction = FALSE;
    beh->GetInputParameterValue(ENABLE_XFRICTION, &enableXFriction);

    float xFriction = 0.0f;
    beh->GetInputParameterValue(X_FRICTION, &xFriction);

    IVP_Real_Object *obj = man->GetBody(ent);
    if (!obj)
        return CKBR_OK;
    IVP_Core *core = obj->get_core();
    IVP_Material_Simple *mat = (IVP_Material_Simple *)(obj->l_default_material);

    int mask = changeMask;
    if (mask & 1)
        obj->change_unmovable_flag(fixed ? IVP_TRUE : IVP_FALSE);
    if (mask & 2)
        mat->friction_value = friction;
    if (mask & 4)
        mat->elasticity = elasticity;
    if (mask & 8)
        obj->change_mass(mass);
    if (mask & 16)
    {
        char *group = (char *)(beh->GetInputParameterReadDataPtr(COLLISION_GROUP));
        if (group && strlen(group) < IVP_NO_COLL_GROUP_STRING_LEN)
            obj->change_nocoll_group_ident(group);
    }
    if (mask & 32)
        mat->second_friction_x_enabled = enableXFriction ? IVP_TRUE : IVP_FALSE;
    if (mask & 64)
        mat->second_friction_x = xFriction;
    if (mask & 102)
        obj->recompile_material_changed();

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR ModifyPhysicsPropertiesCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int changeMask = 127;
    beh->GetLocalParameterValue(0, &changeMask);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORLOAD)
        return CK_OK;

    for (int i = 0; i < 7; ++i)
        if (CKParameterIn *p = beh->GetInputParameter(i))
            p->Enable((changeMask & (1 << i)) != 0);

    return CK_OK;
}
