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

    PhysicsObject *object = man->GetPhysicsObject(ent, TRUE);
    if (!object)
        return CKBR_OWNERERROR;

    IVP_Real_Object *obj = object->m_RealObject;
    IVP_Material_Simple *mat = (IVP_Material_Simple *)object->m_Material;
    int changeMask = 63;
    beh->GetLocalParameterValue(0, &changeMask);

    if (changeMask & 1)
    {
        CKBOOL fixed = FALSE;
        beh->GetInputParameterValue(FIXED, &fixed);
        obj->change_unmovable_flag(fixed ? IVP_TRUE : IVP_FALSE);
    }
    if (changeMask & 2)
    {
        float friction = 0.4f;
        beh->GetInputParameterValue(FRICTION, &friction);
        mat->friction_value = friction;
    }
    if (changeMask & 4)
    {
        float elasticity = 0.5f;
        beh->GetInputParameterValue(ELASTICITY, &elasticity);
        mat->elasticity = elasticity;
    }
    if (changeMask & 8)
    {
        float mass = 1.0f;
        beh->GetInputParameterValue(MASS, &mass);
        obj->change_mass(mass);
    }
    if (changeMask & 16)
    {
        char *group = (char *)beh->GetInputParameterReadDataPtr(COLLISION_GROUP);
        if (!group || strlen(group) < IVP_NO_COLL_GROUP_STRING_LEN)
            obj->change_nocoll_group_ident(group);
        else if (strlen(group) == IVP_NO_COLL_GROUP_STRING_LEN)
            memcpy(obj->nocoll_group_ident, group, IVP_NO_COLL_GROUP_STRING_LEN);
    }
    if (changeMask & 32)
    {
        CKBOOL enable = FALSE;
        beh->GetInputParameterValue(ENABLE_XFRICTION, &enable);
        mat->second_friction_x_enabled = enable ? IVP_TRUE : IVP_FALSE;
    }
    if (changeMask & 64)
    {
        float friction = 0.0f;
        beh->GetInputParameterValue(X_FRICTION, &friction);
        mat->second_friction_x = friction;
    }
    if (changeMask & (2 | 4 | 32 | 64))
        obj->recompile_material_changed();
    if (changeMask & (8 | 16))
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

    for (int i = 0; i < beh->GetInputParameterCount(); ++i)
        if (CKParameterIn *p = beh->GetInputParameter(i))
            p->Enable((changeMask & (1 << i)) != 0);

    return CK_OK;
}
