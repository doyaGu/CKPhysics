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
#ifdef _WIN32
#include <windows.h>
#endif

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

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
    PhysicsObject *object = man->GetPhysicsObject(ent, TRUE);
    if (!object)
        return CKBR_OWNERERROR;
    IVP_Real_Object *obj = object->m_RealObject;
    IVP_Core *core = obj->get_core();
    IVP_Material_Simple *mat = (IVP_Material_Simple *)object->m_Material;

    CKBOOL fixed = IVP_MTIS_IS_STATIC(obj->get_movement_state()) != 0;
    beh->SetOutputParameterValue(0, &fixed);
    float friction = float(mat->friction_value);
    beh->SetOutputParameterValue(1, &friction);
    float elasticity = float(mat->elasticity);
    beh->SetOutputParameterValue(2, &elasticity);
    float mass = float(core->get_mass());
    beh->SetOutputParameterValue(3, &mass);
    const char *group = obj->nocoll_group_ident;
    char name[IVP_NO_COLL_GROUP_STRING_LEN + 1];
    if (!memchr(group, 0, IVP_NO_COLL_GROUP_STRING_LEN))
    {
        memcpy(name, group, IVP_NO_COLL_GROUP_STRING_LEN);
        name[IVP_NO_COLL_GROUP_STRING_LEN] = 0;
        group = name;
    }
    beh->SetOutputParameterValue(4, group, int(strlen(group)) + 1);

    IVP_U_Float_Point massCenter;
    if (!object->m_SurfaceManager)
    {
#ifdef _WIN32
        const ULONG_PTR args[] = {0, 0};
        RaiseException(EXCEPTION_ACCESS_VIOLATION, 0, 2, args);
#endif
        return CKBR_OWNERERROR;
    }
    object->m_SurfaceManager->get_mass_center(&massCenter);
    VxVector center = PhysicsVector(massCenter);
    for (int i = 0; i < 3; ++i)
        center[i] /= object->m_WorldScale[i];
    beh->SetOutputParameterValue(5, &center);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
