/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Set Physics Constraint
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorSetPhysicsConstraintDecl();
CKERROR CreateSetPhysicsConstraintProto(CKBehaviorPrototype **pproto);
int SetPhysicsConstraint(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsConstraintCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsConstraintDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Constraint");
    od->SetDescription("Sets a generic physics constraint between two physics objects.");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x7D540A69, 0x2AE25A0D));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateSetPhysicsConstraintProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateSetPhysicsConstraintProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Constraint");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Translation Freedoms", CKPGUID_BOX);
    proto->DeclareInParameter("Rotation Freedoms", CKPGUID_BOX);
    proto->DeclareInParameter("Primary Referential", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Secondary Referential", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Force Factor", CKPGUID_FLOAT, "1.0");
    proto->DeclareInParameter("Damp Factor", CKPGUID_FLOAT, "1.0");

    proto->DeclareSetting("Retrieve Constraint", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsConstraint);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDOUTPUTPARAMS));
    proto->SetBehaviorCallbackFct(SetPhysicsConstraintCallBack);

    *pproto = proto;
    return CK_OK;
}

#define OBJECT2 0
#define TRANSLATION_FREEDOMS 1
#define ROTATION_FREEDOMS 2
#define PRIMARY_REFERENTIAL 3
#define SECONDARY_REFERENTIAL 4
#define FORCE_FACTOR 5
#define DAMP_FACTOR 6

static void SetConstraintAxes(IVP_U_Matrix3 &axes, const VxVector &dir, const VxVector &up, const VxVector &right)
{
    for (int i = 0; i < 3; ++i)
    {
        axes.set_elem(i, 0, right[i]);
        axes.set_elem(i, 1, up[i]);
        axes.set_elem(i, 2, dir[i]);
    }
}

int SetPhysicsConstraint(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    man->EnsureEnvironment();
    if (!man->GetEnvironment())
        return CKBR_GENERICERROR;

    CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
    IVP_Real_Object *o = man->GetBody(ent, FALSE, TRUE);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;
    CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
    IVP_Real_Object *second = man->GetBody(other, FALSE, TRUE);
    if (!second)
        return CKBR_ACTIVATENEXTFRAME;

    PhysicsLink link = {PHYSICS_CONSTRAINT, ent ? ent->GetID() : 0, other ? other->GetID() : 0, NULL, false,
                        VxVector(0, 0, 0), VxVector(0, 0, 0)};

    VxBbox translation, rotation;
    translation.Min.Set(0, 0, 0);
    translation.Max.Set(0, 0, 0);
    rotation = translation;
    beh->GetInputParameterValue(TRANSLATION_FREEDOMS, &translation);
    beh->GetInputParameterValue(ROTATION_FREEDOMS, &rotation);
    CK3dEntity *primary = (CK3dEntity *)beh->GetInputParameterObject(PRIMARY_REFERENTIAL);
    CK3dEntity *secondary = (CK3dEntity *)beh->GetInputParameterObject(SECONDARY_REFERENTIAL);

    IVP_Template_Constraint t;
    t.objectR = o;
    t.objectA = second;
    if (primary)
    {
        VxVector position, dir, up, right;
        primary->GetPosition(&position, ent);
        PhysicsObject *object = man->GetPhysicsObject(ent);
        if (object)
            for (int i = 0; i < 3; ++i)
                position[i] *= object->m_WorldScale[i];
        t.mm_Ros_f_Rfs.vv.set(position.x, position.y, position.z);
        primary->GetOrientation(&dir, &up, &right, ent);
        SetConstraintAxes(t.mm_Ros_f_Rfs, dir, up, right);
        t.m_Ros_f_Rfs = &t.mm_Ros_f_Rfs;
        if (secondary)
        {
            secondary->GetOrientation(&dir, &up, &right, ent);
            SetConstraintAxes(t.mm_Ros_f_Rrs, dir, up, right);
            t.m_Ros_f_Rrs = &t.mm_Ros_f_Rrs;
        }
    }
    for (int i = 0; i < 6; ++i)
    {
        const VxBbox &bounds = i < 3 ? translation : rotation;
        float left = bounds.Min[i % 3], right = bounds.Max[i % 3];
        if (left == right)
            t.axis_type[i] = IVP_CONSTRAINT_AXIS_FIXED;
        else if (left < right)
        {
            t.axis_type[i] = IVP_CONSTRAINT_AXIS_LIMITED;
            t.borderleft_Rfs[i] = left;
            t.borderright_Rfs[i] = right;
        }
        else
            t.axis_type[i] = IVP_CONSTRAINT_AXIS_FREE;
    }
    t.limited_axis_stiffness = 1.0f;
    t.force_factor = 1.0f;
    t.damp_factor = 1.0f;
    beh->GetInputParameterValue(FORCE_FACTOR, &t.force_factor);
    beh->GetInputParameterValue(DAMP_FACTOR, &t.damp_factor);
    link.ptr = man->CreateConstraint(&t);

    man->StoreLink(beh, link);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsConstraintCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage != CKM_BEHAVIORATTACH && behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;
    return CKPhysicsManager::RetrieveLink(behcontext.Behavior, 0);
}
