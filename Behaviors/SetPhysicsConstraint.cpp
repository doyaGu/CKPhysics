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
#define FORCE_FACTOR 5
#define DAMP_FACTOR 6

int SetPhysicsConstraint(const CKBehaviorContext &behcontext)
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

    float forceFactor = 1.0f;
    beh->GetInputParameterValue(FORCE_FACTOR, &forceFactor);

    float dampFactor = 1.0f;
    beh->GetInputParameterValue(DAMP_FACTOR, &dampFactor);

    IVP_Real_Object *o = man->GetBody(ent);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;
    PhysicsLink link = {PHYSICS_CONSTRAINT, 0, ent->GetID(), 0, NULL, false, VxVector(0, 0, 0), VxVector(0, 0, 0)};
    CK3dEntity *other = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
    IVP_Real_Object *second = man->GetBody(other);
    if (!second || second == o)
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    link.second = other->GetID();
    IVP_Template_Constraint t;
    t.set_fixed(o, second);
    for (int j = 1; j <= 2; ++j)
    {
        VxBbox *box = (VxBbox *)(beh->GetInputParameterReadDataPtr(j));
        if (!box)
            continue;
        for (int i = 0; i < 3; ++i)
        {
            IVP_COORDINATE_INDEX axis = static_cast<IVP_COORDINATE_INDEX>(i);
            float lo = box->Min[i], hi = box->Max[i];
            if (lo > hi)
            {
                if (j == 1)
                    t.free_translation_axis(axis);
                else
                    t.free_rotation_axis(axis);
            }
            else if (lo < hi)
            {
                if (j == 1)
                    t.limit_translation_axis(axis, lo, hi);
                else
                    t.limit_rotation_axis(axis, lo, hi);
            }
        }
    }
    t.force_factor = forceFactor;
    t.damp_factor = dampFactor;
    link.ptr = man->CreateConstraint(&t);

    if (beh->GetOutputParameterCount())
        link.output = beh->GetOutputParameter(0)->GetID();
    if (link.ptr)
        man->m_Links[++man->m_Serial] = link;
    if (link.output)
    {
        int handle = link.ptr ? man->m_Serial : 0;
        beh->SetOutputParameterValue(0, &handle);
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

CKERROR SetPhysicsConstraintCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    int retrieveHandle = 0;
    beh->GetLocalParameterValue(0, &retrieveHandle);

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED && behcontext.CallbackMessage != CKM_BEHAVIORATTACH)
        return CK_OK;
    if (retrieveHandle)
    {
        if (!beh->GetOutputParameterCount())
            beh->CreateOutputParameter("Constraint", PhysicsConstraintGuid());
    }
    else if (beh->GetOutputParameterCount())
        CKDestroyObject(beh->RemoveOutputParameter(0));
    return CK_OK;
}
