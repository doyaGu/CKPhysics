/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Physicalize
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"

CKObjectDeclaration *FillBehaviorPhysicalizeDecl();
CKERROR CreatePhysicalizeProto(CKBehaviorPrototype **pproto);
int Physicalize(const CKBehaviorContext &behcontext);
CKERROR PhysicalizeCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicalizeDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Physicalize");
    od->SetDescription("Makes an object part of the physics world");
    od->SetCategory("Physics/Creation");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x210657D4, 0x52BE1084));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreatePhysicalizeProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreatePhysicalizeProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Physicalize");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Fixed", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Friction", CKPGUID_FLOAT, "0.7");
    proto->DeclareInParameter("Elasticity", CKPGUID_FLOAT, "0.4");
    proto->DeclareInParameter("Mass", CKPGUID_FLOAT, "1.0");
    proto->DeclareInParameter("Collision Group", CKPGUID_STRING);
    proto->DeclareInParameter("Start Frozen", CKPGUID_BOOL, "FALSE");
    proto->DeclareInParameter("Enable Collision", CKPGUID_BOOL, "TRUE");
    proto->DeclareInParameter("Shift Mass Center", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Linear Speed Dampening", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Rot Speed Dampening", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Surface Name", CKGUID(0x23475F59, 0x1CF5559B));
    proto->DeclareInParameter("Convex", CKPGUID_MESH);

    proto->DeclareSetting("Convex Count", CKPGUID_INT, "1");
    proto->DeclareSetting("Concave Count", CKPGUID_INT, "0");
    proto->DeclareSetting("Physicallize Options", CKGUID(0x63AF548A, 0x54C16065), "Auto Mass Center,Use Convex Hull");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(Physicalize);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS));
    proto->SetBehaviorCallbackFct(PhysicalizeCallBack);

    *pproto = proto;
    return CK_OK;
}

#define FIXED 0
#define FRICTION 1
#define ELASTICITY 2
#define MASS 3
#define COLLISION_GROUP 4
#define START_FROZEN 5
#define ENABLE_COLLISION 6
#define SHIFT_MASS_CENTER 7
#define LINEAR_SPEED_DAMPENING 8
#define ROT_SPEED_DAMPENING 9
#define COLLISION_SURFACE 10
#define CONVEX 11

int Physicalize(const CKBehaviorContext &behcontext)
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

    int convexCount = 1;
    beh->GetLocalParameterValue(0, &convexCount);

    int concaveCount = 0;
    beh->GetLocalParameterValue(1, &concaveCount);

    int options = 10;
    beh->GetLocalParameterValue(2, &options);

    VxVector shiftMassCenter = VxVector(0, 0, 0);
    if (!(options & 2))
        beh->GetInputParameterValue(SHIFT_MASS_CENTER, &shiftMassCenter);

    float friction = 0.4f;
    beh->GetInputParameterValue(FRICTION, &friction);

    float elasticity = 0.5f;
    beh->GetInputParameterValue(ELASTICITY, &elasticity);

    CKBOOL fixed = FALSE;
    beh->GetInputParameterValue(FIXED, &fixed);

    float mass = 1.0f;
    beh->GetInputParameterValue(MASS, &mass);

    CKBOOL startFrozen = FALSE;
    beh->GetInputParameterValue(START_FROZEN, &startFrozen);

    CKBOOL enableCollision = TRUE;
    beh->GetInputParameterValue(ENABLE_COLLISION, &enableCollision);

    float linearDampening = 0.1f;
    beh->GetInputParameterValue(LINEAR_SPEED_DAMPENING, &linearDampening);

    float rotDampening = 0.1f;
    beh->GetInputParameterValue(ROT_SPEED_DAMPENING, &rotDampening);

    if (convexCount < 0 || concaveCount < 0 || convexCount > 65535 || concaveCount > 65535)
        return CKBR_GENERICERROR;

    int index = CONVEX;
    XArray<CKMesh *> convex, concave;
    convex.Resize(convexCount);
    concave.Resize(concaveCount);
    for (int i = 0; i < convexCount; ++i)
        convex[i] = (CKMesh *)beh->GetInputParameterObject(index++);

    float radius = 1.0f;
    if (options & 1)
    {
        beh->GetInputParameterValue(index++, &radius);
        if (radius <= 0.0f)
            radius = 1.0f;
    }

    for (int i = 0; i < concaveCount; ++i)
        concave[i] = (CKMesh *)beh->GetInputParameterObject(index++);
    if (options & 8)
        concaveCount = -concaveCount;

    CKSTRING surface = (CKSTRING)beh->GetInputParameterReadDataPtr(COLLISION_SURFACE);
    CKSTRING group = (CKSTRING)beh->GetInputParameterReadDataPtr(COLLISION_GROUP);
    VxVector rotation(rotDampening, rotDampening, rotDampening);
    IVP_Material_Simple *material = new IVP_Material_Simple(friction, elasticity);
    if (man->CreatePhysicsObjectOnParameters(ent, convexCount, convex.Begin(), options & 1, concaveCount,
                                             concave.Begin(), radius, surface, (options & 2) ? NULL : &shiftMassCenter,
                                             fixed, material, mass, group, startFrozen, enableCollision,
                                             linearDampening, rotation, VxVector(1, 1, 1), options & 4) != CK_OK)
    {
        delete material;
        context->OutputToConsoleEx("Can't Physicallize %s, try to use another topology", ent->GetName());
    }

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}

static void RemoveInputParameters(CKBehavior *beh, int count)
{
    while (beh->GetInputParameterCount() > count)
        CKDestroyObject(beh->RemoveInputParameter(beh->GetInputParameterCount() - 1));
}

static void SetInputParameter(CKBehavior *beh, int i, CKSTRING name, CKGUID guid)
{
    if (i >= beh->GetInputParameterCount())
        beh->CreateInputParameter(name, guid);
    else if (CKParameterIn *p = beh->GetInputParameter(i))
        p->SetGUID(guid, TRUE, name);
}

CKERROR PhysicalizeCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;

    if (!beh || !beh->GetOwner())
        return CKBR_OWNERERROR;

    if (behcontext.CallbackMessage == CKM_BEHAVIORATTACH)
    {
        if (beh->GetOwner()->GetClassID() != CKCID_3DOBJECT)
            return CK_OK;
        CK3dEntity *entity = (CK3dEntity *)beh->GetOwner();
        CKMesh *mesh = entity ? entity->GetCurrentMesh() : NULL;
        if (mesh && mesh->GetName() && beh->GetInputParameterCount() > CONVEX &&
            beh->GetInputParameter(CONVEX)->GetGUID() == CKPGUID_MESH)
        {
            CKParameter *s = beh->GetInputParameter(COLLISION_SURFACE)->GetRealSource();
            CKParameter *m = beh->GetInputParameter(CONVEX)->GetRealSource();
            CK_ID id = mesh->GetID();
            if (!m)
                return CK_OK;
            if (m->GetType())
                m->SetValue(&id, sizeof(id));
            XString name(mesh->GetName());
            name += "_Surface";
            if (s)
                s->SetValue(name.CStr(), int(strlen(name.CStr())) + 1);
        }
        return CK_OK;
    }

    if (behcontext.CallbackMessage != CKM_BEHAVIORSETTINGSEDITED)
        return CK_OK;
    int options = 10;
    beh->GetLocalParameterValue(2, &options);
    int n = CONVEX;
    for (int j = 0; j < 2; ++j)
    {
        int count = 1 - j;
        beh->GetLocalParameterValue(j, &count);
        if (count < 0 || count > 65535)
            return CKERR_INVALIDPARAMETER;
        for (int i = 0; i < count; ++i)
        {
            char name[48];
            snprintf(name, sizeof(name), "%s %d", j ? "Concave" : "Convex", i + 1);
            SetInputParameter(beh, n++, name, CKPGUID_MESH);
        }
    }
    if (options & 1)
        SetInputParameter(beh, n++, "Ball Radius", CKPGUID_FLOAT);
    RemoveInputParameters(beh, n);

    return CK_OK;
}
