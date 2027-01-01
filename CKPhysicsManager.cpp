// IVP geometry and material support adapted from physics_RT/CKIpionManager (Apache-2.0).
// Modified for the Virtools Physics manager.
#include "CKPhysicsManager.h"
#include "Convert.h"
#include "PhysicsRayCar.h"
#include "PhysicsVehicle.h"
#include "ivp_anchor.hxx"
#include "ivp_core.hxx"
#include "VxMemory.h"
#include "ivp_compact_surface.hxx"
#include "ivp_compact_ledge.hxx"
#include "ivp_actuator.hxx"
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "CKTimeManager.h"
#include "CKMesh.h"
#include "CK3dEntity.h"
#include "CKParameterOut.h"
#include "VxMatrix.h"
#include "VxWindowFunctions.h"

#include "ivp_performancecounter.hxx"
#include "ivp_surman_polygon.hxx"
#include "ivu_fpu.hxx"

#include <float.h>

static CKERROR CreatePhysicsParameter(CKParameter *param)
{
    CKPhysicsManager *man = CKPhysicsManager::GetManager(param->GetCKContext());
    if (man)
        man->m_Parameters.PushBack(param);
    return CK_OK;
}

static void DeletePhysicsParameter(CKParameter *param)
{
    CKPhysicsManager *man = CKPhysicsManager::GetManager(param->GetCKContext());
    if (!man)
        return;
    for (int i = 0; i < man->m_Parameters.Size(); ++i)
        if (man->m_Parameters[i] == param)
        {
            man->m_Parameters.RemoveAt(i);
            break;
        }
}

static void SaveLoadPhysicsParameter(CKParameter *, CKStateChunk **chunk, CKBOOL load)
{
    if (!load && chunk)
        *chunk = NULL;
}

static int PhysicsSurfaceString(CKParameter *p, char *s, CKBOOL read)
{
    if (!p)
        return 0;
    if (read)
    {
        if (s)
            p->SetValue(s, int(strlen(s)) + 1);
        return 0;
    }
    if (s)
        p->GetValue(s, FALSE);
    return p->GetDataSize();
}

CKPhysicsManager::CKPhysicsManager(CKContext *context)
    : CKBaseManager(context, PHYSICS_MANAGER_GUID, "Physics Manager")
{
    ivp_set_fpu_control_word_callbacks(VxGetFPUControlWord, VxSetFPUControlWord);
    m_Listener = NULL;
    m_Environment = NULL;
    m_ObjectType = -1;
    m_RayMaterial = -1;
    m_DefaultMaterial = NULL;
    m_DebugMaterial = CK_ID(-1);
    m_CollectDebug = TRUE;
    m_Debug = 0;
    m_FPUControlWord = 0;
    m_DeltaTime = 0.0f;
    m_PhysicsDeltaTime = 0.0f;
    m_PhysicsTimeFactor = 0.001f;
    context->RegisterNewManager(this);

    CKParameterManager *pm = context->GetParameterManager();
    CKParameterTypeDesc desc;
    desc.TypeName = "Physics Surface";
    desc.Guid = CKGUID(0x23475F59, 0x1CF5559B);
    desc.DerivedFrom = CKPGUID_STRING;
    desc.DefaultSize = 64;
    desc.StringFunction = PhysicsSurfaceString;
    pm->RegisterParameterType(&desc);

    desc.TypeName = "Physics Spring";
    desc.Guid = PhysicsSpringGuid();
    desc.DefaultSize = sizeof(IVP_Controller *);
    desc.CreateDefaultFunction = CreatePhysicsParameter;
    desc.DeleteFunction = DeletePhysicsParameter;
    desc.SaveLoadFunction = SaveLoadPhysicsParameter;
    pm->RegisterParameterType(&desc);

    desc.TypeName = "Physics Constraint";
    desc.Guid = PhysicsConstraintGuid();
    pm->RegisterParameterType(&desc);

    desc.TypeName = "Physics Motor";
    desc.Guid = PhysicsMotorGuid();
    pm->RegisterParameterType(&desc);
}

CKPhysicsManager::~CKPhysicsManager()
{
    DestroyEnvironment();
    DeleteCollisionSurfaces(FALSE);
}

CKStateChunk *CKPhysicsManager::SaveData(CKFile *file)
{
    if (!m_CollisionSurfaces.Size())
        return NULL;

    CKStateChunk *chunk = CreateCKStateChunk(0, file);
    if (chunk)
    {
        chunk->StartWrite();
        chunk->WriteIdentifier(PHYSICS_MANAGER_GUID.d1);
        chunk->WriteInt(1);
        SaveCollisionSurfaces(chunk);
        chunk->CloseChunk();
    }
    return chunk;
}

CKERROR CKPhysicsManager::LoadData(CKStateChunk *chunk, CKFile *)
{
    if (!chunk)
        return CKERR_INVALIDPARAMETER;

    chunk->StartRead();
    if (chunk->SeekIdentifier(PHYSICS_MANAGER_GUID.d1) && chunk->ReadInt() <= 1)
        return LoadCollisionSurfaces(chunk);
    return CK_OK;
}

CKERROR CKPhysicsManager::OnCKInit()
{
    m_FPUControlWord = VxGetFPUControlWord();
    SetPhysicsPrecision();
    RegisterAttributes();
    m_PhysicsTimeFactor = 0.001f;
    m_CollectDebug = TRUE;
    m_Debug = 0;
    m_DebugMaterial = CK_ID(-1);
    return CK_OK;
}

CKERROR CKPhysicsManager::OnCKPlay()
{
    if (m_Context->IsReseted())
        m_DeltaTime = 15.0f;
    return CK_OK;
}

CKERROR CKPhysicsManager::OnCKPostReset()
{
    DestroyEnvironment();
    DeleteCollisionSurfaces(TRUE);
    m_PhysicsTimeFactor = 0.001f;

    CKAttributeManager *am = m_Context->GetAttributeManager();
    const XObjectPointerArray &objects = am->GetGlobalAttributeListPtr(m_ObjectType);
    while (objects.Size())
    {
        CKBeObject *object = (CKBeObject *)objects[0];
        if (!object->RemoveAttribute(m_ObjectType))
            break;
    }

    for (int i = 0; i < m_Parameters.Size(); ++i)
    {
        CKParameter *parameter = m_Parameters[i];
        if (!parameter)
            continue;
        void *value = parameter->GetWriteDataPtr();
        if (value)
            memset(value, 0, parameter->GetDataSize());
    }
    return CK_OK;
}

CKERROR CKPhysicsManager::PostClearAll()
{
    RegisterAttributes();
    DeleteCollisionSurfaces(FALSE);
    return CK_OK;
}

CKERROR CKPhysicsManager::OnCKEnd()
{
    DestroyEnvironment();
    DeleteCollisionSurfaces(FALSE);
    return CK_OK;
}

#if PHYSICS_STABLE_ENTITY_ORDER
static IVP_BOOL EntityIdentityLess(const void *a, const void *b)
{
    CK3dEntity *firstEntity = static_cast<CK3dEntity *>(const_cast<void *>(a));
    CK3dEntity *secondEntity = static_cast<CK3dEntity *>(const_cast<void *>(b));
    const CK_ID first = firstEntity ? firstEntity->GetID() : 0;
    const CK_ID second = secondEntity ? secondEntity->GetID() : 0;
    return first < second ? IVP_TRUE : IVP_FALSE;
}
#endif

IVP_Environment *CKPhysicsManager::GetEnvironment()
{
    if (m_Environment)
        return m_Environment;

    IVP_Application_Environment appEnv;
    appEnv.material_manager = new IVP_Material_Manager(IVP_TRUE);
    appEnv.performancecounter = new IVP_PerformanceCounter_Simple();
    appEnv.env_active_float_manager = new IVP_U_Active_Value_Manager(IVP_TRUE);

    IVP_Environment_Manager *envManager = IVP_Environment_Manager::get_environment_manager();
    m_Environment = envManager->create_environment(&appEnv, "NeMo", 0x7EFAD621);
    if (!m_Environment)
        return NULL;
#if PHYSICS_STABLE_ENTITY_ORDER
    // The native object allocator does not preserve the original relationship
    // between object identity and address. Sphere contacts must use identity.
    m_Environment->set_client_data_compare(EntityIdentityLess);
#endif

    IVP_U_Point gravity = IVP_U_Point(0.0, -9.81, 0.0);
    m_Environment->set_gravity(&gravity);
    m_Listener = new PhysicsCollisionListener(this);
    m_Environment->add_listener_collision_global(m_Listener);

    VxVector zero(0, 0, 0), one(1, 1, 1);
    m_FixedObject.m_RealObject = CreatePhysicsBall("NULL fixed object", 0, 0, NULL, 0, zero, one,
                                                  NULL, TRUE, TRUE, NULL, FALSE, NULL);
    return m_Environment;
}

static void DeleteCollisionSurface(PhysicsCollisionSurface &entry)
{
    if (entry.m_CompactSurface)
    {
        if (entry.m_Save)
            VxDeleteAligned(entry.m_CompactSurface);
        else
            ivp_free_aligned(entry.m_CompactSurface);
    }
    delete entry.m_SurfaceManager;
}

CKBOOL CKPhysicsManager::IsBodyInWorld(IVP_Real_Object *body) const
{
    if (!m_Environment || !body)
        return FALSE;
    IVP_Cluster *root = m_Environment->get_root_cluster();
    for (IVP_Object *o = root->get_first_object_of_cluster(); o; o = root->get_next_object_in_cluster(o))
        if (o == body)
            return TRUE;
    return FALSE;
}

CKBOOL CKPhysicsManager::IsSurfaceInUse(IVP_SurfaceManager *surface) const
{
    if (!m_Environment || !surface)
        return FALSE;
    IVP_Cluster *root = m_Environment->get_root_cluster();
    for (IVP_Object *o = root->get_first_object_of_cluster(); o; o = root->get_next_object_in_cluster(o))
        if (o->get_type() != IVP_CLUSTER && o->to_real()->get_surface_manager() == surface)
            return TRUE;
    return FALSE;
}

void CKPhysicsManager::RetireSurface(const PhysicsCollisionSurface &surface)
{
    if (IsSurfaceInUse(surface.m_SurfaceManager))
        m_RetiredSurfaces.PushBack(surface);
    else
    {
        PhysicsCollisionSurface entry = surface;
        DeleteCollisionSurface(entry);
    }
}

void CKPhysicsManager::CollectRetiredResources()
{
    for (int i = m_RetiredObjects.Size() - 1; i >= 0; --i)
    {
        PhysicsObject *object = m_RetiredObjects[i];
        if (!IsBodyInWorld(object->m_RealObject))
        {
            delete object->m_Material;
            delete object;
            m_RetiredObjects.RemoveAt(i);
        }
    }
    for (int i = m_RetiredSurfaces.Size() - 1; i >= 0; --i)
        if (!IsSurfaceInUse(m_RetiredSurfaces[i].m_SurfaceManager))
        {
            DeleteCollisionSurface(m_RetiredSurfaces[i]);
            m_RetiredSurfaces.RemoveAt(i);
        }
}

void CKPhysicsManager::ReleaseCarsUsing(IVP_Real_Object *body)
{
    const XObjectPointerArray &objects = m_Context->GetObjectListByType(CKCID_BEHAVIOR, FALSE);
    CK3dEntity *entity = body ? (CK3dEntity *)body->client_data : NULL;
    for (int i = 0; i < objects.Size(); ++i)
    {
        CKBehavior *beh = (CKBehavior *)objects[i];
        if (beh->GetPrototypeGuid() != CKGUID(0x1B744037, 0x7F455BFF))
            continue;
        PhysicsVehicle *car = NULL;
        beh->GetLocalParameterValue(0, &car);
        if (!car)
            continue;
        CKBOOL used = !body || car->m_Chassis == body;
        for (int wheel = 0; wheel < 4; ++wheel)
            if (car->m_Wheels[wheel] && car->m_Wheels[wheel] == entity)
                used = TRUE;
        if (!used)
            continue;
        car->Reset();
        if (!body || car->m_Chassis == body)
            car->m_Chassis = NULL;
        for (int wheel = 0; wheel < 4; ++wheel)
            if (!body || car->m_Wheels[wheel] == entity)
                car->m_Wheels[wheel] = NULL;
    }
}

void CKPhysicsManager::DestroyEnvironment()
{
    m_RayCars.Clear();
    m_Springs.Clear();
    if (m_Environment)
    {
        ReleaseCarsUsing(NULL);
        m_Environment->remove_listener_collision_global(m_Listener);
        delete m_Listener;
        m_Listener = NULL;
        delete m_Environment;
        m_Environment = NULL;
        m_FixedObject.m_RealObject = NULL;
    }
    for (int i = 0; i < m_LiquidSurfaces.Size(); ++i)
        delete m_LiquidSurfaces[i];
    m_LiquidSurfaces.Clear();
    CollectRetiredResources();
    if (m_DefaultMaterial)
    {
        CKDestroyObject(m_DefaultMaterial);
        m_DefaultMaterial = NULL;
    }
    m_CollectDebug = TRUE;
    m_Debug = 0;
    m_DebugMaterial = CK_ID(-1);
}

void CKPhysicsManager::SetPhysicsPrecision()
{
    VxSetFPUControlWord(m_FPUControlWord | 0x0300);
}

void CKPhysicsManager::RestorePrecision()
{
    VxSetFPUControlWord(m_FPUControlWord);
}

IVP_Time CKPhysicsManager::GetSimulationTime() const
{
    return m_Environment->get_current_time();
}

double CKPhysicsManager::GetSimulationTimeStep() const
{
    return m_Environment->get_delta_PSI_time();
}

void CKPhysicsManager::SetSimulationTimeStep(double step)
{
    m_Environment->set_delta_PSI_time(step);
}

void CKPhysicsManager::SetTimeFactor(float factor)
{
    m_PhysicsTimeFactor = factor * 0.001f;
}

void CKPhysicsManager::GetGravity(VxVector &gravity) const
{
    const IVP_U_Point *g = m_Environment->get_gravity();
    gravity.Set((float)g->k[0], (float)g->k[1], (float)g->k[2]);
}

void CKPhysicsManager::SetGravity(const VxVector &gravity)
{
    IVP_U_Point g(gravity.x, gravity.y, gravity.z);
    m_Environment->set_gravity(&g);
}

IVP_SurfaceManager *CKPhysicsManager::GetSurfaceByName(const char *name, CKBOOL rebuild)
{
    if (!name)
        return NULL;
    PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Find(XString(name));
    if (it == m_CollisionSurfaces.End())
        return NULL;
    if (rebuild)
        (*it).m_Rebuild = TRUE;
    return (*it).m_SurfaceManager;
}

void CKPhysicsManager::AddCollisionSurface(const char *name, IVP_SurfaceManager *surface, IVP_Compact_Surface *compact,
                                           CKBOOL save, CKBOOL rebuild)
{
    PhysicsCollisionSurface entry(surface, compact);
    entry.m_Save = save;
    entry.m_Rebuild = rebuild;
    PhysicsCollisionSurfaceTable::Iterator old = m_CollisionSurfaces.Find(XString(name));
    if (old != m_CollisionSurfaces.End() &&
        ((*old).m_SurfaceManager != surface || (*old).m_CompactSurface != compact))
        RetireSurface(*old);
    m_CollisionSurfaces.Insert(XString(name), entry);
}

void CKPhysicsManager::DeleteStoredSurface(const char *name)
{
    if (!name)
        return;
    PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Find(XString(name));
    if (it == m_CollisionSurfaces.End())
        return;
    RetireSurface(*it);
    m_CollisionSurfaces.Remove(it);
    CollectRetiredResources();
}

void CKPhysicsManager::DeleteCollisionSurfaces(CKBOOL rebuildOnly)
{
    for (PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Begin(); it != m_CollisionSurfaces.End();)
    {
        if (!rebuildOnly || (*it).m_Rebuild)
        {
            RetireSurface(*it);
            it = m_CollisionSurfaces.Remove(it);
        }
        else
            ++it;
    }
}

void CKPhysicsManager::SaveCollisionSurfaces(CKStateChunk *chunk)
{
    int count = 0;
    PhysicsCollisionSurfaceTable::Iterator it;
    for (it = m_CollisionSurfaces.Begin(); it != m_CollisionSurfaces.End(); ++it)
        if ((*it).m_Save)
            ++count;

    chunk->WriteInt(count);
    for (it = m_CollisionSurfaces.Begin(); it != m_CollisionSurfaces.End(); ++it)
    {
        if (!(*it).m_Save)
            continue;
        XString name = it.GetKey();
        IVP_Compact_Surface *surface = (*it).m_CompactSurface;
        chunk->WriteString(name.Str());
        chunk->WriteBuffer(surface->get_size(), surface);
    }
}

CKERROR CKPhysicsManager::LoadCollisionSurfaces(CKStateChunk *chunk)
{
    int count = chunk->ReadInt();
    for (int i = 0; i < count; ++i)
    {
        char *text = NULL;
        if (chunk->ReadString(&text) <= 0 || !text)
            return CKERR_INVALIDPARAMETER;
        XString name(text);
        CKDeletePointer(text);
        void *buffer = NULL;
        int size = chunk->ReadBuffer(&buffer);
        if (!buffer || size < (int)sizeof(IVP_Compact_Surface) ||
            ((IVP_Compact_Surface *)buffer)->get_size() != size)
        {
            if (buffer)
                CKDeletePointer(buffer);
            return CKERR_INVALIDPARAMETER;
        }
        IVP_Compact_Surface *surface = (IVP_Compact_Surface *)VxNewAligned(size, 16);
        if (!surface)
        {
            CKDeletePointer(buffer);
            return CKERR_OUTOFMEMORY;
        }
        memcpy(surface, buffer, size);
        CKDeletePointer(buffer);

        IVP_SurfaceManager *manager = new IVP_SurfaceManager_Polygon(surface);
        AddCollisionSurface(name.CStr(), manager, surface, TRUE, FALSE);
    }
    return CK_OK;
}

void CKPhysicsManager::OnPhysicsAttribute(CKAttributeType, CKBOOL added, CKBeObject *obj, void *arg)
{
    CK3dEntity *entity = (CK3dEntity *)obj;
    CKDWORD flags = entity->GetMoveableFlags();
    if (added)
    {
        entity->SetMoveableFlags(flags | VX_MOVEABLE_DONTUPDATEFROMPARENT);
        return;
    }

    entity->SetMoveableFlags(flags & ~VX_MOVEABLE_DONTUPDATEFROMPARENT);
    CKPhysicsManager *man = (CKPhysicsManager *)arg;
    PhysicsObject *object = man->GetPhysicsObject(entity, FALSE, TRUE);
    if (!object)
        return;
    if (man->IsBodyInWorld(object->m_RealObject))
        man->m_RetiredObjects.PushBack(object);
    else
    {
        delete object->m_Material;
        delete object;
    }
}

void CKPhysicsManager::RegisterAttributes()
{
    CKAttributeManager *am = m_Context->GetAttributeManager();
    am->AddCategory("Physics Manager", FALSE);
    CK_ATTRIBUT_FLAGS flags = (CK_ATTRIBUT_FLAGS)(CK_ATTRIBUT_HIDDEN | CK_ATTRIBUT_DONOTSAVE | CK_ATTRIBUT_DONOTCOPY);
    m_ObjectType = am->RegisterNewAttributeType("Physics Object", CKPGUID_POINTER, CKCID_3DENTITY, flags);
    am->SetAttributeCategory(m_ObjectType, "Physics Manager");
    am->SetAttributeCallbackFunction(m_ObjectType, OnPhysicsAttribute, this);
    m_RayMaterial =
        am->RegisterNewAttributeType("Physics Raycast Car Material", CKPGUID_FLOAT, CKCID_MATERIAL, CK_ATTRIBUT_SYSTEM);
    am->SetAttributeCategory(m_RayMaterial, "Physics Manager");
}

CKERROR CKPhysicsManager::SequenceToBeDeleted(CK_ID *, int)
{
    CKAttributeManager *am = m_Context->GetAttributeManager();
    const XObjectPointerArray &objects = am->GetGlobalAttributeListPtr(m_ObjectType);
    for (int i = 0; i < objects.Size();)
    {
        CK3dEntity *entity = (CK3dEntity *)objects[i];
        if (entity->IsToBeDeleted() && CKIsChildClassOf(entity, CKCID_3DENTITY) && GetBody(entity))
            RemoveBody(entity, FALSE);
        else
            ++i;
    }
    for (int i = m_RetiredObjects.Size() - 1; i >= 0; --i)
    {
        PhysicsObject *object = m_RetiredObjects[i];
        if (IsBodyInWorld(object->m_RealObject))
        {
            CKBeObject *entity = (CKBeObject *)object->m_RealObject->client_data;
            if (entity && entity->IsToBeDeleted())
            {
                ReleaseCarsUsing(object->m_RealObject);
                object->m_RealObject->delete_and_check_vicinity();
                object->m_RealObject = NULL;
            }
        }
    }
    CollectRetiredResources();
    return CK_OK;
}

void CKPhysicsManager::RemoveBody(CK3dEntity *ent, CKBOOL silent)
{
    PhysicsObject *object = GetPhysicsObject(ent);
    if (!object || !object->m_RealObject)
        return;
    ReleaseCarsUsing(object->m_RealObject);
    if (silent)
        object->m_RealObject->delete_silently();
    else
        object->m_RealObject->delete_and_check_vicinity();
    object->m_RealObject = NULL;
    ent->RemoveAttribute(m_ObjectType);
    CollectRetiredResources();
}

CKERROR CKPhysicsManager::PreProcess()
{
    CollectRetiredResources();
    CKAttributeManager *am = m_Context->GetAttributeManager();
    const XObjectPointerArray &entities = am->GetGlobalAttributeListPtr(m_ObjectType);
    if (!m_Environment || !entities.Size())
        return CK_OK;

    SetPhysicsPrecision();
    if (!m_Listener->m_Collisions.Allocated())
        m_Listener->m_Collisions.Reserve(1);
    m_Listener->m_Collisions.Resize(0);
    // 0x10003DEE stores two float copies with FST, then passes the
    // unrounded value as a double to simulate_dtime. Do not reload either float.
    double dt = m_Context->GetTimeManager()->GetLastDeltaTime();
    if (dt > 200.0)
        dt = 200.0;
    const double smooth = (dt + 3.0 * m_DeltaTime) * .25;
    m_DeltaTime = float(smooth);
    const double seconds = smooth * m_PhysicsTimeFactor;
    m_PhysicsDeltaTime = float(seconds);
    m_Environment->simulate_dtime(seconds);
    for (int i = 0; i < m_RayCars.Size(); ++i)
        if (m_RayCars[i])
            m_RayCars[i]->update_wheel_positions();
    for (int i = 0; i < entities.Size(); ++i)
        UpdateObjectWorldMatrix((CK3dEntity *)entities[i]);
    RestorePrecision();
    return CK_OK;
}

void CKPhysicsManager::AddSpring(IVP_Actuator_Two_Point *spring, IVP_Template_Two_Point *tmpl)
{
    if (!m_CollectDebug)
        return;

    PhysicsSpringData data;
    for (int i = 0; i < 2; ++i)
    {
        IVP_Template_Anchor *anchor = tmpl->anchors[i];
        IVP_Real_Object *body = anchor->get_object();
        data.m_Positions[i] = PhysicsVector(*anchor->get_anchor_point_ws());
        data.m_Entities[i] = body ? (CK3dEntity *)body->client_data : NULL;
        if (data.m_Entities[i])
            data.m_Entities[i]->InverseTransform(&data.m_Positions[i], &data.m_Positions[i]);
    }
    m_Springs.Insert(spring, data);
}

static void SetPhysicsRenderStates(CKRenderContext *rc, CKBOOL zWrite)
{
    rc->SetState(VXRENDERSTATE_CULLMODE, VXCULL_NONE);
    rc->SetState(VXRENDERSTATE_ZWRITEENABLE, zWrite);
    rc->SetState(VXRENDERSTATE_ALPHABLENDENABLE, FALSE);
    rc->SetState(VXRENDERSTATE_SRCBLEND, VXBLEND_ONE);
    rc->SetState(VXRENDERSTATE_DESTBLEND, VXBLEND_ZERO);
}

static CKWORD *PhysicsIndices(CKRenderContext *rc, int count)
{
    CKWORD *indices = rc->GetDrawPrimitiveIndices(count);
    if (indices)
        for (int i = 0; i < count; ++i)
            indices[i] = (CKWORD)i;
    return indices;
}

void CKPhysicsManager::DrawSprings(CKRenderContext *rc)
{
    int count = 2 * m_Springs.Size();
    if (!count || count > 65536)
        return;

    VxDrawPrimitiveData *data = rc->GetDrawPrimitiveStructure(CKRST_DP_TR_CL_VC, count);
    if (!data || !data->PositionPtr || !data->ColorPtr)
        return;
    SetPhysicsRenderStates(rc, FALSE);
    CKDWORD color = RGBAFTOCOLOR(0, 1, 0, 1);
    VxFillStructure(count, data->ColorPtr, data->ColorStride, sizeof(color), &color);
    CKBYTE *position = (CKBYTE *)data->PositionPtr;
    for (PhysicsSpringTable::Iterator it = m_Springs.Begin(); it != m_Springs.End(); ++it)
    {
        PhysicsSpringData &spring = *it;
        for (int i = 0; i < 2; ++i)
        {
            CK3dEntity *entity = spring.m_Entities[i];
            VxVector point = spring.m_Positions[i];
            if (entity)
                entity->Transform((VxVector *)position, &point);
            else
                *(VxVector *)position = point;
            ((float *)position)[3] = 1.0f;
            position += data->PositionStride;
        }
    }
    CKWORD *indices = PhysicsIndices(rc, count);
    rc->SetWorldTransformationMatrix(VxMatrix::Identity());
    if (indices)
        rc->DrawPrimitive(VX_LINELIST, indices, count, data);
}

void CKPhysicsManager::DrawSurfaces(CKRenderContext *rc)
{
    CKAttributeManager *am = m_Context->GetAttributeManager();
    const XObjectPointerArray &objects = am->GetGlobalAttributeListPtr(m_ObjectType);
    if (!objects.Size())
        return;

    SetPhysicsRenderStates(rc, TRUE);
    CKMaterial *material = (CKMaterial *)m_Context->GetObject(m_DebugMaterial);
    if (!material)
    {
        if (!m_DefaultMaterial)
        {
            m_DefaultMaterial = (CKMaterial *)m_Context->CreateObject(CKCID_MATERIAL);
            if (!m_DefaultMaterial)
                return;
            m_DefaultMaterial->ModifyObjectFlags(CK_OBJECT_INTERFACEOBJ | CK_OBJECT_PRIVATE | CK_OBJECT_NOTTOBESAVED, 0);
            m_DefaultMaterial->SetAmbient(VxColor(0.0f, 0.0f, 0.0f, 0.0f));
            m_DefaultMaterial->SetDiffuse(VxColor(0.0f, .9f, 0.0f, .5f));
            m_DefaultMaterial->SetEmissive(VxColor(0.0f, .2f, 0.0f, 0.0f));
            m_DefaultMaterial->SetSpecular(VxColor(0.0f, 0.0f, 0.0f, 0.0f));
            m_DefaultMaterial->EnableAlphaBlend(TRUE);
            m_DefaultMaterial->SetSourceBlend(VXBLEND_SRCALPHA);
            m_DefaultMaterial->SetDestBlend(VXBLEND_INVSRCALPHA);
        }
        material = m_DefaultMaterial;
    }
    material->SetAsCurrent(rc, TRUE, 0);

    IVP_U_BigVector<IVP_Compact_Ledge> ledges;
    for (int i = 0; i < objects.Size(); ++i)
    {
        CK3dEntity *entity = (CK3dEntity *)objects[i];
        if (entity->IsAllOutsideFrustrum())
            continue;
        PhysicsObject *object = GetPhysicsObject(entity);
        IVP_SurfaceManager *surface = object ? object->m_SurfaceManager : NULL;
        if (!surface || surface->get_type() != IVP_SURMAN_POLYGON)
            continue;

        ledges.remove_all();
        surface->get_all_terminal_ledges(&ledges);
        int count = 0;
        for (int j = 0; j < ledges.len(); ++j)
            count += 3 * ledges.element_at(j)->get_n_triangles();
        if (!count || count > 65536)
            continue;

        VxDrawPrimitiveData *data = rc->GetDrawPrimitiveStructure(CKRST_DP_TR_CL_VNT, count);
        if (!data || !data->PositionPtr || !data->NormalPtr)
            continue;
        CKBYTE *position = (CKBYTE *)data->PositionPtr;
        CKBYTE *normal = (CKBYTE *)data->NormalPtr;
        for (int j = 0; j < ledges.len(); ++j)
        {
            const IVP_Compact_Ledge *ledge = ledges.element_at(j);
            const IVP_Compact_Triangle *triangle = ledge->get_first_triangle();
            for (int k = 0; k < ledge->get_n_triangles(); ++k, triangle = triangle->get_next_tri())
            {
                VxVector points[3];
                for (int n = 0; n < 3; ++n)
                {
                    const IVP_Compact_Poly_Point *point = triangle->get_edge(n)->get_start_point(ledge);
                    points[n].Set(point->k[0], point->k[1], point->k[2]);
                    *(VxVector *)position = points[n];
                    ((float *)position)[3] = 1.0f;
                    position += data->PositionStride;
                }
                VxVector face = CrossProduct(points[1] - points[0], points[2] - points[0]);
                for (int n = 0; n < 3; ++n)
                {
                    *(VxVector *)normal = face;
                    normal += data->NormalStride;
                }
            }
        }
        CKWORD *indices = PhysicsIndices(rc, count);
        if (!indices)
            continue;
        entity->SetScale3f(1, 1, 1, FALSE, TRUE);
        rc->SetWorldTransformationMatrix(entity->GetWorldMatrix());
        entity->SetScale(&object->m_WorldScale, FALSE, TRUE);
        VxMatrix projection = rc->GetProjectionTransformationMatrix();
        projection[3][2] = -1.005f;
        rc->SetProjectionTransformationMatrix(projection);
        rc->DrawPrimitive(VX_TRIANGLELIST, indices, count, data);
        projection[3][2] = -1.0f;
        rc->SetProjectionTransformationMatrix(projection);
    }
}

CKERROR CKPhysicsManager::OnPostRender(CKRenderContext *rc)
{
    if (!rc || !m_Debug)
        return CK_OK;
    if (m_Debug & 1)
        DrawSprings(rc);
    if (m_Debug & 2)
        DrawSurfaces(rc);
    return CK_OK;
}

CKERROR CKPhysicsManager::RetrieveLink(CKBehavior *beh, int setting)
{
    CKParameterLocal *param = beh->GetLocalParameter(setting);
    if (!param)
        return CK_OK;

    CKBOOL retrieve = FALSE;
    param->GetValue(&retrieve, FALSE);
    if (beh->GetOutputParameterCount())
    {
        if (!retrieve)
            ::CKDestroyObject(beh->RemoveOutputParameter(0));
    }
    else if (retrieve && param->GetName())
    {
        CKSTRING name = param->GetName();
        if (strstr(name, "Spring"))
            beh->CreateOutputParameter("Spring", PhysicsSpringGuid());
        if (strstr(name, "Constraint"))
            beh->CreateOutputParameter("Constraint", PhysicsConstraintGuid());
        if (strstr(name, "Motor"))
            beh->CreateOutputParameter("Motor", PhysicsMotorGuid());
    }
    return CK_OK;
}

static CKBOOL HasController(IVP_Real_Object *body, IVP_Controller *controller)
{
    if (!body)
        return FALSE;
    if (body->get_core()->controllers_of_core.index_of(controller) >= 0)
        return TRUE;
    // Fixed anchors have no movable core in the controller's core list.
    for (IVP_Anchor *anchor = body->get_first_anchor(); anchor; anchor = anchor->get_next_anchor())
        if (anchor->l_actuator == controller)
            return TRUE;
    return FALSE;
}

CKBOOL CKPhysicsManager::IsControllerInWorld(IVP_Controller *controller) const
{
    if (!m_Environment || !controller)
        return FALSE;
    IVP_Cluster *root = m_Environment->get_root_cluster();
    for (IVP_Object *obj = root->get_first_object_of_cluster(); obj; obj = root->get_next_object_in_cluster(obj))
        if (obj->get_type() != IVP_CLUSTER && HasController(obj->to_real(), controller))
            return TRUE;
    return FALSE;
}

IVP_Controller *CKPhysicsManager::ReleaseController(CKBehavior *beh)
{
    IVP_Controller *controller = NULL;
    beh->GetInputParameterValue(0, &controller);
    if (!controller)
        return NULL;

    CKParameter *source = beh->GetInputParameter(0)->GetRealSource();
    *(IVP_Controller **)source->GetWriteDataPtr() = NULL;
    CKBOOL update = TRUE;
    beh->GetLocalParameterValue(0, &update);
    if (update)
    {
        for (int i = 0; i < m_Parameters.Size(); ++i)
        {
            CKParameter *parameter = m_Parameters[i];
            IVP_Controller **value = (IVP_Controller **)parameter->GetWriteDataPtr();
            if (*value == controller)
                *value = NULL;
        }
    }
    if (!IsControllerInWorld(controller))
        return NULL;
    IVP_U_Vector<IVP_Core> *cores = controller->get_associated_controlled_cores();
    if (cores && cores->len() && cores->element_at(0))
        cores->element_at(0)->ensure_core_in_simulation_delayed();
    return controller;
}
