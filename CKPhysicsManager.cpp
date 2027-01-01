// IVP geometry and material support adapted from physics_RT/CKIpionManager (Apache-2.0).
// Modified for the Virtools Physics manager.
#include "CKPhysicsManager.h"
#include "Convert.h"
#include "ivp_controller_motion.hxx"
#include "ivp_controller_stiff_spring.hxx"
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
    : CKBaseManager(context, PHYSICS_MANAGER_GUID, "Physics Manager"), m_Listener(this)
{
    ivp_set_fpu_control_word_callbacks(VxGetFPUControlWord, VxSetFPUControlWord);
    m_Observed = NULL;
    m_Serial = 0;
    m_Debug = 0;
    m_CollectDebug = true;
    m_DebugMaterial = 0;
    m_ObjectType = -1;
    m_RayMaterial = -1;
    m_CollisionFilterExclusivePair = NULL;
    m_Environment = NULL;
    m_TimeManager = NULL;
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
    desc.DefaultSize = 4;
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
    DeleteCars();
    DeleteCollisionSurfaces();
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
    ClearCollisionSurfaces();
    for (int i = 0; i < m_Parameters.Size(); ++i)
    {
        int *value = (int *)m_Parameters[i]->GetWriteDataPtr();
        if (value)
            *value = 0;
    }
    m_PhysicsTimeFactor = 0.001f;
    return CK_OK;
}

CKERROR CKPhysicsManager::PostClearAll()
{
    return OnCKPostReset();
}

CKERROR CKPhysicsManager::OnCKEnd()
{
    DestroyEnvironment();
    DeleteCollisionSurfaces();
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

void CKPhysicsManager::CreateEnvironment()
{
    if (m_Environment)
        return;

    IVP_Application_Environment appEnv;
    appEnv.material_manager = new IVP_Material_Manager(IVP_TRUE);
    appEnv.performancecounter = new IVP_PerformanceCounter_Simple();
    appEnv.env_active_float_manager = new IVP_U_Active_Value_Manager(IVP_TRUE);

    IVP_Collision_Filter_Coll_Group_Ident *groupCollisionFilter = new IVP_Collision_Filter_Coll_Group_Ident(IVP_TRUE);
    m_CollisionFilterExclusivePair = new IVP_Collision_Filter_Exclusive_Pair;

    IVP_Meta_Collision_Filter *collisionFilter = new IVP_Meta_Collision_Filter(IVP_TRUE);
    collisionFilter->add_collision_filter(m_CollisionFilterExclusivePair);
    collisionFilter->add_collision_filter(groupCollisionFilter);
    appEnv.collision_filter = collisionFilter;

    IVP_Environment_Manager *envManager = IVP_Environment_Manager::get_environment_manager();
    m_Environment = envManager->create_environment(&appEnv, "NeMo", 0x7EFAD621);
#if PHYSICS_STABLE_ENTITY_ORDER
    // The native object allocator does not preserve the original relationship
    // between object identity and address. Sphere contacts must use identity.
    m_Environment->set_client_data_compare(EntityIdentityLess);
#endif

    IVP_U_Point gravity = IVP_U_Point(0.0, -9.81, 0.0);
    m_Environment->set_gravity(&gravity);
}

void CKPhysicsManager::DestroyEnvironment()
{
    ClearPhysicsState();
    for (PhysicsObjectTable::Iterator it = m_PhysicsObjects.Begin(); it != m_PhysicsObjects.End(); ++it)
    {
        delete (*it)->m_Motion;
        delete *it;
    }
    m_PhysicsObjects.Clear();
    delete m_Environment;
    m_Environment = NULL;
    m_CollisionFilterExclusivePair = NULL;

    DeleteMaterials();
    ClearLiquidSurfaces();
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
    if (factor < 0.0f)
        factor = 0.0f;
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
                                           CKBOOL rebuild)
{
    PhysicsCollisionSurface entry(surface, compact);
    entry.m_Rebuild = rebuild;
    m_CollisionSurfaces.Insert(XString(name), entry);
}

static void DeleteCollisionSurface(PhysicsCollisionSurface &entry)
{
    delete entry.m_SurfaceManager;
    if (entry.m_CompactSurface)
        ivp_free_aligned(entry.m_CompactSurface);
}

void CKPhysicsManager::DeleteStoredSurface(const char *name)
{
    if (!name)
        return;
    PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Find(XString(name));
    if (it == m_CollisionSurfaces.End())
        return;
    DeleteCollisionSurface(*it);
    m_CollisionSurfaces.Remove(it);
}

void CKPhysicsManager::DeleteCollisionSurfaces()
{
    for (PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Begin(); it != m_CollisionSurfaces.End(); ++it)
        DeleteCollisionSurface(*it);
    m_CollisionSurfaces.Clear();
}

void CKPhysicsManager::ClearCollisionSurfaces()
{
    for (PhysicsCollisionSurfaceTable::Iterator it = m_CollisionSurfaces.Begin(); it != m_CollisionSurfaces.End();)
    {
        if ((*it).m_Rebuild)
        {
            DeleteCollisionSurface(*it);
            it = m_CollisionSurfaces.Remove(it);
        }
        else
            ++it;
    }
}

void CKPhysicsManager::OwnMaterial(CK3dEntity *owner, IVP_Material *material)
{
    if (!owner || !material)
        return;

    m_MaterialOwners.add(new PhysicsMaterialOwner(owner->GetID(), material));
}

void CKPhysicsManager::DeleteMaterial(CK_ID owner)
{
    for (int i = m_MaterialOwners.len() - 1; i >= 0; --i)
    {
        PhysicsMaterialOwner *owned = m_MaterialOwners.element_at(i);
        if (owned && owned->m_Owner == owner)
        {
            m_MaterialOwners.remove_at(i);
            delete owned->m_Material;
            delete owned;
        }
    }
}

void CKPhysicsManager::DeleteMaterials()
{
    for (int i = m_MaterialOwners.len() - 1; i >= 0; --i)
    {
        PhysicsMaterialOwner *owned = m_MaterialOwners.element_at(i);
        m_MaterialOwners.remove_at(i);
        if (owned)
        {
            delete owned->m_Material;
            delete owned;
        }
    }
}

void CKPhysicsManager::ClearLiquidSurfaces()
{
    const int len = m_LiquidSurfaces.len();
    for (int i = len - 1; i >= 0; --i)
    {
        IVP_Liquid_Surface_Descriptor_Simple *surface = m_LiquidSurfaces.element_at(i);
        m_LiquidSurfaces.remove_at(i);
        delete surface;
    }
}

void CKPhysicsManager::EnsureEnvironment()
{
    if (!GetEnvironment())
        CreateEnvironment();
    if (GetEnvironment() && m_Observed != GetEnvironment())
    {
        m_Observed = GetEnvironment();
        m_Observed->add_listener_collision_global(&m_Listener);
    }
}

void CKPhysicsManager::OnPhysicsAttribute(CKAttributeType, CKBOOL added, CKBeObject *obj, void *arg)
{
    if (!added && obj)
        static_cast<CKPhysicsManager *>(arg)->RemoveBody(static_cast<CK3dEntity *>(obj));
}

CKERROR CKPhysicsManager::OnCKInit()
{
    CKAttributeManager *am = m_Context->GetAttributeManager();
    am->AddCategory("Physics Manager", FALSE);
    m_ObjectType = am->RegisterNewAttributeType("Physics Object", CKPGUID_POINTER, CKCID_3DENTITY,
                                                static_cast<CK_ATTRIBUT_FLAGS>(76));
    m_RayMaterial =
        am->RegisterNewAttributeType("Physics Raycast Car Material", CKPGUID_FLOAT, CKCID_MATERIAL, CK_ATTRIBUT_SYSTEM);
    am->SetAttributeCategory(m_ObjectType, "Physics Manager");
    am->SetAttributeCategory(m_RayMaterial, "Physics Manager");
    am->SetAttributeCallbackFunction(m_ObjectType, OnPhysicsAttribute, this);
    m_TimeManager = m_Context->GetTimeManager();
    return CK_OK;
}

void CKPhysicsManager::TrackObject(CK3dEntity *e, float radius)
{
    m_Surfaces[e->GetID()] = radius;
    e->SetAttribute(m_ObjectType);
    if (CKParameterOut *p = e->GetAttributeParameter(m_ObjectType))
    {
        PhysicsObject *record = GetPhysicsObject(e);
        p->SetValue(&record, sizeof(record));
    }
}

void CKPhysicsManager::ClearPhysicsState()
{
    XArray<CK_ID> active;
    for (PhysicsSurfaceTable::Iterator s = m_Surfaces.Begin(); s != m_Surfaces.End(); ++s)
        active.PushBack(s.GetKey());
    m_Surfaces.Clear();
    for (int i = 0; i < active.Size(); ++i)
    {
        CK3dEntity *e = static_cast<CK3dEntity *>(m_Context->GetObject(active[i]));
        if (e)
            e->RemoveAttribute(m_ObjectType);
    }
    m_DebugMaterial = 0;
    m_CollectDebug = true;
    StopCars(0);
    if (m_Observed && m_Observed == GetEnvironment())
    {
        m_Observed->remove_listener_collision_global(&m_Listener);
        for (PhysicsLinkTable::Iterator it = m_Links.Begin(); it != m_Links.End(); ++it)
            (*it).Destroy();
    }
    m_Observed = NULL;
    m_Links.Clear();
    m_Listener.contacts.Clear();
    m_Listener.hits.Clear();
    m_Debug = 0;
}

void CKPhysicsManager::DetachObject(CK_ID owner)
{
    m_Surfaces.Remove(owner);
    StopCars(owner);
    for (PhysicsLinkTable::Iterator it = m_Links.Begin(); it != m_Links.End();)
    {
        PhysicsLink &link = *it;
        if (link.first == owner || link.second == owner)
        {
            link.Destroy();
            it = m_Links.Remove(it);
        }
        else
            ++it;
    }
    for (int i = m_Listener.contacts.Size() - 1; i >= 0; --i)
    {
        PhysicsContactPair &p = m_Listener.contacts[i];
        if (p.first == owner || p.second == owner)
            m_Listener.contacts.RemoveAt(i);
    }
}

CKERROR CKPhysicsManager::SequenceToBeDeleted(CK_ID *ids, int count)
{
    for (int i = 0; i < count; ++i)
    {
        if (m_PhysicsObjects.Find(ids[i]) != m_PhysicsObjects.End())
            RemoveBody((CK3dEntity *)m_Context->GetObject(ids[i]));
        else
            DetachObject(ids[i]);
    }
    return CK_OK;
}

void CKPhysicsManager::RemoveBody(CK3dEntity *ent, CKBOOL silent)
{
    IVP_Real_Object *o = GetBody(ent);
    if (!o)
        return;
    bool tracked = m_Surfaces.Find(ent->GetID()) != m_Surfaces.End();
    DetachObject(ent->GetID());
    PhysicsObject *object = GetPhysicsObject(ent);
    delete object->m_Motion;
    object->m_Motion = NULL;
    if (silent)
        o->delete_silently();
    else
        o->delete_and_check_vicinity();
    RemovePhysicsObject(ent);
    if (tracked && ent->GetAttributeParameter(m_ObjectType))
        ent->RemoveAttribute(m_ObjectType);
}

CKERROR CKPhysicsManager::PreProcess()
{
    if (!GetEnvironment() || !GetPhysicsObjectCount() || !m_TimeManager)
        return CK_OK;
    m_Listener.hits.Clear();
    // 0x10003DEE stores two float copies with FST, then passes the
    // unrounded value as a double to simulate_dtime. Do not reload either float.
    double dt = m_TimeManager->GetLastDeltaTime();
    if (dt > 200.0)
        dt = 200.0;
    const double smooth = (dt + 3.0 * m_DeltaTime) * .25;
    m_DeltaTime = float(smooth);
    const double seconds = smooth * m_PhysicsTimeFactor;
    m_PhysicsDeltaTime = float(seconds);
    GetEnvironment()->simulate_dtime(seconds);
    const XObjectPointerArray &entities = m_Context->GetAttributeManager()->GetGlobalAttributeListPtr(m_ObjectType);
    for (int i = 0; i < entities.Size(); ++i)
        UpdateObjectWorldMatrix(GetBody((CK3dEntity *)entities[i]));
    return CK_OK;
}

void PhysicsLink::Destroy()
{
    if (kind == PHYSICS_SPRING)
    {
        if (stiff)
            delete static_cast<IVP_Controller_Stiff_Spring *>(ptr);
        else
            delete static_cast<IVP_Actuator_Spring *>(ptr);
    }
    else if (kind == PHYSICS_MOTOR)
        delete static_cast<IVP_Actuator_Rot_Mot *>(ptr);
    else
        delete static_cast<IVP_Constraint *>(ptr);
    ptr = NULL;
}

static void DrawPhysicsLine(CKRenderContext *rc, const VxVector &a, const VxVector &b, CKDWORD color)
{
    VxDrawPrimitiveData *data = rc->GetDrawPrimitiveStructure(CKRST_DP_TR_CL_VC, 2);
    if (!data || !data->PositionPtr || !data->ColorPtr)
        return;
    char *v = static_cast<char *>(data->PositionPtr);
    char *c = static_cast<char *>(data->ColorPtr);
    memcpy(v, &a, sizeof(a));
    memcpy(v + data->PositionStride, &b, sizeof(b));
    memcpy(c, &color, 4);
    memcpy(c + data->ColorStride, &color, 4);
    CKWORD indices[] = {0, 1};
    rc->DrawPrimitive(VX_LINELIST, indices, 2, data);
}

CKERROR CKPhysicsManager::OnPostRender(CKRenderContext *rc)
{
    if (!rc || !m_Debug || !m_CollectDebug)
        return CK_OK;
    VxMatrix prev = rc->GetWorldTransformationMatrix();
    VxMatrix identity;
    identity.SetIdentity();
    rc->SetWorldTransformationMatrix(identity);
    CKMaterial *material = static_cast<CKMaterial *>(m_Context->GetObject(m_DebugMaterial));
    if (material)
        rc->SetCurrentMaterial(material, FALSE);

    if (m_Debug & 1)
        for (PhysicsLinkTable::Iterator entry = m_Links.Begin(); entry != m_Links.End(); ++entry)
        {
            PhysicsLink &l = *entry;
            if (l.kind != PHYSICS_SPRING)
                continue;
            CK3dEntity *a = static_cast<CK3dEntity *>(m_Context->GetObject(l.first));
            CK3dEntity *b = static_cast<CK3dEntity *>(m_Context->GetObject(l.second));
            VxVector p = l.localA, q = l.localB;
            if (a)
                a->Transform(&p, &l.localA);
            if (b)
                b->Transform(&q, &l.localB);
            DrawPhysicsLine(rc, p, q, 0xffffcc00);
        }
    if (m_Debug & 2)
        for (PhysicsSurfaceTable::Iterator entry = m_Surfaces.Begin(); entry != m_Surfaces.End(); ++entry)
        {
            CK3dEntity *e = static_cast<CK3dEntity *>(m_Context->GetObject(entry.GetKey()));
            if (!e)
                continue;
            if ((*entry) > 0)
            {
                for (int axis = 0; axis < 3; ++axis)
                {
                    VxVector last;
                    for (int i = 0; i <= 32; ++i)
                    {
                        float angle = i * .19634954f;
                        VxVector p = PhysicsPosition(e);
                        p[axis] += (*entry) * cosf(angle);
                        p[(axis + 1) % 3] += (*entry) * sinf(angle);
                        if (i)
                            DrawPhysicsLine(rc, last, p, 0xff66ffff);
                        last = p;
                    }
                }
            }
            else if (CKMesh *mesh = e->GetCurrentMesh())
            {
                for (int i = 0; i < mesh->GetFaceCount(); ++i)
                {
                    VxVector p[3];
                    for (int j = 0; j < 3; ++j)
                        e->Transform(&p[j], &mesh->GetFaceVertex(i, j));
                    for (int j = 0; j < 3; ++j)
                        DrawPhysicsLine(rc, p[j], p[(j + 1) % 3], 0xff66ffff);
                }
            }
        }
    rc->SetWorldTransformationMatrix(prev);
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

void CKPhysicsManager::StoreLink(CKBehavior *beh, PhysicsLink &link)
{
    int handle = 0;
    if (link.ptr)
    {
        handle = ++m_Serial;
        m_Links[handle] = link;
    }
    if (beh->GetOutputParameterCount())
        beh->SetOutputParameterValue(0, &handle);
}

CKBOOL CKPhysicsManager::DestroyLink(CKBehavior *beh, PhysicsLinkType type)
{
    CKParameterIn *input = beh->GetInputParameter(0);
    CKParameter *source = input ? input->GetRealSource() : NULL;
    int handle = 0;
    if (source)
        source->GetValue(&handle);
    if (!handle)
        return FALSE;

    PhysicsLinkTable::Iterator it = m_Links.Find(handle);
    if (it == m_Links.End() || (*it).kind != type)
        return FALSE;

    *(int *)source->GetWriteDataPtr() = 0;
    CKBOOL update = TRUE;
    beh->GetLocalParameterValue(0, &update);
    if (update)
    {
        for (int i = 0; i < m_Parameters.Size(); ++i)
        {
            int *value = (int *)m_Parameters[i]->GetWriteDataPtr();
            if (value && *value == handle)
                *value = 0;
        }
    }
    (*it).Destroy();
    m_Links.Remove(it);
    return TRUE;
}
