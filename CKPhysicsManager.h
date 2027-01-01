// IVP geometry and material support adapted from physics_RT/CKIpionManager (Apache-2.0).
// Modified for the Virtools Physics manager.
#ifndef PHYSICS_CKPHYSICSMANAGER_H
#define PHYSICS_CKPHYSICSMANAGER_H

#include "CKAll.h"
#include "CKAttributeManager.h"
#include "CKContext.h"
#include "XNHashTable.h"
#include "XClassArray.h"
#include "VxTimeProfiler.h"

#include "ivu_types.hxx"
#include "ivp_physics.hxx"
#include "ivp_time.hxx"
#include "ivp_real_object.hxx"
#include "ivp_ball.hxx"
#include "ivp_polygon.hxx"
#include "ivp_material.hxx"
#include "ivp_constraint.hxx"
#include "ivp_phantom.hxx"
#include "ivp_templates.hxx"
#include "ivp_template_constraint.hxx"
#include "ivp_controller_factory.hxx"
#include "ivp_actuator_spring.hxx"
#include "ivp_listener_object.hxx"
#include "ivp_collision_filter.hxx"
#include "ivp_surbuild_ledge_soup.hxx"
#include "ivp_controller_buoyancy.hxx"
#include "ivp_liquid_surface_descript.hxx"

#include "ivp_listener_collision.hxx"

#include "XArray.h"
#define VIRTOOLS_GUID CKGUID(0x56495254, 0x4f4f4c53)
#define PHYSICS_MANAGER_GUID CKGUID(0x02b90b3d, 0x518d34df)

class PhysicsCollisionSurface
{
public:
    PhysicsCollisionSurface(IVP_SurfaceManager *surfaceManager = NULL, IVP_Compact_Surface *compactSurface = NULL)
        : m_SurfaceManager(surfaceManager), m_CompactSurface(compactSurface), m_Rebuild(FALSE)
    {
    }

    IVP_SurfaceManager *m_SurfaceManager;
    IVP_Compact_Surface *m_CompactSurface;
    CKBOOL m_Rebuild;
};
typedef XNHashTable<PhysicsCollisionSurface, XString> PhysicsCollisionSurfaceTable;

class PhysicsMaterialOwner
{
public:
    PhysicsMaterialOwner(CK_ID owner = 0, IVP_Material *material = NULL) : m_Owner(owner), m_Material(material) {}

    CK_ID m_Owner;
    IVP_Material *m_Material;
};

class PhysicsObject
{
public:
    PhysicsObject()
        : m_SurfaceManager(NULL), m_RealObject(NULL), m_Material(NULL), m_WorldScale(1.0f, 1.0f, 1.0f), m_Motion(NULL),
          m_CollisionTick(CKDWORD(-1)), m_PhantomTick(CKDWORD(-1))
    {
    }
    IVP_SurfaceManager *m_SurfaceManager;
    IVP_Real_Object *m_RealObject;
    IVP_Material *m_Material;
    VxVector m_WorldScale;
    class IVP_Controller_Motion *m_Motion;
    CKDWORD m_CollisionTick;
    XArray<int> m_Collisions;
    CKDWORD m_PhantomTick;
    XArray<CK_ID> m_Intruders;
};
typedef XNHashTable<PhysicsObject *, CK_ID> PhysicsObjectTable;
inline CKGUID PhysicsSpringGuid()
{
    return CKGUID(0x51DE00D5, 0x2FD06A67);
}
inline CKGUID PhysicsMotorGuid()
{
    return CKGUID(0x177C7CEF, 0x21E81173);
}
inline CKGUID PhysicsConstraintGuid()
{
    return CKGUID(0x7C3440F1, 0x6BCC2467);
}
struct PhysicsHit
{
    CK_ID first, second;
    VxVector normal, speed, position;
    float shock;
};
struct PhysicsContactPair
{
    CK_ID first, second;
    int count;
    PhysicsContactPair(CK_ID a = 0, CK_ID b = 0) : first(a), second(b), count(1) {}
};
class CKPhysicsManager;

struct PhysicsCollisionListener : IVP_Listener_Collision
{
    PhysicsCollisionListener(CKPhysicsManager *manager)
        : IVP_Listener_Collision(IVP_LISTENER_COLLISION_CALLBACK_POST_COLLISION |
                                 IVP_LISTENER_COLLISION_CALLBACK_FRICTION),
          m_Manager(manager)
    {
    }

    CKPhysicsManager *m_Manager;
    XArray<PhysicsHit> hits;
    XArray<PhysicsContactPair> contacts;
    int FindContact(CK_ID a, CK_ID b) const;
    void event_post_collision(IVP_Event_Collision *);
    void event_friction_created(IVP_Event_Friction *);
    void event_friction_deleted(IVP_Event_Friction *);
};
enum PhysicsLinkType
{
    PHYSICS_SPRING,
    PHYSICS_MOTOR,
    PHYSICS_CONSTRAINT
};
struct PhysicsLink
{
    PhysicsLinkType kind;
    CK_ID first, second;
    void *ptr;
    bool stiff;
    VxVector localA, localB;
    void Destroy();
};
class PhysicsVehicle;
typedef XNHashTable<PhysicsVehicle *, CK_ID> PhysicsVehicleTable;

typedef XNHashTable<PhysicsLink, int> PhysicsLinkTable;

typedef XNHashTable<float, CK_ID> PhysicsSurfaceTable;

class CKPhysicsManager : public CKBaseManager
{
public:
    explicit CKPhysicsManager(CKContext *context);
    virtual ~CKPhysicsManager();

    virtual CKERROR OnCKInit();
    virtual CKERROR OnCKEnd();
    virtual CKERROR OnCKPlay();
    virtual CKERROR OnCKPostReset();
    virtual CKERROR PostClearAll();
    virtual CKERROR PreProcess();
    virtual CKERROR OnPostRender(CKRenderContext *rc);
    virtual CKERROR SequenceToBeDeleted(CK_ID *ids, int count);
    virtual CKDWORD GetValidFunctionsMask()
    {
        return CKMANAGER_FUNC_PreProcess | CKMANAGER_FUNC_PostClearAll | CKMANAGER_FUNC_OnCKInit |
               CKMANAGER_FUNC_OnCKEnd | CKMANAGER_FUNC_OnSequenceToBeDeleted | CKMANAGER_FUNC_OnCKPlay |
               CKMANAGER_FUNC_OnCKPostReset | CKMANAGER_FUNC_OnPostRender;
    }

    void EnsureEnvironment();
    void RemoveBody(CK3dEntity *ent, CKBOOL silent = TRUE);
    void DeleteStoredSurface(const char *name);
    void TrackObject(CK3dEntity *e, float radius);
    static void OnPhysicsAttribute(CKAttributeType, CKBOOL, CKBeObject *, void *);
    void ClearPhysicsState();
    void DetachObject(CK_ID id);
    void StoreLink(CKBehavior *beh, PhysicsLink &link);
    CKBOOL DestroyLink(CKBehavior *beh, PhysicsLinkType type);
    static CKERROR RetrieveLink(CKBehavior *beh, int setting);
    void StopCars(CK_ID id);
    void DeleteCars();
    int GetPhysicsObjectCount() const;
    PhysicsObject *GetPhysicsObject(CK3dEntity *entity, CKBOOL warn = FALSE);

    void RemovePhysicsObject(CK3dEntity *entity);

    int CreatePhysicsObjectOnParameters(CK3dEntity *target, int convexCount, CKMesh **convexes, CKBOOL useBall,
                                        int concaveCount, CKMesh **concaves, float ballRadius,
                                        CKSTRING collisionSurface, VxVector *shiftMassCenter, CKBOOL fixed,
                                        IVP_Material *material, float mass, CKSTRING collisionGroup, CKBOOL startFrozen,
                                        CKBOOL enableCollision, float linearSpeedDampening,
                                        const VxVector &rotSpeedDampening, const VxVector &rotInertia,
                                        CKBOOL rebuildSurface);

    IVP_Ball *CreatePhysicsBall(CKSTRING name, float mass, float ballRadius, IVP_Material *material,
                                float linearSpeedDampening, const VxVector &rotSpeedDampening,
                                const VxVector &rotInertia, CK3dEntity *entity, CKBOOL startFrozen, CKBOOL fixed,
                                CKSTRING collisionGroup, CKBOOL enableCollision, VxVector *shiftMassCenter);

    IVP_Polygon *CreatePhysicsPolygon(CKSTRING name, float mass, IVP_Material *material, float linearSpeedDampening,
                                      const VxVector &rotSpeedDampening, const VxVector &rotInertia, CK3dEntity *target,
                                      CKBOOL startFrozen, CKBOOL fixed, CKSTRING collisionGroup, CKBOOL enableCollision,
                                      IVP_SurfaceManager *surman, VxVector *shiftMassCenter);

    IVP_Constraint *CreateConstraint(const IVP_Template_Constraint *tmpl)
    {
        return IVP_Controller_Factory::create_constraint(m_Environment, tmpl);
    }

    IVP_Actuator_Spring *CreateSpring(IVP_Template_Spring *tmpl)
    {
        return IVP_Controller_Factory::create_spring(m_Environment, tmpl);
    }

    IVP_Environment *GetEnvironment() const { return m_Environment; }
    void CreateEnvironment();
    void DestroyEnvironment();

    IVP_Time GetSimulationTime() const;

    double GetSimulationTimeStep() const;
    void SetSimulationTimeStep(double step);

    void SetTimeFactor(float factor);

    void GetGravity(VxVector &gravity) const;
    void SetGravity(const VxVector &gravity);

    IVP_SurfaceManager *GetSurfaceByName(const char *name, CKBOOL rebuild);
    void AddCollisionSurface(const char *name, IVP_SurfaceManager *surface, IVP_Compact_Surface *compact,
                             CKBOOL rebuild);
    void DeleteCollisionSurfaces();
    void ClearCollisionSurfaces();

    void OwnMaterial(CK3dEntity *owner, IVP_Material *material);
    void DeleteMaterial(CK_ID owner);
    void DeleteMaterials();

    void ClearLiquidSurfaces();

    static void FillTemplateInfo(IVP_Template_Real_Object *templ, IVP_U_Point *position, IVP_U_Quat *quaternion,
                                 CKSTRING name, float mass, IVP_Material *material, float linearSpeedDampening,
                                 const VxVector &rotSpeedDampening, const VxVector &rotInertia, CK3dEntity *target,
                                 CKBOOL fixed, CKSTRING collisionGroup, IVP_U_Matrix *massCenterMatrix,
                                 VxVector *shiftMassCenter);

    static int AddConvexSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *convex, VxVector *scale);
    static void AddConcaveSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *concave, VxVector *scale);

    void UpdateObjectWorldMatrix(IVP_Real_Object *obj);

    static CKPhysicsManager *GetManager(CKContext *ctx)
    {
        return static_cast<CKPhysicsManager *>(ctx->GetManagerByGuid(PHYSICS_MANAGER_GUID));
    }
    IVP_Real_Object *GetBody(CK3dEntity *entity, CKBOOL warn = FALSE, CKBOOL world = FALSE)
    {
        if (!entity && world && m_Environment)
            return m_Environment->get_static_object();
        PhysicsObject *p = GetPhysicsObject(entity, warn);
        return p ? p->m_RealObject : NULL;
    }

    IVP_U_Vector<PhysicsMaterialOwner> m_MaterialOwners;
    IVP_U_Vector<IVP_Liquid_Surface_Descriptor_Simple> m_LiquidSurfaces;
    IVP_Collision_Filter_Exclusive_Pair *m_CollisionFilterExclusivePair;
    PhysicsCollisionSurfaceTable m_CollisionSurfaces;
    IVP_Environment *m_Environment;
    CKTimeManager *m_TimeManager;
    float m_DeltaTime;
    float m_PhysicsDeltaTime;
    float m_PhysicsTimeFactor;
    PhysicsObjectTable m_PhysicsObjects;
    XArray<CKParameter *> m_Parameters;
    PhysicsCollisionListener m_Listener;
    IVP_Environment *m_Observed;
    PhysicsLinkTable m_Links;
    PhysicsVehicleTable m_Cars;
    int m_Serial, m_Debug;
    bool m_CollectDebug;
    CK_ID m_DebugMaterial;
    CKAttributeType m_ObjectType, m_RayMaterial;
    PhysicsSurfaceTable m_Surfaces;
};

#endif
