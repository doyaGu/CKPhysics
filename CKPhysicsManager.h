// IVP geometry and material support adapted from physics_RT/CKIpionManager (Apache-2.0).
// Modified for the Virtools Physics manager.
#ifndef PHYSICS_CKPHYSICSMANAGER_H
#define PHYSICS_CKPHYSICSMANAGER_H

#include "CKAll.h"
#include "CKAttributeManager.h"
#include "CKContext.h"
#include "XNHashTable.h"
#include "XArray.h"
#include "XList.h"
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

#define VIRTOOLS_GUID CKGUID(0x56495254, 0x4f4f4c53)
#define PHYSICS_MANAGER_GUID CKGUID(0x02b90b3d, 0x518d34df)

class PhysicsCollisionSurface
{
public:
    PhysicsCollisionSurface(IVP_SurfaceManager *surfaceManager = NULL, IVP_Compact_Surface *compactSurface = NULL)
        : m_SurfaceManager(surfaceManager), m_CompactSurface(compactSurface), m_Save(FALSE), m_Rebuild(FALSE)
    {
    }

    IVP_SurfaceManager *m_SurfaceManager;
    IVP_Compact_Surface *m_CompactSurface;
    CKBOOL m_Save;
    CKBOOL m_Rebuild;
};
typedef XNHashTable<PhysicsCollisionSurface, XString> PhysicsCollisionSurfaceTable;

class PhysicsObject
{
public:
    PhysicsObject()
        : m_SurfaceManager(NULL), m_RealObject(NULL), m_Material(NULL), m_WorldScale(1.0f, 1.0f, 1.0f), m_Motion(NULL),
          m_LastTick(CKDWORD(-1))
    {
    }
    IVP_SurfaceManager *m_SurfaceManager;
    IVP_Real_Object *m_RealObject;
    IVP_Material *m_Material;
    VxVector m_WorldScale;
    class IVP_Controller_Motion *m_Motion;
    CKDWORD m_LastTick;
    XArray<int> m_Collisions;
    XList<IVP_Real_Object *> m_Contacts;
};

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

class CKPhysicsManager;
class PhysicsVehicle;
class PhysicsRayCar;

struct PhysicsCollision
{
    IVP_U_Float_Point m_Normal;
    IVP_U_Float_Point m_Speed;
    IVP_U_Point m_Position;
    IVP_Real_Object *m_Objects[2];
};

class PhysicsCollisionListener : public IVP_Listener_Collision
{
public:
    explicit PhysicsCollisionListener(CKPhysicsManager *manager)
        : IVP_Listener_Collision(IVP_LISTENER_COLLISION_CALLBACK_POST_COLLISION |
                                 IVP_LISTENER_COLLISION_CALLBACK_FRICTION),
          m_Manager(manager)
    {
    }

    virtual void event_post_collision(IVP_Event_Collision *event);
    virtual void event_friction_created(IVP_Event_Friction *event);
    virtual void event_friction_deleted(IVP_Event_Friction *event);

    CKPhysicsManager *m_Manager;
    XArray<PhysicsCollision> m_Collisions;
};

struct PhysicsSpringData
{
    VxVector m_Positions[2];
    CK3dEntity *m_Entities[2];
};

struct PhysicsSpringHash
{
    int operator()(const IVP_Actuator_Two_Point *spring) const { return (int)((size_t)spring >> 8); }
};

typedef XNHashTable<PhysicsSpringData, IVP_Actuator_Two_Point *, PhysicsSpringHash> PhysicsSpringTable;

enum PhysicsLinkType
{
    PHYSICS_SPRING,
    PHYSICS_MOTOR,
    PHYSICS_CONSTRAINT
};

class CKPhysicsManager : public CKBaseManager
{
    friend class PhysicsCollisionListener;

public:
    explicit CKPhysicsManager(CKContext *context);
    virtual ~CKPhysicsManager();

    virtual CKStateChunk *SaveData(CKFile *file);
    virtual CKERROR LoadData(CKStateChunk *chunk, CKFile *file);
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

    void RemoveBody(CK3dEntity *ent, CKBOOL silent = FALSE);
    void DeleteStoredSurface(const char *name);
    void RegisterAttributes();
    void DrawSprings(CKRenderContext *rc);
    void DrawSurfaces(CKRenderContext *rc);
    static void OnPhysicsAttribute(CKAttributeType, CKBOOL, CKBeObject *, void *);
    void SetPhysicsPrecision();
    void RestorePrecision();
    void DetachObject(CK3dEntity *entity);
    void StoreLink(CKBehavior *beh, PhysicsLinkType type, IVP_Controller *controller, CK3dEntity *first,
                   CK3dEntity *second);
    IVP_Controller *GetController(int handle, PhysicsLinkType type);
    void AddSpring(IVP_Actuator_Two_Point *spring, IVP_Template_Two_Point *tmpl);
    void RegisterVehicle(PhysicsVehicle *vehicle);
    void UnregisterVehicle(PhysicsVehicle *vehicle);
    CKBOOL DestroyLink(CKBehavior *beh, PhysicsLinkType type);
    static CKERROR RetrieveLink(CKBehavior *beh, int setting);
    void StopCars(CK_ID id);
    PhysicsObject *GetPhysicsObject(CK3dEntity *entity, CKBOOL warn = FALSE, CKBOOL world = FALSE);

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

    IVP_Environment *GetEnvironment();
    void DestroyEnvironment();

    IVP_Time GetSimulationTime() const;

    double GetSimulationTimeStep() const;
    void SetSimulationTimeStep(double step);

    void SetTimeFactor(float factor);

    void GetGravity(VxVector &gravity) const;
    void SetGravity(const VxVector &gravity);

    IVP_SurfaceManager *GetSurfaceByName(const char *name, CKBOOL rebuild);
    void AddCollisionSurface(const char *name, IVP_SurfaceManager *surface, IVP_Compact_Surface *compact,
                             CKBOOL save, CKBOOL rebuild);
    void DeleteCollisionSurfaces(CKBOOL rebuildOnly);
    void SaveCollisionSurfaces(CKStateChunk *chunk);
    CKERROR LoadCollisionSurfaces(CKStateChunk *chunk);

    static void FillTemplateInfo(IVP_Template_Real_Object *templ, IVP_U_Point *position, IVP_U_Quat *quaternion,
                                 CKSTRING name, float mass, IVP_Material *material, float linearSpeedDampening,
                                 const VxVector &rotSpeedDampening, const VxVector &rotInertia, CK3dEntity *target,
                                 CKBOOL fixed, CKSTRING collisionGroup, IVP_U_Matrix *massCenterMatrix,
                                 VxVector *shiftMassCenter);

    CKBOOL AddConvexSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *convex, VxVector *scale);
    CKBOOL AddConcaveSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *concave, VxVector *scale);

    void UpdateObjectWorldMatrix(CK3dEntity *entity);

    static CKPhysicsManager *GetManager(CKContext *ctx)
    {
        return static_cast<CKPhysicsManager *>(ctx->GetManagerByGuid(PHYSICS_MANAGER_GUID));
    }
    IVP_Real_Object *GetBody(CK3dEntity *entity, CKBOOL warn = FALSE, CKBOOL world = FALSE)
    {
        PhysicsObject *p = GetPhysicsObject(entity, warn, world);
        return p ? p->m_RealObject : NULL;
    }

    PhysicsCollisionListener *m_Listener;
    XArray<IVP_Liquid_Surface_Descriptor_Simple *> m_LiquidSurfaces;
    PhysicsCollisionSurfaceTable m_CollisionSurfaces;
    IVP_Environment *m_Environment;
    float m_DeltaTime;
    float m_PhysicsDeltaTime;
    float m_PhysicsTimeFactor;
    CKAttributeType m_ObjectType;
    CKAttributeType m_RayMaterial;
    PhysicsObject m_FixedObject;
    XArray<CKParameter *> m_Parameters;
    XArray<PhysicsRayCar *> m_RayCars;
    CKWORD m_FPUControlWord;
    CKBOOL m_CollectDebug;
    int m_Debug;
    CKMaterial *m_DefaultMaterial;
    CK_ID m_DebugMaterial;
    PhysicsSpringTable m_Springs;
};

#if defined(_M_IX86)
typedef char PhysicsCollisionSize[sizeof(PhysicsCollision) == 0x48 ? 1 : -1];
typedef char PhysicsListenerSize[sizeof(PhysicsCollisionListener) == 0x18 ? 1 : -1];
typedef char PhysicsSpringDataSize[sizeof(PhysicsSpringData) == 0x20 ? 1 : -1];
typedef char PhysicsObjectSize[sizeof(PhysicsObject) == 0x34 ? 1 : -1];
typedef char PhysicsManagerSize[sizeof(CKPhysicsManager) == 0xe0 ? 1 : -1];
#endif

#endif
