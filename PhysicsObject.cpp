// IVP geometry and material support adapted from physics_RT/CKIpionManager (Apache-2.0).
// Modified for the Virtools Physics manager.
#include "CKPhysicsManager.h"
#include "Convert.h"
#include "CKTimeManager.h"
#include "CKMesh.h"
#include "CK3dEntity.h"
#include "CK3dObject.h"
#include "CKParameterOut.h"
#include "VxMatrix.h"
#include "VxWindowFunctions.h"
#include "VxScalar.h"

#include "ivp_performancecounter.hxx"
#include "ivp_surbuild_pointsoup.hxx"
#include "ivp_surman_polygon.hxx"
#include "ivu_fpu.hxx"

#include "ivp_template_surbuild.hxx"
#include "ivp_compact_ledge.hxx"
#include <string.h>
#include <float.h>
#include <math.h>

PhysicsObject *CKPhysicsManager::GetPhysicsObject(CK3dEntity *entity, CKBOOL warn, CKBOOL world)
{
    if (!entity)
        return world ? &m_FixedObject : NULL;

    CKParameterOut *parameter = entity->GetAttributeParameter(m_ObjectType);
    if (!parameter)
    {
        if (warn)
            m_Context->OutputToConsoleEx("You must Physicallize %s ...", entity->GetName());
        return NULL;
    }
    PhysicsObject **object = (PhysicsObject **)parameter->GetWriteDataPtr();
    return object ? *object : NULL;
}

int CKPhysicsManager::CreatePhysicsObjectOnParameters(
    CK3dEntity *target, int convexCount, CKMesh **convexes, CKBOOL useBall, int concaveCount, CKMesh **concaves,
    float ballRadius, CKSTRING collisionSurface, VxVector *shiftMassCenter, CKBOOL fixed, IVP_Material *material,
    float mass, CKSTRING collisionGroup, CKBOOL startFrozen, CKBOOL enableCollision, float linearSpeedDampening,
    const VxVector &rotSpeedDampening, const VxVector &rotInertia, CKBOOL rebuildSurface)
{
    if (!target || convexCount < 0 || (convexCount && !convexes) || (concaveCount && !concaves))
        return CKERR_INVALIDPARAMETER;
    if (GetPhysicsObject(target))
        return CKERR_ALREADYPRESENT;

    VxVector scale = PhysicsScale(target);
    VxVector offset;
    if (shiftMassCenter)
    {
        offset.Set(shiftMassCenter->x * scale.x, shiftMassCenter->y * scale.y, shiftMassCenter->z * scale.z);
        shiftMassCenter = &offset;
    }

    IVP_Real_Object *obj = NULL;
    IVP_SurfaceManager *surman = NULL;
    if (useBall || !collisionSurface || !*collisionSurface)
    {
        if (!useBall)
            enableCollision = FALSE;
        obj =
            CreatePhysicsBall(target->GetName(), mass, ballRadius, material, linearSpeedDampening, rotSpeedDampening,
                              rotInertia, target, startFrozen, fixed, collisionGroup, enableCollision, shiftMassCenter);
    }
    else
    {
        surman = GetSurfaceByName(collisionSurface, rebuildSurface);
        if (!surman)
        {
            IVP_SurfaceBuilder_Ledge_Soup builder;
            int ledgeCount = 0;

            if (convexCount > 0)
            {
                for (int i = 0; i < convexCount; i++)
                {
                    if (convexes[i])
                    {
                        if (!AddConvexSurface(&builder, convexes[i], &scale))
                            return CKERR_INVALIDPARAMETER;
                        ++ledgeCount;
                    }
                }
            }

            CKBOOL hull = concaveCount < 0;
            if (hull)
                concaveCount = -concaveCount;
            if (concaveCount > 0)
            {
                for (int i = 0; i < concaveCount; i++)
                {
                    if (concaves[i])
                    {
                        if (!AddConcaveSurface(&builder, concaves[i], &scale))
                            return CKERR_INVALIDPARAMETER;
                        ++ledgeCount;
                    }
                }
            }

            if (ledgeCount != 0)
            {
                IVP_Template_Surbuild_LedgeSoup options;
                options.build_root_convex_hull = hull ? IVP_TRUE : IVP_FALSE;
                IVP_Compact_Surface *compactSurface = builder.compile(&options);
                if (compactSurface)
                {
                    surman = new IVP_SurfaceManager_Polygon(compactSurface);
                    if (surman)
                        AddCollisionSurface(collisionSurface, surman, compactSurface, FALSE, rebuildSurface);
                    else
                        ivp_free_aligned(compactSurface);
                }
            }
            else
            {
                m_Context->OutputToConsoleEx("Error: no mesh for %s !\n", target->GetName());
            }
        }

        if (!surman)
            return CKERR_INVALIDPARAMETER;

        obj =
            CreatePhysicsPolygon(target->GetName(), mass, material, linearSpeedDampening, rotSpeedDampening, rotInertia,
                                 target, startFrozen, fixed, collisionGroup, enableCollision, surman, shiftMassCenter);
    }

    if (!obj)
    {
        m_Context->OutputToConsoleEx("Error: failed to create physics object for %s !\n", target->GetName());
        return CKERR_INVALIDPARAMETER;
    }

    // IVP reserves the last byte for a terminator. Retail compares all eight bytes.
    if (collisionGroup && strlen(collisionGroup) >= IVP_NO_COLL_GROUP_STRING_LEN)
        memcpy(obj->nocoll_group_ident, collisionGroup, IVP_NO_COLL_GROUP_STRING_LEN);

    PhysicsObject *po = new PhysicsObject;
    po->m_SurfaceManager = surman;
    po->m_RealObject = obj;
    po->m_Material = material;
    po->m_WorldScale = scale;
    target->SetAttribute(m_ObjectType);
    obj->client_data = target;
    CKParameterOut *parameter = target->GetAttributeParameter(m_ObjectType);
    if (!parameter || parameter->SetValue(&po, sizeof(po)) != CK_OK)
    {
        obj->delete_silently();
        delete po;
        target->RemoveAttribute(m_ObjectType);
        return CKERR_INVALIDPARAMETER;
    }
    return CK_OK;
}

IVP_Ball *CKPhysicsManager::CreatePhysicsBall(CKSTRING name, float mass, float ballRadius, IVP_Material *material,
                                              float linearSpeedDampening, const VxVector &rotSpeedDampening,
                                              const VxVector &rotInertia, CK3dEntity *target, CKBOOL startFrozen,
                                              CKBOOL fixed, CKSTRING collisionGroup, CKBOOL enableCollision,
                                              VxVector *shiftMassCenter)
{
    SetPhysicsPrecision();
    IVP_Template_Real_Object objectTemplate;
    IVP_U_Point position;
    IVP_U_Quat quaternion;
    IVP_U_Matrix massCenter;

    FillTemplateInfo(&objectTemplate, &position, &quaternion, name, mass, material, linearSpeedDampening,
                     rotSpeedDampening, rotInertia, target, fixed, collisionGroup, &massCenter, shiftMassCenter);

    IVP_Template_Ball ballTemplate;
    ballTemplate.radius = ballRadius;

    // Store the unit sphere inertia once. Scale by the axis factor and mass
    // in the same register before storing the final moment.
    const VxScalarContext math;
    float inertia = (math.Load(ballRadius) * ballRadius * .4f).ToFloat();
    float bodyMass = mass < P_RES_EPS ? 1.0f : mass;
    objectTemplate.rot_inertia_is_factor = IVP_FALSE;
    for (int i = 0; i < 3; ++i)
        objectTemplate.rot_inertia.k[i] = (math.Load(inertia) * objectTemplate.rot_inertia.k[i] * bodyMass).ToFloat();

    IVP_Ball *ball = GetEnvironment()->create_ball(&ballTemplate, &objectTemplate, &quaternion, &position);
    if (ball)
    {
        if (!startFrozen)
            ball->ensure_in_simulation();
        if (enableCollision)
            ball->enable_collision_detection();
    }

    RestorePrecision();
    return ball;
}

IVP_Polygon *CKPhysicsManager::CreatePhysicsPolygon(CKSTRING name, float mass, IVP_Material *material,
                                                    float linearSpeedDampening, const VxVector &rotSpeedDampening,
                                                    const VxVector &rotInertia, CK3dEntity *target, CKBOOL startFrozen,
                                                    CKBOOL fixed, CKSTRING collisionGroup, CKBOOL enableCollision,
                                                    IVP_SurfaceManager *surman, VxVector *shiftMassCenter)
{
    SetPhysicsPrecision();
    IVP_Template_Real_Object objectTemplate;
    IVP_U_Point position;
    IVP_U_Quat quaternion;
    IVP_U_Matrix massCenter;

    FillTemplateInfo(&objectTemplate, &position, &quaternion, name, mass, material, linearSpeedDampening,
                     rotSpeedDampening, rotInertia, target, fixed, collisionGroup, &massCenter, shiftMassCenter);

    IVP_U_Float_Point inertia;
    surman->get_rotation_inertia(&inertia);
    const VxScalarContext math;
    float bodyMass = mass < P_RES_EPS ? 1.0f : mass;
    objectTemplate.rot_inertia_is_factor = IVP_FALSE;
    for (int i = 0; i < 3; ++i)
        objectTemplate.rot_inertia.k[i] =
            (math.Load(inertia.k[i]) * objectTemplate.rot_inertia.k[i] * bodyMass).ToFloat();

    IVP_Polygon *polygon = GetEnvironment()->create_polygon(surman, &objectTemplate, &quaternion, &position);
    if (polygon)
    {
        if (!startFrozen)
            polygon->ensure_in_simulation();
        if (enableCollision)
            polygon->enable_collision_detection();
    }

    RestorePrecision();
    return polygon;
}

void CKPhysicsManager::FillTemplateInfo(IVP_Template_Real_Object *templ, IVP_U_Point *position, IVP_U_Quat *quaternion,
                                        CKSTRING name, float mass, IVP_Material *material, float linearSpeedDampening,
                                        const VxVector &rotSpeedDampening, const VxVector &rotInertia,
                                        CK3dEntity *target, CKBOOL fixed, CKSTRING collisionGroup,
                                        IVP_U_Matrix *massCenterMatrix, VxVector *shiftMassCenter)
{
    templ->mass = mass;
    templ->material = material;
    templ->physical_unmoveable = fixed ? IVP_TRUE : IVP_FALSE;
    templ->set_name(name);
#if PHYSICS_STABLE_ENTITY_ORDER
    templ->client_data = target;
#endif
    templ->rot_inertia_is_factor = IVP_TRUE;
    templ->rot_inertia.set(rotInertia.x, rotInertia.y, rotInertia.z);
    templ->rot_speed_damp_factor.set(rotSpeedDampening.x, rotSpeedDampening.y, rotSpeedDampening.z);
    templ->speed_damp_factor = linearSpeedDampening;
    char group[IVP_NO_COLL_GROUP_STRING_LEN];
    if (collisionGroup)
    {
        strncpy(group, collisionGroup, sizeof(group) - 1);
        group[sizeof(group) - 1] = 0;
        templ->set_nocoll_group_ident(group);
    }
    if (shiftMassCenter)
    {
        IVP_U_Point offset(shiftMassCenter->x, shiftMassCenter->y, shiftMassCenter->z);
        massCenterMatrix->init();
        massCenterMatrix->shift_os(&offset);
        templ->mass_center_override = massCenterMatrix;
    }

    VxMatrix mat = target ? target->GetWorldMatrix() : VxMatrix::Identity();

    position->k[0] = mat[3][0];
    position->k[1] = mat[3][1];
    position->k[2] = mat[3][2];
    *quaternion = PhysicsOrientation(mat);
}

CKBOOL CKPhysicsManager::AddConvexSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *convex, VxVector *scale)
{
    if (!builder)
        return FALSE;

    SetPhysicsPrecision();
    VxVector s = (scale) ? *scale : VxVector(1.0f, 1.0f, 1.0f);

    const int vertexCount = convex->GetVertexCount();
    CKDWORD stride;
    VxVector *pos = (VxVector *)convex->GetPositionsPtr(&stride);

    VxVector **vertices = new VxVector *[vertexCount];

    int count = 0;
    VxVector **ptr = vertices;
    for (int j = 0; j < vertexCount; ++j, pos = (VxVector *)((CKBYTE *)pos + stride))
    {
        // Filter out duplicate vertices
        int i;
        for (i = 0; i < count; ++i)
        {
            double dx = (double)pos->x - vertices[i]->x;
            double dy = (double)pos->y - vertices[i]->y;
            double dz = (double)pos->z - vertices[i]->z;
            if (sqrt(dx * dx + dy * dy + dz * dz) <= FLT_EPSILON)
                break;
        }
        if (i == count)
        {
            *ptr++ = pos;
            ++count;
        }
    }

    IVP_U_Vector<IVP_U_Point> points(count);
    IVP_U_Point *pts = new IVP_U_Point[count];
    const VxScalarContext math;
    for (int p = 0; p < count; ++p)
    {
        const VxVector *vertex = vertices[p];
        for (int axis = 0; axis < 3; ++axis)
            pts[p].k[axis] = (math.Load((*vertex)[axis]) * s[axis]).ToDouble();

        points.add(&pts[p]);
    }

    delete[] vertices;

    IVP_Compact_Ledge *ledge = IVP_SurfaceBuilder_Pointsoup::convert_pointsoup_to_compact_ledge(&points);
    if (ledge)
        builder->insert_ledge(ledge);
    RestorePrecision();
    delete[] pts;
    return ledge != NULL;
}

CKBOOL CKPhysicsManager::AddConcaveSurface(IVP_SurfaceBuilder_Ledge_Soup *builder, CKMesh *concave, VxVector *scale)
{
    if (!builder)
        return FALSE;

    SetPhysicsPrecision();
    VxVector s = (scale) ? *scale : VxVector(1.0f, 1.0f, 1.0f);

    VxVector vertex1, vertex2, vertex3;
    IVP_U_Vector<IVP_U_Point> points(3);
    IVP_U_Point point1, point2, point3;
    points.add(&point1);
    points.add(&point2);
    points.add(&point3);

    typedef XNHashTable<int, CKMaterial *> MaterialTable;
    MaterialTable materials;
    for (int m = 0; m < concave->GetMaterialCount(); ++m)
        materials.Insert(concave->GetMaterial(m), m + 1);

    const int faceCount = concave->GetFaceCount();
    for (int i = 0; i < faceCount; ++i)
    {
        int vi1, vi2, vi3;
        concave->GetFaceVertexIndex(i, vi1, vi2, vi3);
        concave->GetVertexPosition(vi1, &vertex1);
        concave->GetVertexPosition(vi2, &vertex2);
        concave->GetVertexPosition(vi3, &vertex3);
        VxVector t1 = vertex1 * s;
        VxVector t2 = vertex2 * s;
        VxVector t3 = vertex3 * s;
        point1.set(t1.x, t1.y, t1.z);
        point2.set(t2.x, t2.y, t2.z);
        point3.set(t3.x, t3.y, t3.z);

        IVP_Compact_Ledge *ledge = IVP_SurfaceBuilder_Pointsoup::convert_pointsoup_to_compact_ledge(&points);
        if (!ledge)
        {
            RestorePrecision();
            return FALSE;
        }
        builder->insert_ledge(ledge);
        MaterialTable::Iterator index = materials.Find(concave->GetFaceMaterial(i));
        if (index != materials.End())
            ledge->set_client_data(*index);
    }
    RestorePrecision();
    return TRUE;
}

void CKPhysicsManager::UpdateObjectWorldMatrix(CK3dEntity *ent)
{
    PhysicsObject *object = GetPhysicsObject(ent);
    if (!object || !object->m_RealObject)
        return;

    IVP_U_Matrix mat;
    object->m_RealObject->get_m_world_f_object_AT(&mat);

    VxMatrix m;

    // Transpose
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            m[j][i] = (float)mat.get_elem(i, j);
    m[0][3] = 0.0f;
    m[1][3] = 0.0f;
    m[2][3] = 0.0f;

    m[3][0] = (float)mat.vv.k[0];
    m[3][1] = (float)mat.vv.k[1];
    m[3][2] = (float)mat.vv.k[2];
    m[3][3] = 1.0f;

    ent->SetWorldMatrix(m);
    ent->SetScale(&object->m_WorldScale, FALSE, TRUE);
}
