#include "PhysicsVehicle.h"
#include "Convert.h"
#include "PhysicsCarSystem.h"
#include "PhysicsRayCar.h"
#include "ivp_cache_object.hxx"
#include "ivu_fpu.hxx"
#include "VxScalar.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

class PhysicsCarNames
{
public:
    PhysicsCarNames() : m_Surface(NULL), m_Group(NULL) {}
    ~PhysicsCarNames()
    {
        delete[] m_Surface;
        delete[] m_Group;
    }

    void SetSurface(CK3dEntity *entity)
    {
        delete[] m_Surface;
        m_Surface = NULL;
        CKMesh *mesh = entity->GetCurrentMesh();
        if (mesh)
        {
            m_Surface = new char[strlen(mesh->GetName()) + 16];
            sprintf(m_Surface, "%s_Surface", mesh->GetName());
        }
    }

    void SetGroup(CK3dEntity *entity)
    {
        delete[] m_Group;
        m_Group = NULL;
        const char *name = entity->GetName();
        size_t length = strlen(name);
        m_Group = new char[length + 1];
        strcpy(m_Group, name);
        if (length > IVP_NO_COLL_GROUP_STRING_LEN)
            m_Group[IVP_NO_COLL_GROUP_STRING_LEN] = 0;
    }

    char *m_Surface;
    char *m_Group;
};

void PhysicsVehicle::Reset()
{
    delete m_CarSystem;
    m_CarSystem = NULL;
}

static CKBOOL ReadCarInput(CKBehavior *beh, int i)
{
    if (!beh->IsInputActive(i))
        return FALSE;
    beh->ActivateInput(i, FALSE);
    return TRUE;
}

float PhysicsVehicle::GetWheelRadius(int i)
{
    CK3dEntity *wheel = m_Wheels[i];
    if (!wheel)
        return 0.0f;
    const VxBbox &box = wheel->GetBoundingBox(TRUE);
    return fabsf(box.Min.y) * PhysicsScale(wheel).y;
}

int PhysicsVehicle::Execute(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    CK3dEntity *e = (CK3dEntity *)beh->GetOwner();

    if (beh->IsInputActive(1))
    {
        beh->ActivateInput(1, FALSE);
        Reset();
        int mask = 3;
        beh->GetInputParameterValue(3, &mask);
        if (mask & 1)
        {
            man->RemoveBody(e);
            m_Chassis = NULL;
        }
        if (mask & 2)
        {
            for (int i = 0; i < 4; ++i)
            {
                if (m_Wheels[i])
                    man->RemoveBody(m_Wheels[i]);
                m_Wheels[i] = NULL;
            }
        }
        beh->ActivateOutput(1, TRUE);
        return CKBR_OK;
    }
    if (beh->IsInputActive(0))
    {
        beh->ActivateInput(0, FALSE);
        m_ControlIndex = beh->GetVersion() >= 0x30000 ? 5 : 4;
        if (!m_CarSystem)
        {
            CKDataArray *chassis = (CKDataArray *)beh->GetInputParameterObject(0);
            if (!chassis)
            {
                context->OutputToConsole((CKSTRING)"You must provide a BODY Data Array", TRUE);
                return CKBR_OK;
            }
            m_Mass = .6f;
            float friction = .4f, elasticity = 1.0f, damping = .1f;
            VxVector rotation(.1f, .1f, .1f), inertia(1, 1, 1), center(0, -.3f, 0);
            float counterTorque = .03f, extraGravity = -.2f, downForceOffset = -.2f;
            m_DownForce = -.5f;
            m_AirSteering = 2.5f;
            float tilt = .45f;
            m_AirRotation = 12.5f;
            m_AirDamping = 15.0f;
            float airSpeed = 10.0f;
            chassis->GetElementValue(0, 0, &m_Mass);
            chassis->GetElementValue(0, 1, &friction);
            chassis->GetElementValue(0, 2, &elasticity);
            chassis->GetElementValue(0, 3, &damping);
            chassis->GetElementValue(0, 4, &rotation);
            chassis->GetElementValue(0, 5, &inertia);
            chassis->GetElementValue(0, 6, &center);
            chassis->GetElementValue(0, 7, &counterTorque);
            chassis->GetElementValue(0, 8, &extraGravity);
            chassis->GetElementValue(0, 9, &m_DownForce);
            chassis->GetElementValue(0, 10, &downForceOffset);
            chassis->GetElementValue(0, 11, &m_AirSteering);
            chassis->GetElementValue(0, 12, &tilt);
            m_TiltCos = (float)cos(tilt);
            chassis->GetElementValue(0, 13, &m_AirRotation);
            chassis->GetElementValue(0, 14, &m_AirDamping);
            chassis->GetElementValue(0, 15, &airSpeed);
            m_AirSpeedSquared = airSpeed * airSpeed;

            CKDataArray *axles = (CKDataArray *)beh->GetInputParameterObject(1);
            if (!axles)
            {
                context->OutputToConsole((CKSTRING)"You must provide a WHEEL & SUSPENSION Data Array", TRUE);
                return CKBR_OK;
            }
            m_WheelMass[0] = m_WheelMass[1] = .1f;
            float wheelFriction[2] = {2.5f, 2.5f};
            float wheelElasticity[2] = {.2f, .2f};
            float wheelDamping[2] = {0, 0};
            float wheelRotation[2] = {.02f, .02f};
            float wheelInertia[2] = {.9f, 1.7f};
            float spring[2] = {14, 10};
            float springDamping[2] = {5, 3};
            float compression[2] = {.2f, .2f};
            float maxForce[2] = {6, 6};
            float stabilizer[2] = {15, 3};
            for (int i = 0; i < 2; ++i)
            {
                axles->GetElementValue(i, 0, &m_WheelMass[i]);
                axles->GetElementValue(i, 1, &wheelFriction[i]);
                axles->GetElementValue(i, 2, &wheelElasticity[i]);
                axles->GetElementValue(i, 3, &wheelDamping[i]);
                axles->GetElementValue(i, 4, &wheelRotation[i]);
                axles->GetElementValue(i, 5, &wheelInertia[i]);
                axles->GetElementValue(i, 6, &spring[i]);
                axles->GetElementValue(i, 7, &springDamping[i]);
                axles->GetElementValue(i, 8, &compression[i]);
                axles->GetElementValue(i, 9, &maxForce[i]);
                axles->GetElementValue(i, 10, &stabilizer[i]);
            }

            CKDataArray *engine = (CKDataArray *)beh->GetInputParameterObject(2);
            if (!engine)
            {
                context->OutputToConsole((CKSTRING)"You must provide a ENGINE & STEERING Data Array", TRUE);
                return CKBR_OK;
            }
            m_SteeringLimit = .7f;
            engine->GetElementValue(0, 0, &m_SteeringLimit);
            m_SteeringSpeed = 30.0f;
            engine->GetElementValue(0, 1, &m_SteeringSpeed);
            m_SteeringRate = .0015f;
            engine->GetElementValue(0, 2, &m_SteeringRate);
            m_EnginePower = .12f;
            engine->GetElementValue(0, 3, &m_EnginePower);
            m_MinRPM = 1500.0f;
            engine->GetElementValue(0, 4, &m_MinRPM);
            m_MaxRPM = 4000.0f;
            engine->GetElementValue(0, 5, &m_MaxRPM);
            m_FrontDrive = .2f;
            engine->GetElementValue(0, 6, &m_FrontDrive);
            m_MaxSpeed = 180.0f;
            engine->GetElementValue(0, 7, &m_MaxSpeed);
            m_BrakeForce[0] = .5f;
            engine->GetElementValue(0, 8, &m_BrakeForce[0]);
            m_BrakeForce[1] = 1.5f;
            engine->GetElementValue(0, 9, &m_BrakeForce[1]);
            const float ratios[5] = {3.8f, 2.2f, 1.3f, 1.0f, .8f};
            for (int i = 0; i < 5; ++i)
            {
                m_GearRatio[i] = ratios[i];
                engine->GetElementValue(0, 10 + i, &m_GearRatio[i]);
            }
            m_Steering = 0;
            m_Gear = 0;
            m_Handbrake = FALSE;
            int flags = 0;
            beh->GetLocalParameterValue(1, &flags);
            m_Analog = flags & 1;
            m_Raycast = flags & 2;
            m_Ackerman = flags & 4;
            m_Manual = beh->GetVersion() <= 0x10000 ? TRUE : flags & 8;

            man->SetPhysicsPrecision();
            PhysicsCarNames names;
            PhysicsObject *body = man->GetPhysicsObject(e);
            names.SetGroup(e);
            if (!body)
            {
                IVP_Material_Simple *material = new IVP_Material_Simple(friction, elasticity);
                CKMesh *mesh = e->GetCurrentMesh();
                if (!mesh)
                {
                    delete material;
                    man->RestorePrecision();
                    return CKBR_OWNERERROR;
                }
                names.SetSurface(e);
                body = man->CreatePhysicsObjectOnParameters(e, 1, &mesh, FALSE, 0, NULL, 0, names.m_Surface, &center,
                                                            FALSE, material, m_Mass, names.m_Group, FALSE, TRUE,
                                                            damping, rotation, inertia, FALSE);
                if (!body)
                {
                    delete material;
                    man->RestorePrecision();
                    return CKBR_OWNERERROR;
                }
            }
            m_Chassis = body->m_RealObject;
            PhysicsObject *wheels[4] = {NULL, NULL, NULL, NULL};
            int count = e->GetChildrenCount();
            for (int i = 0; i < count; ++i)
            {
                CK3dEntity *child = e->GetChild(i);
                const char *name = child->GetName();
                int wheel;
                if (strstr(name, "FL"))
                    wheel = 0;
                else if (strstr(name, "FR"))
                    wheel = 1;
                else if (strstr(name, "BL"))
                    wheel = 2;
                else if (strstr(name, "BR"))
                    wheel = 3;
                else
                    continue;

                m_Wheels[wheel] = child;
                wheels[wheel] = man->GetPhysicsObject(child);
                if (!wheels[wheel])
                {
                    int row = wheel / 2;
                    IVP_Material_Simple *material = new IVP_Material_Simple(wheelFriction[row], wheelElasticity[row]);
                    float radius = GetWheelRadius(wheel);
                    names.SetSurface(child);
                    float d = wheelRotation[row], f = wheelInertia[row];
                    wheels[wheel] = man->CreatePhysicsObjectOnParameters(
                        child, 0, NULL, TRUE, 0, NULL, radius, names.m_Surface, NULL, m_Raycast, material,
                        m_WheelMass[row], names.m_Group, FALSE, TRUE, wheelDamping[row], VxVector(d, d, d),
                        VxVector(f, f, f), FALSE);
                    if (!wheels[wheel])
                    {
                        delete material;
                        man->RestorePrecision();
                        return CKBR_OWNERERROR;
                    }
                }
                if (wheel == 2)
                    m_Radius = GetWheelRadius(2);
            }

            IVP_Template_Car_System t(4, 2);
            t.car_body = m_Chassis;
            t.fast_turn_factor = 1.0f;
            for (int i = 0; i < 4; ++i)
            {
                IVP_Real_Object *wheel = t.car_wheel[i] = wheels[i]->m_RealObject;
                t.friction_of_wheel[i] = (float)wheel->l_default_material->get_friction_factor();
                t.wheel_radius[i] = wheel->get_geom_radius();
                VxVector local;
                m_Wheels[i]->GetPosition(&local, e);
                const VxVector &s = body->m_WorldScale;
                t.wheel_pos_Bos[i].set(local.x * s.x, local.y * s.y, local.z * s.z);
                int row = i / 2;
                t.spring_constant[i] = spring[row];
                t.spring_dampening[i] = springDamping[row];
                t.spring_dampening_compression[i] = compression[row];
                t.max_body_force[i] = maxForce[row];
            }
            const VxScalarContext math;
            for (int i = 0; i < 2; ++i)
            {
                t.wheel_max_rotation_speed[i] =
                    (math.Load(m_MaxSpeed) * .4458333333333333 / t.wheel_radius[i]).ToFloat();
                t.stabilizer_constant[i] = stabilizer[i];
            }
            t.body_counter_torque_factor = counterTorque;
            t.body_down_force_vertical_offset = downForceOffset;
            m_PhysicsManager = man;
            const IVP_U_Point *g = man->GetEnvironment()->get_gravity();
            VxScalar magnitude =
                (math.Load(g->k[0]) * g->k[0] + math.Load(g->k[1]) * g->k[1] + math.Load(g->k[2]) * g->k[2])
                    .SquareRoot();
            t.extra_gravity_force_value = (magnitude * m_Mass * extraGravity).ToFloat();
            if (m_Raycast)
                m_CarSystem = new PhysicsRayCar(man, &t);
            else
            {
                IVP_FPU_Precision_Scope precision(53);
                m_CarSystem = new PhysicsCarSystem(man->GetEnvironment(), &t);
            }
            beh->ActivateOutput(0, TRUE);
        }
    }

    if (!m_CarSystem)
    {
        man->RestorePrecision();
        return CKBR_OK;
    }
    Update(behcontext);
    m_Chassis->ensure_in_simulation();
    man->RestorePrecision();
    return CKBR_ACTIVATENEXTFRAME;
}

void PhysicsVehicle::Update(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    const VxScalarContext math;
    float delta = (math.Load(behcontext.DeltaTime) * .001f).ToFloat();
    int offset = m_ControlIndex;
    float speed = (float)m_CarSystem->get_body_speed(IVP_INDEX_Z);
    beh->SetOutputParameterValue(0, &speed);
    int brake = m_Analog ? 2 : 6;
    if (m_Analog)
    {
        float turn = 0.0f;
        beh->GetInputParameterValue(offset + 1, &turn);
        if (turn > 1.0f)
            turn = 1.0f;
        if (turn < -1.0f)
            turn = -1.0f;
        m_Steering = turn * m_SteeringLimit;
    }
    else
    {
        float turn = 0.0f;
        if (ReadCarInput(beh, 5))
            turn = m_SteeringRate;
        if (ReadCarInput(beh, 4))
            turn -= m_SteeringRate;
        if (turn != 0.0f)
            m_Steering = (math.Load(turn) * delta + m_Steering).ToFloat();
        else if (beh->GetVersion() <= 0x10000)
        {
            VxScalar correction = math.Load(m_SteeringRate) * m_Steering * delta;
            m_Steering = (math.Load(m_Steering) - (correction + correction)).ToFloat();
        }
        else
        {
            VxScalar angle = math.Load(m_Steering > 0 ? -m_SteeringRate : m_SteeringRate) * delta + m_Steering;
            m_Steering = angle * m_Steering <= 0.0f ? 0.0f : angle.ToFloat();
        }
        float minimum = (math.Load(m_SteeringLimit) * .1f).ToFloat();
        VxScalar limit = math.Load(minimum);
        if (m_SteeringSpeed != 0.0f)
            limit = math.Load(speed) / m_SteeringSpeed * (math.Load(minimum) - m_SteeringLimit) + m_SteeringLimit;
        if (limit < minimum)
            limit = math.Load(minimum);
        if (m_Steering > limit)
            m_Steering = limit.ToFloat();
        if (m_Steering < -limit)
            m_Steering = -limit.ToFloat();
    }
    if (m_Ackerman)
        m_CarSystem->do_steering(m_Steering);
    else
    {
        m_CarSystem->do_steering_wheel(IVP_FRONT_RIGHT, m_Steering);
        m_CarSystem->do_steering_wheel(IVP_FRONT_LEFT, m_Steering);
    }
    CKBOOL lock = ReadCarInput(beh, brake);
    if (lock != m_Handbrake)
    {
        m_Handbrake = lock;
        m_CarSystem->fix_wheel((IVP_POS_WHEEL)2, lock ? IVP_TRUE : IVP_FALSE);
        m_CarSystem->fix_wheel((IVP_POS_WHEEL)3, lock ? IVP_TRUE : IVP_FALSE);
    }
    float booster = ReadCarInput(beh, brake + 1) ? 3.0f : 0.0f;
    float drive = 0.0f;
    if (m_Analog)
        beh->GetInputParameterValue(offset, &drive);
    else
    {
        if (ReadCarInput(beh, 2))
            drive += 1.0f;
        if (ReadCarInput(beh, 3))
            drive -= 1.0f;
    }
    drive += booster;
    float braking = 0.0f;
    if (drive * speed < 0.0f && fabsf(speed) > 4.0f)
    {
        braking = fabsf(drive);
        drive = 0.0f;
    }
    if ((fabsf(speed) < 4.0f && fabsf(drive) < .1f) ||
        (fabsf(speed) > math.Load(m_MaxSpeed) * (1.0 / 3.6) && drive > 0.0f))
    {
        drive = 0.0f;
        braking = .05f;
    }

    float rotations = 0;
    for (int i = 0; i < 4; ++i)
        rotations =
            (math.Load(m_CarSystem->get_wheel_angular_velocity((IVP_POS_WHEEL)i)).Absolute() + rotations).ToFloat();
    const float first = m_GearRatio[0];
    const float rpmBase = (math.Load(rotations) * .039788734f * first * 60.0f).ToFloat();
    const float high = m_MaxRPM, low = m_MinRPM;
    if (m_Manual)
    {
        if (ReadCarInput(beh, brake + 2) && m_Gear < 4)
            ++m_Gear;
        if (ReadCarInput(beh, brake + 3) && m_Gear > 0)
            --m_Gear;
    }
    else
    {
        while (m_Gear < 4 && rpmBase * m_GearRatio[m_Gear] > high)
        {
            ++m_Gear;
            beh->ActivateOutput(2, TRUE);
        }
        while (m_Gear > 0 && rpmBase * m_GearRatio[m_Gear] < low)
        {
            --m_Gear;
            beh->ActivateOutput(3, TRUE);
        }
    }
    float ratio = m_GearRatio[m_Gear];
    float rpm = rpmBase * ratio;
    beh->SetOutputParameterValue(1, &m_Gear);
    beh->SetOutputParameterValue(2, &rpm);
    if (m_Handbrake)
    {
        drive = 0;
        braking = .4f;
    }
    PhysicsRayCar *rayCar = m_Raycast ? (PhysicsRayCar *)m_CarSystem : NULL;
    if (rayCar && rayCar->m_Friction[2] > 0.0f && rayCar->m_Friction[3] > 0.0f)
    {
        const IVP_U_Float_Point &velocity = m_Chassis->get_core()->speed;
        VxVector direction(velocity.k[0], velocity.k[1], velocity.k[2]);
        rayCar->m_SpeedSquared = (math.Load(direction.x) * direction.x + math.Load(direction.y) * direction.y +
                                  math.Load(direction.z) * direction.z)
                                     .ToFloat();
        if (rayCar->m_SpeedSquared > 0.0f)
        {
            CK3dEntity *body = (CK3dEntity *)m_Chassis->client_data;
            PhysicsNormalize(direction);
            const VxMatrix &matrix = body->GetWorldMatrix();
            float alignment = (math.Load(direction.z) * matrix[2][2] + math.Load(direction.y) * matrix[2][1] +
                               math.Load(direction.x) * matrix[2][0])
                                  .ToFloat();
            float turnSpeed = alignment > m_TiltCos
                                  ? (math.Load(m_AirSteering) * m_SteeringRate * m_Mass * m_Steering * delta).ToFloat()
                                  : 0.0f;
            IVP_U_Float_Point rotation(0, turnSpeed, 0);
            m_Chassis->async_add_rot_speed_object_cs(&rotation);

            double angle = acos(fabsf(alignment) > 1.0f ? 1.0 : fabsf(alignment));
            VxScalar acceleration = math.Load(angle) * m_AirRotation;
            if (rayCar->m_SpeedSquared < m_AirSpeedSquared)
                acceleration = acceleration + m_AirDamping;
            VxVector push(0, 0, (math.Load(m_Radius) * m_Mass * acceleration * drive * delta).ToFloat());
            body->TransformVector(&push, &push);
            IVP_U_Float_Point change(push.x, push.y, push.z);
            m_Chassis->async_add_speed_object_ws(&change);
        }
    }
    float front = m_FrontDrive;
    float force = high > 0 ? (math.Load(ratio) * m_EnginePower * first * drive * 42000.0f /
                              (math.Load(high) * m_Radius * 6.283185307179586))
                                 .ToFloat()
                           : 0.0f;
    const IVP_U_Point *g = m_PhysicsManager->GetEnvironment()->get_gravity();
    VxScalar gravity =
        (math.Load(g->k[0]) * g->k[0] + math.Load(g->k[1]) * g->k[1] + math.Load(g->k[2]) * g->k[2]).SquareRoot();
    VxScalar wheels = math.Load(m_WheelMass[0]) + m_WheelMass[1];
    float brakeLoad = (gravity * (wheels + wheels + m_Mass) * braking).ToFloat();
    for (int j = 0; j < 4; ++j)
    {
        IVP_POS_WHEEL wheel = static_cast<IVP_POS_WHEEL>(j);
        VxScalar share = j < 2 ? math.Load(front) : math.Load(1.0) - front;
        float torque = (share * m_Radius * force * -.5).ToFloat();
        if (braking > 0)
        {
            torque = (math.Load(m_BrakeForce[j / 2]) * m_Radius * brakeLoad * .5).ToFloat();
            if (m_CarSystem->get_wheel_angular_velocity(wheel) > 0)
                torque = -torque;
        }
        m_CarSystem->change_wheel_torque(wheel, torque);
    }
    IVP_Cache_Object *cache = m_Chassis->get_cache_object();
    float downforce = 0.0f;
    if (fabs(cache->m_world_f_object.get_elem(1, 1)) < .5)
        downforce = (gravity * m_DownForce * m_Mass).ToFloat();
    cache->remove_reference();
    m_CarSystem->change_body_downforce(downforce);
    m_CarSystem->update_body_countertorque();
    CKDataArray *skid = (CKDataArray *)beh->GetInputParameterObject(4);
    if (skid)
    {
        IVP_Wheel_Skid_Info info[4];
        m_CarSystem->get_skid_info(info);
        for (int i = 0; i < 4; ++i)
        {
            IVP_U_Float_Point &p = info[i].last_contact_position_ws;
            VxVector v(p.k[0], p.k[1], p.k[2]);
            float value = info[i].last_skid_value;
            skid->SetElementValue(i, 0, &value);
            skid->SetElementValue(i, 1, &v);
        }
        if (rayCar)
        {
            for (int i = 0; i < 4; ++i)
            {
                VxVector normal = PhysicsVector(rayCar->m_Normal[i]);
                skid->SetElementValue(i, 2, &normal);
                skid->SetElementValue(i, 3, &rayCar->m_Friction[i]);
            }
        }
        else
        {
            IVP_U_Float_Point up(0, 1, 0), normal;
            m_Chassis->transform_vector_to_world_coords(&up, &normal);
            VxVector n = PhysicsVector(normal);
            for (int i = 0; i < 4; ++i)
                skid->SetElementValue(i, 2, &n);
        }
    }
}
