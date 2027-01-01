#include "PhysicsVehicle.h"
#include "Convert.h"
#include "PhysicsCarSystem.h"
#include "PhysicsRayCar.h"
#include "ivp_cache_object.hxx"
#include "VxScalar.h"
#include <math.h>
#include <string.h>

void PhysicsVehicle::Reset()
{
    if (m_CarSystem)
    {
        if (!m_Raycast)
            ((PhysicsCarSystem *)m_CarSystem)->Release(m_PhysicsManager);
        else if (m_PhysicsManager->m_RayCars.IsHere((PhysicsRayCar *)m_CarSystem))
            delete m_CarSystem;
        m_CarSystem = NULL;
    }
}

// CK parameter columns can contain vectors as well as scalars.
template <class T> static T ReadCarValue(CKDataArray *data, int row, int col, T fallback)
{
    if (!data || row >= data->GetRowCount() || col >= data->GetColumnCount())
        return fallback;
    CK_ARRAYTYPE type = data->GetColumnType(col);
    if (type == CKARRAYTYPE_PARAMETER)
    {
        if (!data->GetElement(row, col))
            return fallback;
        CKParameter *p = reinterpret_cast<CKParameter *>(*data->GetElement(row, col));
        if (!p || p->GetDataSize() != sizeof(T))
            return fallback;
    }
    else if (type != CKARRAYTYPE_FLOAT || sizeof(T) != sizeof(float))
        return fallback;
    data->GetElementValue(row, col, &fallback);
    return fallback;
}

static CKDataArray *CarArray(CKBehavior *beh, int i)
{
    return (CKDataArray *)(beh->GetInputParameterObject(i));
}

static CKBOOL ReadCarInput(CKBehavior *beh, int i)
{
    if (i >= beh->GetInputCount() || !beh->IsInputActive(i))
        return FALSE;
    beh->ActivateInput(i, FALSE);
    return TRUE;
}

static IVP_Real_Object *BuildCarPart(CKPhysicsManager *world, CKDataArray *chassis, CKDataArray *axles, char *group,
                                     CK3dEntity *obj, int index, float radius, CKBOOL fixed)
{
    if (IVP_Real_Object *existing = world->GetBody(obj))
        return existing;
    if (index >= 0 && radius <= 0)
        return NULL;
    bool wheel = index >= 0;
    CKDataArray *table = wheel ? axles : chassis;
    int row = wheel ? index / 2 : 0;
    CKMesh *mesh = obj->GetCurrentMesh();
    if (!wheel && !mesh)
        return NULL;
    VxVector center(0, 0, 0);
    VxVector shift = wheel ? center : ReadCarValue(chassis, 0, 6, VxVector(0, -.3f, 0));
    float damp = ReadCarValue(axles, row, 4, .02f);
    float inertia = ReadCarValue(axles, row, 5, row ? 1.7f : .9f);
    VxVector rotation = wheel ? VxVector(damp, damp, damp) : ReadCarValue(chassis, 0, 4, VxVector(.1f, .1f, .1f));
    VxVector factor = wheel ? VxVector(inertia, inertia, inertia) : ReadCarValue(chassis, 0, 5, VxVector(1, 1, 1));
    IVP_Material_Simple *m = new IVP_Material_Simple(ReadCarValue(table, row, 1, wheel ? 2.5f : .4f),
                                                     ReadCarValue(table, row, 2, wheel ? .2f : 1.0f));
    XString surface;
    if (mesh && mesh->GetName())
        surface = mesh->GetName();
    surface += "_Surface";
    int result = world->CreatePhysicsObjectOnParameters(
        obj, wheel ? 0 : 1, &mesh, wheel, 0, NULL, radius, surface.Str(), wheel ? NULL : &shift, fixed, m,
        ReadCarValue(table, row, 0, wheel ? .1f : .6f), group, FALSE, TRUE,
        ReadCarValue(table, row, 3, wheel ? 0.0f : .1f), rotation, factor, FALSE);
    if (result != CK_OK)
    {
        delete m;
        return NULL;
    }
    return world->GetBody(obj);
}

int PhysicsVehicle::Execute(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;

    CK3dEntity *e = (CK3dEntity *)(beh->GetOwner());
    if (!e)
        return CKBR_OWNERERROR;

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
            CKAttributeManager *am = context->GetAttributeManager();
            const XObjectPointerArray &objects = am->GetGlobalAttributeListPtr(man->m_ObjectType);
            for (int i = 0; i < 4; ++i)
            {
                if (m_Wheels[i] && objects.IsHere(m_Wheels[i]))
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
            CKDataArray *chassis = CarArray(beh, 0);
            if (!chassis)
            {
                context->OutputToConsole((CKSTRING)"You must provide a BODY Data Array", TRUE);
                return CKBR_OK;
            }
            m_Mass = ReadCarValue(chassis, 0, 0, .6f);
            m_DownForce = ReadCarValue(chassis, 0, 9, -.5f);
            m_AirSteering = ReadCarValue(chassis, 0, 11, 2.5f);
            m_TiltCos = (float)cos(ReadCarValue(chassis, 0, 12, .45f));
            m_AirRotation = ReadCarValue(chassis, 0, 13, 12.5f);
            m_AirDamping = ReadCarValue(chassis, 0, 14, 15.0f);
            float airSpeed = ReadCarValue(chassis, 0, 15, 10.0f);
            m_AirSpeedSquared = airSpeed * airSpeed;

            CKDataArray *axles = CarArray(beh, 1);
            if (!axles)
            {
                context->OutputToConsole((CKSTRING)"You must provide a WHEEL & SUSPENSION Data Array", TRUE);
                return CKBR_OK;
            }
            m_WheelMass[0] = ReadCarValue(axles, 0, 0, .1f);
            m_WheelMass[1] = ReadCarValue(axles, 1, 0, .1f);

            CKDataArray *engine = CarArray(beh, 2);
            if (!engine)
            {
                context->OutputToConsole((CKSTRING)"You must provide a ENGINE & STEERING Data Array", TRUE);
                return CKBR_OK;
            }
            m_SteeringLimit = ReadCarValue(engine, 0, 0, .7f);
            m_SteeringSpeed = ReadCarValue(engine, 0, 1, 30.0f);
            m_SteeringRate = ReadCarValue(engine, 0, 2, .0015f);
            m_EnginePower = ReadCarValue(engine, 0, 3, .12f);
            m_MinRPM = ReadCarValue(engine, 0, 4, 1500.0f);
            m_MaxRPM = ReadCarValue(engine, 0, 5, 4000.0f);
            m_FrontDrive = ReadCarValue(engine, 0, 6, .2f);
            m_MaxSpeed = ReadCarValue(engine, 0, 7, 180.0f);
            m_BrakeForce[0] = ReadCarValue(engine, 0, 8, .5f);
            m_BrakeForce[1] = ReadCarValue(engine, 0, 9, 1.5f);
            const float ratios[5] = {3.8f, 2.2f, 1.3f, 1.0f, .8f};
            for (int i = 0; i < 5; ++i)
                m_GearRatio[i] = ReadCarValue(engine, 0, 10 + i, ratios[i]);
            m_Steering = 0;
            m_Gear = 0;
            m_Handbrake = FALSE;
            int flags = 0;
            beh->GetLocalParameterValue(1, &flags);
            m_Analog = flags & 1;
            m_Raycast = flags & 2;
            m_Ackerman = flags & 4;
            m_Manual = beh->GetVersion() <= 0x10000 ? TRUE : flags & 8;

            IVP_Template_Car_System t(4, 2);
            char group[IVP_NO_COLL_GROUP_STRING_LEN + 1];
            strncpy(group, e->GetName() ? e->GetName() : "", IVP_NO_COLL_GROUP_STRING_LEN);
            group[IVP_NO_COLL_GROUP_STRING_LEN] = 0;

            if (!man->GetEnvironment())
                return CKBR_GENERICERROR;
            man->SetPhysicsPrecision();
            t.car_body = BuildCarPart(man, chassis, axles, group, e, -1, 0, FALSE);
            if (!t.car_body)
            {
                man->RestorePrecision();
                return CKBR_OWNERERROR;
            }
            m_Chassis = t.car_body;
            const char *labels[] = {"FL", "FR", "BL", "BR"};
            for (int i = 0; i < e->GetChildrenCount(); ++i)
            {
                CK3dEntity *child = e->GetChild(i);
                if (!child || !child->GetName())
                    continue;
                int wheel = 0;
                while (wheel < 4 && !strstr(child->GetName(), labels[wheel]))
                    ++wheel;
                if (wheel == 4)
                    continue;
                m_Wheels[wheel] = child;
                float radius = fabsf(child->GetBoundingBox(TRUE).Min.y) * PhysicsScale(child).y;
                t.car_wheel[wheel] = BuildCarPart(man, chassis, axles, group, child, wheel, radius, m_Raycast);
                if (!t.car_wheel[wheel])
                {
                    man->RestorePrecision();
                    return CKBR_OWNERERROR;
                }
                if (wheel == 2)
                    m_Radius = radius;
            }

            t.body_counter_torque_factor = ReadCarValue(chassis, 0, 7, .03f);
            t.fast_turn_factor = 1.0f;
            const VxScalarContext math;
            const IVP_U_Point *g = man->GetEnvironment()->get_gravity();
            VxScalar magnitude =
                (math.Load(g->k[0]) * g->k[0] + math.Load(g->k[1]) * g->k[1] + math.Load(g->k[2]) * g->k[2])
                    .SquareRoot();
            t.extra_gravity_force_value = (magnitude * m_Mass * ReadCarValue(chassis, 0, 8, -.2f)).ToFloat();
            t.body_down_force_vertical_offset = ReadCarValue(chassis, 0, 10, -.2f);
            for (int i = 0; i < 4; ++i)
            {
                IVP_Real_Object *wheel = t.car_wheel[i];
                if (!wheel || wheel->get_geom_radius() <= 0)
                {
                    man->RestorePrecision();
                    return CKBR_OWNERERROR;
                }
                t.friction_of_wheel[i] = (float)wheel->l_default_material->get_friction_factor();
                t.wheel_radius[i] = wheel->get_geom_radius();
                VxVector local;
                m_Wheels[i]->GetPosition(&local, e);
                const VxVector &s = man->GetPhysicsObject(e)->m_WorldScale;
                t.wheel_pos_Bos[i].set(local.x * s.x, local.y * s.y, local.z * s.z);
                int row = i / 2;
                t.spring_constant[i] = ReadCarValue(axles, row, 6, row ? 10.0f : 14.0f);
                t.spring_dampening[i] = ReadCarValue(axles, row, 7, row ? 3.0f : 5.0f);
                t.spring_dampening_compression[i] = ReadCarValue(axles, row, 8, .2f);
                t.max_body_force[i] = ReadCarValue(axles, row, 9, 6.0f);
                t.stabilizer_constant[row] = ReadCarValue(axles, row, 10, row ? 3.f : 15.f);
                if (i < 2)
                    t.wheel_max_rotation_speed[i] =
                        (math.Load(m_MaxSpeed) * .4458333333333333 / t.wheel_radius[i]).ToFloat();
            }
            m_PhysicsManager = man;
            if (flags & 2)
                m_CarSystem = new PhysicsRayCar(man, &t);
            else
                m_CarSystem = CreateCarSystem(man->GetEnvironment(), &t);

            if (!m_CarSystem)
            {
                man->RestorePrecision();
                return CKBR_OWNERERROR;
            }
            beh->ActivateOutput(0, TRUE);
        }
    }
    if (!m_CarSystem || man->GetBody(e) != m_Chassis)
        return CKBR_OK;
    if (m_Raycast)
    {
        if (!man->m_RayCars.IsHere((PhysicsRayCar *)m_CarSystem))
            return CKBR_OK;
    }
    else if (!((PhysicsCarSystem *)m_CarSystem)->HasSolver(man))
        return CKBR_OK;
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
    CKDataArray *skid = CarArray(beh, 4);
    if (skid && skid->GetRowCount() >= 4 && skid->GetColumnCount() >= 2)
    {
        IVP_Wheel_Skid_Info info[4];
        m_CarSystem->get_skid_info(info);
        for (int i = 0; i < 4; ++i)
        {
            IVP_U_Float_Point &p = info[i].last_contact_position_ws;
            VxVector v(p.k[0], p.k[1], p.k[2]);
            float value = info[i].last_skid_value;
            skid->SetElementValue(i, 0, &value, sizeof(value));
            skid->SetElementValue(i, 1, &v, sizeof(v));
        }
        if (skid->GetColumnCount() >= 3)
        {
            IVP_U_Float_Point up(0, 1, 0), normal;
            if (!rayCar)
                m_Chassis->transform_vector_to_world_coords(&up, &normal);
            for (int i = 0; i < 4; ++i)
            {
                if (rayCar)
                    normal = rayCar->m_Normal[i];
                VxVector n(normal.k[0], normal.k[1], normal.k[2]);
                skid->SetElementValue(i, 2, &n, sizeof(n));
                if (rayCar && skid->GetColumnCount() >= 4)
                    skid->SetElementValue(i, 3, &rayCar->m_Friction[i], sizeof(float));
            }
        }
    }
}
