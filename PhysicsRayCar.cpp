#include "PhysicsRayCar.h"
#include "ivp_cache_object.hxx"
#include "ivp_compact_ledge.hxx"
#include "ivp_ray_solver.hxx"
#include "ivp_solver_core_reaction.hxx"
#include "VxScalar.h"
#include <math.h>

PhysicsRayCar::PhysicsRayCar(CKPhysicsManager *manager, IVP_Template_Car_System *car)
    : IVP_Controller_Raycast_Car(manager->GetEnvironment(), car)
{
    m_PhysicsManager = manager;
    m_SpeedSquared = 0.0f;
    m_CounterTorque = car->body_counter_torque_factor;
    for (int i = 0; i < n_wheels; ++i)
    {
        m_Wheels[i] = car->car_wheel[i];
        m_Wheels[i]->enable_collision_detection(IVP_FALSE);
        m_Friction[i] = 0.0f;
        m_Normal[i].set(0, 1, 0);

        IVP_Raycast_Car_Wheel &wheel = wheels_of_car[i];
        float offset = gravity_y_direction * car->raycast_startpoint_height_offset;
        wheel.distance_orig_hp_to_hp = wheel.hp_cs.k[index_y] + offset;
        wheel.spring_len = gravity_y_direction * (wheel.distance_orig_hp_to_hp - car->spring_pre_tension[i]);
        wheel.hp_cs.k[index_y] = -offset;
        wheel.friction_of_wheel = car->friction_of_wheel[i];
        wheel.torque = 0.0f;
    }
    m_PhysicsManager->m_RayCars.PushBack(this);
}

PhysicsRayCar::~PhysicsRayCar()
{
    m_PhysicsManager->m_RayCars.Remove(this);
}

void PhysicsRayCar::do_raycasts(IVP_Event_Sim *event, int count, IVP_Ray_Solver_Template *rays, IVP_Ray_Hit *hits,
                                IVP_FLOAT *friction)
{
    const float offset = .4f;
    for (int i = 0; i < count; ++i)
    {
        rays[i].ray_start_point.add_multiple(&rays[i].ray_normized_direction, -offset);
        rays[i].ray_length += offset;
        rays[i].ray_flags = IVP_RAY_SOLVER_IGNORE_PHANTOMS;
    }

    IVP_Ray_Solver_Min fl(rays), fr(rays + 1), bl(rays + 2), br(rays + 3);
    IVP_Ray_Solver *solvers[] = {&fl, &fr, &bl, &br};
    IVP_Ray_Solver_Group group(count, solvers);
    group.check_ray_group_against_all_objects_in_sim(event->environment);

    for (int i = 0; i < count; ++i)
    {
        IVP_Ray_Hit *hit = ((IVP_Ray_Solver_Min *)solvers[i])->get_ray_hit();
        if (hit)
        {
            hits[i] = *hit;
            hits[i].hit_distance -= offset;
            IVP_Real_Object *object = hit->hit_real_object;
            friction[i] = (float)object->l_default_material->get_friction_factor();
            int index = hit->hit_compact_ledge ? hit->hit_compact_ledge->get_client_data() : 0;
            CK3dEntity *entity = (CK3dEntity *)object->client_data;
            CKMesh *mesh = index > 0 && entity ? entity->GetCurrentMesh() : NULL;
            CKMaterial *material = mesh && index <= mesh->GetMaterialCount() ? mesh->GetMaterial(index - 1) : NULL;
            if (material)
            {
                CKParameterOut *p = material->GetAttributeParameter(m_PhysicsManager->m_RayMaterial);
                if (p)
                    p->GetValue(friction + i);
            }
            object->transform_vector_to_world_coords(&hit->hit_surface_direction_os, &m_Normal[i]);
        }
        else
        {
            hits[i].hit_real_object = NULL;
            friction[i] = 0.0f;
            m_Normal[i].set(0, 1, 0);
        }
        m_Friction[i] = friction[i];
    }
}

void PhysicsRayCar::update_body_countertorque()
{
    const VxScalarContext math;
    VxScalar torque = math.Load(0.0f);
    for (int i = 0; i < n_wheels; ++i)
        if (m_Friction[i] > 0)
            torque = torque + wheels_of_car[i].torque;
    IVP_U_Float_Point rotation;
    rotation.set((math.Load(m_PhysicsManager->m_PhysicsDeltaTime) * m_CounterTorque * torque).ToFloat(), 0, 0);
    car_body->async_add_rot_speed_object_cs(&rotation);
}

void PhysicsRayCar::update_wheel_positions()
{
    IVP_Cache_Object *cache = car_body->get_cache_object();
    IVP_U_Matrix core;
    car_body->calc_m_core_f_object(&core);
    for (int i = 0; i < n_wheels; ++i)
    {
        if (!m_PhysicsManager->IsBodyInWorld(m_Wheels[i]))
            continue;
        IVP_Raycast_Car_Wheel &wheel = wheels_of_car[i];
        IVP_U_Float_Point center, local;
        center.add_multiple(&wheel.hp_cs, &wheel.spring_direction_cs, wheel.raycast_dist - wheel.wheel_radius);
        core.vimult4(&center, &local);
        IVP_U_Point position;
        cache->transform_position_to_world_coords(&local, &position);
        IVP_U_Point axis(&wheel.axis_direction_cs), up(0, 0, 0);
        up.k[index_y] = -1;
        up.rotate(index_x, wheel.angle_wheel);
        IVP_U_Matrix3 rotation, world;
        rotation.init_normized3_col(&axis, index_x, &up);
        cache->m_world_f_object.mmult3(&rotation, &world);
        IVP_U_Quat q;
        q.set_quaternion(&world);
        m_Wheels[i]->beam_object_to_new_position(&q, &position);
    }
    cache->remove_reference();
}

void PhysicsRayCar::get_skid_info(IVP_Wheel_Skid_Info *info)
{
    IVP_U_Matrix pose;
    car_body->get_m_world_f_object_AT(&pose);
    for (int i = 0; i < n_wheels; ++i)
    {
        IVP_Raycast_Car_Wheel &wheel = wheels_of_car[i];
        IVP_U_Float_Point local;
        local.add_multiple(&wheel.hp_cs, &wheel.spring_direction_cs, wheel.raycast_dist);
        IVP_U_Point position;
        pose.vmult4(&local, &position);
        info[i].last_contact_position_ws.set(&position);
        info[i].last_skid_time = IVP_Time(0);
        info[i].last_skid_value = 0;
        if (m_Friction[i] > 0)
        {
            IVP_U_Float_Point direction(0, 0, 1), forward, speed;
            if (i < 2)
                direction.set(-wheel.axis_direction_cs.k[2], 0, wheel.axis_direction_cs.k[0]);
            pose.vmult3(&direction, &forward);
            car_body->get_core()->get_surface_speed_ws(&position, &speed);
            speed.add_multiple(&forward, wheel.wheel_angular_velocity * wheel.wheel_radius);
            info[i].last_skid_value = (float)speed.real_length();
        }
    }
}

void PhysicsRayCar::do_simulation_controller(IVP_Event_Sim *event, IVP_U_Vector<IVP_Core> *)
{
    IVP_Core *core = car_body->get_core();
    const IVP_U_Matrix *pose = core->get_m_world_f_core_PSI();
    IVP_Raycast_Car_Wheel_Temp wt[4];
    IVP_Ray_Solver_Template rays[4];
    IVP_Ray_Hit hits[4];
    IVP_FLOAT friction[4];
    SetupWheelRaycasts(rays, pose, wt);
    do_raycasts(event, n_wheels, rays, hits, friction);
    if (!DoSimulationWheels(rays, pose, wt, hits, friction, core))
        return;
    const VxScalarContext math;
    for (int i = 0; i < n_axis; ++i)
    {
        IVP_Raycast_Car_Wheel &left = wheels_of_car[2 * i];
        IVP_Raycast_Car_Wheel &right = wheels_of_car[2 * i + 1];
        VxScalar dl = math.Load(left.raycast_dist) - left.spring_len - left.wheel_radius;
        VxScalar dr = math.Load(right.raycast_dist) - right.spring_len - right.wheel_radius;
        float stabilizer = ((dr - dl) * axis_of_car[i].stabilizer_constant).ToFloat();
        wt[2 * i].stabilizer_force = stabilizer;
        wt[2 * i + 1].stabilizer_force = -stabilizer;
    }

    core->speed.add_multiple(&normized_gravity_ws,
                             (math.Load(extra_gravity) * core->get_inv_mass() * event->delta_time).ToDouble());
    for (int i = 0; i < n_wheels; ++i)
    {
        if (!hits[i].hit_real_object)
            continue;
        IVP_Raycast_Car_Wheel &wheel = wheels_of_car[i];
        IVP_Raycast_Car_Wheel_Temp &contact = wt[i];
        VxScalar diff = math.Load(wheel.raycast_dist) - wheel.spring_len - wheel.wheel_radius;
        if (diff >= 0.0)
            continue;

        const IVP_U_Float_Point &v = contact.surface_speed_wheel_ws;
        const IVP_U_Float_Point &projected = contact.projected_surface_speed_wheel_ws;
        const IVP_U_Float_Point &dir = contact.spring_direction_ws;
        VxScalar speed = (math.Load(projected.k[0]) - v.k[0]) * dir.k[0] +
                         (math.Load(projected.k[1]) - v.k[1]) * dir.k[1] +
                         (math.Load(projected.k[2]) - v.k[2]) * dir.k[2];
        VxScalar pressure =
            (math.Load(contact.stabilizer_force) - diff * wheel.spring_constant) * contact.inv_normal_dot_dir -
            speed * (speed > 0.0 ? wheel.spring_damp_relax : wheel.spring_damp_compress);
        if (pressure < 0.0)
            pressure = math.Load(0.0);
        wheel.pressure = pressure.ToFloat();
        IVP_U_Float_Point impulse;
        VxScalar magnitude = pressure * event->delta_time;
        for (int j = 0; j < 3; ++j)
            impulse.k[j] = (magnitude * contact.ground_normal_ws.k[j]).ToFloat();
        core->push_core_ws(&contact.ground_hit_ws, &impulse);
    }
    DoSimulationBooster(event, core);

    IVP_Solver_Core_Reaction front, rear;
    IVP_U_Point frontPos, rearPos;
    frontPos.set_interpolate(&wt[0].ground_hit_ws, &wt[1].ground_hit_ws, .5);
    rearPos.set_interpolate(&wt[2].ground_hit_ws, &wt[3].ground_hit_ws, .5);
    IVP_U_Float_Point &frontAxis = wt[0].axis_direction_ws;
    IVP_U_Float_Point &rearAxis = wt[2].axis_direction_ws;
    front.init_reaction_solver_translation_ws(core, NULL, frontPos, &frontAxis, NULL, NULL);
    rear.init_reaction_solver_translation_ws(core, NULL, rearPos, &rearAxis, NULL, NULL);
    const IVP_U_Float_Point &a = front.cr_mult_inv0[0];
    const IVP_U_Float_Point &b = rear.cross_direction_position_cs0[0];
    VxScalar coupling = math.Load(frontAxis.k[1]) * rearAxis.k[1] + math.Load(frontAxis.k[2]) * rearAxis.k[2] +
                        math.Load(frontAxis.k[0]) * rearAxis.k[0];
    float cross = (coupling * core->get_inv_mass() +
                   (math.Load(a.k[0]) * b.k[0] + math.Load(a.k[1]) * b.k[1] + math.Load(a.k[2]) * b.k[2]))
                      .ToFloat();

    IVP_FLOAT forces[2] = {0, 0};
    VxScalar m00 = math.Load(front.m_velocity_ds_f_impulse_ds.get_elem(0, 0));
    VxScalar m11 = math.Load(rear.m_velocity_ds_f_impulse_ds.get_elem(0, 0));
    VxScalar determinant = m00 * m11 - math.Load(cross) * cross;
    if (determinant * determinant >= 1.e-38)
    {
        VxScalar inv = math.Load(1.0) / determinant;
        VxScalar f = -math.Load(front.delta_velocity_ds.k[0]) * event->i_delta_time * 1.2f;
        VxScalar r = -math.Load(rear.delta_velocity_ds.k[0]) * event->i_delta_time * 1.2f;
        forces[0] = (m11 * inv * f - inv * cross * r).ToFloat();
        forces[1] = (math.Load((m00 * inv).ToDouble()) * r - math.Load((inv * cross).ToDouble()) * f).ToFloat();
    }

    for (int i = 0; i < n_wheels; ++i)
    {
        IVP_Raycast_Car_Wheel &wheel = wheels_of_car[i];
        IVP_U_Float_Point &dir = wt[i].spring_direction_ws;
        IVP_U_Float_Point &side = wt[i].projected_axis_direction_ws;
        IVP_U_Float_Point forward, impulse;
        for (int j = 0; j < 3; ++j)
        {
            int y = (j + 1) % 3, z = (j + 2) % 3;
            forward.k[j] = (math.Load(side.k[y]) * dir.k[z] - math.Load(side.k[z]) * dir.k[y]).ToFloat();
        }
        forward.normize();
        VxScalar speed = math.Load(forward.k[0]) * core->speed.k[0] + math.Load(forward.k[2]) * core->speed.k[2] +
                         math.Load(forward.k[1]) * core->speed.k[1];
        IVP_FLOAT force;
        if (wheel.wheel_is_fixed)
        {
            force = (speed * core->get_mass() * -.5 * event->i_delta_time).ToFloat();
            wheel.wheel_angular_velocity = 0;
        }
        else
        {
            force = wheel.torque * wheel.inv_wheel_radius;
            wheel.wheel_angular_velocity = (speed * wheel.inv_wheel_radius).ToFloat();
        }
        int axis = i / wheels_per_axis;
        VxScalar lateral = math.Load(forces[axis]);
        IVP_FLOAT limit = (math.Load(wt[i].friction_value) * wheel.pressure * 1.2f).ToFloat();
        VxScalar square = math.Load(force) * force + lateral * lateral;
        VxScalar maximum = math.Load(limit) * limit;
        if (square > maximum)
        {
            VxScalar scale = (maximum / square).SquareRoot();
            lateral = lateral * scale;
            force = (scale * force).ToFloat();
        }
        forces[axis] = (math.Load(forces[axis]) - lateral).ToFloat();
        wheel.angle_wheel =
            (math.Load(wheel.angle_wheel) - math.Load(wheel.wheel_angular_velocity) * event->delta_time).ToFloat();
        VxScalar magnitude = lateral * event->delta_time;
        for (int j = 0; j < 3; ++j)
            impulse.k[j] = (magnitude * side.k[j]).ToFloat();
        core->push_core_ws(&wt[i].ground_hit_ws, &impulse);
        magnitude = math.Load(force) * event->delta_time;
        for (int j = 0; j < 3; ++j)
            impulse.k[j] = (magnitude * forward.k[j]).ToFloat();
        core->push_core_ws(&wt[i].ground_hit_ws, &impulse);
    }
}
