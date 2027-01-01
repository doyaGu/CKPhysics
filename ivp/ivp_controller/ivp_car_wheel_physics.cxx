// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.
// Car-wheel-specific physics code extracted from ivp_friction.cxx and
// ivp_calc_next_psi_solver.cxx to break ivp_physics to ivp_controller cycle.

#include <ivp_physics.hxx>
#include <ivu_evaluation.hxx>
#include <ivp_constraint_car.hxx>
#include <ivp_friction.hxx>
#include <ivp_solver_core_reaction.hxx>
#include <ivp_calc_next_psi_solver.hxx>

bool IVP_Contact_Point::friction_force_local_constraint_2d_wheel(IVP_Core *core_a, IVP_Impact_Solver_Long_Term *info,
                                                                 const IVP_Event_Sim *es, IVP_FLOAT &flEnergy)
{
    IVP_Constraint_Car_Object *wheel = core_a->car_wheel;
    IVP_Constraint_Solver_Car *solver = wheel->solver_car;

    IVP_Eval fp;
    IVP_DOUBLE maximum_impulse_force =
        fp.store_double(fp(now_friction_pressure) * fp(real_friction_factor) * fp(es->delta_time));

    IVP_U_Float_Point axis_bs;
    wheel->target_position_bs.get_col(IVP_COORDINATE_INDEX(solver->x_idx), &axis_bs);
    IVP_U_Float_Point axis_ws;
    const IVP_U_Matrix *m_world_f_core = solver->body_object->get_core()->get_m_world_f_core_PSI();
    m_world_f_core->vmult3(&axis_bs, &axis_ws);

    // search new span system for which one axis.dot(axis_ws) == 0
    IVP_U_Float_Point span_v_0; // span which is orthogonal to any car body influences
    IVP_U_Float_Point span_v_1; // span which is influences by car body weight

    span_v_0.calc_cross_product(&axis_ws, &info->surf_normal);
    if (span_v_0.quad_length() < 0.001f)
        return false;

    span_v_0.normize();
    span_v_1.calc_cross_product(&span_v_0, &info->surf_normal);

    IVP_DOUBLE dot_old0_new0 = info->span_friction_v[0].dot_product(&span_v_0);
    IVP_DOUBLE dot_old0_new1 = info->span_friction_v[0].dot_product(&span_v_1);
    IVP_DOUBLE dot_old1_new0 = info->span_friction_v[1].dot_product(&span_v_0);
    IVP_DOUBLE dot_old1_new1 = info->span_friction_v[1].dot_product(&span_v_1);

    IVP_DOUBLE span_s_0 =
        fp.store_double(fp(span_friction_s[0]) * fp(dot_old0_new0) + fp(span_friction_s[1]) * fp(dot_old1_new0));
    IVP_DOUBLE span_s_1 =
        fp.store_double(fp(span_friction_s[0]) * fp(dot_old0_new1) + fp(span_friction_s[1]) * fp(dot_old1_new1));

    // calculate pushing behaviour between wheel and car in wheel axis direction
    IVP_DOUBLE p_wheel;
    IVP_DOUBLE p_body;

    IVP_DOUBLE wheel_vel;
    IVP_DOUBLE body_vel;

    IVP_Solver_Core_Reaction tcb;
    tcb.init_reaction_solver_translation_ws(core_a, NULL, info->contact_point_ws, &span_v_0, &span_v_1, NULL);
    {
        p_wheel = tcb.m_velocity_ds_f_impulse_ds.get_elem(1, 1);
        wheel_vel = tcb.delta_velocity_ds.k[1];
    }

    {
        IVP_Solver_Core_Reaction sc_body;
        sc_body.init_reaction_solver_translation_ws(solver->body_object->get_core(), NULL, info->contact_point_ws,
                                                    &span_v_1, NULL, NULL);
        p_body = sc_body.m_velocity_ds_f_impulse_ds.get_elem(0, 0);
        body_vel = sc_body.delta_velocity_ds.k[0];
    }

    IVP_Eval::Value a = fp(span_s_0) * fp(es->i_delta_time) - fp(tcb.delta_velocity_ds.k[0]);
    IVP_Eval::Value b = fp(span_s_1) * fp(es->i_delta_time) - (fp(wheel_vel) + fp(body_vel) * fp(0.0));

    // Only the upper triangle of the reaction matrix has been filled.
    IVP_U_Matrix3 &tpm = tcb.m_velocity_ds_f_impulse_ds;
    IVP_Eval::Value xx = fp(tpm.get_elem(0, 0));
    IVP_Eval::Value xy = fp(tpm.get_elem(0, 1));
    IVP_Eval::Value yy = fp(tpm.get_elem(1, 1));
    IVP_Eval::Value det = xx * yy - xy * xy;
    if (det * det < fp(1.0e-38))
    {
        flEnergy = 0.0f;
        return true;
    }
    IVP_Eval::Value inv = fp(1.0) / det;
    IVP_Eval::Value off = fp.spill_double(fp(-1.0) * xy * inv);
    IVP_U_Float_Point impulses;
    impulses.k[0] = fp.store_float(off * b + fp.spill_double(yy * inv) * a);
    impulses.k[1] = fp.store_float(xx * inv * b + off * a);

    IVP_DOUBLE project_span_v1 = IVP_Inline_Math::fabsd(span_v_1.dot_product(&axis_ws));

    //
    IVP_DOUBLE relaxation_coefficient = 0.3f; // ~1.0f tends to oscillate
    IVP_DOUBLE body_impulse_factor =
        fp.store_double((fp(project_span_v1) / fp(p_body) * fp(p_wheel) + fp(1.0)) * fp(relaxation_coefficient));

    IVP_DOUBLE imp0_sqrd = (IVP_DOUBLE)impulses.k[0] * impulses.k[0];
    IVP_DOUBLE imp1_sqrd = (IVP_DOUBLE)impulses.k[1] * impulses.k[1];

    // check for sliding with body push
    core_a->car_wheel->last_contact_position_ws.set(&info->contact_point_ws);
    core_a->car_wheel->last_skid_time = es->environment->get_current_time();

    // handbrake !!!
    IVP_DOUBLE square_impulse;
    if (core_a->car_wheel->fix_wheel_constraint)
    {
        square_impulse = (imp0_sqrd + imp1_sqrd) * body_impulse_factor * body_impulse_factor;

        if (square_impulse > maximum_impulse_force * maximum_impulse_force) // test for sliding
        {
            // sliding handbrake
            IVP_DOUBLE isum_impulse = IVP_Inline_Math::isqrt_float(square_impulse); // body push
            IVP_DOUBLE f = maximum_impulse_force * isum_impulse * body_impulse_factor;
            impulses.k[0] *= f;
            impulses.k[1] *= f;

            f /= body_impulse_factor;

            span_friction_s[0] *= f; // update reference point
            span_friction_s[1] *= f;

            core_a->car_wheel->last_skid_value =
                (1.0f - f) * this->now_friction_pressure * solver->body_object->get_core()->get_inv_mass();
        }
        else
        {
            // still handbrake
            IVP_DOUBLE impulse_factor = .5f; // reduce real values to avoid jitter effects
            impulses.k[0] *= body_impulse_factor * impulse_factor;
            impulses.k[1] *= body_impulse_factor * impulse_factor;
            core_a->car_wheel->last_skid_value = 0.0f;
        }
    }
    else
    {
        square_impulse = imp0_sqrd + imp1_sqrd * body_impulse_factor * body_impulse_factor;
        if (square_impulse > maximum_impulse_force * maximum_impulse_force)
        {
            // check for sliding with no body push
            IVP_DOUBLE square2 = imp0_sqrd + imp1_sqrd;
            if (square2 > maximum_impulse_force * maximum_impulse_force)
            {
                // clip impulse on a circle
                IVP_Eval::Value f =
                    fp.isqrt(fp.spill_float(fp(imp0_sqrd) + fp(imp1_sqrd)), 2) * fp(maximum_impulse_force);
                for (int i = 0; i < 2; ++i)
                {
                    impulses.k[i] = fp.store_float(fp(impulses.k[i]) * f);
                    span_friction_s[i] = fp.store_float(fp(span_friction_s[i]) * f);
                }
                core_a->car_wheel->last_skid_value =
                    fp.store_float((fp(1.0) - f) * fp(this->now_friction_pressure) *
                                   fp(solver->body_object->get_core()->get_inv_mass()));
            }
            else
            {
                // reduce body push until no sliding (clipping impulse on a elipse)
                IVP_DOUBLE y = IVP_Inline_Math::sqrtd(maximum_impulse_force * maximum_impulse_force - imp0_sqrd);
                IVP_DOUBLE old1 = impulses.k[1];
                if (impulses.k[1] > 0)
                {
                    impulses.k[1] = y;
                }
                else
                {
                    impulses.k[1] = -y;
                }

                // update reference point
                {

                    static IVP_DOUBLE extra_factor = .9f;
                    IVP_DOUBLE s_factor = extra_factor * impulses.k[1] / (old1 * body_impulse_factor);
                    core_a->car_wheel->last_skid_value = 0.3f * (1.0f - s_factor) * this->now_friction_pressure *
                                                         solver->body_object->get_core()->get_inv_mass();
                    if (s_factor < 1.0f)
                    {
                        span_s_1 *= s_factor;
                        IVP_DOUBLE s0 = span_s_0 * dot_old0_new0 + span_s_1 * dot_old0_new1;
                        IVP_DOUBLE s1 = span_s_0 * dot_old1_new0 + span_s_1 * dot_old1_new1;
                        span_friction_s[0] = s0;
                        span_friction_s[1] = s1;
                    }
                }
            }

            square_impulse = maximum_impulse_force * maximum_impulse_force;
        }
        else // no sliding
        {
        }
    }

    tcb.exert_impulse_dim2(core_a, NULL, impulses);

    flEnergy = 0.0f; // current_energy
    return true;
}

#ifdef IVP_FAST_WHEELS_ENABLED
void IVP_Calc_Next_PSI_Solver::calc_fast_wheel_rotation(IVP_FLOAT delta_sim_time, IVP_U_Quat *q_core_f_core)
{
    IVP_Core *pc = core;
    int axis = pc->car_wheel->solver_car->x_idx;
    IVP_DOUBLE rot_speed_wheel_axis = pc->rot_speed.k[axis];
    IVP_U_Float_Point p(pc->rot_speed);
    p.k[axis] = 0.0f;

    IVP_U_Quat gyro_rotation;
    gyro_rotation.set_fast_multiple_with_clip(&p, delta_sim_time);

    // Use the stored double sine for W, but its float value for the axis.
    IVP_Eval fp;
    IVP_DOUBLE sinus = IVP_Inline_Math::sind(rot_speed_wheel_axis * 0.5 * delta_sim_time);
    p.set_to_zero();
    p.k[axis] = (IVP_FLOAT)sinus;
    IVP_Eval::Value x = fp(p.k[0]), y = fp(p.k[1]), z = fp(p.k[2]);
    IVP_Eval::Value w = fp.square_root(fp(1.0) - fp(sinus) * fp(sinus));
    IVP_Eval::Value gx = fp(gyro_rotation.x), gy = fp(gyro_rotation.y);
    IVP_Eval::Value gz = fp(gyro_rotation.z), gw = fp(gyro_rotation.w);

    q_core_f_core->x = fp.store_double(gy * z + gw * x + gx * w - gz * y);
    q_core_f_core->y = fp.store_double(gy * w + gw * y + gz * x - gx * z);
    q_core_f_core->z = fp.store_double(gz * w + gw * z + gx * y - gy * x);
    q_core_f_core->w = fp.store_double(gw * w - gx * x - gy * y - gz * z);
}
#endif
