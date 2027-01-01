#include "CKPhysicsManager.h"
#include "PhysicsCarSystem.h"
#include "ivp_actuator.hxx"
#include "ivp_constraint_car.hxx"
#include "ivp_core.hxx"

#if defined(_M_IX86)
typedef char PhysicsCarSystemSize[sizeof(PhysicsCarSystem) == 0x144 ? 1 : -1];
typedef char PhysicsCarSolverSize[sizeof(IVP_Constraint_Solver_Car) == 0xa8 ? 1 : -1];
typedef char PhysicsCarObjectSize[sizeof(IVP_Constraint_Car_Object) == 0xb0 ? 1 : -1];
typedef char PhysicsCarBuilderSize[sizeof(IVP_Constraint_Solver_Car_Builder) == 0x30 ? 1 : -1];
typedef char PhysicsCarTemplateSize[sizeof(IVP_Template_Car_System) == 0x264 ? 1 : -1];
#endif

PhysicsCarSystem::PhysicsCarSystem(IVP_Environment *env, IVP_Template_Car_System *car)
    : IVP_Car_System_Real_Wheels(env, car)
{
}

PhysicsCarSystem::~PhysicsCarSystem()
{
    delete car_act_torque_body;
    car_act_torque_body = NULL;
    delete car_act_down_force;
    car_act_down_force = NULL;
    delete car_act_extra_gravity;
    car_act_extra_gravity = NULL;
    delete booster_actuator;
    booster_actuator = NULL;

    for (int i = 0; i < 4; ++i)
    {
        delete car_spring[i];
        car_spring[i] = NULL;
        delete car_act_torque[i];
        car_act_torque[i] = NULL;
        delete fix_wheel_constraint[i];
        fix_wheel_constraint[i] = NULL;
    }
    for (int i = 0; i < 2; ++i)
    {
        delete car_stabilizer[i];
        car_stabilizer[i] = NULL;
    }
}
