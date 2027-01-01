#include "CKPhysicsManager.h"
#include "PhysicsCarSystem.h"
#include "ivp_actuator.hxx"
#include "ivp_constraint_car.hxx"
#include "ivp_core.hxx"
#include "ivu_fpu.hxx"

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
    if (car_constraint_solver)
        ReleaseActuators(NULL);
}

static void DeleteController(IVP_Controller *controller, CKPhysicsManager *manager)
{
    if (controller && (!manager || manager->IsControllerInWorld(controller)))
        delete controller;
}

void PhysicsCarSystem::ReleaseActuators(CKPhysicsManager *manager)
{
    DeleteController(car_act_torque_body, manager);
    DeleteController(car_act_down_force, manager);
    DeleteController(car_act_extra_gravity, manager);
    DeleteController(booster_actuator, manager);

    for (int i = 0; i < 4; ++i)
    {
        DeleteController(car_spring[i], manager);
        DeleteController(car_act_torque[i], manager);
        DeleteController(fix_wheel_constraint[i], manager);
    }
    for (int i = 0; i < 2; ++i)
        DeleteController(car_stabilizer[i], manager);
}

bool PhysicsCarSystem::HasSolver(CKPhysicsManager *manager) const
{
    return manager->IsBodyInWorld(car_body) &&
           car_body->get_core()->controllers_of_core.index_of(car_constraint_solver) >= 0;
}

void PhysicsCarSystem::Release(CKPhysicsManager *manager)
{
    // A deleted core takes the solver and its own actuators with it.
    if (!HasSolver(manager))
    {
        car_constraint_solver = NULL;
        ReleaseActuators(manager);
    }
    delete this;
}

IVP_Car_System *CreateCarSystem(IVP_Environment *env, IVP_Template_Car_System *car)
{
    // Solve the initial wheel matrix with a 53-bit significand. The PSI loop uses 64 bits.
    IVP_FPU_Precision_Scope precision(53);
    PhysicsCarSystem *system = new PhysicsCarSystem(env, car);
    if (system->IsValid())
        return system;
    delete system;
    return NULL;
}
