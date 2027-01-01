#ifndef PHYSICS_CARSYSTEM_H
#define PHYSICS_CARSYSTEM_H

#include "ivp_car_system.hxx"

class CKPhysicsManager;

class PhysicsCarSystem : public IVP_Car_System_Real_Wheels
{
public:
    PhysicsCarSystem(IVP_Environment *env, IVP_Template_Car_System *car);
    virtual ~PhysicsCarSystem();

    bool IsValid() const { return car_constraint_solver != NULL; }
    bool HasSolver(CKPhysicsManager *manager) const;
    void Release(CKPhysicsManager *manager);

private:
    void ReleaseActuators(CKPhysicsManager *manager);
};

IVP_Car_System *CreateCarSystem(IVP_Environment *env, IVP_Template_Car_System *car);

#endif
