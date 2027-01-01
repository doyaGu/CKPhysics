#ifndef PHYSICS_CARSYSTEM_H
#define PHYSICS_CARSYSTEM_H

#include "ivp_car_system.hxx"

class PhysicsCarSystem : public IVP_Car_System_Real_Wheels
{
public:
    PhysicsCarSystem(IVP_Environment *env, IVP_Template_Car_System *car);
    virtual ~PhysicsCarSystem();
};

#endif
