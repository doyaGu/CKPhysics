#ifndef PHYSICS_CARSYSTEM_H
#define PHYSICS_CARSYSTEM_H

#include "ivp_listener_object.hxx"

class PhysicsVehicle;
class IVP_Car_System;
class IVP_Template_Car_System;

class PhysicsCarListener : public IVP_Listener_Object
{
public:
    explicit PhysicsCarListener(PhysicsVehicle *vehicle) : m_Vehicle(vehicle) {}

    void Attach(IVP_Real_Object *body, IVP_Real_Object **wheels);
    void Detach(IVP_Real_Object *body, IVP_Real_Object **wheels);
    virtual void event_object_deleted(IVP_Event_Object *);
    virtual void event_object_created(IVP_Event_Object *) {}
    virtual void event_object_revived(IVP_Event_Object *) {}
    virtual void event_object_frozen(IVP_Event_Object *) {}

    PhysicsVehicle *m_Vehicle;
};

IVP_Car_System *CreateCarSystem(PhysicsVehicle *vehicle, IVP_Template_Car_System *car);

#endif
