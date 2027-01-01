#include "CKPhysicsManager.h"
#include "PhysicsCarSystem.h"
#include "PhysicsVehicle.h"
#include "ivp_car_system.hxx"
#include "ivu_fpu.hxx"

void PhysicsCarListener::Attach(IVP_Real_Object *body, IVP_Real_Object **wheels)
{
    body->add_listener_object(this);
    for (int i = 0; i < 4; ++i)
        wheels[i]->add_listener_object(this);
}

void PhysicsCarListener::Detach(IVP_Real_Object *body, IVP_Real_Object **wheels)
{
    body->remove_listener_object(this);
    for (int i = 0; i < 4; ++i)
        wheels[i]->remove_listener_object(this);
}

void PhysicsCarListener::event_object_deleted(IVP_Event_Object *)
{
    m_Vehicle->Clear();
}

class PhysicsCarSystem : public IVP_Car_System_Real_Wheels, public PhysicsCarListener
{
public:
    PhysicsCarSystem(PhysicsVehicle *vehicle, IVP_Template_Car_System *car)
        : IVP_Car_System_Real_Wheels(vehicle->m_PhysicsManager->GetEnvironment(), car), PhysicsCarListener(vehicle)
    {
        if (IsValid())
            Attach(car_body, car_wheel);
    }

    virtual ~PhysicsCarSystem()
    {
        if (IsValid())
            Detach(car_body, car_wheel);
    }

    bool IsValid() const { return car_constraint_solver != NULL; }
};

IVP_Car_System *CreateCarSystem(PhysicsVehicle *vehicle, IVP_Template_Car_System *car)
{
    // Solve the initial wheel matrix with a 53-bit significand. The PSI loop uses 64 bits.
    IVP_FPU_Precision_Scope precision(53);
    PhysicsCarSystem *system = new PhysicsCarSystem(vehicle, car);
    if (system->IsValid())
        return system;
    delete system;
    return NULL;
}
