#ifndef PHYSICS_RAYCAR_H
#define PHYSICS_RAYCAR_H

#include "CKPhysicsManager.h"
#include "ivp_car_system.hxx"
#include "ivp_controller_raycast_car.hxx"

class PhysicsRayCar : public IVP_Controller_Raycast_Car
{
public:
    PhysicsRayCar(CKPhysicsManager *manager, IVP_Template_Car_System *car);
    virtual ~PhysicsRayCar();

    void update_body_countertorque();
    void update_wheel_positions();
    void get_skid_info(IVP_Wheel_Skid_Info *info);

protected:
    void do_raycasts(IVP_Event_Sim *event, int count, IVP_Ray_Solver_Template *rays, IVP_Ray_Hit *hits,
                     IVP_FLOAT *friction);
    void do_simulation_controller(IVP_Event_Sim *event, IVP_U_Vector<IVP_Core> *cores);

public:
    CKPhysicsManager *m_PhysicsManager;
    IVP_Real_Object *m_Wheels[IVP_RAYCAST_CAR_MAX_WHEELS];
    float m_SpeedSquared;
    float m_Friction[4];
    IVP_U_Float_Point m_Normal[4];
    float m_CounterTorque;
};

#if defined(_M_IX86)
typedef char PhysicsRayCarSize[sizeof(PhysicsRayCar) == 0x6d8 ? 1 : -1];
#endif

#endif
