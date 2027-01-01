#ifndef PHYSICS_VEHICLE_H
#define PHYSICS_VEHICLE_H

#include "CKPhysicsManager.h"
#include "ivp_car_system.hxx"

class PhysicsVehicle
{
public:
    PhysicsVehicle()
    {
        m_PhysicsManager = NULL;
        m_Reserved1C = m_Reserved60 = 0;
        m_Chassis = NULL;
        m_CarSystem = NULL;
        for (int i = 0; i < 4; ++i)
            m_Wheels[i] = NULL;
        m_Analog = m_Raycast = m_Ackerman = m_Manual = FALSE;
    }
    ~PhysicsVehicle() { delete m_CarSystem; }
    void Reset()
    {
        delete m_CarSystem;
        m_CarSystem = NULL;
        m_Chassis = NULL;
        for (int i = 0; i < 4; ++i)
            m_Wheels[i] = NULL;
    }
    int Execute(const CKBehaviorContext &behcontext);
    void Update(const CKBehaviorContext &behcontext);

    CKPhysicsManager *m_PhysicsManager;
    IVP_Real_Object *m_Chassis;
    CK3dEntity *m_Wheels[4];
    IVP_Car_System *m_CarSystem;
    CKDWORD m_Reserved1C;
    float m_GearRatio[5];
    float m_FrontDrive;
    float m_EnginePower;
    float m_MaxRPM;
    float m_MinRPM;
    float m_MaxSpeed;
    float m_BrakeForce[2];
    float m_Mass;
    float m_WheelMass[2];
    float m_DownForce;
    CKDWORD m_Reserved60;
    float m_SteeringLimit;
    float m_SteeringSpeed;
    float m_SteeringRate;
    float m_Steering;
    int m_Gear;
    float m_Radius;
    CKBOOL m_Handbrake;
    CKBOOL m_Analog;
    CKBOOL m_Raycast;
    CKBOOL m_Ackerman;
    CKBOOL m_Manual;
    float m_AirSteering;
    float m_TiltCos;
    float m_AirRotation;
    float m_AirDamping;
    float m_AirSpeedSquared;
    int m_ControlIndex;
};

#if defined(_M_IX86)
typedef char PhysicsVehicleSize[sizeof(PhysicsVehicle) == 0xa8 ? 1 : -1];
#endif

#endif
