#include "CKPhysicsManager.h"
#include "PhysicsCarSystem.h"
#include "ivp_car_system.hxx"
#include "ivu_fpu.hxx"

class PhysicsCarSystem : public IVP_Car_System_Real_Wheels
{
public:
    PhysicsCarSystem(IVP_Environment *env, IVP_Template_Car_System *car) : IVP_Car_System_Real_Wheels(env, car) {}
    bool IsValid() const { return car_constraint_solver != NULL; }
};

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
