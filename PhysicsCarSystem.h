#ifndef PHYSICS_CARSYSTEM_H
#define PHYSICS_CARSYSTEM_H

class IVP_Car_System;
class IVP_Environment;
class IVP_Template_Car_System;

IVP_Car_System *CreateCarSystem(IVP_Environment *env, IVP_Template_Car_System *car);

#endif
