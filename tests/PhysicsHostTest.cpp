#include "PhysicsTest.h"
#include "PhysicsVehicle.h"
#include <stddef.h>

static void run(CKContext *ctx, CKBehavior *b)
{
    CKBehaviorContext c;
    memset(&c, 0, sizeof(c));
    c.Behavior = b;
    c.Context = ctx;
    c.DeltaTime = 16;
    c.TimeManager = ctx->GetTimeManager();
    c.ParameterManager = ctx->GetParameterManager();
    b->ActivateInput(0, TRUE);
    check(b->GetFunction()(c) == CKBR_OK, b->GetName());
}

static void BindCarParameters(CKContext *ctx, CKBehavior *car, int port, int rows, int cols, float *values)
{
    CKDataArray *arr = static_cast<CKDataArray *>(ctx->CreateObject(CKCID_DATAARRAY, "settings"));
    check(arr != NULL, "car data");
    for (int j = 0; j < cols; ++j)
    {
        char name[16];
        snprintf(name, sizeof(name), "c%d", j);
        bool vec = port == 0 && j >= 4 && j <= 6;
        arr->InsertColumn(-1, vec ? CKARRAYTYPE_PARAMETER : (port == 0 && cols == 1 ? CKARRAYTYPE_INT : CKARRAYTYPE_FLOAT),
                          name,
                          vec ? CKPGUID_VECTOR : CKGUID(0, 0));
    }
    check(arr->GetColumnCount() == cols, "car columns");
    for (int i = 0; i < rows; ++i)
    {
        arr->AddRow();
        for (int j = 0; j < cols; ++j)
        {
            float value = values[i * cols + j];
            if (port == 0 && j >= 4 && j <= 6)
            {
                VxVector v(value, value, value);
                if (j == 6)
                    v = VxVector(0, value, 0);
                arr->SetElementValue(i, j, &v, sizeof(v));
            }
            else
                arr->SetElementValue(i, j, &value, sizeof(value));
        }
    }
    CK_ID id = arr->GetID();
    car->GetInputParameter(port)->GetRealSource()->SetValue(&id);
}
static void CreateGround(CKContext *ctx, float extent)
{
    char groundName[] = "ground";
    CK3dEntity *floor = box(ctx, groundName, extent, .5f, extent);
    VxVector groundPosition(0, -1.5f, 0);
    floor->SetPosition(&groundPosition);
    CKBehavior *ground = block(ctx, floor, CKGUID(0x210657D4, 0x52BE1084));
    int one = 1;
    ground->GetInputParameter(0)->GetRealSource()->SetValue(&one);
    ground->GetInputParameter(10)->GetRealSource()->SetStringValue("Ground");
    CK_ID meshId = floor->GetCurrentMesh()->GetID();
    ground->GetInputParameter(11)->GetRealSource()->SetValue(&meshId);
    run(ctx, ground);
}

enum CarStop
{
    CarOff,
    KeepAll,
    RemoveBody,
    RemoveWheels,
    RemoveAll,
    CarReset,
    WheelDeleted,
    BodyRemoved,
    WheelRemoved,
    UnphysicalizeBody,
    UnphysicalizeWheel,
    SilentBody,
    SilentWheel,
    WorldReset
};

static void CheckCarAnchors(CKContext *ctx)
{
    CKAttributeManager *am = ctx->GetAttributeManager();
    CKAttributeType type = am->GetAttributeTypeByName("Physics Object");
    const XObjectPointerArray &objects = am->GetGlobalAttributeListPtr(type);
    for (int i = 0; i < objects.Size(); ++i)
    {
        PhysicsObject *part = NULL;
        ((CK3dEntity *)objects[i])->GetAttributeParameter(type)->GetValue(&part);
        check(part && part->m_RealObject && !part->m_RealObject->get_first_anchor(), "car actuators released");
    }
}

static void CheckCarSettings(CKContext *ctx, int version)
{
    CK3dEntity *owner = (CK3dEntity *)ctx->CreateObject(CKCID_3DOBJECT, "Settings");
    CKBehavior *car = block(ctx, owner, CKGUID(0x1B744037, 0x7F455BFF));
    car->SetVersion(version);
    PhysicsVehicle *state = NULL;
    if (car->GetLocalParameter(0)->GetDataSize() == sizeof(state))
        car->GetLocalParameterValue(0, &state);
    if (!state)
        car->CallCallbackFunction(CKM_BEHAVIORATTACH);
    car->GetLocalParameterValue(0, &state);
    check(state != NULL, "settings state");

    float mass = 1.75f;
    float wheels[] = {.25f, .35f};
    run(ctx, car);
    check(!car->IsInputActive(0) && state->m_ControlIndex == (version >= 0x30000 ? 5 : 4), "missing body");
    BindCarParameters(ctx, car, 0, 1, 1, &mass);
    run(ctx, car);
    check(state->m_Mass == mass && !state->m_Chassis, "missing suspension");
    BindCarParameters(ctx, car, 1, 2, 1, wheels);
    run(ctx, car);
    check(state->m_WheelMass[1] == wheels[1] && !state->m_CarSystem, "missing engine");

    int flags[] = {0, 8, 9, 11, 1, 0};
    CKParameterIn *last = NULL;
    for (int i = 0; i < 6; ++i)
    {
        int analog = flags[i] & 1;
        bool manual = version > 0x10000 && (flags[i] & 8);
        CKBehaviorIO *first = car->GetInput(2);
        car->SetLocalParameterValue(1, &flags[i]);
        car->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        check(state->m_Analog == analog && !!state->m_Manual == manual, "control settings");
        check(car->GetInputCount() == (analog ? 4 : 8) + (manual ? 2 : 0), "control inputs");
        check(car->GetInputParameterCount() == (analog ? 7 : 5), "control parameters");
        if (i != 2 && i != 5)
            check(first == car->GetInput(2), "keep existing connections");
        if (i == 2)
            last = car->GetInputParameter(6);
    }
    check(car->GetInputParameter(4) == last, "retail parameter removal order");
    car->CallCallbackFunction(CKM_BEHAVIORDETACH);
    PhysicsVehicle *local = NULL;
    car->GetLocalParameterValue(0, &local);
    check(!local, "detach clears local value");
    car->CallCallbackFunction(CKM_BEHAVIORATTACH);
}

static void drive(CKContext *ctx, CKBaseManager *m, bool defaults, bool varied, float groundExtent, int frames,
                  CarStop stop = CarOff)
{
    char name[] = "body1234_long";
    CK3dEntity *chassis = box(ctx, name, .8f, .25f, 1.8f);
    char labels[][10] = {"wheel_FL", "wheel_FR", "wheel_BL", "wheel_BR"};
    if (stop == CarReset)
    {
        strcpy(labels[0], "BR_BLFRFL");
        CK3dEntity *extra = (CK3dEntity *)ctx->CreateObject(CKCID_3DOBJECT, "child");
        extra->SetParent(chassis);
        extra->SetName((CKSTRING)"");
        check(extra->GetName() && !extra->GetName()[0], "empty child name");
    }
    for (int i = 0; i < 4; ++i)
    {
        CK3dEntity *wheel = box(ctx, labels[i], .15f, .32f, .32f);
        wheel->SetParent(chassis);
        VxVector p(i % 2 ? .9f : -.9f, -.3f, i < 2 ? 1.2f : -1.2f);
        wheel->SetPosition(&p, chassis);
    }
    CKBehavior *car = block(ctx, chassis, CKGUID(0x1B744037, 0x7F455BFF));
    car->SetVersion(0x30000);
    PhysicsVehicle *state = NULL;
    if (car->GetLocalParameter(0)->GetDataSize() == sizeof(state))
        car->GetLocalParameterValue(0, &state);
    if (!state)
        car->CallCallbackFunction(CKM_BEHAVIORATTACH);

    car->GetLocalParameterValue(0, &state);
    check(state != NULL, "vehicle state");
    if (sizeof(void *) == 4)
        check(offsetof(PhysicsVehicle, m_CarSystem) == 0x18 && offsetof(PhysicsVehicle, m_GearRatio) == 0x20 &&
              offsetof(PhysicsVehicle, m_DownForce) == 0x5c && offsetof(PhysicsVehicle, m_SteeringLimit) == 0x64 &&
              sizeof(PhysicsVehicle) == 0xa8, "vehicle layout");
    CKBYTE *first = (CKBYTE *)state + offsetof(PhysicsVehicle, m_GearRatio) - sizeof(CKDWORD);
    CKBYTE *second = (CKBYTE *)state + offsetof(PhysicsVehicle, m_SteeringLimit) - sizeof(CKDWORD);
    const CKDWORD markers[] = {0x3fedcba9, 0x40123456};
    memcpy(first, markers, sizeof(CKDWORD));
    memcpy(second, markers + 1, sizeof(CKDWORD));

    if (stop != CarOff)
    {
        int flags = varied ? 2 : 0;
        car->SetLocalParameterValue(1, &flags);
        car->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        car->AddInput("Unused");
        car->ActivateInput(8, TRUE);
    }

    float body[] = {1.6f, .8f, .3f, .2f, .1f, 1, -.2f, .4f, 1, 10, -.2f, .5f, .3f, .5f, 0, 20};
    float axle[] = {.08f, 2.2f, .2f, .01f, .02f, 1, 70, 5, .9f, 6, 15,
                    .08f, 1.6f, .2f, .01f, .02f, 1, 70, 5, .9f, 6, 3};
    float engine[] = {.5f, 100000, 1, 7, 1500, 8200, .6f, 250, 1.5f, 2, 3.5f, 2.7f, 2.2f, 1.6f, 1};
    BindCarParameters(ctx, car, 0, 1, defaults ? 0 : 16, body);
    BindCarParameters(ctx, car, 1, 2, defaults ? 0 : 11, axle);
    BindCarParameters(ctx, car, 2, 1, defaults ? 0 : 15, engine);
    CKBehaviorContext c;
    memset(&c, 0, sizeof(c));
    c.Context = ctx;
    c.Behavior = car;
    c.DeltaTime = 16;
    c.TimeManager = ctx->GetTimeManager();
    m->OnCKPlay();
    run(ctx, block(ctx, chassis, CKGUID(0x38A15C52, 0x581B7B9E)));
    if (groundExtent > 0.0f)
        CreateGround(ctx, groundExtent);
    int previousGear = 0;
    bool shiftedUp = false, shiftedDown = false;
    car->ActivateInput(0, TRUE);
    for (int i = 0; i < frames; ++i)
    {
        c.DeltaTime = varied ? float(5 + (i * 7) % 25) : 16.0f;
        c.TimeManager->SetLastDeltaTime(c.DeltaTime);
        car->ActivateInput(varied && i >= 80 ? 3 : 2, TRUE);
        if (!varied && (stop == SilentWheel || stop == SilentBody))
            car->ActivateInput(6, TRUE);
        if (i >= 20 && i < 50)
            car->ActivateInput(varied ? 5 : 4, TRUE);
        int result = car->GetFunction()(c);
        if (result != CKBR_ACTIVATENEXTFRAME)
        {
            CKAttributeType attr = ctx->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
            fprintf(stderr, "car frame %d result %d created %d\n", i, result,
                    ctx->GetAttributeManager()->GetGlobalAttributeListPtr(attr).Size());
        }
        check(result == CKBR_ACTIVATENEXTFRAME, "car active");
        check(!memcmp(first, markers, sizeof(CKDWORD)) && !memcmp(second, markers + 1, sizeof(CKDWORD)),
              "vehicle storage");
        m->PreProcess();
        if (stop != CarOff)
        {
            car->GetLocalParameterValue(0, &state);
            check(state && state->m_CarSystem && state->m_Chassis, "active car state");
            check(!car->IsInputActive(2) && !car->IsInputActive(6) && car->IsInputActive(8),
                  "only consume active controls");
            check(!strncmp(state->m_Chassis->nocoll_group_ident, name, IVP_NO_COLL_GROUP_STRING_LEN), "car group");
            check(!strcmp(chassis->GetName(), name), "keep original chassis name");
            if (stop == CarReset)
                check(!strcmp(state->m_Wheels[0]->GetName(), labels[0]), "FL takes precedence");
            CKPhysicsManager *world = (CKPhysicsManager *)m;
            check(world->m_CollisionSurfaces.Find(XString("body1234_long_Surface")) != world->m_CollisionSurfaces.End(),
                  "chassis surface");
            if (stop <= CarReset)
            {
                int mask = stop == CarReset ? 0 : stop - KeepAll;
                if (stop == CarReset)
                    car->CallCallbackFunction(CKM_BEHAVIORRESET);
                else
                {
                    car->GetInputParameter(3)->GetRealSource()->SetValue(&mask);
                    car->ActivateInput(1, TRUE);
                    check(car->GetFunction()(c) == CKBR_OK, "selective car off");
                }
                check(!state->m_CarSystem && (state->m_Chassis != NULL) == !(mask & 1), "retained chassis");
                for (int n = 0; n < 4; ++n)
                    check((state->m_Wheels[n] != NULL) == !(mask & 2), "retained wheel");

                CheckCarAnchors(ctx);
                if (mask != 3)
                {
                    for (int frame = 0; frame < 60; ++frame)
                    {
                        c.TimeManager->SetLastDeltaTime(16.0f);
                        m->PreProcess();
                        if (varied && !(mask & 2))
                        {
                            for (int n = 0; n < 4; ++n)
                            {
                                VxVector position;
                                state->m_Wheels[n]->GetPosition(&position);
                                check(position.y > -.31f && position.y < -.30f, "retained ray wheel height");
                            }
                        }
                    }
                }
                mask = 3;
                car->GetInputParameter(3)->GetRealSource()->SetValue(&mask);
                car->ActivateInput(1, TRUE);
                check(car->GetFunction()(c) == CKBR_OK, "second car off");
                CKAttributeManager *am = ctx->GetAttributeManager();
                CKAttributeType type = am->GetAttributeTypeByName("Physics Object");
                check(!am->GetGlobalAttributeListPtr(type).Size(), "all car parts removed");
            }
            else
            {
                CKPhysicsManager *physics = (CKPhysicsManager *)m;
                CKAttributeManager *am = ctx->GetAttributeManager();
                CKAttributeType type = am->GetAttributeTypeByName("Physics Object");
                CK3dEntity *wheel = state->m_Wheels[0];
                IVP_Real_Object *body = state->m_Chassis;
                IVP_Car_System *system = state->m_CarSystem;
                bool removeBody = stop == UnphysicalizeBody || stop == SilentBody;
                bool attribute = stop == BodyRemoved || stop == WheelRemoved;
                if (!attribute && (!varied || removeBody || stop == WorldReset))
                {
                    car->CallCallbackFunction(CKM_BEHAVIORRESET);
                    check(!state->m_CarSystem, "release car before destroying parts");
                    CheckCarAnchors(ctx);
                    system = NULL;
                }
                if (stop == WheelDeleted)
                    ctx->DestroyObject(wheel);
                else if (attribute)
                    (stop == BodyRemoved ? chassis : wheel)->RemoveAttribute(type);
                else if (stop == WorldReset)
                    m->OnCKPostReset();
                else
                {
                    CKBehavior *remove = block(ctx, removeBody ? chassis : wheel, CKGUID(0x342E1060, 0x589765A3));
                    int silent = stop == SilentBody || stop == SilentWheel;
                    remove->GetInputParameter(0)->GetRealSource()->SetValue(&silent);
                    run(ctx, remove);
                }

                if (attribute)
                    check(state->m_Chassis == body && state->m_Wheels[0] == wheel && state->m_CarSystem == system,
                          "attribute removal keeps live car");
                else if (stop == WorldReset)
                    check(!state->m_Chassis && !state->m_Wheels[0] && !state->m_CarSystem, "world reset clears car");
                else
                    check(!state->m_CarSystem && state->m_Chassis == (removeBody ? NULL : body) &&
                          state->m_Wheels[0] == (removeBody ? wheel : NULL), "removed parts release car");
                check(am->GetGlobalAttributeListPtr(type).Size() == (stop == WorldReset ? 0 : 4), "remaining parts");
                bool ray = varied && state->m_CarSystem != NULL;
                check(physics->m_RayCars.Size() == (ray ? 1 : 0), "ray controller lifetime");
                if (ray)
                    check((void *)physics->m_RayCars[0] == system, "same ray controller");
            }

            for (int n = 0; n < car->GetInputCount(); ++n)
                car->ActivateInput(n, FALSE);
            if (stop == BodyRemoved || stop == WheelRemoved)
                check(car->GetFunction()(c) == CKBR_ACTIVATENEXTFRAME, "car after attribute removal");
            else if (!state->m_CarSystem)
                check(car->GetFunction()(c) == CKBR_OK, "car after reset");
            car->CallCallbackFunction(CKM_BEHAVIORRESET);
            check(!state->m_CarSystem, "release controller on behavior reset");
            check(!memcmp(first, markers, sizeof(CKDWORD)) && !memcmp(second, markers + 1, sizeof(CKDWORD)),
                  "vehicle storage on reset");
            CheckCarAnchors(ctx);
            m->OnCKPostReset();
            return;
        }
        VxVector p;
        chassis->GetPosition(&p);
        int gear = 0;
        float speed = 0, rpm = 0;
        car->GetOutputParameterValue(0, &speed);
        car->GetOutputParameterValue(1, &gear);
        car->GetOutputParameterValue(2, &rpm);
        check(gear >= 0 && gear <= 4 && rpm >= 0, "transmission");
        if (gear > previousGear)
            shiftedUp = true;
        if (gear < previousGear)
            shiftedDown = true;
        previousGear = gear;
        if (groundExtent > 0)
        {
            if (i == 20)
                check(speed > 5 && speed < 8 && p.z > .4f && p.z < .8f, "launch");
            if (i == 50)
                check(speed > 15 && p.x < -1 && p.z > 7, "left turn");
            if (i == 119)
                check(p.y > -1 && p.y < 0 && p.x < -10 && p.z > 15, "ground contact");
            if (i == 1199)
                check(p.y > -.8f && p.y < -.6f && speed > -.1f && speed < .1f, "resting chassis");
        }
        else if (i == 119)
        {
            if (defaults)
                check(gear == 3 && p.y < -15 && p.y > -16 && speed < -1, "default car");
            else if (varied)
                check(gear == 4 && p.y < -42 && p.y > -43 && speed > 30, "reverse input");
            else
                check(gear == 4 && p.y < -38 && p.y > -39 && speed > 10, "airborne car");
        }
        printf("%d\t%08x\t%08x\t%08x\t%08x\t%08x\t%08x\n", i, bits(p.x), bits(p.y), bits(p.z), bits(speed), gear,
               bits(rpm));
    }
    check(shiftedUp && (!groundExtent || shiftedDown), "automatic shifting");
    car->ActivateInput(1, TRUE);
    check(car->GetFunction()(c) == CKBR_OK, "car off");
}

int main(int argc, char **argv)
{
#if defined(_WIN32)
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
#endif
    setvbuf(stdout, NULL, _IONBF, 0);
    const bool collision = argc > 1 && !strcmp(argv[argc - 1], "--collision");
    const bool bounce = collision || argc > 1 && !strcmp(argv[argc - 1], "--bounce");
    const bool varied = argc > 1 && !strcmp(argv[argc - 1], "--varied");
    const bool defaults = argc > 1 && !strcmp(argv[argc - 1], "--car-defaults");
    const bool variedCar = argc > 1 && !strcmp(argv[argc - 1], "--car-varied");
    const bool groundCar = argc > 1 && !strcmp(argv[argc - 1], "--car-ground");
    const bool contactCar = argc > 1 && !strcmp(argv[argc - 1], "--car-contact");
    const bool carStop = argc > 1 && !strcmp(argv[argc - 1], "--car-stop");
    const bool lifetime = argc > 1 && !strcmp(argv[argc - 1], "--car-lifetime");
    const bool vehicle =
        defaults || variedCar || groundCar || contactCar || (argc > 1 && !strcmp(argv[argc - 1], "--car"));
    if (bounce || varied || vehicle || lifetime || carStop)
        --argc;
    if (argc < 3)
        return 1;
    check(CKStartUp() == CK_OK, "startup");
    for (int i = 1; i < argc; ++i)
        check(CKGetPluginManager()->RegisterPlugin(argv[i]) == CK_OK, argv[i]);
    CKContext *ctx = NULL;
    check(CKCreateContext(&ctx, NULL, 0, 0) == CK_OK && ctx, "context");
    CKBaseManager *m = ctx->GetManagerByGuid(CKGUID(0x02b90b3d, 0x518d34df));
    check(m != NULL, "manager");
    CKBaseManager *rt = ctx->GetManagerByGuid(CKGUID(0x6BED328B, 0x141F5148));
    if (argc > 3)
        check(rt && rt != m, "independent managers");
    fprintf(stderr, "managers ready\n");
    if (lifetime || carStop)
    {
        CheckCarSettings(ctx, 0x10000);
        CheckCarSettings(ctx, 0x20000);
        CheckCarSettings(ctx, 0x30000);
        for (int mode = 0; mode < 2; ++mode)
            for (int stop = KeepAll; stop <= (carStop ? CarReset : WorldReset); ++stop)
                drive(ctx, m, false, mode != 0, 0, 1, (CarStop)stop);
        CKCloseContext(ctx);
        CKShutdown();
        return 0;
    }
    if (vehicle)
    {
        // Keep the overturned chassis on the mesh through the low-speed friction phase.
        float extent = contactCar ? 500.0f : (groundCar ? 25.0f : 0.0f);
        drive(ctx, m, defaults, variedCar, extent, contactCar ? 1200 : 120);
        m->OnCKPostReset();
        CKCloseContext(ctx);
        CKShutdown();
        return 0;
    }
    CK3dEntity *e = static_cast<CK3dEntity *>(ctx->CreateObject(CKCID_3DOBJECT, "ball"));
    check(e != NULL, "3D entity");
    CKBehavior *globals = block(ctx, e, CKGUID(0x38A15C52, 0x581B7B9E));
    CKBehavior *create = block(ctx, e, CKGUID(0x210657D4, 0x52BE1084));
    CKBehavior *speed = block(ctx, e, CKGUID(0x1D8247D7, 0x337C720B));
    CKBehavior *impulse = block(ctx, e, CKGUID(0x6FD01A14, 0x5B700E34));
    CKBehavior *remove = block(ctx, e, CKGUID(0x342E1060, 0x589765A3));
    int zero = 0, options = 3;
    create->SetLocalParameterValue(0, &zero);
    create->SetLocalParameterValue(1, &zero);
    create->SetLocalParameterValue(2, &options);
    create->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
    check(create->GetInputParameterCount() == 12, "ball ports");
    CKParameterLocal *radius = ctx->CreateCKParameterLocal("Radius", CKPGUID_FLOAT);
    float r = 1.f;
    radius->SetValue(&r);
    create->GetInputParameter(11)->SetDirectSource(radius);
    create->GetInputParameter(10)->GetRealSource()->SetStringValue("Ball");
    fprintf(stderr, "blocks ready\n");
    check(m->GetValidFunctionsMask() == 0x8201e5, "manager callbacks");
    m->OnCKPlay();
    run(ctx, globals);
    run(ctx, create);
    CKBehavior *event = NULL;
    int collisions = 0;
    if (bounce)
    {
        CK3dEntity *base = static_cast<CK3dEntity *>(ctx->CreateObject(CKCID_3DOBJECT, "fixed"));
        VxVector pos(0, -3, 0);
        base->SetPosition(&pos);
        CKBehavior *fixed = block(ctx, base, CKGUID(0x210657D4, 0x52BE1084));
        fixed->SetLocalParameterValue(0, &zero);
        fixed->SetLocalParameterValue(1, &zero);
        fixed->SetLocalParameterValue(2, &options);
        fixed->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        int one = 1;
        fixed->GetInputParameter(0)->GetRealSource()->SetValue(&one);
        fixed->GetInputParameter(11)->SetDirectSource(radius);
        fixed->GetInputParameter(10)->GetRealSource()->SetStringValue("Fixed");
        run(ctx, fixed);
        if (collision)
        {
            ctx->GetTimeManager()->OnCKPlay();
            event = block(ctx, e, CKGUID(0x655645E2, 0x003F6620));
            void *state = NULL;
            event->GetLocalParameterValue(0, &state);
            if (!state)
                event->CallCallbackFunction(CKM_BEHAVIORATTACH);
            event->SetLocalParameterValue(1, &one);
            event->SetLocalParameterValue(2, &one);
            CK_ID first = e->GetID(), second = base->GetID();
            event->GetInputParameter(0)->GetRealSource()->SetValue(&first);
            event->GetInputParameter(1)->GetRealSource()->SetValue(&second);
        }
    }
    if (varied)
    {
        VxVector v(1, 2, -3);
        impulse->GetInputParameter(2)->GetRealSource()->SetValue(&v);
        int mode = 4;
        impulse->SetLocalParameterValue(0, &mode);
        float hz = 120.f;
        globals->GetInputParameter(2)->GetRealSource()->SetValue(&hz);
        run(ctx, globals);
    }
    fprintf(stderr, "physicalized\n");
    CK3dEntity *other = NULL;
    if (rt)
    {
        rt->OnCKPlay();
        other = static_cast<CK3dEntity *>(ctx->CreateObject(CKCID_3DOBJECT, "RT ball"));
        check(other != NULL, "RT entity");
        CKBehavior *g = block(ctx, other, CKGUID(0x72af347c, 0x03da71e1));
        CKBehavior *physicalize = block(ctx, other, CKGUID(0x7522370e, 0x37ec15ec));
        VxVector gravity(0, 4, 0), center(0, 0, 0);
        g->GetInputParameter(0)->GetRealSource()->SetValue(&gravity);
        run(ctx, g);
        int one = 1;
        physicalize->SetLocalParameterValue(0, &zero);
        physicalize->SetLocalParameterValue(1, &one);
        physicalize->SetLocalParameterValue(2, &zero);
        physicalize->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        check(physicalize->GetInputParameterCount() == 13, "RT ports");
        CKParameterLocal *point = ctx->CreateCKParameterLocal("center", CKPGUID_VECTOR);
        point->SetValue(&center);
        physicalize->GetInputParameter(11)->SetDirectSource(point);
        physicalize->GetInputParameter(12)->SetDirectSource(radius);
        physicalize->GetInputParameter(10)->GetRealSource()->SetStringValue("Ball");
        run(ctx, physicalize);
    }
    for (int i = 0; i < 120; ++i)
    {
        if (collision)
            ctx->GetTimeManager()->PreProcess();
        ctx->GetTimeManager()->SetLastDeltaTime(varied ? float(5 + (i * 7) % 25) : 16.f);
        if (!bounce && (i == 10 || (varied && i == 46)))
            run(ctx, impulse);
        if (rt && i < 50)
            rt->PostProcess();
        if (rt && i == 50)
        {
            VxVector otherPos(0, 0, 0);
            other->GetPosition(&otherPos);
            check(otherPos.y > 0 && otherPos.z == 0, "RT gravity and impulse isolation");
            rt->OnCKPostReset();
        }
        if (m->GetValidFunctionsMask() & CKMANAGER_FUNC_PreProcess)
            m->PreProcess();
        if (m->GetValidFunctionsMask() & CKMANAGER_FUNC_PostProcess)
            m->PostProcess();
        run(ctx, speed);
        VxVector p(0, 0, 0), v(0, 0, 0);
        e->GetPosition(&p);
        speed->GetOutputParameterValue(0, &v);
        if (event)
        {
            event->ActivateOutput(0, FALSE);
            event->ActivateOutput(1, FALSE);
            run(ctx, event);
            VxVector normal(0, 0, 0), speedAtContact(0, 0, 0), contact(0, 0, 0);
            float shock = 0;
            int hit = event->IsOutputActive(1) ? 1 : 0;
            int order = 0;
            if (hit)
            {
                ++collisions;
                order = event->GetOutputParameterObject(0) == e ? 1 : 2;
                event->GetOutputParameterValue(2, &normal);
                event->GetOutputParameterValue(3, &speedAtContact);
                event->GetOutputParameterValue(4, &contact);
                event->GetOutputParameterValue(5, &shock);
                check(order == 1 && normal.y < -.99f && contact.y > -2.01f && contact.y < -1.99f,
                      "collision pair and normal");
                check(speedAtContact.y < 0 && shock > 0, "impact speed");
            }
            printf("%d\t%08x\t%08x\t%08x\t%08x\t%08x\t%08x\n", i, hit, order, bits(normal.y), bits(speedAtContact.y),
                   bits(contact.y), bits(shock));
        }
        else
            printf("%d\t%08x\t%08x\t%08x\t%08x\t%08x\t%08x\n", i, bits(p.x), bits(p.y), bits(p.z), bits(v.x), bits(v.y),
                   bits(v.z));
        if (i == 119)
        {
            if (bounce)
                check(p.y < -.5f && p.y > -1.5f, "sphere contact");
            else if (varied)
                check(p.x > 7 && p.x < 8 && v.z < -13 && v.z > -14, "variable steps");
            else
                check(p.y < -17 && p.y > -18 && v.y < 0 && v.z > 8 && v.z < 9, "gravity and impulse");
        }
    }
    if (collision)
        check(collisions == 2, "collision events");
    run(ctx, remove);
    m->OnCKPostReset();
    CKCloseContext(ctx);
    CKShutdown();
    return 0;
}
