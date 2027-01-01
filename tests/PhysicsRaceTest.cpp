#ifdef _WIN32
#include <windows.h>
#endif
#include "PhysicsVehicle.h"
#include "PhysicsRayCar.h"
#include "ivp_core.hxx"
#include "ivp_surman_polygon.hxx"
#include "ivp_compact_surface.hxx"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void Check(bool ok, const char *stage)
{
    if (!ok)
    {
        fprintf(stderr, "failed at %s\n", stage);
        exit(2);
    }
}

static CKBehavior *Block(CKContext *ctx, CKBeObject *owner, CKGUID g)
{
    CKBehaviorPrototype *p = CKGetPrototypeFromGuid(g);
    Check(p != NULL, "prototype");
    CKBehavior *b = static_cast<CKBehavior *>(ctx->CreateObject(CKCID_BEHAVIOR, p->GetName()));
    Check(b && b->InitFromGuid(g) == CK_OK, "instantiate");
    for (int i = 0; i < p->GetInParameterCount(); ++i)
    {
        CKPARAMETER_DESC *d = p->GetInParameterList()[i];
        CKParameterLocal *s = ctx->CreateCKParameterLocal(d->Name, d->Guid);
        Check(s && b->GetInputParameter(i)->SetDirectSource(s) == CK_OK, "bind");
        if (d->DefaultValueString)
            s->SetStringValue(d->DefaultValueString);
    }
    Check(b->SetOwner(owner, FALSE) == CK_OK, "owner");
    return b;
}

static CKContext *Context;
static CKBehaviorContext Call;
static CKBehavior *Car[3], *Follow[3];
static CK3dEntity *Target[3];
static FILE *Scene, *Inputs, *Trace, *Core, *Surfaces;
static int Frame;
static int Contact[3][4];
static float PeakSpeed[3];

static void Read(void *data, int bytes)
{
    Check(fread(data, 1, bytes, Scene) == (size_t)bytes, "scene data");
}

static int Number()
{
    int n;
    Read(&n, 4);
    return n;
}

static void Name(char *name)
{
    int n = Number();
    Check(n >= 0 && n < 256, "name length");
    Read(name, n);
    name[n] = 0;
}

static CK3dEntity *Entity()
{
    char name[256];
    Name(name);
    CK3dEntity *e = (CK3dEntity *)Context->CreateObject(CKCID_3DOBJECT, name);
    VxMatrix m;
    Read(&m, 64);
    e->SetWorldMatrix(m);
    return e;
}

static CKMesh *Mesh()
{
    CKMesh *mesh = (CKMesh *)Context->CreateObject(CKCID_MESH, "mesh");
    int vertices = Number();
    Check(vertices > 0 && vertices < 65536 && mesh->SetVertexCount(vertices), "vertices");
    for (int i = 0; i < vertices; i++)
    {
        VxVector p;
        Read(&p, 12);
        mesh->SetVertexPosition(i, &p);
    }
    CKMaterial *material[128];
    int count = Number();
    Check(count >= 0 && count < 128, "materials");
    for (int i = 0; i < count; i++)
    {
        material[i] = (CKMaterial *)Context->CreateObject(CKCID_MATERIAL, "road");
        Check(Number() == 0, "unexpected material override");
    }
    int faces = Number();
    Check(faces >= 0 && faces < 65536, "faces");
    mesh->SetFaceCount(faces);
    for (int i = 0; i < faces; i++)
    {
        int v[4];
        Read(v, 16);
        for (int k = 0; k < 3; k++)
            Check(v[k] >= 0 && v[k] < vertices, "vertex index");
        mesh->SetFaceVertexIndex(i, v[0], v[1], v[2]);
        Check(v[3] >= 0 && v[3] <= count, "face material");
        if (v[3] != count)
            mesh->SetFaceMaterial(i, material[v[3]]);
    }
    mesh->VertexMove();
    return mesh;
}

static void Bind(CKBehavior *b, int port, const void *value, int bytes)
{
    CKParameterIn *p = b->GetInputParameter(port);
    Check(p != NULL, "input");
    if (!p->GetRealSource())
        p->SetDirectSource(Context->CreateCKParameterLocal(p->GetName(), p->GetGUID()));
    Check(p->GetRealSource()->SetValue((void *)value, bytes) == CK_OK, "value");
}

static void BindObject(CKBehavior *b, int port, CKObject *obj)
{
    CK_ID id = obj->GetID();
    Bind(b, port, &id, sizeof(id));
}

static int Execute(CKBehavior *b, unsigned mask)
{
    Call.Behavior = b;
    for (int i = 0; i < b->GetInputCount(); i++)
        b->ActivateInput(i, (mask >> i) & 1);
    return b->GetFunction()(Call);
}

static void Globals()
{
    Check(Number() == 1, "globals");
    CKBeObject *level = (CKBeObject *)Context->CreateObject(CKCID_3DOBJECT, "globals");
    CKBehavior *b = Block(Context, level, CKGUID(0x38A15C52, 0x581B7B9E));
    for (int i = 0; i < 4; i++)
    {
        int v[3];
        int size = i ? 4 : 12;
        Read(v, size);
        Bind(b, i, v, size);
    }
    Check(Execute(b, 1) == CKBR_OK, "globals");
}

static void Track()
{
    for (int n = 0; n < 128; n++)
    {
        Check(Number() == 0, "physicalize");
        CK3dEntity *e = Entity();
        CKBehavior *b = Block(Context, e, CKGUID(0x210657D4, 0x52BE1084));
        for (int i = 0; i < 3; i++)
        {
            int setting = Number();
            b->SetLocalParameterValue(i, &setting);
        }
        for (int i = 0; i < 11; i++)
        {
            if (i == 4 || i == 10)
            {
                char name[256];
                Name(name);
                Bind(b, i, name, (int)strlen(name) + 1);
            }
            else
            {
                int v[3];
                int size = i == 7 ? 12 : 4;
                Read(v, size);
                Bind(b, i, v, size);
            }
        }
        CKMesh *mesh = Mesh();
        e->SetCurrentMesh(Number() ? Mesh() : mesh);
        BindObject(b, 11, mesh);
        Check(Execute(b, 1) == CKBR_OK, "track body");
    }
    Check(fgetc(Scene) == EOF, "scene end");
}

static void Parameters(CKBehavior *b, int port, int rows, int cols)
{
    CKDataArray *table = (CKDataArray *)Context->CreateObject(CKCID_DATAARRAY, "settings");
    for (int j = 0; j < cols; j++)
    {
        char name[16];
        sprintf(name, "c%d", j);
        bool vector = !port && j >= 4 && j <= 6;
        table->InsertColumn(-1, vector ? CKARRAYTYPE_PARAMETER : CKARRAYTYPE_FLOAT, name,
                            vector ? CKPGUID_VECTOR : CKGUID(0, 0));
    }
    for (int i = 0; i < rows; i++)
    {
        table->AddRow();
        for (int j = 0; j < cols; j++)
        {
            float v[3];
            int size = !port && j >= 4 && j <= 6 ? 12 : 4;
            Read(v, size);
            table->SetElementValue(i, j, v, size);
        }
    }
    BindObject(b, port, table);
}

static void Vehicle(int id)
{
    Check(Number() == 2 && Number() == id, "vehicle order");
    int version = Number();
    CK3dEntity *body = Entity();
    CKMesh *mesh = Mesh();
    const char *bodyName = body->GetName();
    XString name(bodyName[0] == '0' + id ? bodyName + 1 : bodyName);
    name += "_mesh";
    mesh->SetName(name.Str());
    body->SetCurrentMesh(mesh);
    for (int i = 0; i < 4; i++)
    {
        CK3dEntity *wheel = Entity();
        VxMatrix matrix;
        Read(&matrix, 64);
        VxVector p, s, bounds;
        Read(&p, 12);
        Read(&s, 12);
        Read(&bounds, 12);
        wheel->SetCurrentMesh(Mesh());
        wheel->SetParent(body);
        wheel->SetLocalMatrix(matrix);
        VxVector position, scale;
        wheel->GetPosition(&position, body);
        wheel->GetScale(&scale, TRUE);
        Check(!memcmp(&p, &position, 12) && s.y == scale.y && bounds.y == wheel->GetBoundingBox(TRUE).Min.y,
              "wheel geometry");
    }
    CKBehavior *b = Car[id] = Block(Context, body, CKGUID(0x1B744037, 0x7F455BFF));
    b->SetVersion(version);
    PhysicsVehicle *state = NULL;
    if (b->GetLocalParameter(0)->GetDataSize() == sizeof(state))
        b->GetLocalParameterValue(0, &state);
    if (!state)
        b->CallCallbackFunction(CKM_BEHAVIORATTACH);
    Check(b->GetLocalParameter(0)->GetDataSize() == sizeof(state), "vehicle state size");
    int flags = 11;
    b->SetLocalParameterValue(1, &flags);
    b->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
    Parameters(b, 0, 1, 16);
    Parameters(b, 1, 2, 11);
    Parameters(b, 2, 1, 15);
    if (id)
    {
        Follow[id] = Block(Context, body, CKGUID(0x0D9832AE, 0x21F56337));
        Target[id] = (CK3dEntity *)Context->CreateObject(CKCID_3DOBJECT, "AI");
        BindObject(Follow[id], 0, Target[id]);
    }
}

class WheelAccess : public IVP_Controller_Raycast_Car
{
public:
    static const IVP_Raycast_Car_Wheel &Get(IVP_Controller_Raycast_Car *car, int index)
    {
        IVP_Raycast_Car_Wheel (IVP_Controller_Raycast_Car::*wheels)[IVP_RAYCAST_CAR_MAX_WHEELS] =
            &WheelAccess::wheels_of_car;
        return (car->*wheels)[index];
    }
};

static unsigned Bits(float f)
{
    unsigned raw;
    memcpy(&raw, &f, 4);
    Check((raw & 0x7f800000u) != 0x7f800000u, "non-finite race sample");
    return raw;
}

// Match the retail observer. Position is sampled on entry, outputs and IVP state on return.
static void Drive(int id, unsigned mask, float *v)
{
    if (!Car[id])
        Vehicle(id);
    CKBehavior *b = Car[id];
    Bind(b, 5, v, 4);
    Bind(b, 6, v + 1, 4);
    VxVector p;
    ((CK3dEntity *)b->GetOwner())->GetPosition(&p);
    Check(Execute(b, mask) == CKBR_ACTIVATENEXTFRAME, "drive");
    float speed, rpm;
    int gear;
    b->GetOutputParameterValue(0, &speed);
    b->GetOutputParameterValue(1, &gear);
    b->GetOutputParameterValue(2, &rpm);
    Check(gear == 0 && rpm >= 0 && rpm < 30000, "manual transmission");
    Check(speed > -60 && speed < 60 && p.y > -40 && p.y < 10, "track limits");
    if (speed > PeakSpeed[id])
        PeakSpeed[id] = speed;
    if (Frame == 700)
        Check(speed > 17 && p.x > 70 && p.x < 95 && p.z < -65 && p.z > -80, "start straight");
    if (Frame == 1250)
        Check(p.x > 160 && p.x < 200 && p.y < -8 && p.z > 0, "first bend");
    fprintf(Trace, "%d %d %08x %08x %08x %08x %08x %08x\n", Frame, id, Bits(p.x), Bits(p.y), Bits(p.z),
            Bits(speed), (unsigned)gear, Bits(rpm));
    PhysicsVehicle *state = NULL;
    b->GetLocalParameterValue(0, &state);
    Check(state && state->m_Chassis && state->m_CarSystem, "car system");
    if (Surfaces && Frame == 3)
    {
        CKAttributeType type = Context->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
        PhysicsObject *object = NULL;
        b->GetOwner()->GetAttributeParameter(type)->GetValue(&object);
        Check(object && object->m_SurfaceManager, "chassis surface");
        IVP_SurfaceManager_Polygon *polygon = (IVP_SurfaceManager_Polygon *)object->m_SurfaceManager;
        const IVP_Compact_Surface *surface = polygon->get_compact_surface();
        size_t size = surface->get_size();
        Check(fwrite(surface, 1, size, Surfaces) == size, "compact surface");
    }
    IVP_Core *core = state->m_Chassis->get_core();
    fprintf(Core, "%d %d", Frame, id);
    for (int j = 0; j < 3; j++)
        fprintf(Core, " %08x", Bits(core->rot_speed.k[j]));
    for (int j = 0; j < 3; j++)
        fprintf(Core, " %08x", Bits(core->speed.k[j]));
    for (int j = 0; j < 4; j++)
    {
        const IVP_Raycast_Car_Wheel &wheel = WheelAccess::Get((PhysicsRayCar *)state->m_CarSystem, j);
        Check(wheel.pressure >= 0 && wheel.raycast_dist >= 0 && wheel.raycast_dist < 1, "suspension");
        if (wheel.pressure > 0)
            Contact[id][j]++;
        fprintf(Core, " %08x %08x %08x", Bits(wheel.wheel_angular_velocity), Bits(wheel.pressure),
                Bits(wheel.raycast_dist));
    }
    fputc('\n', Core);
}

static void Motion(int id, unsigned mask, float *v)
{
    CKBehavior *b = Follow[id];
    VxMatrix m;
    memcpy(&m, v, 64);
    Target[id]->SetWorldMatrix(m);
    Bind(b, 1, v + 16, 12);
    Bind(b, 2, v + 19, 12);
    for (int i = 3; i <= 6; i++)
        Bind(b, i, v + 19 + i, 4);
    Check(Execute(b, mask) == ((mask & 2) ? CKBR_OK : CKBR_ACTIVATENEXTFRAME), "motion controller");
}

int main(int argc, char **argv)
{
    if (argc != 7 && argc != 8)
    {
        fprintf(stderr, "Usage: physics_race CK2_3D Physics setup.bin original.inputs output.trace output.core\n");
        return 1;
    }
    if (argc == 8)
    {
        Surfaces = fopen(argv[7], "wb");
        Check(Surfaces != NULL, "open surfaces");
    }
    Scene = fopen(argv[3], "rb");
    Inputs = fopen(argv[4], "r");
    Trace = fopen(argv[5], "w");
    Core = fopen(argv[6], "w");
    Check(Scene && Inputs && Trace && Core, "files");
    Check(CKStartUp() == CK_OK, "startup");
    for (int i = 1; i <= 2; i++)
        Check(CKGetPluginManager()->RegisterPlugin(argv[i]) == CK_OK, argv[i]);
    Check(CKCreateContext(&Context, NULL, 0, 0) == CK_OK && Context, "context");
    CKBaseManager *manager = Context->GetManagerByGuid(CKGUID(0x02b90b3d, 0x518d34df));
    Check(manager != NULL, "manager");
    manager->OnCKPlay();
    Call.Context = Context;
    Call.TimeManager = Context->GetTimeManager();
    Call.ParameterManager = Context->GetParameterManager();
    Frame = -1;
    int count = 0, targets = 0;
    int f, id;
    unsigned mask;
    char event;
    int fields;
    while ((fields = fscanf(Inputs, "%d %c %d %x", &f, &event, &id, &mask)) == 4)
    {
        float v[26];
        for (int i = 0; i < (event == 'T' ? 1 : event == 'C' ? 2 : 26); i++)
        {
            unsigned word;
            Check(fscanf(Inputs, "%x", &word) == 1, "input word");
            memcpy(v + i, &word, 4);
        }
        if (event == 'T')
        {
            Check(f == Frame + 1 && v[0] == 16.0f, "tick");
            Frame = f;
            Call.DeltaTime = v[0];
            Call.TimeManager->SetLastDeltaTime(v[0]);
            manager->PreProcess();
            if (!Frame)
                Globals();
        }
        else if (event == 'C')
        {
            Check(Frame == f && Frame == 3 + count / 3 && id == count % 3, "car order");
            Drive(id, mask, v);
            if (++count == 3)
                Track();
        }
        else
        {
            Check(event == 'M' && f == Frame && (id == 1 || id == 2) && Follow[id], "motion");
            Motion(id, mask, v);
            targets++;
        }
    }
    fprintf(stderr, "frame %d cars %d motion %d\n", Frame, count, targets);
    Check(fields == EOF && feof(Inputs) && Frame == 12234 && count == 36696 && targets == 19694, "incomplete");
    CKPhysicsManager *physics = (CKPhysicsManager *)manager;
    Check(physics->m_RayCars.Size() == 3, "ray car count");
    for (int car = 0; car < 3; car++)
    {
        PhysicsVehicle *vehicle = NULL;
        Car[car]->GetLocalParameterValue(0, &vehicle);
        Check(vehicle && physics->m_RayCars[car] == vehicle->m_CarSystem, "ray car registration");
        Check(PeakSpeed[car] > (car ? 25 : 20), "race acceleration");
        for (int wheel = 0; wheel < 4; wheel++)
            Check(Contact[car][wheel] > 6000, "wheel contact");
    }
    Check(fclose(Core) == 0 && fclose(Trace) == 0, "write");
    fclose(Inputs);
    if (Surfaces)
        Check(fclose(Surfaces) == 0, "close surfaces");
    fclose(Scene);
    PhysicsVehicle *vehicles[3];
    IVP_Car_System *systems[3];
    for (int car = 0; car < 3; ++car)
    {
        Car[car]->GetLocalParameterValue(0, &vehicles[car]);
        systems[car] = vehicles[car]->m_CarSystem;
    }
    manager->OnCKPostReset();
    Check(!physics->m_RayCars.Size() && !physics->m_RayCars.Allocated(), "ray car storage released");
    for (int car = 0; car < 3; ++car)
    {
        Check(vehicles[car]->m_CarSystem == systems[car], "manager reset keeps behavior locals");
        Car[car]->CallCallbackFunction(CKM_BEHAVIORRESET);
        Check(!vehicles[car]->m_CarSystem, "behavior reset clears controller");
    }
    CKCloseContext(Context);
    CKShutdown();
    return 0;
}
