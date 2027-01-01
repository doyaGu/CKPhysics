#include "PhysicsTest.h"
#include "CKPhysicsManager.h"
#include "VxWindowFunctions.h"

static CKContext *Context;
static CKBaseManager *Manager;
static CK3dEntity *First;
static CK3dEntity *Second;

enum
{
    TestPhysicsCar,
    TestPhysicalize,
    TestSetPhysicsSpring,
    TestSetPhysicsBallJoint,
    TestSetPhysicsHinge,
    TestPhysicsImpulse,
    TestPhysicsTorque,
    TestMotionController,
    TestModifyPhysicsGlobals,
    TestUnPhysicalize,
    TestModifyPhysicsProperties,
    TestModifyPhysicsSpring,
    TestModifyPhysicsMotor,
    TestDestroyPhysicsSpring,
    TestDestroyPhysicsConstraint,
    TestDestroyPhysicsMotor,
    TestSetPhysicsConstraint,
    TestConvertToBuoyancy,
    TestConvertToForceField,
    TestConvertToPhantom,
    TestPhysicsCollisionEvent,
    TestPhantomEvent,
    TestPhysicsIsContact,
    TestSetPhysicsMotor,
    TestGetPhysicsProperties,
    TestGetPhysicsSpeed,
    TestBeamPhysicsObject,
    TestPhysicsDebugRendering,
    TestIsInsidePhantom
};

static const CKGUID Guids[] = {
    CKGUID(0x1B744037, 0x7F455BFF),
    CKGUID(0x210657D4, 0x52BE1084),
    CKGUID(0x243D2287, 0x09C21271),
    CKGUID(0x378B5544, 0x6C320AB3),
    CKGUID(0x251C02D5, 0x7C1F6232),
    CKGUID(0x6FD01A14, 0x5B700E34),
    CKGUID(0x6970424E, 0x7A3E2C54),
    CKGUID(0x0D9832AE, 0x21F56337),
    CKGUID(0x38A15C52, 0x581B7B9E),
    CKGUID(0x342E1060, 0x589765A3),
    CKGUID(0x5C5F42AA, 0x13264894),
    CKGUID(0x4FDE04BA, 0x0D32133D),
    CKGUID(0x243F77D4, 0x04142877),
    CKGUID(0x02B43613, 0x69EC5545),
    CKGUID(0x119B5AED, 0x5C56662C),
    CKGUID(0x0BE872B0, 0x0B294E5A),
    CKGUID(0x7D540A69, 0x2AE25A0D),
    CKGUID(0x288A6E40, 0x132B4BFB),
    CKGUID(0x1F58746A, 0x2CC96EAC),
    CKGUID(0x70E3704A, 0x71F3624A),
    CKGUID(0x655645E2, 0x003F6620),
    CKGUID(0x45D81EAC, 0x00330159),
    CKGUID(0x469200FE, 0x63BC7EF0),
    CKGUID(0x12957109, 0x0E683EEB),
    CKGUID(0x19C263A9, 0x60D524CD),
    CKGUID(0x1D8247D7, 0x337C720B),
    CKGUID(0x6C0034AF, 0x1BED746E),
    CKGUID(0x5EAB4916, 0x440E3E54),
    CKGUID(0x70B950B6, 0x5025770E)
};

static CKBehavior *Create(int id, CK3dEntity *owner)
{
    CKBehavior *b = block(Context, owner, Guids[id]);
    if (id == TestPhantomEvent || id == TestPhysicsCollisionEvent)
    {
        void *state = NULL;
        b->GetLocalParameterValue(0, &state);
        if (!state)
            b->CallCallbackFunction(CKM_BEHAVIORATTACH);
    }
    return b;
}

static void Parameter(CKBehavior *b, int port, const void *value)
{
    CKParameter *p = b->GetInputParameter(port)->GetRealSource();
    check(p && p->SetValue(value) == CK_OK, "parameter");
}

static void Object(CKBehavior *b, int port, CKObject *obj)
{
    CK_ID id = obj ? obj->GetID() : 0;
    Parameter(b, port, &id);
}

static void Edit(CKBehavior *b, int setting, int value)
{
    b->SetLocalParameterValue(setting, &value);
    b->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
}

static void Ports(CKBehavior *b)
{
    printf("%s", b->GetName());
    for (int i = 0; i < b->GetInputParameterCount(); ++i)
        printf(" %c%s", b->IsInputParameterEnabled(i) ? '+' : '-', b->GetInputParameter(i)->GetName());
    for (int i = 0; i < b->GetOutputParameterCount(); ++i)
        printf(" >%s", b->GetOutputParameter(i)->GetName());
    puts("");
}

static int Execute(CKBehavior *b, int mask = 1)
{
    CKBehaviorContext c;
    memset(&c, 0, sizeof(c));
    c.Context = Context;
    c.Behavior = b;
    c.TimeManager = Context->GetTimeManager();
    c.ParameterManager = Context->GetParameterManager();
    c.DeltaTime = 16;
    for (int i = 0; i < b->GetInputCount(); i++)
        b->ActivateInput(i, (mask >> i) & 1);
    for (int i = 0; i < b->GetOutputCount(); i++)
        b->ActivateOutput(i, FALSE);
    int ret = b->GetFunction()(c);
    int inputs = 0, outputs = 0;
    for (int i = 0; i < b->GetInputCount(); i++)
        if (b->IsInputActive(i))
            inputs |= 1 << i;
    for (int i = 0; i < b->GetOutputCount(); i++)
        if (b->IsOutputActive(i))
            outputs |= 1 << i;
    printf("%s %x %d %d\n", b->GetName(), ret, inputs, outputs);
    return ret;
}

static void Ball(CK3dEntity *e, int fixed)
{
    CKBehavior *b = Create(TestPhysicalize, e);
    int zero = 0;
    b->SetLocalParameterValue(0, &zero);
    b->SetLocalParameterValue(1, &zero);
    Edit(b, 2, 3);
    Parameter(b, 0, &fixed);
    b->GetInputParameter(10)->GetRealSource()->SetStringValue("Sphere");
    CKParameterLocal *p = Context->CreateCKParameterLocal("Radius", CKPGUID_FLOAT);
    float radius = fixed ? 2.0f : .5f;
    p->SetValue(&radius);
    b->GetInputParameter(11)->SetDirectSource(p);
    check(Execute(b) == CKBR_OK, "sphere");
}

static void Step(int n)
{
    for (int i = 0; i < n; i++)
    {
        Context->GetTimeManager()->PreProcess();
        Context->GetTimeManager()->SetLastDeltaTime(16);
        Manager->PreProcess();
    }
}

static void Vector(const VxVector &v)
{
    printf(" %08x %08x %08x", bits(v.x), bits(v.y), bits(v.z));
}

static void Speed(CK3dEntity *e)
{
    CKBehavior *b = Create(TestGetPhysicsSpeed, e);
    check(Execute(b) == CKBR_OK, "speed");
    VxVector value;
    printf("sample");
    e->GetPosition(&value);
    Vector(value);
    for (int i = 0; i < 5; i++)
    {
        if (i == 1 || i == 3)
        {
            float s;
            b->GetOutputParameterValue(i, &s);
            printf(" %08x", bits(s));
        }
        else
        {
            b->GetOutputParameterValue(i, &value);
            Vector(value);
        }
    }
    puts("");
}

static void InterfaceTest()
{
    for (int id = TestPhysicalize; id <= TestIsInsidePhantom; id++)
    {
        CKBehavior *b = Create(id, First);
        if (id == TestPhysicalize)
        {
            int two = 2;
            b->SetLocalParameterValue(0, &two);
            b->SetLocalParameterValue(1, &two);
            Edit(b, 2, 3);
            Ports(b);
            Edit(b, 0, 0);
            Ports(b);
            continue;
        }
        if (id == TestPhysicsImpulse)
        {
            int modes[] = {4, 5, 1, 0, 4, 0};
            for (int j = 0; j < 6; j++)
            {
                Edit(b, 0, modes[j]);
                Ports(b);
            }
        }
        if (id == TestModifyPhysicsProperties)
        {
            Edit(b, 0, 0x25);
            Ports(b);
        }
        if (id == TestPhysicsCollisionEvent)
        {
            Edit(b, 1, 3);
            Edit(b, 2, 2);
            Ports(b);
            Edit(b, 1, 1);
            Edit(b, 2, 1);
            Ports(b);
        }
        if (id == TestSetPhysicsSpring || id == TestSetPhysicsBallJoint || id == TestSetPhysicsHinge ||
            id == TestSetPhysicsConstraint || id == TestSetPhysicsMotor)
        {
            if (id == TestSetPhysicsBallJoint)
                Edit(b, 0, 1);
            int port = id == TestSetPhysicsBallJoint ? 1 : 0;
            Edit(b, port, 1);
            Ports(b);
            Edit(b, port, 0);
            if (id == TestSetPhysicsBallJoint)
                Edit(b, 0, 0);
            Ports(b);
        }
        Execute(b);
    }
}

static void LinkTest(int id, bool world, bool option)
{
    CKBehavior *b = Create(id, First);
    int set = id == TestSetPhysicsBallJoint ? 1 : 0;
    if (id == TestSetPhysicsSpring)
        Edit(b, 1, option);
    if (id == TestSetPhysicsBallJoint && option)
        Edit(b, 0, 1);
    Edit(b, set, 1);
    Ports(b);
    if (id != TestSetPhysicsMotor && !world)
    {
        Object(b, 0, Second);
        Execute(b);
        Ball(Second, 1);
    }
    if (id == TestSetPhysicsSpring)
    {
        VxVector end(3, 0, 0);
        Parameter(b, 3, &end);
    }
    if (id == TestSetPhysicsConstraint && option)
    {
        Object(b, 3, Second);
        Object(b, 4, First);
    }
    Execute(b);
    IVP_Controller *handle = NULL;
    check(b->GetOutputParameter(0)->GetDataSize() == sizeof(handle), "controller pointer size");
    b->GetOutputParameterValue(0, &handle);
    CKPhysicsManager *physics = (CKPhysicsManager *)Manager;
    check(physics->m_Springs.Size() == (id == TestSetPhysicsSpring ? 1 : 0), "spring table");
    if (id == TestSetPhysicsSpring)
    {
        PhysicsSpringTable::Iterator it = physics->m_Springs.Begin();
        check(handle == it.GetKey(), "spring handle");
        check((*it).m_Entities[0] == First && (*it).m_Entities[1] == (world ? NULL : Second), "spring bodies");
        check((*it).m_Positions[0].x == 0 && (*it).m_Positions[1].x == (world ? 3 : 0), "spring anchors");
    }
    printf("handle %d\n", handle != 0);
    if (!handle)
        return;
    if (id == TestSetPhysicsMotor || id == TestSetPhysicsSpring)
    {
        CKBehavior *modify = Create(id == TestSetPhysicsMotor ? TestModifyPhysicsMotor : TestModifyPhysicsSpring, First);
        Parameter(modify, 0, &handle);
        Execute(modify);
    }
    Step(8);
    Speed(First);
    int destroy = id == TestSetPhysicsMotor ? TestDestroyPhysicsMotor :
                  id == TestSetPhysicsSpring ? TestDestroyPhysicsSpring : TestDestroyPhysicsConstraint;
    CKBehavior *remove = Create(destroy, First);
    Parameter(remove, 0, &handle);
    int update = !option;
    remove->SetLocalParameterValue(0, &update);
    Execute(remove);
    check(!physics->m_Springs.Size(), "spring removed");
    IVP_Controller *input = handle;
    remove->GetInputParameterValue(0, &input);
    b->GetOutputParameterValue(0, &handle);
    printf("after %d %d\n", input != 0, handle != 0);
}

static void CheckContacts()
{
    CKPhysicsManager *physics = (CKPhysicsManager *)Manager;
    PhysicsObject *first = NULL, *second = NULL;
    First->GetAttributeParameter(physics->m_ObjectType)->GetValue(&first);
    Second->GetAttributeParameter(physics->m_ObjectType)->GetValue(&second);
    check(first && second, "contact bodies");

    int events = 0;
    for (int i = 0; i < 120; ++i)
    {
        Step(1);
        XArray<PhysicsCollision> &collisions = physics->m_Listener->m_Collisions;
        if (!collisions.Size())
            continue;
        check(collisions.Size() == 1 && collisions.Allocated() == 1, "collision buffer");
        check(first->m_LastTick == Context->GetTimeManager()->GetMainTickCount() &&
              first->m_LastTick == second->m_LastTick, "collision tick");
        check(first->m_Collisions.Size() == 1 && second->m_Collisions.Size() == 1 &&
              !first->m_Collisions[0] && !second->m_Collisions[0], "collision indices");
        PhysicsCollision &hit = collisions[0];
        check((hit.m_Objects[0] == first->m_RealObject && hit.m_Objects[1] == second->m_RealObject) ||
              (hit.m_Objects[1] == first->m_RealObject && hit.m_Objects[0] == second->m_RealObject), "collision bodies");
        // The contact point belongs to the first body in the IVP record.
        bool moving = hit.m_Objects[0] == first->m_RealObject;
        check(hit.m_Normal.k[1] == (moving ? -1.0f : 1.0f) &&
              hit.m_Normal.k[1] * hit.m_Speed.k[1] < 0, "raw contact data");
        check(bits((float)hit.m_Position.k[1]) == bits(moving ? -.99f : -1.0f), "contact position");
        ++events;
    }
    check(events == 2, "collision count");
    check(first->m_Contacts.Size() == 1 && first->m_Contacts.Front() == second->m_RealObject &&
          second->m_Contacts.Size() == 1 && second->m_Contacts.Front() == first->m_RealObject, "friction lists");
}

static void Exercise(int id, bool world, bool option)
{
    if (!id)
    {
        InterfaceTest();
        return;
    }
    Execute(Create(TestModifyPhysicsGlobals, First));
    VxVector other(3, 0, 0);
    Second->SetPosition(&other);
    if (id == TestModifyPhysicsProperties || id == TestGetPhysicsProperties || id == TestConvertToBuoyancy)
    {
        CKBehavior *shape = Create(TestPhysicalize, First);
        CKBOOL fixed = id == TestConvertToBuoyancy;
        Parameter(shape, 0, &fixed);
        shape->GetInputParameter(10)->GetRealSource()->SetStringValue("First_Surface");
        Object(shape, 11, First->GetCurrentMesh());
        char longGroup[] = "12345678XYZ";
        char shortGroup[] = "1234567";
        CKParameter *group = shape->GetInputParameter(4)->GetRealSource();
        if (id == TestModifyPhysicsProperties)
            check(group->SetValue(longGroup, sizeof(longGroup)) == CK_OK, "long group");
        else if (id == TestGetPhysicsProperties)
            check(group->SetValue(shortGroup, sizeof(shortGroup)) == CK_OK, "short group");
        check(Execute(shape) == CKBR_OK, "convex mesh");
        if (id == TestModifyPhysicsProperties)
        {
            check(group->GetDataSize() == sizeof(longGroup) &&
                  !memcmp(group->GetReadDataPtr(), "12345678\0YZ", sizeof(longGroup)), "truncate source in place");
            CKAttributeType type = Context->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
            PhysicsObject *object = NULL;
            First->GetAttributeParameter(type)->GetValue(&object);
            check(object && !memcmp(object->m_RealObject->nocoll_group_ident, "12345678", 8), "initial group");
        }
    }
    else
        Ball(First, id == TestConvertToPhantom || id == TestConvertToForceField);
    if (id == TestSetPhysicsSpring || id == TestSetPhysicsHinge || id == TestSetPhysicsBallJoint ||
        id == TestSetPhysicsMotor || id == TestSetPhysicsConstraint)
    {
        LinkTest(id, world, option);
        return;
    }
    CKBehavior *b = Create(id, First);
    switch (id)
    {
    case TestUnPhysicalize:
    {
        CKBOOL silent = option;
        Parameter(b, 0, &silent);
        Execute(b);
        Execute(Create(TestGetPhysicsSpeed, First));
        break;
    }
    case TestModifyPhysicsProperties:
    case TestGetPhysicsProperties:
    {
        if (id == TestModifyPhysicsProperties)
        {
            float friction = .125f, mass = 3;
            Edit(b, 0, 26);
            char group[] = "ABCDEFGH";
            check(b->GetInputParameter(4)->GetRealSource()->SetValue(group, sizeof(group)) == CK_OK, "set group");
            Parameter(b, 1, &friction);
            Parameter(b, 3, &mass);
            Execute(b);
            b = Create(TestGetPhysicsProperties, First);
        }
        Execute(b);
        if (id == TestModifyPhysicsProperties)
        {
            CKParameterOut *group = b->GetOutputParameter(4);
            check(group->GetDataSize() >= IVP_NO_COLL_GROUP_STRING_LEN &&
                  !memcmp(group->GetReadDataPtr(), "ABCDEFGH", IVP_NO_COLL_GROUP_STRING_LEN),
                  "eight byte collision group");
        }
        else
        {
            CKParameterOut *group = b->GetOutputParameter(4);
            check(group->GetDataSize() == 8 && !memcmp(group->GetReadDataPtr(), "1234567", 8), "short group output");
        }
        float f[3] = {};
        for (int i = 0; i < 3; i++)
            b->GetOutputParameterValue(i + 1, f + i);
        printf("properties %08x %08x %08x", bits(f[0]), bits(f[1]), bits(f[2]));
        VxVector center;
        b->GetOutputParameterValue(5, &center);
        Vector(center);
        puts("");
        break;
    }
    case TestBeamPhysicsObject:
    {
        Execute(Create(TestPhysicsTorque, First));
        Execute(Create(TestPhysicsImpulse, First));
        Step(4);
        Speed(First);
        int keep = option;
        Parameter(b, 1, &keep);
        Parameter(b, 2, &keep);
        First->SetPosition(&other);
        Execute(b);
        Speed(First);
        Step(2);
        Speed(First);
        break;
    }
    case TestConvertToPhantom:
    case TestConvertToForceField:
    case TestConvertToBuoyancy:
    {
        if (id == TestConvertToForceField)
        {
            VxVector direction(2, 3, 0);
            Parameter(b, 0, &direction);
        }
        Execute(b);
        CKBehavior *inside = Create(TestIsInsidePhantom, First);
        CKBehavior *event = Create(TestPhantomEvent, First);
        Object(inside, 0, Second);
        other.Set(0, 0, 0);
        Second->SetPosition(&other);
        Ball(Second, 0);
        for (int i = 0; i < 4; i++)
        {
            if (i == 2)
            {
                other.Set(0, 10, 0);
                Second->SetPosition(&other);
                Execute(Create(TestBeamPhysicsObject, Second));
            }
            Step(1);
            Execute(inside);
            Execute(event);
            Execute(event, 2);
            Speed(Second);
        }
        break;
    }
    case TestMotionController:
        Object(b, 0, Second);
        Execute(b);
        Step(4);
        Execute(b, 0);
        Speed(First);
        Execute(b, 2);
        break;
    case TestPhysicsImpulse:
    case TestPhysicsTorque:
    {
        Step(2);
        int mode = id == TestPhysicsTorque ? int(option) : (option ? 7 : 1);
        b->SetLocalParameterValue(0, &mode);
        Object(b, id == TestPhysicsTorque ? 1 : 3, Second);
        Execute(b);
        Step(5);
        Speed(First);
        break;
    }
    case TestPhysicsCollisionEvent:
    {
        other.Set(0, -3, 0);
        Second->SetPosition(&other);
        Ball(Second, 1);
        Object(b, 0, First);
        Object(b, 1, Second);
        int i;
        for (i = 0; i < 90; ++i)
        {
            Step(1);
            Execute(b);
            if (b->IsOutputActive(1))
                break;
        }
        check(i < 90, "collision");
        check(b->GetOutputParameterObject(0) == First && b->GetOutputParameterObject(1) == Second, "pair");
        Execute(b, 2);
        Execute(b);
        Context->GetTimeManager()->PreProcess();
        Execute(b);
        Edit(b, 1, 3);
        Edit(b, 2, 3);
        Execute(b);
        CKPhysicsManager *physics = (CKPhysicsManager *)Manager;
        XArray<PhysicsCollision> &hits = physics->m_Listener->m_Collisions;
        check(hits.Size() == 1, "recorded collision");
        IVP_Real_Object *a = hits[0].m_Objects[0];
        IVP_Real_Object *otherBody = hits[0].m_Objects[1];
        Context->DestroyObject(Second);
        check(hits.Size() == 1 && hits[0].m_Objects[0] == a && hits[0].m_Objects[1] == otherBody,
              "retain frame collisions");
        break;
    }
    case TestPhysicsIsContact:
    {
        other.Set(0, -3, 0);
        Second->SetPosition(&other);
        Ball(Second, 1);
        CheckContacts();
        Execute(b);
        Object(b, 0, Second);
        Execute(b);
        break;
    }
    default:
        Execute(b);
        break;
    }
}

#ifdef _MSC_VER
static int PropertyException(EXCEPTION_POINTERS *info, int write)
{
    const EXCEPTION_RECORD *record = info->ExceptionRecord;
    if (record->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && record->NumberParameters == 2 &&
        record->ExceptionInformation[0] == (ULONG_PTR)write && record->ExceptionInformation[1] == 0)
        return EXCEPTION_EXECUTE_HANDLER;
    return EXCEPTION_CONTINUE_SEARCH;
}

static void CheckPropertyException(CKBehavior *b, int write)
{
    __try
    {
        Execute(b);
    }
    __except (PropertyException(GetExceptionInformation(), write))
    {
        check(b->IsInputActive(0) && !b->IsOutputActive(0), "unfinished property behavior");
        return;
    }
    check(false, "expected property exception");
}
#endif

static void CheckGeometryFailure()
{
    CKPhysicsManager *physics = (CKPhysicsManager *)Manager;
    for (int concave = 0; concave < 2; ++concave)
    {
        CK3dEntity *entity = (CK3dEntity *)Context->CreateObject(CKCID_3DOBJECT, "Failed geometry");
        CKMesh *mesh = (CKMesh *)Context->CreateObject(CKCID_MESH, "Collinear");
        check(entity && mesh && mesh->SetVertexCount(3), "failure mesh");
        for (int i = 0; i < 3; ++i)
        {
            VxVector p(float(11 + i), float(17 + i), float(23 + i));
            mesh->SetVertexPosition(i, &p);
        }
        if (concave)
        {
            check(mesh->SetFaceCount(1), "failure face");
            mesh->SetFaceVertexIndex(0, 0, 1, 2);
        }
        CKBehavior *shape = Create(TestPhysicalize, entity);
        int convexCount = concave ? 0 : 1;
        shape->SetLocalParameterValue(0, &convexCount);
        shape->SetLocalParameterValue(1, &concave);
        shape->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        shape->GetInputParameter(10)->GetRealSource()->SetStringValue("Degenerate_Surface");
        Object(shape, 11, mesh);
        CKWORD saved = VxGetFPUControlWord();
        VxSetFPUControlWord(physics->m_FPUControlWord);
        check(Execute(shape) == CKBR_OK, "failed geometry return");
        check(VxGetFPUControlWord() == (physics->m_FPUControlWord | 0x0300), "failed geometry precision");
        CKAttributeType type = Context->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
        check(!entity->HasAttribute(type), "failed geometry has no body");
        VxSetFPUControlWord(saved);
    }
}

static void CheckProperties()
{
    Execute(Create(TestModifyPhysicsGlobals, First));
    CKBehavior *set = Create(TestModifyPhysicsProperties, First);
    CKBehavior *get = Create(TestGetPhysicsProperties, First);
    check(Execute(set) == CKBR_OWNERERROR && Execute(get) == CKBR_OWNERERROR, "missing physics object");
    CKBehavior *shape = Create(TestPhysicalize, First);
    int noMeshes = 0;
    shape->SetLocalParameterValue(0, &noMeshes);
    shape->GetInputParameter(10)->GetRealSource()->SetStringValue("Missing_Surface");
    check(Execute(shape) == CKBR_OK, "physicalize failure returns normally");
    CKAttributeType physics = Context->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
    check(!First->HasAttribute(physics), "failed body has no attribute");
    int oneMesh = 1;
    shape->SetLocalParameterValue(0, &oneMesh);
    shape->GetInputParameter(10)->GetRealSource()->SetStringValue("Group_Surface");
    Object(shape, 11, First->GetCurrentMesh());
    check(Execute(shape) == CKBR_OK, "group mesh");

    Edit(set, 0, 16);
    char names[][9] = {"ABCDEFGH", "ABCDEFG", "A", "", "ABCDEFGH"};
    CKParameter *source = set->GetInputParameter(4)->GetRealSource();
    CKParameterOut *group = get->GetOutputParameter(4);
    for (int i = 0; i < 5; ++i)
    {
        int size = int(strlen(names[i])) + 1;
        check(source->SetValue(names[i], size) == CK_OK, "group input");
        check(Execute(set) == CKBR_OK && Execute(get) == CKBR_OK, "group update");
        CKAttributeType type = Context->GetAttributeManager()->GetAttributeTypeByName("Physics Object");
        PhysicsObject *object = NULL;
        First->GetAttributeParameter(type)->GetValue(&object);
        int bytes = int(strlen(object->m_RealObject->nocoll_group_ident)) + 1;
        check(group->GetDataSize() == bytes &&
              !memcmp(group->GetReadDataPtr(), object->m_RealObject->nocoll_group_ident, bytes), "group output");
        check(!memcmp(group->GetReadDataPtr(), names[i], size - 1), "group prefix");
    }

#ifdef _MSC_VER
    Edit(set, 0, 26);
    float friction = .125f, mass = 3.0f;
    Parameter(set, 1, &friction);
    Parameter(set, 3, &mass);
    char longGroup[] = "123456789";
    check(source->SetValue(longGroup, sizeof(longGroup)) == CK_OK, "oversize group");
    CheckPropertyException(set, 1);
    check(Execute(get) == CKBR_OK && !memcmp(group->GetReadDataPtr(), names[4], 8), "unchanged group");
    float value = 0;
    get->GetOutputParameterValue(1, &value);
    check(value == friction, "friction before exception");
    get->GetOutputParameterValue(3, &value);
    check(value == mass, "mass before exception");

    Ball(Second, 0);
    get = Create(TestGetPhysicsProperties, Second);
    VxVector center(7, 8, 9);
    get->SetOutputParameterValue(5, &center);
    char oldName[] = "previous";
    get->SetOutputParameterValue(4, oldName, sizeof(oldName));
    CheckPropertyException(get, 0);
    group = get->GetOutputParameter(4);
    check(group->GetDataSize() == 1 && !*(const char *)group->GetReadDataPtr(), "group before exception");
    center.Set(0, 0, 0);
    get->GetOutputParameterValue(5, &center);
    check(center.x == 7 && center.y == 8 && center.z == 9, "center after exception");
#endif

    char name[] = "Phantom";
    CK3dEntity *phantom = box(Context, name, 2, 2, 2);
    shape = Create(TestPhysicalize, phantom);
    CKBOOL fixed = TRUE;
    Parameter(shape, 0, &fixed);
    shape->GetInputParameter(10)->GetRealSource()->SetStringValue("Phantom_Surface");
    Object(shape, 11, phantom->GetCurrentMesh());
    check(Execute(shape) == CKBR_OK, "fixed mesh");
    get = Create(TestGetPhysicsProperties, phantom);
    check(Execute(get) == CKBR_OK, "fixed properties");
    fixed = FALSE;
    get->GetOutputParameterValue(0, &fixed);
    check(fixed, "static body");
    check(Execute(Create(TestConvertToPhantom, phantom)) == CKBR_OK, "convert fixed mesh");
    check(Execute(get) == CKBR_OK, "phantom properties");
    get->GetOutputParameterValue(0, &fixed);
    check(!fixed, "static phantom");
    CheckGeometryFailure();
}

int main(int argc, char **argv)
{
    bool properties = argc == 4 && !strcmp(argv[3], "--properties");
    if (!properties && argc != 6)
        return 1;
    setvbuf(stdout, NULL, _IONBF, 0);
    check(CKStartUp() == CK_OK, "startup");
    for (int i = 1; i <= 2; ++i)
        check(CKGetPluginManager()->RegisterPlugin(argv[i]) == CK_OK, argv[i]);
    check(CKCreateContext(&Context, NULL, 0, 0) == CK_OK && Context, "context");
    Manager = Context->GetManagerByGuid(CKGUID(0x02b90b3d, 0x518d34df));
    check(Manager != NULL, "manager");
    int id = properties ? TestGetPhysicsProperties : atoi(argv[3]);
    char name[] = "First";
    if (id == TestModifyPhysicsProperties || id == TestGetPhysicsProperties || id == TestConvertToBuoyancy)
        First = box(Context, name, 2, 2, 2);
    else
        First = (CK3dEntity *)Context->CreateObject(CKCID_3DOBJECT, name);
    Second = (CK3dEntity *)Context->CreateObject(CKCID_3DOBJECT, "Second");
    Manager->OnCKPlay();
    Context->GetTimeManager()->OnCKPlay();
    if (properties)
        CheckProperties();
    else
        Exercise(id, atoi(argv[4]) != 0, atoi(argv[5]) != 0);
    Manager->OnCKPostReset();
    CKCloseContext(Context);
    CKShutdown();
    return 0;
}
