#include "CKPhysicsManager.h"
#include "Convert.h"
#include "CKTimeManager.h"
#include "VxScalar.h"

static CK_ID PhysicsObjectID(IVP_Real_Object *o)
{
    CK3dEntity *e = static_cast<CK3dEntity *>(o->client_data);
    return e ? e->GetID() : 0;
}

void PhysicsCollisionListener::event_post_collision(IVP_Event_Collision *e)
{
    IVP_Contact_Situation *s = e->contact_situation;
    CK_ID a = PhysicsObjectID(s->objects[0]), b = PhysicsObjectID(s->objects[1]);
    if (!a || !b)
        return;
    VxVector n = PhysicsVector(s->surf_normal), v = PhysicsVector(s->speed);
    const VxScalarContext math;
    VxScalar dot = math.Load(n.x) * v.x + math.Load(n.y) * v.y + math.Load(n.z) * v.z;
    if (dot < 0.0f)
        v = -v;
    PhysicsHit h = {a, b, n, v, PhysicsVector(s->contact_point_ws), dot.Absolute().ToFloat()};
    CKDWORD tick = ((CK3dEntity *)s->objects[0]->client_data)->GetCKContext()->GetTimeManager()->GetMainTickCount();
    for (int i = 0; i < 2; ++i)
    {
        CK3dEntity *entity = (CK3dEntity *)s->objects[i]->client_data;
        PhysicsObject *object = m_Manager->GetPhysicsObject(entity);
        if (!object)
            continue;
        if (object->m_LastTick != tick || !hits.Size())
        {
            object->m_Collisions.Clear();
            object->m_LastTick = tick;
        }
        object->m_Collisions.PushBack(hits.Size());
    }
    hits.PushBack(h);
}

int PhysicsCollisionListener::FindContact(CK_ID a, CK_ID b) const
{
    for (int i = 0; i < contacts.Size(); ++i)
    {
        const PhysicsContactPair &c = contacts[i];
        if (!b && (c.first == a || c.second == a))
            return i;
        if ((c.first == a && c.second == b) || (c.first == b && c.second == a))
            return i;
    }
    return -1;
}

void PhysicsCollisionListener::event_friction_created(IVP_Event_Friction *e)
{
    IVP_Contact_Situation *s = e->contact_situation;
    CK_ID a = PhysicsObjectID(s->objects[0]), b = PhysicsObjectID(s->objects[1]);
    int i = FindContact(a, b);
    if (i >= 0)
        ++contacts[i].count;
    else
        contacts.PushBack(PhysicsContactPair(a, b));
}

void PhysicsCollisionListener::event_friction_deleted(IVP_Event_Friction *e)
{
    IVP_Contact_Situation *s = e->contact_situation;
    int i = FindContact(PhysicsObjectID(s->objects[0]), PhysicsObjectID(s->objects[1]));
    if (i >= 0 && --contacts[i].count <= 0)
        contacts.RemoveAt(i);
}
