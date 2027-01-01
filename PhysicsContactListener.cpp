#include "CKPhysicsManager.h"
#include "CKTimeManager.h"

void PhysicsCollisionListener::event_post_collision(IVP_Event_Collision *event)
{
    if (!event)
        return;
    IVP_Contact_Situation *contact = event->contact_situation;
    IVP_Real_Object *first = contact->objects[0];
    IVP_Real_Object *second = contact->objects[1];
    if (!first || !second)
        return;

    PhysicsCollision collision;
    collision.m_Normal = contact->surf_normal;
    collision.m_Speed = contact->speed;
    collision.m_Position = contact->contact_point_ws;
    collision.m_Objects[0] = first;
    collision.m_Objects[1] = second;
    m_Collisions.PushBack(collision);

    CKDWORD tick = m_Manager->m_Context->GetTimeManager()->GetMainTickCount();
    for (int i = 0; i < 2; ++i)
    {
        CK3dEntity *entity = (CK3dEntity *)contact->objects[i]->client_data;
        PhysicsObject *object = m_Manager->GetPhysicsObject(entity);
        if (!object)
            continue;
        if (object->m_LastTick != tick)
        {
            if (!object->m_Collisions.Allocated())
                object->m_Collisions.Reserve(1);
            object->m_Collisions.Resize(0);
            object->m_LastTick = tick;
        }
        object->m_Collisions.PushBack(m_Collisions.Size() - 1);
    }
}

void PhysicsCollisionListener::event_friction_created(IVP_Event_Friction *event)
{
    if (!event)
        return;
    IVP_Real_Object **objects = event->contact_situation->objects;
    if (!objects[0] || !objects[1])
        return;

    PhysicsObject *first = m_Manager->GetPhysicsObject((CK3dEntity *)objects[0]->client_data);
    PhysicsObject *second = m_Manager->GetPhysicsObject((CK3dEntity *)objects[1]->client_data);
    if (first && second)
    {
        first->m_Contacts.PushBack(objects[1]);
        second->m_Contacts.PushBack(objects[0]);
    }
}

void PhysicsCollisionListener::event_friction_deleted(IVP_Event_Friction *event)
{
    if (!event)
        return;
    IVP_Real_Object **objects = event->contact_situation->objects;
    if (!objects[0] || !objects[1])
        return;

    PhysicsObject *first = m_Manager->GetPhysicsObject((CK3dEntity *)objects[0]->client_data);
    PhysicsObject *second = m_Manager->GetPhysicsObject((CK3dEntity *)objects[1]->client_data);
    if (first)
        first->m_Contacts.Remove(objects[1]);
    if (second)
        second->m_Contacts.Remove(objects[0]);
}
