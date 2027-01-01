#include "PhysicsTest.h"
#include "CKPhysicsManager.h"
#include "ivp_surman_polygon.hxx"
#include "ivp_compact_surface.hxx"
#include "VxWindowFunctions.h"

static const CKDWORD PhysicsIdentifier = 0x02B90B3D;
#if defined(_MSC_VER) && defined(_M_IX86)
typedef void (__fastcall *DeleteSurfaceFunction)(CKPhysicsManager *, void *, const char *);
#else
typedef void (*DeleteSurfaceFunction)(CKPhysicsManager *, const char *);
#endif
static DeleteSurfaceFunction DeleteSurface;

static void RemoveStoredSurface(CKPhysicsManager *manager)
{
#if defined(_MSC_VER) && defined(_M_IX86)
    DeleteSurface(manager, NULL, "Box_Surface");
#else
    DeleteSurface(manager, "Box_Surface");
#endif
}

static int SurfaceCount(CKBaseManager *manager)
{
    CKStateChunk *chunk = manager->SaveData(NULL);
    if (!chunk)
        return -1;
    chunk->StartRead();
    check(chunk->SeekIdentifier(PhysicsIdentifier) && chunk->ReadInt() == 1, "surface header");
    int count = chunk->ReadInt();
    DeleteCKStateChunk(chunk);
    return count;
}

static void Execute(CKContext *context, CKBehavior *beh)
{
    CKBehaviorContext c;
    memset(&c, 0, sizeof(c));
    c.Behavior = beh;
    c.Context = context;
    c.TimeManager = context->GetTimeManager();
    c.ParameterManager = context->GetParameterManager();
    beh->ActivateInput(0, TRUE);
    check(beh->GetFunction()(c) == CKBR_OK, "execute");
}

static void Physicalize(CKContext *context, CK3dEntity *entity, CKBOOL rebuild)
{
    CKBehavior *beh = block(context, entity, CKGUID(0x210657D4, 0x52BE1084));
    int options = rebuild ? 14 : 10;
    beh->SetLocalParameterValue(2, &options);
    beh->GetInputParameter(10)->GetRealSource()->SetStringValue("Box_Surface");
    CK_ID mesh = entity->GetCurrentMesh()->GetID();
    beh->GetInputParameter(11)->GetRealSource()->SetValue(&mesh);
    Execute(context, beh);
}

static void CheckSprings(CKContext *context, CKPhysicsManager *manager, CK3dEntity *entity)
{
    for (int i = 0; i < 2; ++i)
    {
        CKBehavior *beh = block(context, entity, CKGUID(0x243D2287, 0x09C21271));
        CKBOOL retrieve = FALSE;
        beh->SetLocalParameterValue(0, &retrieve);
        beh->SetLocalParameterValue(1, &i);
        beh->CallCallbackFunction(CKM_BEHAVIORSETTINGSEDITED);
        VxVector position(3, 0, 0);
        beh->GetInputParameter(3)->GetRealSource()->SetValue(&position);
        Execute(context, beh);
        check(!beh->GetOutputParameterCount() && manager->m_Springs.Size() == i + 1, "spring without handle");
    }

    CKBehavior *globals = block(context, entity, CKGUID(0x38A15C52, 0x581B7B9E));
    CKBOOL stop = TRUE;
    globals->GetInputParameter(3)->GetRealSource()->SetValue(&stop);
    Execute(context, globals);
    CKBehavior *spring = block(context, entity, CKGUID(0x243D2287, 0x09C21271));
    VxVector position(0, 3, 0);
    spring->GetInputParameter(3)->GetRealSource()->SetValue(&position);
    Execute(context, spring);
    check(!manager->m_CollectDebug && manager->m_Springs.Size() == 2, "disabled spring collection");
}

static void CheckStoredSurface(CKBaseManager *manager, CKParameterOut *attribute)
{
    PhysicsObject *object = NULL;
    attribute->GetValue(&object);
    check(object && object->m_SurfaceManager, "object surface");
    IVP_SurfaceManager_Polygon *polygon = (IVP_SurfaceManager_Polygon *)object->m_SurfaceManager;
    const IVP_Compact_Surface *surface = polygon->get_compact_surface();
    check(surface && surface->get_size() > 0, "compact surface");

    char name[] = "Box_Surface";
    CKStateChunk *chunk = CreateCKStateChunk(0, NULL);
    chunk->StartWrite();
    chunk->WriteIdentifier(PhysicsIdentifier);
    chunk->WriteInt(1);
    chunk->WriteInt(1);
    chunk->WriteString(name);
    chunk->WriteBuffer(surface->get_size(), (void *)surface);
    chunk->CloseChunk();
    check(manager->LoadData(chunk, NULL) == CK_OK, "import surface");
    DeleteCKStateChunk(chunk);

    chunk = manager->SaveData(NULL);
    check(chunk != NULL, "save surface");
    chunk->StartRead();
    check(chunk->SeekIdentifier(PhysicsIdentifier) && chunk->ReadInt() == 1 && chunk->ReadInt() == 1, "saved count");
    char *key = NULL;
    chunk->ReadString(&key);
    check(key && !strcmp(name, key), "saved name");
    CKDeletePointer(key);
    void *copy = NULL;
    int size = chunk->ReadBuffer(&copy);
    check(polygon == object->m_SurfaceManager && polygon->get_compact_surface() == surface, "live surface");
    check(size == surface->get_size() && copy && !memcmp(copy, surface, size), "saved bytes");
    CKDeletePointer(copy);
    DeleteCKStateChunk(chunk);
}

#ifdef _WIN32
static void CheckRendering(CKContext *context, CKPhysicsManager *manager, HWND window, const char *filename)
{
    CKRenderManager *rm = context->GetRenderManager();
    check(rm && rm->GetRenderDriverCount(), "render driver");
    CKRenderContext *rc = rm->CreateRenderContext(window, 0);
    check(rc != NULL, "render context");
    CKCamera *camera = (CKCamera *)context->CreateObject(CKCID_CAMERA, "Camera");
    VxVector cameraPosition(0, 0, -8);
    camera->SetPosition(&cameraPosition);
    camera->SetFrontPlane(1);
    camera->SetBackPlane(100);
    rc->AttachViewpointToCamera(camera);
    manager->OnCKPlay();
    char name[] = "Box";
    CK3dEntity *entity = box(context, name, 1, 1.5f, 1);
    VxVector pos(-1, 0, 0);
    entity->SetPosition(&pos);
    Physicalize(context, entity, FALSE);
    CheckSprings(context, manager, entity);
    CKBehavior *debug = block(context, entity, CKGUID(0x5EAB4916, 0x440E3E54));
    CKMaterial *material = (CKMaterial *)context->CreateObject(CKCID_MATERIAL, "Test");
    material->SetEmissive(VxColor(.6f, .1f, .3f, 1.0f));
    CK_ID custom = material->GetID();

    FILE *file = fopen(filename, "wb");
    check(file != NULL, "open render capture");
    CKBYTE *previous = NULL;
    for (int i = 0; i < 6; ++i)
    {
        if (i == 4)
        {
            debug->GetInputParameter(1)->GetRealSource()->SetValue(&custom);
            VxVector size(.75f, .5f, 1.0f);
            entity->SetScale(&size, FALSE, TRUE);
            VxVector axis(0, 1, 0);
            entity->Rotate(&axis, .37f);
        }
        int show = i < 4 ? i : i - 2;
        debug->GetInputParameter(0)->GetRealSource()->SetValue(&show);
        Execute(context, debug);
        rc->PrepareCameras();
        rc->Clear((CK_RENDER_FLAGS)(CK_RENDER_CLEARZ | CK_RENDER_CLEARBACK));
        rc->DrawScene();
        VxImageDescEx image;
        int size = rc->DumpToMemory(NULL, VXBUFFER_BACKBUFFER, image);
        check(size == 256 * 256 * 4 && image.Width == 256 && image.Height == 256, "back buffer");
        image.Image = new CKBYTE[size];
        memset(image.Image, 0, size);
        rc->DumpToMemory(NULL, VXBUFFER_BACKBUFFER, image);
        check(!previous || memcmp(image.Image, previous, size), "distinct debug modes");
        check(fwrite(image.Image, 1, size, file) == (size_t)size, "render capture");
        delete [] previous;
        previous = image.Image;
    }
    delete [] previous;
    check(fclose(file) == 0, "close render capture");
    manager->OnCKPostReset();
    rm->DestroyRenderContext(rc);
}
#endif

static void CheckResourceOwnership(CKContext *context, CKPhysicsManager *manager)
{
    CKAttributeManager *am = context->GetAttributeManager();
    CKAttributeType type = am->GetAttributeTypeByName("Physics Object");
    char name[] = "Repeated body";
    CK3dEntity *entity = box(context, name, 1, 2, 3);
    manager->OnCKPlay();
    Physicalize(context, entity, FALSE);
    Physicalize(context, entity, FALSE);
    check(manager->m_RetiredObjects.Size() == 1, "replacement retains old live body");
    entity->RemoveAttribute(type);
    check(manager->m_RetiredObjects.Size() == 2, "attribute removal retains materials");
    manager->PreProcess();
    context->DestroyObject(entity);
    check(!manager->m_RetiredObjects.Size(), "deleted entity releases retired bodies");
    RemoveStoredSurface(manager);
    check(!manager->m_RetiredSurfaces.Size(), "unused surface released");

    char firstName[] = "Surface user 1", secondName[] = "Surface user 2";
    CK3dEntity *first = box(context, firstName, 1, 2, 3);
    CK3dEntity *second = box(context, secondName, 1, 2, 3);
    Physicalize(context, first, FALSE);
    Physicalize(context, second, FALSE);
    RemoveStoredSurface(manager);
    check(manager->m_CollisionSurfaces.Find(XString("Box_Surface")) == manager->m_CollisionSurfaces.End() && manager->m_RetiredSurfaces.Size() == 1,
          "live surface detached from cache");
    manager->PreProcess();
    context->DestroyObject(first);
    check(manager->m_RetiredSurfaces.Size() == 1, "shared surface kept for second user");
    context->DestroyObject(second);
    check(!manager->m_RetiredSurfaces.Size(), "last user releases surface");
    manager->OnCKPostReset();
    check(!manager->m_RetiredObjects.Size() && !manager->m_RetiredSurfaces.Size(), "retired resources reset");
}

int main(int argc, char **argv)
{
    if (argc != 3
#ifdef _WIN32
        && argc != 4
#endif
    )
        return 1;
    check(CKStartUp() == CK_OK, "startup");
    for (int i = 1; i <= 2; ++i)
        check(CKGetPluginManager()->RegisterPlugin(argv[i]) == CK_OK, argv[i]);

    CKContext *context = NULL;
    check(CKCreateContext(&context, NULL, 0, 0) == CK_OK && context, "context");
    CKBaseManager *manager = context->GetManagerByGuid(CKGUID(0x02B90B3D, 0x518D34DF));
    check(manager && manager->GetValidFunctionsMask() == 0x008201E5, "callbacks");
    CKPhysicsManager *physics = (CKPhysicsManager *)manager;
#ifdef _WIN32
    if (argc == 4)
    {
        HWND window = CreateWindowExA(0, "STATIC", "Physics", WS_POPUP, 0, 0, 256, 256,
                                      NULL, NULL, GetModuleHandle(NULL), NULL);
        check(window != NULL, "render window");
        CheckRendering(context, physics, window, argv[3]);
        CKCloseContext(context);
        CKShutdown();
        DestroyWindow(window);
        return 0;
    }
#endif
#if defined(_M_IX86)
    const char *base = (const char *)physics;
    check((const char *)&physics->m_Listener - base == 0x28 &&
          (const char *)&physics->m_CollisionSurfaces - base == 0x38 &&
          (const char *)&physics->m_Environment - base == 0x50 &&
          (const char *)&physics->m_FixedObject - base == 0x68 &&
          (const char *)&physics->m_Parameters - base == 0x9c &&
          (const char *)&physics->m_RayCars - base == 0xa8 &&
          (const char *)&physics->m_FPUControlWord - base == 0xb4 &&
          (const char *)&physics->m_Springs - base == 0xc8, "manager layout");
#endif
    check(!physics->m_Environment && !physics->m_Listener, "deferred world");
    check(physics->m_PhysicsTimeFactor == .001f && physics->m_CollectDebug &&
          !physics->m_Debug && physics->m_DebugMaterial == CK_ID(-1), "initial state");
    CKAttributeManager *am = context->GetAttributeManager();
    CKAttributeType type = am->GetAttributeTypeByName("Physics Object");
    CKAttributeType ray = am->GetAttributeTypeByName("Physics Raycast Car Material");
    check(type >= 0 && ray >= 0 && (am->GetAttributeFlags(type) & ~CK_ATTRIBUT_USER) == 76 &&
          am->GetAttributeFlags(ray) == CK_ATTRIBUT_SYSTEM, "attributes");
    check(physics->m_ObjectType == type && physics->m_RayMaterial == ray, "attribute indices");
    check(!strcmp(am->GetAttributeCategory(type), "Physics Manager"), "category");
    check(manager->LoadData(NULL, NULL) == CKERR_INVALIDPARAMETER, "null chunk");
    CKStateChunk *future = CreateCKStateChunk(0, NULL);
    future->StartWrite();
    future->WriteIdentifier(PhysicsIdentifier);
    future->WriteInt(2);
    future->WriteInt(1);
    future->CloseChunk();
    check(manager->LoadData(future, NULL) == CK_OK, "skip future version");
    DeleteCKStateChunk(future);
    check(SurfaceCount(manager) == -1, "empty cache");
    manager->OnCKPlay();

    char name[] = "Box";
    CK3dEntity *entity = box(context, name, 1, 2, 3);
    Physicalize(context, entity, FALSE);
    check(entity->GetAttributeParameter(type) != NULL, "body");
    check((entity->GetMoveableFlags() & VX_MOVEABLE_DONTUPDATEFROMPARENT) != 0, "parent transform");
    check(physics->m_Environment && physics->m_Listener && physics->m_FixedObject.m_RealObject, "world");
    check(physics->m_Listener->m_Manager == physics && !physics->m_Listener->m_Collisions.Size(), "listener");
    check(!physics->m_RayCars.Size() && !physics->m_Springs.Size(), "empty debug and car lists");
    check(SurfaceCount(manager) == 0, "runtime surface");
    context->GetTimeManager()->SetLastDeltaTime(300);
    float previous = physics->m_DeltaTime;
    manager->PreProcess();
    check(physics->m_DeltaTime == (200 + previous * 3) * .25f, "frame cap and smoothing");
    check(VxGetFPUControlWord() == physics->m_FPUControlWord, "restore precision");
    CK_ID id = entity->GetID();
    manager->SequenceToBeDeleted(&id, 1);
    check(entity->GetAttributeParameter(type) != NULL, "unmarked object");

    CKParameterLocal *handle = context->CreateCKParameterLocal("Spring", CKGUID(0x51DE00D5, 0x2FD06A67));
    check(handle && handle->GetDataSize() == sizeof(void *), "spring pointer size");
    void *value = entity;
    handle->SetValue(&value);
    manager->OnCKPostReset();
    check(!physics->m_Environment && !physics->m_Listener, "reset world");
    handle->GetValue(&value);
    check(value == NULL, "reset handle");
    check(entity->GetAttributeParameter(type) == NULL, "reset body");
    check(!(entity->GetMoveableFlags() & VX_MOVEABLE_DONTUPDATEFROMPARENT), "release transform");
    check(SurfaceCount(manager) == 0, "cache across reset");

    manager->OnCKPlay();
    Physicalize(context, entity, TRUE);
    CheckSprings(context, physics, entity);
    manager->OnCKPostReset();
    check(physics->m_CollectDebug && !physics->m_Springs.Size(), "reset spring table");
    check(SurfaceCount(manager) == -1, "rebuild on reset");

    manager->OnCKPlay();
    Physicalize(context, entity, FALSE);
    char otherName[] = "Other box";
    CK3dEntity *other = box(context, otherName, 1, 2, 3);
    VxVector position(8, 0, 0);
    other->SetPosition(&position);
    Physicalize(context, other, FALSE);
    PhysicsObject *first = NULL, *second = NULL;
    entity->GetAttributeParameter(type)->GetValue(&first);
    other->GetAttributeParameter(type)->GetValue(&second);
    check(first && second && first->m_SurfaceManager == second->m_SurfaceManager, "shared surface");
    CheckStoredSurface(manager, entity->GetAttributeParameter(type));
    PhysicsCollisionSurfaceTable::Iterator it = physics->m_CollisionSurfaces.Find(XString("Box_Surface"));
    check(it != physics->m_CollisionSurfaces.End() && (*it).m_Save && !(*it).m_Rebuild, "stored surface flags");
    check(((size_t)(*it).m_CompactSurface & 15) == 0, "surface alignment");
    check((*it).m_SurfaceManager != second->m_SurfaceManager, "replacement surface");
    check(physics->m_RetiredSurfaces.Size() == 1, "old surface retained for live bodies");
    IVP_SurfaceManager *stored = (*it).m_SurfaceManager;
    CheckStoredSurface(manager, entity->GetAttributeParameter(type));
    it = physics->m_CollisionSurfaces.Find(XString("Box_Surface"));
    check(it != physics->m_CollisionSurfaces.End() && (*it).m_SurfaceManager != stored, "replace unused surface");
    check(physics->m_CollisionSurfaces.Size() == 1, "one entry per surface name");
    check(physics->m_RetiredSurfaces.Size() == 1, "unused replacement freed immediately");
    IVP_SurfaceManager_Polygon *old = (IVP_SurfaceManager_Polygon *)second->m_SurfaceManager;
    const IVP_Compact_Surface *surface = old->get_compact_surface();
    int size = surface->get_size();
    CheckSprings(context, physics, entity);
    context->DestroyObject(entity);
    check(physics->m_Springs.Size() == 0, "body deletion removed both springs");
    manager->PreProcess();
    check(second->m_SurfaceManager == old && old->get_compact_surface() == surface &&
          surface->get_size() == size, "surviving polygon");
    context->DestroyObject(other);
    check(am->GetGlobalAttributeListPtr(type).Size() == 0, "remove body");
    check(!physics->m_RetiredSurfaces.Size(), "last body releases replaced surface");
    manager->OnCKPostReset();
    check(SurfaceCount(manager) == 1, "persistent cache");
    manager->PostClearAll();
    check(SurfaceCount(manager) == -1, "clear cache");

    VxSharedLibrary library;
    check(library.Load(argv[2]) != NULL, "load surface exports");
    DeleteSurface = (DeleteSurfaceFunction)library.GetFunctionPtr((CKSTRING)"DeleteStoredSurface");
    check(DeleteSurface != NULL, "delete surface export");
    CheckResourceOwnership(context, physics);
    library.ReleaseLibrary();
    CKCloseContext(context);
    CKShutdown();
    return 0;
}
