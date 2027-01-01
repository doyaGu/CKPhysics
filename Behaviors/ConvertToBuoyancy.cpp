/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Convert To Buoyancy
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"

CKObjectDeclaration *FillBehaviorConvertToBuoyancyDecl();
CKERROR CreateConvertToBuoyancyProto(CKBehaviorPrototype **pproto);
int ConvertToBuoyancy(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorConvertToBuoyancyDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Convert To Buoyancy");
    od->SetDescription("Converts a physics objects to buoyancy volume...");
    od->SetCategory("Physics/Special");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x288A6E40, 0x132B4BFB));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateConvertToBuoyancyProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateConvertToBuoyancyProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Convert To Buoyancy");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("In");

    proto->DeclareOutput("Out");

    proto->DeclareInParameter("Current Direction", CKPGUID_VECTOR, "0,0,1");
    proto->DeclareInParameter("Current Direction Ref", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Current Strength (m/s)", CKPGUID_FLOAT, "1.0");
    proto->DeclareInParameter("Density (kg/m^3)", CKPGUID_FLOAT, "0.01");
    proto->DeclareInParameter("Pressure Factor", CKPGUID_FLOAT, "1.0");
    proto->DeclareInParameter("Friction Factor", CKPGUID_FLOAT, "0.05");
    proto->DeclareInParameter("Viscosity Factor", CKPGUID_FLOAT, ".01");
    proto->DeclareInParameter("Torque Factor", CKPGUID_FLOAT, "0.0");
    proto->DeclareInParameter("Suction Factor", CKPGUID_FLOAT, ".1");
    proto->DeclareInParameter("Wing Behavior", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(ConvertToBuoyancy);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE));

    *pproto = proto;
    return CK_OK;
}

#define CURRENT_DIRECTION 0
#define CURRENT_REF 1
#define CURRENT_STRENGTH 2
#define DENSITY 3
#define PRESSURE_FACTOR 4
#define FRICTION_FACTOR 5
#define VISCOSITY_FACTOR 6
#define TORQUE_FACTOR 7
#define SUCTION_FACTOR 8
#define WING_BEHAVIOR 9

int ConvertToBuoyancy(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OK;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    IVP_Real_Object *o = man->GetBody(ent, TRUE);
    if (!o)
        return CKBR_ACTIVATENEXTFRAME;

    float currentStrength = 1.0f;
    beh->GetInputParameterValue(CURRENT_STRENGTH, &currentStrength);

    float density = 0.01f;
    beh->GetInputParameterValue(DENSITY, &density);

    float pressureFactor = 1.0f;
    beh->GetInputParameterValue(PRESSURE_FACTOR, &pressureFactor);

    float frictionFactor = 0.05f;
    beh->GetInputParameterValue(FRICTION_FACTOR, &frictionFactor);

    float viscosityFactor = 0.01f;
    beh->GetInputParameterValue(VISCOSITY_FACTOR, &viscosityFactor);

    float torqueFactor = 0.0f;
    beh->GetInputParameterValue(TORQUE_FACTOR, &torqueFactor);

    float suctionFactor = 0.1f;
    beh->GetInputParameterValue(SUCTION_FACTOR, &suctionFactor);

    CKBOOL wingBehavior = FALSE;
    beh->GetInputParameterValue(WING_BEHAVIOR, &wingBehavior);

    VxVector currentDirection(0, 0, 1);
    beh->GetInputParameterValue(CURRENT_DIRECTION, &currentDirection);
    CK3dEntity *currentRef = (CK3dEntity *)beh->GetInputParameterObject(CURRENT_REF);
    VxVector worldCurrentDirection = currentDirection;
    if (currentRef)
        currentRef->Transform(&worldCurrentDirection, &currentDirection);

    if (o->get_controller_phantom())
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
        return CKBR_OK;
    }
    IVP_Template_Phantom ph;
    ph.manage_intruding_objects = IVP_TRUE;
    ph.manage_intruding_cores = IVP_TRUE;
    o->convert_to_phantom(&ph);

    IVP_U_Float_Point flow(worldCurrentDirection.x, worldCurrentDirection.y, worldCurrentDirection.z);
    flow.normize();
    flow.mult(currentStrength);

    const VxBbox &box = ent->GetBoundingBox(TRUE);
    VxVector corner = box.Max;
    VxVector a, b, c;
    ent->Transform(&a, &corner);
    corner.x = box.Min.x;
    ent->Transform(&b, &corner);
    corner.z = box.Min.z;
    ent->Transform(&c, &corner);
    IVP_U_Float_Point x(a.x, a.y, a.z), y(c.x, c.y, c.z), z(b.x, b.y, b.z);
    IVP_U_Float_Hesse plane;
    plane.calc_hesse(&x, &y, &z);
    plane.normize();
    IVP_Liquid_Surface_Descriptor_Simple *surface = new IVP_Liquid_Surface_Descriptor_Simple(&plane, &flow);
    man->m_LiquidSurfaces.PushBack(surface);
    IVP_Template_Buoyancy t;
    t.medium_density = density;
    t.pressure_damp_factor = pressureFactor;
    t.friction_damp_factor = frictionFactor;
    t.viscosity_factor = viscosityFactor;
    t.torque_factor = torqueFactor;
    t.viscosity_input_factor = suctionFactor;
    t.simulate_wing_behavior = wingBehavior ? IVP_TRUE : IVP_FALSE;
    t.use_interpolation = IVP_FALSE;
    new IVP_Attacher_To_Cores_Buoyancy(t, o->get_controller_phantom()->get_intruding_cores(), surface);

    beh->ActivateInput(0, FALSE);
    beh->ActivateOutput(0, TRUE);
    return CKBR_OK;
}
