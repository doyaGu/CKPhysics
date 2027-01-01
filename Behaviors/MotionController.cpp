/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//                 Motion Controller
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "CKAll.h"

#include "CKPhysicsManager.h"
#include "Convert.h"
#include "ivp_controller_motion.hxx"

CKObjectDeclaration *FillBehaviorMotionControllerDecl();
CKERROR CreateMotionControllerProto(CKBehaviorPrototype **pproto);
int MotionController(const CKBehaviorContext &behcontext);
CKERROR MotionControllerCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorMotionControllerDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Motion Controller");
    od->SetDescription("Controls a physics object by trying to make it follow another 3d entity");
    od->SetCategory("Physics/Control");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x0D9832AE, 0x21F56337));
    od->SetAuthorGuid(VIRTOOLS_GUID);
    od->SetAuthorName("Virtools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(CreateMotionControllerProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    return od;
}

CKERROR CreateMotionControllerProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Motion Controller");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("On");
    proto->DeclareInput("Off");

    proto->DeclareOutput("Exit On");
    proto->DeclareOutput("Exit Off");

    proto->DeclareInParameter("Entity to Follow", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Max Tanslation Force", CKPGUID_VECTOR, "100,100,100");
    proto->DeclareInParameter("Max Rotation Force", CKPGUID_VECTOR, "100,100,100");
    proto->DeclareInParameter("Force Factor", CKPGUID_FLOAT, "0.8");
    proto->DeclareInParameter("Damp Factor", CKPGUID_FLOAT, "1.2");
    proto->DeclareInParameter("Torque Factor", CKPGUID_FLOAT, "0.8");
    proto->DeclareInParameter("Angular Damp Factor", CKPGUID_FLOAT, "1.2");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(MotionController);

    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS));
    proto->SetBehaviorCallbackFct(MotionControllerCallBack);

    *pproto = proto;
    return CK_OK;
}

#define FOLLOW 0
#define MAX_TRANSLATION_FORCE 1
#define MAX_ROTATION_FORCE 2
#define FORCE_FACTOR 3
#define DAMP_FACTOR 4
#define TORQUE_FACTOR 5
#define ANGULAR_DAMP_FACTOR 6

int MotionController(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CK3dEntity *ent = (CK3dEntity *)(beh->GetTarget());
    if (!ent)
        return CKBR_OWNERERROR;

    CKPhysicsManager *man = CKPhysicsManager::GetManager(context);
    if (!man)
        return CKBR_GENERICERROR;
    PhysicsObject *object = man->GetPhysicsObject(ent);
    if (!object)
        return CKBR_OK;

    IVP_Real_Object *body = object->m_RealObject;
    if (beh->IsInputActive(1))
    {
        delete object->m_Motion;
        object->m_Motion = NULL;
        beh->ActivateInput(1, FALSE);
        beh->ActivateOutput(beh->GetOutputCount() >= 2 ? 1 : 0, TRUE);
        return CKBR_OK;
    }
    if (beh->IsInputActive(0))
    {
        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
    }

    CK3dEntity *ref = (CK3dEntity *)beh->GetInputParameterObject(FOLLOW);
    VxMatrix matrix = ref ? ref->GetWorldMatrix() : VxMatrix::Identity();
    VxVector maxTranslationForce(100, 100, 100);
    VxVector maxRotationForce(100, 100, 100);
    float forceFactor = .8f, dampFactor = 1.2f;
    float torqueFactor = .8f, angularDampFactor = 1.2f;
    beh->GetInputParameterValue(MAX_TRANSLATION_FORCE, &maxTranslationForce);
    beh->GetInputParameterValue(MAX_ROTATION_FORCE, &maxRotationForce);
    beh->GetInputParameterValue(FORCE_FACTOR, &forceFactor);
    beh->GetInputParameterValue(DAMP_FACTOR, &dampFactor);
    beh->GetInputParameterValue(TORQUE_FACTOR, &torqueFactor);
    beh->GetInputParameterValue(ANGULAR_DAMP_FACTOR, &angularDampFactor);

    IVP_U_Float_Point force(maxTranslationForce.x, maxTranslationForce.y, maxTranslationForce.z);
    IVP_U_Float_Point torque(maxRotationForce.x, maxRotationForce.y, maxRotationForce.z);
    if (!object->m_Motion)
    {
        IVP_Template_Controller_Motion t;
        t.max_translation_force = force;
        t.max_torque = maxRotationForce.x;
        object->m_Motion = IVP_Controller_Factory::create_controller_motion(man->GetEnvironment(), body, &t);
        if (!object->m_Motion)
            return CKBR_GENERICERROR;
    }
    IVP_Controller_Motion *motion = object->m_Motion;
    motion->set_max_torque(&torque);
    motion->set_max_translation_force(&force);
    motion->set_force_factor(forceFactor);
    motion->set_damp_factor(dampFactor);
    motion->set_torque_factor(torqueFactor);
    motion->set_angular_damp_factor(angularDampFactor);

    IVP_U_Point position(matrix[3][0], matrix[3][1], matrix[3][2]);
    IVP_U_Quat orientation = PhysicsOrientation(matrix);
    motion->set_target_object_position_ws(body, &orientation, &position);
    motion->set_target_q_world_f_core(&orientation);
    body->ensure_in_simulation();
    return CKBR_ACTIVATENEXTFRAME;
}

CKERROR MotionControllerCallBack(const CKBehaviorContext &)
{
    return CK_OK;
}
