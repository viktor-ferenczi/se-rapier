// The part of the Havok.dll C ABI the ABI bench calls, as linux-native-wrappers' libHavok.so
// exports it (sysv calling convention, same signatures as HavokWrapper's DllImports).
// The bench links against that library and runs on the real Havok through it, or on
// havok-shim when LD_LIBRARY_PATH puts the shim's libHavok.so first.
#pragma once
#include <cstdint>

struct Vector3 { float X, Y, Z; };
struct Vector3I { int32_t X, Y, Z; };
struct Vector3S { int16_t X, Y, Z; };
struct Quaternion { float X, Y, Z, W; };
struct Matrix { float M[16]; }; // VRageMath row-major, translation in M41..M43
struct BoundingBox { Vector3 Min, Max; };
struct HkMassProperties { float Volume, Mass; Vector3 CenterOfMass; Matrix InertiaTensor; };
struct HkUniformGridShapeArgsPOD { int32_t CellsX, CellsY, CellsZ; float CellSize, CellOffset, CellExpand; };

extern "C" {
void Init(const char *, const char *);
void HkBaseSystem_Init(int32_t, void *, bool);
void *HkJobThreadPool_CreateWithNumThreads(int32_t);
void HkJobThreadPool_ExecuteJobQueue(void *, void *);
void HkJobThreadPool_WaitForCompletion(void *);
void *HkJobQueue_CreateWithNumThreads(int32_t);
void HkJobQueue_SetWaitPolicy(void *, int32_t);
void HkJobQueue_ProcessAllJobs(void *);
void *HkWorld_CreateCInfo(void *, void *);
void HkWorld_RegisterWithJobQueue(void *, void *);
void HkWorld_MarkForWrite(void *);
void HkWorld_UnmarkForWrite(void *);
void HkWorld_ExecutePendingCriticalOperations(void *);
bool HkWorld_InitMtStep(void *, void *, float);
bool HkWorld_FinishMtStep(void *, void *, void *);
void HkWorld_AddEntity(void *, void *);
void HkWorld_RemoveEntity(void *, void *);
void *HkBoxShape_CreateWithConvexRadius(Vector3, float);
void *HkConvexTranslateShape_CreateWithChild(void *, Vector3, int32_t);
void *HkGridShape_Create(float, int32_t);
void HkGridShape_AddShapes(void *, void *, uint32_t, Vector3S, Vector3S);
void HkInertiaTensorComputer_ComputeBoxVolumeMassProperties(Vector3, float, HkMassProperties *);
void *HkRigidBodyCinfo_Create();
void HkRigidBodyCinfo_Release(void *);
void HkRigidBodyCinfo_SetShape(void *, void *);
void HkRigidBodyCinfo_SetMotionType(void *, int32_t);
void HkRigidBodyCinfo_SetQualityType(void *, int32_t);
void HkRigidBodyCinfo_SetPosition(void *, Vector3);
void HkRigidBodyCinfo_SetMassProperties(void *, HkMassProperties);
void HkRigidBodyCinfo_SetFriction(void *, float);
void HkRigidBodyCinfo_SetRestitution(void *, float);
void HkRigidBodyCinfo_SetLinearDamping(void *, float);
void HkRigidBodyCinfo_SetAngularDamping(void *, float);
void HkRigidBodyCinfo_SetMaxLinearVelocity(void *, float);
void HkRigidBodyCinfo_SetMaxAngularVelocity(void *, float);
void *HkRigidBody_CreateWithCustomVelocity(void *);
void HkRigidBody_SetCollisionFilterInfo(void *, uint32_t);
void HkRigidBody_SetLayer(void *, int32_t);
void HkRigidBody_SetEnableDeactivation(void *, bool);
void HkRigidBody_SetLinearVelocity(void *, Vector3);
void HkRigidBody_SetWorldMatrix(void *, Matrix);
void HkRigidBody_ApplyForce(void *, float, Vector3);
int32_t HkRigidBody_UpdateShape(void *);
void *HkRigidBody_GetShape(void *);
Vector3 HkRigidBody_GetPosition(void *);
Vector3 HkRigidBody_GetCenterOfMassWorld(void *);
Quaternion HkRigidBody_GetRotation(void *);
Vector3 HkRigidBody_GetLinearVelocity(void *);
Vector3 HkRigidBody_GetAngularVelocity(void *);
uint32_t HkGroupFilter_CalcFilterInfo(int32_t, int32_t, int32_t, int32_t);
void *HkRigidBody_GetGravityAction(void *, void *, Vector3);
void HkRigidBody_AddGravityAction(void *, void *);
void HkRigidBody_SetGravity(void *, Vector3);
void HkRigidBodyCinfo_SetContactPointCallbackDelay(void *, uint16_t);
void HkRigidBody_SetNumShapeKeysInContactPointProperties(void *, int32_t);
void *HkContactListener_Create(void *, void *, void *, int32_t);
void *HkContactSoundListener_Create(void *);
void HkEntity_SetContactListener(void *, void *, bool);
void HkContactPointEvent_GetFieldOffsets(int32_t *, int32_t *, int32_t *, int32_t *, int32_t *, int32_t *, int32_t *);
void HkContactPointProperties_GetFieldOffsets(int32_t *);
void HkCollisionEvent_GetOffsets(int32_t *);
int32_t HkCollisionEvent_GetSource(void *);
int32_t HkCollisionEvent_GetContactPointCount(void *);
void *HkCollisionEvent_GetContactPointPropertiesAt(void *, int32_t);
int32_t HkContactPointEvent_GetEventType(void *);
float HkContactPointEvent_GetSeparatingVelocity(void *);
uint16_t HkContactPointEvent_GetContactPointId(void *);
uint32_t HkContactPointEvent_GetShapeKey(void *, int32_t);
uint32_t HkContactPointEvent_GetShapeKeyWithShapeID(void *, int32_t, int32_t);
float HkContactPointProperties_GetFriction(void *);
float HkContactPointProperties_GetRestitution(void *);
float HkContactPointProperties_GetMaxImpulse(void *);
float HkContactPointProperties_GetImpulseApplied(void *);
float HkContactPointProperties_GetMaxImpulsePerStep(void *);
bool HkContactPointProperties_GetIsNew(void *);
bool HkContactPointProperties_GetIsDisabled(void *);
bool HkContactPointProperties_WasUsed(void *);
bool HkContactPointProperties_IsPotential(void *);
void *HkBreakOffPartsUtil_Create(void *, void *);
void HkWorld_AddWorldExtension(void *, void *);
void HkBreakOffPartsUtil_MarkEntityBreakable(void *, void *, float);
int32_t HkBreakOffPoints_Count(void *);
void HkBreakOffPoints_Get(void *, int32_t, void *);
void HkGridShape_GetShapeMin(void *, uint32_t, Vector3S *);

int32_t HkShape_GetShapeType(void *);
int32_t HkShape_IsConvex(void *);
void HkShape_SetUserData(void *, uint64_t);
uint64_t HkShape_GetUserData(void *);
void HkShape_RemoveReference(void *);
int32_t HkShape_GetReferenceCount(void *);
void HkShape_GetLocalAABB(void *, float, Vector3 *, Vector3 *);
void *HkBvCompressedMeshShape_CreateUnsafe(void *, int32_t, void *, int32_t, void *, int32_t, int32_t, float);
uint32_t HkBvCompressedMeshShape_GetUserData(void *, uint32_t);

void *HkUniformGridShape_Create(HkUniformGridShapeArgsPOD);
int32_t HkUniformGridShape_GetShapeCount(void *);
void HkUniformGridShape_DiscardLargeData(void *);
int32_t HkUniformGridShape_GetHitsAndClear(void *);
int32_t HkUniformGridShape_GetHitCellsInRange(void *, Vector3, Vector3, int32_t, void *);
int32_t HkUniformGridShape_GetMissingCellsInRange(void *, Vector3, Vector3, int32_t, void *);
int32_t HkUniformGridShape_InvalidateRange(void *, Vector3, Vector3, int32_t, void *);
void HkUniformGridShape_InvalidateRangeImmediate(void *, Vector3I, Vector3I);
void HkUniformGridShape_RemoveChild(void *, int32_t, int32_t, int32_t);
void HkUniformGridShape_SetChild(void *, int32_t, int32_t, int32_t, void *, int32_t);
void *HkUniformGridShape_GetChild(void *, int32_t, int32_t, int32_t);
void HkUniformGridShape_SetDeleteHandler(void *, void *);
void HkUniformGridShape_SetShapeRequestHandler(void *, void *);
void HkUniformGridShape_EnableExtendedCache(void *);
int32_t HkShapeBatch_GetCount(int32_t);
void HkShapeBatch_GetInfo(int32_t, int32_t, Vector3I *);
void HkShapeBatch_SetResult(int32_t, int32_t, void *);
// character (scene character)
void *HkCapsuleShape_Create(Vector3, Vector3, float);
void *HkSphereShape_Create(float);
void *HkListShape_Create(void *, int32_t, int32_t);
void *HkCharacterRigidBodyCinfo_Create();
void HkCharacterRigidBodyCinfo_SetShape(void *, void *);
void HkCharacterRigidBodyCinfo_SetPosition(void *, Vector3);
void HkCharacterRigidBodyCinfo_SetMass(void *, float);
void HkCharacterRigidBodyCinfo_SetFriction(void *, float);
void HkCharacterRigidBodyCinfo_SetMaxSlope(void *, float);
void HkCharacterRigidBodyCinfo_SetUp(void *, Vector3);
void HkCharacterRigidBodyCinfo_SetCollisionFilterInfo(void *, int32_t);
void HkCharacterRigidBodyCinfo_SetMaxLinearVelocity(void *, float);
void HkCharacterRigidBodyCinfo_SetMaxForce(void *, float);
void HkCharacterRigidBodyCinfo_SetAllowedPenetrationDepth(void *, float);
void *HkCharacterRigidBody_Create(void *, float);
void *HkCharacterRigidBody_GetCharacterRigidbody(void *);
void HkCharacterRigidBody_SetWalkingState(void *, void *, float, float, float);
int32_t HkCharacterRigidBody_GetState(void *);
void HkCharacterRigidBody_StepSimulation(void *, float, bool, bool, bool, float, float, float, float, Vector3, Vector3, Vector3, Vector3, Vector3,
                                         float, Vector3 *);
void HkCharacterRigidBody_UpdateVelocity(void *, float, bool, Vector3, Quaternion);
void HkCharacterRigidBody_UpdateSupport(void *, float);
bool HkCharacterRigidBody_IsSupported(void *);
Vector3 HkCharacterRigidBody_GetSupportNormal(void *);
Vector3 HkCharacterRigidBody_GetGroundVelocity(void *);
Vector3 HkCharacterRigidBody_GetPosition(void *);
Vector3 HkCharacterRigidBody_GetLinearVelocity(void *);
void HkCharacterRigidBody_SetLinearVelocity(void *, Vector3);
Matrix HkCharacterRigidBody_GetRigidBodyTransform(void *);
void HkCharacterRigidBody_SetRigidBodyTransform(void *, Matrix);
void HkCharacterRigidBody_SetSupportDistance(void *, float);
void HkCharacterRigidBody_ApplyLinearImpulse(void *, Vector3);
Matrix HkRigidBody_GetInertiaTensor(void *);
void HkRigidBody_SetInertiaTensor(void *, Matrix);
// constraints (SE1-0292 step 4)
void *HkCylinderShape_Create(Vector3, Vector3, float);
void HkCylinderShape_SetNumberOfVirtualSideSegments(int);
void HkInertiaTensorComputer_ComputeCylinderVolumeMassProperties(Vector3, Vector3, float, float, HkMassProperties *);
void HkRigidBody_ApplyAngularImpulse(void *, Vector3);
void HkRigidBody_SetAngularDamping(void *, float);
float HkRigidBody_GetAngularDamping(void *);
void *HkConstraint_Create(void *, void *, void *, int32_t);
void HkConstraint_SetEnabled(void *, bool);
bool HkConstraint_GetEnabled(void *);
bool HkConstraint_IsInWorld(void *);
void HkConstraint_SetWantRuntime(void *, bool);
void HkWorld_AddConstraint(void *, void *);
void HkWorld_RemoveConstraint(void *, void *);
void *HkCustomWheelConstraintData_Create();
void HkCustomWheelConstraintData_SetInBodySpaceInternal(void *, Vector3, Vector3, Vector3, Vector3, Vector3, Vector3);
void HkCustomWheelConstraintData_SetSuspensionStrength(void *, float);
void HkCustomWheelConstraintData_SetSuspensionDamping(void *, float);
void HkCustomWheelConstraintData_SetSuspensionMinLimit(void *, float);
void HkCustomWheelConstraintData_SetSuspensionMaxLimit(void *, float);
void HkCustomWheelConstraintData_SetSteeringAngle(void *, float);
void HkCustomWheelConstraintData_SetFrictionEnabled(void *, bool);
void HkCustomWheelConstraintData_SetMaxFrictionTorque(void *, float);
float HkCustomWheelConstraintData_GetCurrentAngle(void *);
void *HkLimitedHingeConstraintData_Create();
void *HkFixedConstraintData_Create();
void HkFixedConstraintData_SetInBodySpaceInternal(void *, Matrix, Matrix);
void *HkBreakableConstraintData_Create(void *);
void HkBreakableConstraintData_SetThreshold(void *, float);
void HkBreakableConstraintData_SetRemoveFromWorldOnBrake(void *, bool);
void HkBreakableConstraintData_SetReapplyVelocityOnBreak(void *, bool);
bool HkBreakableConstraintData_GetIsBroken(void *, void *);
void *HkMalleableConstraintData_Create(void *);
void HkMalleableConstraintData_SetStrength(void *, float);
void *HkPrismaticConstraintData_Create();
void *HkHingeConstraintData_Create();
void HkHingeConstraintData_SetInBodySpaceInternal(void *, Vector3, Vector3, Vector3, Vector3);
void HkPrismaticConstraintData_SetInBodySpaceInternal(void *, Vector3, Vector3, Vector3, Vector3, Vector3, Vector3);
void HkLimitedHingeConstraintData_SetInBodySpaceInternal(void *, Vector3, Vector3, Vector3, Vector3, Vector3, Vector3);
void HkLimitedHingeConstraintData_SetMotor(void *, void *);
void HkLimitedHingeConstraintData_SetMotorEnabled(void *, void *, bool);
void HkLimitedHingeConstraintData_SetMinAngularLimit(void *, float);
void HkLimitedHingeConstraintData_SetMaxAngularLimit(void *, float);
float HkLimitedHingeConstraintData_GetMinAngularLimit(void *);
float HkLimitedHingeConstraintData_GetMaxAngularLimit(void *);
void HkLimitedHingeConstraintData_DisableLimits(void *);
void HkLimitedHingeConstraintData_SetMaxFrictionTorque(void *, float);
float HkLimitedHingeConstraintData_GetCurrentAngle(void *);
void HkLimitedHingeConstraintData_SetCurrentAngle(void *, float);
void *HkVelocityConstraintMotor_Create(float, float);
void HkVelocityConstraintMotor_SetVelocityTarget(void *, float);
void HkCustomWheelConstraintData_SetCurrentAngle(void *, float);
void HkCustomWheelConstraintData_DisableLimits(void *);
void HkCustomWheelConstraintData_SetAngleLimits(void *, float, float);
bool HkCustomWheelConstraintData_GetLimitsEnabled(void *);
float HkCustomWheelConstraintData_GetAngleLimitsMin(void *);
float HkCustomWheelConstraintData_GetAngleLimitsMax(void *);
// phantoms (scene phantom)
void *HkBvShape_Create(void *, void *);
void *HkPhantomCallbackShape_Create(void *, void *, void *);
void *HkGroupFilter_Create(void *);
bool HkRigidBody_GetIsActive(void *);
// queries (scene queries)
void *HkWorld_CreateBodyPairCollection();
void HkWorld_GetPenetrationsShape(void *, void *, void *, Vector3, Quaternion, int32_t, void *);
void HkWorld_GetPenetrationsBox(void *, void *, Vector3, Vector3, Quaternion, int32_t, void *);
void HkWorld_GetPenetrationsShapeShape(void *, void *, void *, Vector3, Quaternion, void *, Vector3, Quaternion, void *);
bool HkWorld_IsPenetratingShapeShape(void *, void *, Vector3, Quaternion, void *, Vector3, Quaternion);
bool HkWorld_IsPenetratingShapeShapeTransform(void *, void *, Matrix, void *, Matrix);
bool HkWorld_CastShape(void *, Vector3, void *, Matrix, int32_t, float, float *);
bool HkWorld_CastShapeReturnPoint(void *, Vector3, void *, Matrix, int32_t, float, Vector3 *);
bool HkWorld_CastShapeReturnContactData(void *, Vector3, void *, Matrix, uint32_t, float, Vector3 *, Vector3 *, float *);
bool HkWorld_CastShapeReturnContactBodyData(void *, Vector3, void *, Matrix, uint32_t, float, void *);
bool HkWorld_CastShapeReturnContactBodyDatas(void *, Vector3, void *, Matrix, uint32_t, float, void *);
// mass changer (scene masschanger)
void *HkMassChangerUtil_Create(void *, int32_t, float, float);
void HkEntity_SetProperty(void *, int32_t, float);
// restitution (scene restitution)
void HkRigidBody_SetRestitution(void *, float);
}

struct IntermediateBuffer { // HkManagedIntermediateBuffer.Native
    void *Buffer;
    int32_t Capacity, Size;
    uint8_t Unmanaged;
};

#pragma pack(push, 1)
struct HitInfo { // HkWorld.HitInfo, Pack=1
    void *Body;
    uint32_t Keys[8];
    int32_t KeyCount;
    Vector3 Position, Normal;
    float Fraction;
};
struct BodyCollision { // HkWorld.BodyCollision, Pack=1
    void *Body;
    uint32_t ShapeKey;
};
#pragma pack(pop)
struct ShapeCollision { // HkShapeCollision
    uint32_t Keys[8];
    uint32_t KeyCount;
};

#pragma pack(push, 1)
struct WorldCInfo { // HkWorld.CInfo, Pack=1
    Vector3 Gravity;
    int32_t BroadPhaseQuerySize;
    float ContactRestingVelocity;
    uint8_t BroadPhaseType, BroadPhaseBorderBehaviour;
    bool MtPostponeAndSortBroadPhaseBorderCallbacks;
    BoundingBox BroadPhaseWorldAabb;
    float CollisionTolerance, ExpectedMaxLinearVelocity;
    int32_t SizeOfToiEventQueue;
    float ExpectedMinPsiDeltaTime;
    int32_t BroadPhaseNumMarkers;
    uint8_t ContactPointGeneration;
    bool AllowToSkipConfirmedCallbacks;
    float SolverTau, SolverDamp;
    int32_t SolverIterations, SolverMicrosteps;
    float MaxConstraintViolation;
    bool ForceCoherentConstraintOrderingInSolver;
    float SnapCollisionToConvexEdgeThreshold, SnapCollisionToConcaveEdgeThreshold;
    bool EnableToiWeldRejection, EnableDeprecatedWelding;
    float IterativeLinearCastEarlyOutDistance;
    int32_t IterativeLinearCastMaxIterations;
    uint8_t DeactivationNumInactiveFramesSelectFlag0, DeactivationNumInactiveFramesSelectFlag1, DeactivationIntegrateCounter;
    bool ShouldActivateOnRigidBodyTransformChange;
    float DeactivationReferenceDistance, ToiCollisionResponseRotateNormal;
    bool UseCompoundSpuElf;
    int32_t MaxSectorsPerMidphaseCollideTask, MaxSectorsPerNarrowphaseCollideTask;
    bool ProcessToisMultithreaded;
    int32_t MaxEntriesPerToiMidphaseCollideTask, MaxEntriesPerToiNarrowphaseCollideTask, MaxNumToiCollisionPairsSinglethreaded;
    float NumToisTillAllowedPenetrationSimplifiedToi, NumToisTillAllowedPenetrationToi, NumToisTillAllowedPenetrationToiHigher,
        NumToisTillAllowedPenetrationToiForced;
    bool EnableDeactivation;
    uint8_t SimulationType;
    bool EnableSimulationIslands;
    uint32_t MinDesiredIslandSize;
    bool ProcessActionsInSingleThread, AllowIntegrationOfIslandsWithoutConstraintsInASeparateJob;
    float FrameMarkerPsiSnap;
    bool FireCollisionCallbacks;
};
#pragma pack(pop)
static_assert(sizeof(WorldCInfo) == 172, "CInfo layout drifted from HkWorld.CInfo (Pack=1)");

// MyPhysics.CreateWorldCInfo with the game's settings
inline WorldCInfo game_world_cinfo(Vector3 gravity, int iterations = 8, int microsteps = 2)
{
    WorldCInfo c{};
    const float bp = 100000.f;
    c.Gravity = gravity;
    c.BroadPhaseQuerySize = 1024;
    // MyPhysics.RestingVelocity: float max unless BallFriendlyPhysics, so Havok never
    // applies restitution between moving bodies
    c.ContactRestingVelocity = 3.40282e38f;
    c.BroadPhaseBorderBehaviour = 2;
    c.BroadPhaseWorldAabb = {{-bp / 2, -bp / 2, -bp / 2}, {bp / 2, bp / 2, bp / 2}};
    c.CollisionTolerance = 0.1f;
    c.ExpectedMaxLinearVelocity = 200.f;
    c.SizeOfToiEventQueue = 250;
    c.ExpectedMinPsiDeltaTime = 1.f / 60.f;
    c.ContactPointGeneration = 1;
    c.SolverTau = 0.6f;
    c.SolverDamp = 1.f;
    c.SolverIterations = iterations;
    c.SolverMicrosteps = microsteps;
    c.MaxConstraintViolation = 1.8446726E+19f;
    c.SnapCollisionToConvexEdgeThreshold = 0.524f;
    c.SnapCollisionToConcaveEdgeThreshold = 0.698f;
    c.IterativeLinearCastEarlyOutDistance = 0.01f;
    c.IterativeLinearCastMaxIterations = 20;
    c.ShouldActivateOnRigidBodyTransformChange = true;
    c.DeactivationReferenceDistance = 0.02f;
    c.ToiCollisionResponseRotateNormal = 0.2f;
    c.MaxSectorsPerMidphaseCollideTask = 2;
    c.MaxSectorsPerNarrowphaseCollideTask = 4;
    c.ProcessToisMultithreaded = true;
    c.MaxEntriesPerToiMidphaseCollideTask = -1;
    c.MaxEntriesPerToiNarrowphaseCollideTask = -1;
    c.NumToisTillAllowedPenetrationSimplifiedToi = 3.f;
    c.NumToisTillAllowedPenetrationToi = 3.f;
    c.NumToisTillAllowedPenetrationToiHigher = 4.f;
    c.NumToisTillAllowedPenetrationToiForced = 20.f;
    c.EnableDeactivation = true;
    c.SimulationType = 3; // MULTITHREADED
    c.EnableSimulationIslands = true;
    c.MinDesiredIslandSize = 2;
    c.ProcessActionsInSingleThread = true;
    c.FrameMarkerPsiSnap = 0.0001f;
    c.FireCollisionCallbacks = true;
    return c;
}
