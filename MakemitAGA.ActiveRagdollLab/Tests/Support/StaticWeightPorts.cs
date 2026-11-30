// Storage and engine inputs for the actual two static load owners linked into the contract executable.
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Model
{
    internal sealed partial class SingleLegChainReport
    {
        public string Side;
        public int HipAnchorLinearTransportCurrentFixed;
        public Vector3 HipAnchorLinearTransportCurrentAppliedAccelerationWorld;
        public bool HipCharacterJointResponseIsolationEnabled;
        public bool HipTranslationTetherUpperOnlyEnabled;
        public PhysicsStepContext RuntimeContext;
        public int FixedUpdateSequence;
        public Vector3 StanceLowerNativeGravityGravityWorld;
        public float StanceLowerNativeGravityLowerMass;
        public bool StanceLowerNativeGravityCurrentApplied;
        public int StanceLowerNativeGravityCurrentScheduledFixed;
        public KneeSupportNormalReactionReport KneeSupportReaction;
        public string StanceFootLowerReciprocalArm;
        public bool StanceFootLowerReciprocalFinite;
        public bool StanceFootLowerReciprocalEnabled;
        public bool StanceFootLowerReciprocalCurrentApplied;
        public int StanceFootLowerReciprocalCurrentFixed;
        public string StanceLowerSelfWeightTransferArm;
        public bool StanceLowerSelfWeightTransferFinite;
        public string StanceLowerSelfWeightTransferInvalidReason;
        public bool StanceLowerSelfWeightTransferEnabled;
        public int StanceLowerSelfWeightTransferTraceSamples;
        public int StanceLowerSelfWeightTransferEligibleSamples;
        public int StanceLowerSelfWeightTransferAppliedSamples;
        public int StanceLowerSelfWeightTransferNonStanceAppliedSamples;
        public float StanceLowerSelfWeightTransferExpectedForceMean;
        public float StanceLowerSelfWeightTransferExpectedForceMax;
        public float StanceLowerSelfWeightTransferExpectedImpulseMean;
        public float StanceLowerSelfWeightTransferExpectedImpulseMax;
        public float StanceLowerSelfWeightTransferLowerSupportAccelerationMean;
        public float StanceLowerSelfWeightTransferLowerSupportAccelerationMax;
        public float StanceLowerSelfWeightTransferFootLoadAccelerationAbsMean;
        public float StanceLowerSelfWeightTransferFootLoadAccelerationAbsMax;
        internal Physics.LeftTurnWeightRelief.Command LeftStaticWeightCommand;
        public bool StanceLowerSelfWeightTransferCurrentApplied;
        public int StanceLowerSelfWeightTransferCurrentFixed;
        public float StanceLowerSelfWeightTransferCurrentLowerMass;
        public float StanceLowerSelfWeightTransferCurrentFootMass;
        public float StanceLowerSelfWeightTransferCurrentFootLoadAcceleration;
        public Vector3 StanceLowerSelfWeightTransferCurrentForceWorld;
        public string StanceLowerSelfWeightTransferSummary;
    }
    internal sealed partial class FootAnkleFoundationReport
    {
        public PhysicsStepContext RuntimeContext;
        public SourceStepContext RuntimeSourceContext;
        public int FootControllerLastCompletedFixedSequence;
        public Vector3 StanceFootNativeGravityGravityWorld;
        public float StanceFootNativeGravityFootMass;
        public bool StanceFootNativeGravityCurrentApplied;
        public int StanceFootNativeGravityCurrentScheduledFixed;
    }
}
namespace UnityEngine
{
    internal static class Physics
    {
        internal static Vector3 gravity = new Vector3(0f, -30f, 0f);
    }
}
namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal static class FootLowerSupportNormalReciprocalLoadTransferIsolation
    {
        internal const string ArmA = "A_V04200_V04190_B_LOWER_GRAVITY_CHILD_ONLY_FOOT_TETHER";
    }
}
