using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Motor = MakemitAGA.ActiveRagdollLab.Physics.RightApproachAnklePreparation;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Forecast = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private string _approachArm;
        private int _approachLowerId;

        private Motor.Request PrepareRightApproach(in PhysicsStepContext step, int local, in LegTurnStepEvidence leg,
            Vector3 foot, Vector3 lower, Quaternion rotation, Quaternion lowerRotation, Vector3 up)
        {
            var motor = LandingObservationTiming.Run.RightApproach;
            if (motor == null || motor.Arm != _approachArm || RetentionRole != LeftReleaseContact.Role.Peer)
                return null;
            var life = _stanceContactLifecycle;
            var r = life.RetentionFrame;
            if (!r.Step.Matches(step) || r.Local != local || !r.Source.Matches(_report.RuntimeSourceContext)) return null;
            r.Floor = _supportSurface?.MainRoomBox == true ? _supportSurface.SelectedId : 0;
            var phase = LandingPhase(_gameNativeGaitPhase.State);
            var gait = _gameNativeGaitPhase.CurrentEvidence;
            bool formal = FormalStanceContactActive;
            ref readonly var g = ref life.SelectedEntryGeometry;
            bool measured = life.HasSelectedEntryGeometry(local) && g.SupportId == r.Floor && r.Floor != 0;
            var close = life.Precontact.ClosedOn(step,local,out int closedPreview);
            bool edge = motor.Read(new Motor.Sample {
                Frame = r, Lower = _approachLowerId, Preview = life.Precontact.ActiveOrigin,
                ClosedPreview = close == RightFootPrecontact.End.Timeout ? closedPreview : 0,
                Authorized = _contactShadow.AuthorizedColliderId,
                Free = !formal && !life.UnloadedCollider && !_contactShadow.Active,
                Strong = gait.Stance && phase is FootLandingOpportunityAudit.Phase.Approach or FootLandingOpportunityAudit.Phase.Stance,
                Steady = leg.Step.Matches(step) && leg.Source.Matches(r.Source) && leg.Fixed == local && leg.SourcePhase == "STEADY",
                Phase = phase, Ordinary = life.OrdinaryEnabledThisStep, Recovery = life.RecoveryEnabledThisStep,
                Miss = life.FirstMissThisStep, Sole = measured ? g.MinClearance : float.NaN,
                PredictedSole = measured && g.MotionValid ? g.PredictedMinClearance : float.NaN
            });
            if (!edge) return null;
            if (!measured || !g.FullFootprint) return motor.Reject(Motor.Block.Footprint);
            if (!Motor.Shallow(g.MinClearance)) return motor.Reject(Motor.Block.Height);
            if (!life.EntrySample.LegacyReady || life.EntrySample.IdentityHeld || life.EntrySample.Confirmed ||
                life.CurrentDepthLatch != 0 || life.MissInProgress) return motor.Reject(Motor.Block.Entry);
            if (!r.FreshSequence || !_report.ContactIdentityCurrentQualified || _report.ContactIdentityCurrentColliderInstanceId != r.Floor)
                return motor.Reject(Motor.Block.Identity);
            if (!leg.HasChainAnchors(step,r.Source,local,r.Body,_approachLowerId) ||
                !(leg.MeasuredHipDelta.magnitude < HipCharacterJointResponseIsolation.TetherAnchorValidityMeters) ||
                !((leg.PhysicalLowerKnee-leg.PhysicalUpperKnee).magnitude < KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters))
                return motor.Reject(Motor.Block.Chain);

            // All native reads are still PRE_N. Tether and transport have their FOR_N commands.
            // The sole support motor will be zero on this verified free shoe. The ankle owner
            // supplies its own freshly computed baseline pair before either AddTorque call.
            try
            {
                if (!ReleasedShoeUnloaded || !_ankleDrive.DynamicActive || _ankleConstraint.CharacterJointArm ||
                    _ankleJoint != null || _body.isKinematic || _lowerBody.isKinematic ||
                    _body.constraints != RigidbodyConstraints.None || _lowerBody.constraints != RigidbodyConstraints.None ||
                    !_ankleConstraint.TryReadIssuedAcceleration(local,out var acceleration)) return motor.Reject(Motor.Block.Actuator);
                var box = new RightKneePivot.Frame {
                    Dt = step.Dt, Box = g.MinClearance, FootR = rotation, FootAnkle = foot, LowerAnkle = lower,
                    Center = Vector3.Scale(g.LocalBoxCenter-_footAnkleAnchorLocal,g.BoxScale),
                    Half = Vector3.Scale(g.LocalBoxSize,g.BoxScale)*.5f, FloorCenter = g.FloorCenter, FloorHalf = g.FloorHalf
                };
                var t = new Tick {
                    Step = step, Local = local, Body = r.Body, Floor = r.Floor, Gait = gait, Phase = phase,
                    Motion = leg.SourcePhase, Age = r.Age, Foot = foot, Lower = lower, BoxMin = g.MinClearance,
                    Inside = g.FullFootprint, Entry = life.EntrySample, RightIdentity = _contactIdentity.CurrentReading,
                    QualifiedIdentity = true, DescentShoe = new RightReleaseDescent.ShoeReading(_approachLowerId,0f,_lowerBody.worldCenterOfMass.y,true),
                    Source = new FootTransitionSource.Sample { Clock = r.Source, Root = r.Root, Continuity = r.Continuity }
                };
                var f = new RightReleaseIssuedSequence.Receipt();
                f.Start(t);
                f.Pose = new Forecast.Pose { Com = _body.worldCenterOfMass, Velocity = _body.velocity,
                    W = _body.angularVelocity, Box = box, Gap = (foot-lower).magnitude };
                f.Motion = ReadIssuedFootMotion(f.Pose,acceleration);
                f.Motion.Angular.Support = Vector3.zero;
                f.Pair = ReadIssuedAnklePair(f.Pose);
                f.LowerR = lowerRotation; f.LowerCom = _lowerBody.worldCenterOfMass; f.LowerW = _lowerBody.angularVelocity;
                f.LowerDrag = _lowerBody.angularDrag; f.LowerMaxW = _lowerBody.maxAngularVelocity; f.Up = up.normalized;
                f.Geometry = RightFootTorqueForecast.ValidGeometry(box) && RightFootTorqueForecast.ValidRotation(lowerRotation);
                f.PairReady = HipPointPairMobility.ValidBody(f.Pair.LowerMass,f.Pair.LowerInertia,f.Pair.LowerPrincipal);
                return motor.Prepare(t,f) ?? motor.Reject(Motor.Block.Receipt);
            }
            catch (System.Exception) { motor.NoteReadFault(); return null; }
        }
    }
}
