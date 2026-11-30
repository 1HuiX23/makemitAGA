using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        // This late read is still PRE_N. Both legs' commands have completed; PhysX has
        // not advanced. Use the same geometry/motion receipts as the verified 164/165 forecast.
        internal LeftFootReleaseForecast.Frame HandoffFrame(in Trace.Tick t, in LegTurnStepEvidence leg)
        {
            if (!_report.RuntimeContext.Matches(t.Step) || !_report.RuntimeSourceContext.Matches(t.Source.Clock) ||
                LastCompletedControlFixedSequence!=t.Local || _body==null || _lowerBody==null ||
                _body.GetInstanceID()!=t.Body || _supportSurface?.SelectedId!=t.Floor) return default;
            return CaptureReleaseFrame(t.Step,t.Local,t.Lower,t.Foot,_lowerBody.GetPointVelocity(t.Lower),_body.rotation,
                leg,default,compareKnee:false);
        }

        internal bool ReadHandoffMotion(in Trace.Tick t, in LeftFootReleaseForecast.Frame frame, out RightFootLandingForecast.Motion m)
        {
            m=default;
            if (!UnloadedReleaseFrame(frame)) return false;
            m=UnloadedReleaseMotion(t.Step,t.Local,frame);
            return true;
        }

        private bool ReleasedShoeUnloaded => LeftFootReleaseForecast.UnloadedFoot(
            FormalStanceContactActive || _contactShadow.Active,_collider.enabled,_body.useGravity,
            _stanceFootNativeGravity.CurrentApplied,_report.StanceFootNativeGravityCurrentScheduledFixed,
            ExactAuthorizedStanceSupportLoadEligible);

        // All native shoe selectors have finished for this PRE. Later right-shoe amendments
        // require a formal collider. Preserve the native controller and the older trace on a read fault.
        private LandingFootTraction.Input ReadReleasedShoeCommand(int local)
        {
            try
            {
                if (!ReleasedShoeUnloaded ||
                    !_report.AnkleConstraintCurrentDynamic || _ankleConstraint.CharacterJointArm || !_ankleDrive.DynamicActive ||
                    _body.isKinematic || _body.constraints!=RigidbodyConstraints.None) return default;
                var tether = _ankleConstraint.CurrentSequenceTether;
                if (tether.IssuedLocal!=local) return default;
                return new LandingFootTraction.Input { Tether=tether,Drag=_body.drag,Applied=_report.AnkleConstraintCurrentAppliedAccelerationWorld };
            }
            catch { return default; }
        }

        // Physical facts for the submitted PRE, independent of whether a reference replay is still active.
        private RightReleaseDescent.ShoeReading ReadDescentShoe(float lowestLeverY)
        {
            try
            {
                bool free=ReleasedShoeUnloaded
                    && !_body.isKinematic && _body.constraints==RigidbodyConstraints.None;
                return new RightReleaseDescent.ShoeReading(_lowerBody.GetInstanceID(),lowestLeverY,_lowerBody.worldCenterOfMass.y,free);
            }
            catch { return default; }
        }

        private int TransitionSide => _report.Side == "LEFT" ? 0 : _report.Side == "RIGHT" ? 1 : -1;

        private void CaptureTransitionSource(BilateralFootTransitionTrace trace, SourceStepContext source, Vector3 foot, Quaternion sourceRotation)
        {
            using var cost = LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.FootTransitionSource);
            try
            {
                int side = TransitionSide;
                if (side < 0 || _targetRoot == null) { trace.Fault(); return; }
                var visual = default(FootTransitionSource.RenderPose);
                var animationBox = default(RightSupportInterval.SourceBox);
                try
                {
                    var pose = _footObject.transform;
                    var scale = pose.lossyScale;
                    if (scale.x > 0f && scale.y > 0f && scale.z > 0f)
                    {
                        if (side == 1)
                            animationBox = new RightSupportInterval.SourceBox(sourceRotation,
                                Vector3.Scale(_report.ColliderCenterLocal,scale), Vector3.Scale(_report.ColliderSizeLocal,scale)*.5f);
                        var bottom = _report.ColliderCenterLocal-Vector3.up*(_report.ColliderSizeLocal.y*.5f);
                        visual = FootTransitionSource.RenderPose.Capture(foot,sourceRotation,pose.position,pose.rotation,
                            Vector3.Scale(_footAnkleAnchorLocal,scale),Vector3.Scale(bottom,scale));
                    }
                }
                catch { } // Missing visible pose leaves the independent Render derivative usable.
                trace.Source(side).Observe(source, _targetRoot.GetInstanceID(), _targetRoot.position, _targetRoot.rotation, foot, visual, animationBox);
            }
            catch { trace.Fault(); }
        }

        private RightReleaseVerticalTrace.Sample ReadVerticalSample(in Trace.Tick t,Vector3 lowerPointVelocity,
            in FootStanceOnlyAuthorizedContactLifecycle.EntryContext entry)
        {
            try
            {
                var f=t.IssuedShoe;
                bool captured=f?.Geometry==true;
                bool motion=entry.FixedSequence==t.Local && entry.MotionValid;
                float com=captured ? f.Pose.Com.y : motion ? entry.Center.y : _body.worldCenterOfMass.y;
                float vy=captured ? f.Pose.Velocity.y : motion ? entry.Velocity.y : _body.velocity.y;
                float shin=captured ? f.LowerCom.y : _lowerBody.worldCenterOfMass.y;
                int lower=t.DescentShoe.Known ? t.DescentShoe.LowerBody : _lowerBody.GetInstanceID();
                return new RightReleaseVerticalTrace.Sample { Lower=lower,ComY=com,Vy=vy,LowerComY=shin,LowerAnkleVy=lowerPointVelocity.y,
                    Known=lower!=0 && float.IsFinite(com) && float.IsFinite(vy) && float.IsFinite(shin) && float.IsFinite(lowerPointVelocity.y),
                    Command=_ankleConstraint.ReadVerticalTether(t.Local) };
            }
            catch { return default; }
        }

        private RightLandingCoordination.Input ReadCoordination(in Trace.Tick t,in LegTurnStepEvidence leg,
            Quaternion rotation,Vector3 angularVelocity,float shinVy,Vector3 gaitUp)
        {
            var data=new RightLandingCoordination.Input { Rotation=rotation, Angular=angularVelocity, ShinVy=shinVy, Up=gaitUp.normalized,
                Gate=_loadAdmission.Matches(t.Step,t.Local), Ready=_loadAdmission.CurrentReady };
            try
            {
                data.Lower=t.DescentShoe.Known ? t.DescentShoe.LowerBody :
                    t.RightControlLower!=0 ? t.RightControlLower : _lowerBody.GetInstanceID();
                var a=leg.MeasuredAnchors;
                if (leg.HasChainAnchors(t.Step,t.Source.Clock,t.Local,t.Body,data.Lower))
                {
                    data.KneeDelta=a.LowerKnee-a.UpperKnee;
                    data.HipGap=leg.MeasuredHipDelta.magnitude;
                    data.Upper=leg.CommittedUpperId; data.Parent=leg.ChainParentId;
                    data.Joints=IsFinite(data.KneeDelta) && float.IsFinite(data.HipGap);
                }
            }
            catch { } // Missing optional native evidence must not cut either foot's existing trace.
            return data;
        }

        private void CaptureTransitionStep(BilateralFootTransitionTrace trace, in PhysicsStepContext step, int local,
            bool fresh, int held, float age, bool was, int priorFloor, Vector3 foot, Vector3 lower, Vector3 velocity,
            Quaternion rotation, Quaternion lowerRotation, Vector3 lowerPointVelocity, in LegTurnStepEvidence leg, in FootStanceOnlyAuthorizedContactLifecycle.EntryContext entry,
            Quaternion releaseControl,Vector3 gaitReferenceUp)
        {
            using var cost = LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.FootTransitionPair);
            try
            {
                int side = TransitionSide;
                if (side < 0) { trace.Fault(); return; }
                var t = new BilateralFootTransitionTrace.Tick { Step = step, Local = local };
                var source = trace.Source(side).Current;
                if (!source.Clock.Matches(_report.RuntimeSourceContext) || !_report.RuntimeContext.Matches(step) ||
                    (source.World-_sampledFootLinearVelocityWorld).sqrMagnitude > 1e-8f ||
                    LastCompletedControlFixedSequence != local || _gameNativeGaitPhase.CurrentPhaseFixed != local ||
                    _supportSurface == null || !_supportSurface.TryGetTransitionBox(out Vector3 floorCenter,out Vector3 floorHalf))
                { trace.Submit(side,t); return; }

                var lifecycle = _stanceContactLifecycle;
                var gait = _gameNativeGaitPhase.CurrentEvidence;
                var scale = _collider.transform.lossyScale;
                var center = Vector3.Scale(_report.ColliderCenterLocal-_footAnkleAnchorLocal,scale);
                var half = Vector3.Scale(_report.ColliderSizeLocal,scale)*.5f;
                if (!IsFinite(scale) || half.x<=0f || half.y<=0f || half.z<=0f || !RightFootTorqueForecast.ValidRotation(rotation))
                { trace.Submit(side,t); return; }
                var baseLocal = center-Vector3.up*half.y;
                var arm = FootTransitionSource.LowestLever(rotation,center,half);
                var target = _sampledFootPosition + _sampledFootRotation * Vector3.Scale(_footAnkleAnchorLocal,scale);
                bool active = FormalStanceContactActive;
                int eventFloor = active || lifecycle.UnloadedCollider ? _contactShadow.AuthorizedColliderId : 0;
                if (lifecycle.FirstMissThisStep && !active)
                {
                    var g = lifecycle.DiagnosticEntryGeometry;
                    eventFloor = g.Valid && !g.DiagnosticSelectedBox ? g.SupportId : 0;
                }
                bool legId = leg.Step.Matches(step) && leg.Fixed == local && leg.Source.Matches(source.Clock);
                bool hip = legId && leg.TransitionHipValid;
                // This receipt is cleared by the lifecycle before every decision. Only
                // exact surface references from this solve can accompany the actual shoe.
                var geometry = lifecycle.DiagnosticEntryGeometry;
                bool references = !was && geometry.Valid && geometry.ReferencesValid &&
                    !geometry.DiagnosticSelectedBox && geometry.SupportId == _supportSurface.SelectedId &&
                    float.IsFinite(geometry.SourceMinClearance) && float.IsFinite(geometry.ControlMinClearance);
                var angularVelocity = _body.angularVelocity;
                t = new BilateralFootTransitionTrace.Tick {
                    Step=step, Local=local, Source=source, Held=held, Fresh=fresh, Age=age, Body=_body.GetInstanceID(),
                    Floor=_supportSurface.SelectedId, PriorFloor=priorFloor, EventFloor=eventFloor, Was=was, Active=active,
                    Entry=lifecycle.EntrySample, NativeDepthLatch=lifecycle.FirstMissDepthFixed,
                    Precontact=lifecycle.UnloadedCollider, Ordinary=lifecycle.OrdinaryEnabledThisStep, Miss=lifecycle.FirstMissThisStep,
                    Recovery=lifecycle.RecoveryEnabledThisStep, PendingMiss=lifecycle.MissInProgress,
                    Gait=gait, Phase=LandingPhase(_gameNativeGaitPhase.State), Motion=legId ? leg.SourcePhase : null,
                    ReleaseReason=was && !active ? _report.StanceContactLifecycleLastReason : null,
                    Foot=foot, Lower=lower, Target=target, Velocity=velocity,
                    Sole=foot+rotation*baseLocal, SourceSole=target+_sampledFootRotation*baseLocal,
                    CornerVelocity=velocity+Vector3.Cross(angularVelocity,arm),
                    Inside=FootBoxGeometry.Inside(foot,rotation,center,half,floorCenter,floorHalf),
                    BoxMin=FootBoxGeometry.Minimum(foot,rotation,center,half)-(floorCenter.y+floorHalf.y),
                    EntryReferenceValid=references, SourceMin=geometry.SourceMinClearance, ControlMin=geometry.ControlMinClearance,
                    HipValid=hip, HipHeight=hip ? leg.TransitionHipHeight : 0f
                };
                if (side == 1)
                {
                    // For a qualified entry reuse the eight-corner native receipt. Weak STANCE and
                    // the release itself can lack that receipt. Project the same held source and selected
                    // control onto the current selected plane, marking the provenance separately from identity.
                    bool currentPose=entry.FixedSequence==local && entry.ReferencesValid;
                    bool released=t.Released && t.ReleaseReason=="RELEASE_ON_STRONG_STANCE_EXIT";
                    t.RightOpenDepth=lifecycle.CurrentDepthLatch;
                    t.RightPrecontactOrigin=lifecycle.Precontact.ActiveOrigin;
                    t.RightCloseReason=lifecycle.Precontact.ClosedOn(step,local,out t.RightCloseOrigin);
                    t.RightTimeoutOrigin=t.RightCloseReason==RightFootPrecontact.End.Timeout ? t.RightCloseOrigin : 0;
                    bool freeSegment=released || trace.WantsFreeSegment || t.RightCloseOrigin>0;
                    bool freeMoving=RightFreeCrossingAudit.Moving(t.Motion) && !active && !t.Precontact;
                    bool crossing=trace.WantsCrossingFrame;
                    t.RightHoldKnown=lifecycle.TryReadEntryHold(local,t.Floor,out t.RightEntryHoldSeconds);
                    bool fullSequence=freeSegment || trace.WantsIssuedShoe || (trace.WantsDwellCapture && !active && !t.Precontact);
                    bool sequence=fullSequence || freeMoving || (trace.WantsCrossingDetail && !active && !t.Precontact);
                    bool qualification=released || trace.WantsReleaseQualification;
                    if (crossing || t.Motion=="STEADY" || was || currentPose || trace.WantsReleasedShoeGeometry || qualification || sequence || trace.WantsReleaseControlBody)
                    {
                        // Save the selected pose even when an entry receipt rejects this PRE.
                        // This independent plane projection can explain a missing native reference.
                        t.RightPose = new Trace.SelectedPose { Source=_sampledFootRotation,
                            Control=!was && currentPose ? entry.ControlRotation : releaseControl,
                            Center=center, Half=half, PlaneTop=floorCenter.y+floorHalf.y };
                    }
                    if (trace.WantsReleasedShoeGeometry || qualification || sequence)
                        t.DescentShoe=ReadDescentShoe(arm.y);
                    else if (trace.WantsReleaseControlBody)
                    {
                        // A closed replay needs only identity until the next real ledger entry.
                        try { t.RightControlLower=_lowerBody.GetInstanceID(); } catch { t.RightControlLower=0; }
                    }
                    if (references)
                    {
                        t.RightEntryMin = geometry.MinClearance;
                        t.RightReference = BilateralFootTransitionTrace.Reference.Entry;
                    }
                    else if (was || currentPose) t.RightReference = Trace.Reference.SelectedPlane;
                    bool legacyCommand=released || trace.WantsReleasedShoeCommand;
                    if ((legacyCommand || qualification) && !t.Active && !t.Precontact)
                    {
                        t.QualificationOnlyCommand=!legacyCommand;
                        t.ReleasedShoeCommand=ReadReleasedShoeCommand(local);
                    }
                    t.RightFloorCenter = floorCenter;
                    t.RightFloorHalf = floorHalf;
                    t.RightPredicted = geometry.Valid && geometry.MotionValid && !geometry.DiagnosticSelectedBox &&
                        geometry.SupportId == t.Floor ? geometry.PredictedMinClearance : float.NaN;
                    t.RightPredictionKnown = float.IsFinite(t.RightPredicted);
                    t.RightIdentity = _contactIdentity.CurrentReading;
                    t.QualifiedIdentity = _report.ContactIdentityCurrentQualified &&
                        _report.ContactIdentityCurrentColliderInstanceId == t.Floor;
                    bool angle=released || trace.WantsReleaseAngle;
                    if (angle || sequence) ReadReleaseMotion(ref t,rotation,lowerRotation,angle,sequence,translationOnly:!fullSequence && !angle);
                    if ((freeSegment || freeMoving || crossing) && t.IssuedShoe?.Predicted==true)
                        t.IssuedShoe.Motion.Tether=_ankleConstraint.CurrentSequenceTether;
                    if (freeSegment)
                        t.ChainHeight=RightLandingChainHeight.Capture(t,rotation,lowerRotation,leg.RightHeightInput);
                    if (t.Motion=="STEADY" || freeMoving || crossing)
                        t.Coordination=ReadCoordination(t,leg,rotation,angularVelocity,lowerPointVelocity.y,gaitReferenceUp);
                    if (active || sequence || crossing) t.Vertical=ReadVerticalSample(t,lowerPointVelocity,entry);
                }
                if (side == 0 && trace.WantsLeftHeight && legId && leg.Matches(step, local))
                    t.Height = LandingHeightBreakdown.Capture(t, leg.LandingInput, geometry.LandingPath, leg.ReceiverNormalResponse,
                        geometry.LandingGoal, _sampledFootRotation,
                        center, half, floorCenter.y + floorHalf.y);
                SubmitTransitionStep(trace, side, t);
            }
            catch { trace.Fault(); }
        }
    }
}
