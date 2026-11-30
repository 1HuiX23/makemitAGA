using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private readonly FootLandingOpportunityAudit _landingOpportunity = new FootLandingOpportunityAudit();
        private static FootLandingOpportunityAudit.Phase LandingPhase(string gait) =>
            gait == FootGameNativeLocomotionPhaseObserver.StateStance ? FootLandingOpportunityAudit.Phase.Stance :
            gait == FootGameNativeLocomotionPhaseObserver.StateToStance ? FootLandingOpportunityAudit.Phase.Approach :
            gait == FootGameNativeLocomotionPhaseObserver.StateSwing ? FootLandingOpportunityAudit.Phase.Swing :
            gait == FootGameNativeLocomotionPhaseObserver.StateToSwing ? FootLandingOpportunityAudit.Phase.Lift : FootLandingOpportunityAudit.Phase.Unknown;

        private void ObserveLandingOpportunity(PhysicsStepContext step, int localFixed, float age, float gap,
            Quaternion actualRelative, Vector3 lowerAnkle, Vector3 footAnkle, in LegTurnStepEvidence leg, bool wasActive,
            in FootStanceOnlyAuthorizedContactLifecycle.EntryContext entry)
        {
            var timing = LandingObservationTiming.Run;
            using var measurement = timing.Measure(wasActive ? LandingObservationTiming.Stage.ObserverActive :
                LandingObservationTiming.Stage.ObserverInactive);
            try
            {
                string gait = _gameNativeGaitPhase.State;
                var phase = LandingPhase(gait);
                if (wasActive && timing.Compact)
                {
                    // Active steps need only the original clock and gait edge for the next inactive step.
                    _landingOpportunity.ObserveActive(step, _report.RuntimeSourceContext, localFixed,
                        phase, _gameNativeGaitPhase.CurrentStrongStanceSample, FormalStanceContactActive);
                    return;
                }
                var g = _stanceContactLifecycle.DiagnosticEntryGeometry;
                bool legMatches = leg.Matches(step, localFixed) && leg.Source.Matches(_report.RuntimeSourceContext);
                var path = g.LandingPath;
                bool parent = path.Valid && path.ParentPlacementValid && path.Step.Matches(step) &&
                    path.Source.Matches(_report.RuntimeSourceContext) && path.Fixed == localFixed;
                var prep = leg.LandingPreparation;
                float rawY = path.ParentRaw.y, referenceY = path.ParentReference.y, actualY = path.ParentActual.y;
                if (!parent && timing.Compact && g.Valid && legMatches && !leg.LandingInput.Prepared)
                    parent = LandingReferenceCapturePolicy.TryParentHeights(leg.LandingInput, step,
                        _report.RuntimeSourceContext, localFixed, out rawY, out referenceY, out actualY);
                // Values are captured before lifecycle enable/release. The diagnostic
                // selected-Box fallback does not qualify current probe identity; the
                // copied geometry survives ResetStanceHold without rewriting PRE_N.
                var controlRelative = ControlRelativeRotation;
                var sample = new FootLandingOpportunityAudit.Sample
                {
                    Step = step, Source = _report.RuntimeSourceContext, Fixed = localFixed,
                    SupportId = g.SupportId, FloorCenter = g.FloorCenter, FloorHalf = g.FloorHalf,
                    Gait = phase, SourceMotion = FootLandingOpportunityAudit.ClassifySource(legMatches ? leg.SourcePhase : null),
                    WasActive = wasActive, NowActive = FormalStanceContactActive, PrecontactOrigin = _stanceContactLifecycle.PrecontactEventOrigin, FootSide = _report.Side, Strong = _gameNativeGaitPhase.CurrentStrongStanceSample,
                    CurrentDepthLatch = _stanceContactLifecycle.CurrentDepthLatch, DepthLatchFixed = _stanceContactLifecycle.FirstMissDepthFixed,
                    FirstMiss = _stanceContactLifecycle.FirstMissThisStep, MissInProgress = _stanceContactLifecycle.MissInProgress,
                    OrdinaryEnabled = _stanceContactLifecycle.OrdinaryEnabledThisStep,
                    RecoveryEnabled = _stanceContactLifecycle.RecoveryEnabledThisStep,
                    Identity = _report.ContactIdentityCurrentQualified && g.SupportId != 0 &&
                        _report.ContactIdentityCurrentColliderInstanceId == g.SupportId,
                    FivePoint = _report.GroundGeometryReady && _report.GroundProbeHitCount == 5 &&
                        _report.GroundFootprintSameSurface && !_report.GroundColliderHasAttachedRigidbody &&
                        _report.GroundColliderInstanceId == g.SupportId,
                    Adopted = legMatches && prep.Applied && prep.Step.Matches(step) && prep.Source.Matches(_report.RuntimeSourceContext),
                    GeometryValid = g.Valid, MotionValid = g.MotionValid && g.LowestMotionValid,
                    TrackingValid = g.ReferencesValid && IsFinite(lowerAnkle) && IsFinite(footAnkle) &&
                        ValidSourceRotation(actualRelative) && ValidSourceRotation(controlRelative),
                    ParentValid = parent, FullFootprint = g.FullFootprint, SelectedBoxFallback = g.DiagnosticSelectedBox,
                    Min = g.MinClearance, PredictedMin = g.PredictedMinClearance, CornerVelocity = g.LowestCornerNormalVelocity,
                    AnchorGap = gap, SourceAge = age, RawMin = g.SourceMinClearance, ControlMin = g.ControlMinClearance,
                    AnkleDeltaY = footAnkle.y - lowerAnkle.y, RelativeErrorDegrees = Quaternion.Angle(actualRelative, controlRelative),
                    SourcePhase = legMatches ? leg.SourcePhase : null,
                    BoxReferencesValid = g.ReferencesValid,
                    KneeHeightsValid = legMatches && leg.KneeHeightsValid, KneeHeights = leg.KneeHeights,
                    AnkleHeightsValid = g.ReferencesValid && IsFinite(g.SourceAnkleY) && IsFinite(lowerAnkle) && IsFinite(footAnkle),
                    AnkleHeights = new Vector3(g.SourceAnkleY, lowerAnkle.y, footAnkle.y),
                    RawHipY = rawY, ReferenceHipY = referenceY, ActualHipY = actualY
                };
                var landingPhase = RightFormalTrace?.LandingPhase;
                if (landingPhase?.Tracking == true)
                {
                    try
                    {
                        var lifecycle = _stanceContactLifecycle;
                        var f = lifecycle.RetentionFrame;
                        f.Floor = _supportSurface != null && _supportSurface.MainRoomBox ? _supportSurface.SelectedId : 0;
                        var precontact = lifecycle.Precontact;
                        var close = precontact.ClosedOn(step, localFixed, out int origin);
                        if (precontact.Physical) origin = precontact.LinkedOrigin;
                        landingPhase.Observe(f, sample, origin, precontact.Physical, close, _handoffAnchorDelta);
                    }
                    catch { landingPhase.Fault(); }
                }
                _landingOpportunity.Observe(sample, timing.History);
            }
            catch { _landingOpportunity.Fault(); }
        }
    }
}
