using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private Rise LeftRiseTrace => _traceEnabled && RetentionRole==LeftReleaseContact.Role.Retain
            ? LandingObservationTiming.Run.LeftSupport : null;

        private int LeftRiseFloor() => _supportSurface!=null && _supportSurface.MainRoomBox ? _supportSurface.SelectedId : 0;

        private Rise.PreRow LeftRiseRow(in PhysicsStepContext step,int local,in LegTurnStepEvidence evidence)
        {
            var life=_stanceContactLifecycle;
            var f=life.RetentionFrame;
            if (f.Local!=local || !f.Step.Matches(step)) return default;
            f.Floor=LeftRiseFloor();
            return new Rise.PreRow { Frame=f, Lower=_lowerBody.GetInstanceID(), Authorized=_contactShadow.AuthorizedColliderId,
                Target=life.Retention.FollowingFormal ? life.Retention.Release.Local : 0,
                Ordinary=life.OrdinaryEnabledThisStep, Formal=FormalStanceContactActive,
                Motion=evidence.Matches(step,local) && evidence.Source.Matches(f.Source) ? evidence.SourcePhase : null,
                SourceRotation=_sampledFootRotation, RawGaitKnown=f.CurrentGait, RawGait=_gameNativeGaitPhase.CurrentEvidence,
                Gait=_gameNativeGaitPhase.State, Strong=f.CurrentGait && _gameNativeGaitPhase.CurrentStrongStanceSample,
                Life=_report.StanceContactLifecycleLastReason };
        }

        internal LeftTurnWeightRelief.Command SelectLeftStaticWeight(in PhysicsStepContext step, int local,
            Rigidbody upper, in LegTurnStepEvidence evidence)
        {
            if (!_traceEnabled || RetentionRole != LeftReleaseContact.Role.Retain) return default;
            var relief = LandingObservationTiming.Run.LeftWeight;
            if (relief?.Tracking != true) return default;
            var row = LeftRiseRow(step, local, evidence);
            return relief.Select(row, upper == null ? 0 : upper.GetInstanceID(), ExactAuthorizedStanceSupportLoadEligible &&
                StanceContactZeroFriction && CurrentAuthorizedSupportNormalValid() && _collider.enabled &&
                _contactShadow.Active && _contactShadow.RuntimeContractValid(_collider));
        }

        private void ObserveLeftRisePre(in PhysicsStepContext step,int local,bool exact,SingleLegChainReport leg,
            Rigidbody upper,bool upperApplied,bool lowerTransfer,in LegTurnStepEvidence evidence)
        {
            var audit=LeftRiseTrace;
            if (audit==null) return;
            var brake=LandingObservationTiming.Run.LeftLoaded;
            var relief = LandingObservationTiming.Run.LeftWeight;
            bool oldWindow=audit.Tracking || _stanceContactLifecycle.OrdinaryEnabledThisStep;
            if (!oldWindow && !exact && brake?.HasHistory!=true && relief?.Tracking!=true) return;
            using var cost=LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.LeftSupportRise);
            try
            {
                var p=LeftRiseRow(step,local,evidence);
                if (!p.Frame.Step.Valid) { if (oldWindow) audit.Fault(); brake?.Fault(); relief?.Close("MissingPre", local); return; }
                p.Known=!exact || (leg!=null && leg.RuntimeContext.Matches(step) && upper!=null &&
                    leg.KneeSupportReaction!=null && leg.KneeSupportReaction.CurrentFixed==local &&
                    leg.UpperSelfWeightSupport!=null && leg.UpperSelfWeightSupport.CurrentFixed==local);
                var loads = exact && p.Known ? ReadScheduledFootLoads(local, exact, leg, upper, upperApplied, lowerTransfer) : LeftHandoffAudit.Load.None;
                p.Full = loads == LeftHandoffAudit.Load.Full;
                p.Reduced = loads == (LeftHandoffAudit.Load.Full | LeftHandoffAudit.Load.ReducedTransfer);
                if (relief?.Tracking == true)
                {
                    var n = CurrentAuthorizedSupportNormalWorld;
                    relief.Receipt(p, loads, leg == null ? float.NaN : Vector3.Dot(leg.StanceLowerSelfWeightTransferCurrentForceWorld, n),
                        leg?.UpperSelfWeightSupport == null ? float.NaN : Vector3.Dot(leg.UpperSelfWeightSupport.CurrentUpperForce, n),
                        _report.StanceFootNativeGravityFootMass * Vector3.Dot(_report.StanceFootNativeGravityGravityWorld, n));
                }
                brake?.Pre(p,_stanceContactLifecycle.RecoveryEnabledThisStep);
                if (oldWindow) audit.Pre(p);
            }
            catch { audit.Fault(); brake?.Fault(); relief?.Close("ReadFault", local); }
        }

        private void ObserveLeftRiseSettled(in PhysicsStepContext step,int local,float lowerY,float footY,in LegTurnStepEvidence evidence)
        {
            var audit=LeftRiseTrace;
            var brake=_traceEnabled ? LandingObservationTiming.Run.LeftLoaded : null;
            var relief = LandingObservationTiming.Run.LeftWeight;
            if (audit==null || !audit.WantsSettled && brake?.WantsSettled!=true && relief?.NeedsEndpoint!=true) return;
            using var cost=LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.LeftSupportRise);
            try
            {
                // The new lifecycle frame has not yet been prepared. Bind the actual current pair
                // and source here; last step's RetentionFrame cannot identify the new endpoint.
                var f=new LeftReleaseContact.Frame { Step=step, Local=local, Source=_report.RuntimeSourceContext,
                    Root=_targetRoot.GetInstanceID(), Body=_body.GetInstanceID(), Floor=LeftRiseFloor(), Continuity=_pulseSourceContinuity };
                bool captured=_rockingTetherCoupling.TryGetSettledAnkleRise(local,lowerY,footY,out var solve);
                int lower=_lowerBody.GetInstanceID(), authorized=_contactShadow.AuthorizedColliderId;
                relief?.Settle(f, lower, authorized, captured, solve);
                var turn=audit.Settle(f,lower,authorized,captured,solve);
                if (turn.FiveLoaded) relief?.Seed(turn, f, lower, solve.After.magnitude);
                var points=new LeftLoadedAnkleAudit.Points { SourceRotation=_sampledFootRotation };
                if (brake?.NeedsJointPoints==true && evidence.MeasuredAnchors.Valid && evidence.Fixed==local &&
                    evidence.Step.Matches(step) && evidence.Source.Matches(f.Source))
                {
                    points.Knee=evidence.PhysicalLowerKnee-evidence.PhysicalUpperKnee;
                    points.Hip=evidence.MeasuredHipDelta;
                    points.Known=HipPointPairMobility.V(points.Knee) && HipPointPairMobility.V(points.Hip);
                }
                brake?.Settle(f,lower,authorized,captured,solve,points,turn);
            }
            catch { audit.Fault(); brake?.Fault(); relief?.Close("ReadFault", local); }
        }

        internal void ObserveCompletedBrakePeer(LeftLoadedAnkleAudit audit,in PhysicsStepContext step,int local)
        {
            if (!_traceEnabled || RetentionRole!=LeftReleaseContact.Role.Peer || _body==null || _lowerBody==null ||
                _targetRoot==null || _brakePeerLocal!=local-1 || LastCompletedControlFixedSequence!=_brakePeerLocal ||
                !_report.RuntimeContext.Matches(_brakePeerStep) || _brakePeerStep.Epoch!=step.Epoch ||
                _brakePeerStep.Sequence+1!=step.Sequence) return;
            var end=new LeftReleaseContact.Frame { Step=step, Local=local, Source=_report.RuntimeSourceContext,
                Root=_targetRoot.GetInstanceID(), Body=_body.GetInstanceID(), Floor=LeftRiseFloor(), Continuity=_pulseSourceContinuity };
            if (!end.ClockValid || end.Floor==0) return;
            var ankle=_lowerBody.transform.TransformPoint(_lowerAnkleAnchorLocal)-_body.transform.TransformPoint(_footAnkleAnchorLocal);
            if (!HipPointPairMobility.V(ankle)) return;
            var solve=new Rise.Solve { From=local-1, To=local, After=ankle };
            solve.ReadImpulse=_contactShadow.AuthorizedColliderId==end.Floor &&
                _rockingTetherCoupling.TryReadCompletedGround(local-1,out solve.GroundY);
            audit.PeerSettled(end,true,solve);
        }

        private void ObserveLeftRiseBoundary(in PhysicsStepContext step,int local,in LegTurnStepEvidence evidence,bool ankleStop)
        {
            var audit=LeftRiseTrace;
            var relief = LandingObservationTiming.Run.LeftWeight;
            if (audit==null || (!ankleStop && ((!audit.Tracking && relief?.Tracking!=true) || FormalStanceContactActive))) return;
            using var cost=LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.LeftSupportRise);
            try
            {
                var p=LeftRiseRow(step,local,evidence);
                if (!ankleStop || _report.AnkleConstraintInvalidReason == "ANKLE_TRANSLATION_TETHER_OVER_30MM")
                    relief?.Boundary(p, ankleStop);
                if (ankleStop)
                {
                    audit.Gate(p,_report.AnkleConstraintInvalidReason);
                    if (_report.AnkleConstraintInvalidReason=="ANKLE_TRANSLATION_TETHER_OVER_30MM")
                        LandingObservationTiming.Run.LeftLoaded?.Gate(p.Frame,p.Lower);
                }
                else
                {
                    audit.Lifecycle(p);
                    LandingObservationTiming.Run.LeftLoaded?.TurnRelease(p);
                }
            }
            catch { audit.Fault(); LandingObservationTiming.Run.LeftLoaded?.Fault(); relief?.Close("BoundaryFault", local); }
        }
    }
}
