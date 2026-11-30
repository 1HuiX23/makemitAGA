using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private PhysicsStepContext _brakePeerStep;
        private int _brakePeerLocal;
        private bool _brakePeerExact, _brakePeerUpper, _brakePeerLower;

        internal bool BrakePeerMask(in PhysicsStepContext step,int local,SingleLegChainReport leg,Rigidbody upper,
            out LeftHandoffAudit.Load mask)
        {
            mask=default;
            if (!_brakePeerStep.Matches(step) || _brakePeerLocal!=local || LastCompletedControlFixedSequence!=local ||
                leg==null || !leg.RuntimeContext.Matches(step) || upper==null || leg.KneeSupportReaction?.CurrentFixed!=local ||
                leg.UpperSelfWeightSupport?.CurrentFixed!=local) return false;
            mask=ReadScheduledFootLoads(local,_brakePeerExact,leg,upper,_brakePeerUpper,_brakePeerLower);
            return true;
        }

        internal bool OwnsLoadedFoot(in LeftReleaseContact.Frame f) =>
            RetentionRole==LeftReleaseContact.Role.Retain && ExactAuthorizedStanceSupportLoadEligible &&
            _body!=null && !_body.isKinematic && _body.GetInstanceID()==f.Body && _targetRoot!=null &&
            _targetRoot.GetInstanceID()==f.Root && LeftRiseFloor()==f.Floor && _contactShadow.AuthorizedColliderId==f.Floor;

        internal bool PublishLoadedKnee(int local,Vector3 net,Vector3 upperForce) =>
            _rockingTetherCoupling.PublishLoadedKnee(local,net,upperForce);

        internal bool LoadedKneeLedger(in PhysicsStepContext step,int local,out FootContactRockingTetherCouplingObserver.NormalLoad ledger)
        {
            ledger=default;
            return LastCompletedControlFixedSequence==local && _report.RuntimeContext.Matches(step) &&
                _stanceContactFrictionIsolation.ZeroFriction && CurrentAuthorizedSupportNormalValid() &&
                _rockingTetherCoupling.TryGetLoadedCommand(local,out ledger) && ledger.Dt==step.Dt &&
                RightThighTracking.Same(ledger.FootTetherWorld,_report.AnkleConstraintCurrentAppliedAccelerationWorld*(ledger.FootMass*ledger.Dt));
        }
    }

    internal sealed partial class SingleLegShadowChain : Brake.IPair
    {
        internal void ObserveCompletedBrakePeer(in PhysicsStepContext step)
        {
            var audit=LandingObservationTiming.Run.LeftLoaded;
            if (audit==null || !audit.WantsPeer(step) || !_runtimeStep.Matches(step) || !_driveEnabled) return;
            try { _footFoundation?.ObserveCompletedBrakePeer(audit,step,_fixedUpdateSequence); }
            catch { /* Leave the endpoint unread. The physical stop has priority. */ }
        }

        // The right-shoe owner and the pelvis have already returned their current decision.
        internal Brake.Issue CompleteLoadedAnkleBrake(in PhysicsStepContext step,SingleLegShadowChain right,bool pulse,
            RightFirstReadyRescue.Result rightIssue,string arm)
        {
            var audit=LandingObservationTiming.Run.LeftLoaded;
            if (audit==null || !audit.TrySchedule(step,_fixedUpdateSequence,out var p)) return Brake.Issue.None;
            using var time=LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.LeftLoadedBrake);
            var c=new Brake.Context { Frame=p.Frame, Lower=p.Lower, RightLocal=right._fixedUpdateSequence,
                PelvisPulse=pulse, RightDecision=rightIssue, Concurrent=pulse || RightFirstReadyRescue.WroteOrAttempted(rightIssue), LeftStrong=p.Frame.CurrentGait && p.Strong };
            try
            {
                c.Upper=_upperBody.GetInstanceID();
                c.Right=right._footFoundation.HeightPeer(step,c.RightLocal);
                c.PeerMaskKnown=right._footFoundation.BrakePeerMask(step,c.RightLocal,right._report,right._upperBody,out c.RightMask);
                if (_hipAnchorPair.TryGetCommittedInput(step,out _) && right._hipAnchorPair.TryGetCommittedInput(step,out _))
                {
                    var hip=_hipAnchorPair.Report.Current;
                    c.Hips=LeftHandoffHeight.Hip.Pair(hip,right._hipAnchorPair.Report.Current,step,_fixedUpdateSequence,c.RightLocal);
                    c.Hip=hip.ChildPoint-hip.ParentPoint; c.HipV=hip.ChildV-hip.ParentV;
                }
                var knee=_kneeCharacterJointResponseIsolation;
                if (_runtimeStep.Matches(step) && _runtimeSource.Matches(p.Frame.Source) && _report.FixedUpdateSequence==p.Frame.Local &&
                    _lowerBody.GetInstanceID()==p.Lower && !_lowerBody.isKinematic && !_upperBody.isKinematic && knee.Enabled &&
                    knee.CurrentSupportNormalConstraint && !knee.DeferredForcePending && knee.CurrentAnchorValid &&
                    _legTurnCurrent.Fixed==p.Frame.Local && _legTurnCurrent.Step.Matches(step) && _legTurnCurrent.Source.Matches(p.Frame.Source) &&
                    _legTurnCurrent.MeasuredAnchors.Valid && _footFoundation.LoadedKneeLedger(step,p.Frame.Local,out var d))
                {
                    c.Raw=knee.CurrentRawAccelerationWorld; c.Issued=knee.CurrentAppliedAccelerationWorld;
                    c.Cap=KneeCharacterJointResponseIsolation.TetherMaxAcceleration;
                    c.KneeLimit=KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters;
                    c.HipLimit=HipCharacterJointResponseIsolation.TetherAnchorValidityMeters;
                    c.Normal=d.PreNormal; c.Mass=d.LowerMass; c.UpperMass=_upperBody.mass;
                    c.UpperDrag=_upperBody.drag; c.LowerDrag=d.LowerDrag;
                    c.KneeImpulse=d.KneeWorld; c.UpperImpulse=d.KneeReactionUpperWorld;
                    c.LowerV=d.PreLowerV; c.KnownImpulse=d.LowerKnownWorld;
                    c.FootIssued=d.FootTetherWorld/(d.FootMass*d.Dt);
                    var lower=_legTurnCurrent.PhysicalLowerKnee; var upper=_legTurnCurrent.PhysicalUpperKnee;
                    c.Knee=lower-upper;
                    c.KneeV=_lowerBody.GetPointVelocity(lower)-_upperBody.GetPointVelocity(upper);
                    c.Commands=RightThighTracking.Same(c.Knee,-knee.CurrentPositionErrorWorld) &&
                        RightThighTracking.Same(c.Hip,_legTurnCurrent.MeasuredHipDelta);
                }
            }
            catch { c.Commands=false; }
            var baseline=Brake.ForArm(arm);
            var result=audit.DecidePhysical(c,baseline,this,baseline,Brake.ReserveForArm(arm));
            c.OnPhysicalTrajectory=audit.PhysicalTrajectory;
            try { audit.Context(c); }
            catch
            {
                bool wrote=Brake.Attempted(result);
                if (wrote && !Brake.Failed(result)) result=audit.FailPhysicalEvidence();
                audit.Fault();
            }
            return result;
        }

        bool Brake.IPair.Owns(in Brake.Context c)
        {
            var f=c.Frame;
            var reaction=_kneeSupportReaction.Report;
            return _driveEnabled && _traceEnabled && _runtimeStep.Matches(f.Step) && _runtimeSource.Matches(f.Source) &&
                _fixedUpdateSequence==f.Local && _footFoundation.OwnsLoadedFoot(f) &&
                _lowerBody!=null && _upperBody!=null && !_lowerBody.isKinematic && !_upperBody.isKinematic &&
                _lowerBody.GetInstanceID()==c.Lower && _upperBody.GetInstanceID()==c.Upper &&
                _lowerBody.mass==c.Mass && _upperBody.mass==c.UpperMass && _lowerBody.drag==c.LowerDrag && _upperBody.drag==c.UpperDrag &&
                _kneeSupportReaction.CanAmend(f.Local) &&
                _kneeCharacterJointResponseIsolation.CurrentAnchorValid && DynamicKneeCouplingMatches() &&
                RightThighTracking.Same(c.Normal,reaction.CurrentNormalWorld) &&
                RightThighTracking.Same(c.UpperImpulse,reaction.CurrentUpperForceWorld*f.Step.Dt) &&
                RightThighTracking.Same(c.Issued,_kneeCharacterJointResponseIsolation.CurrentAppliedAccelerationWorld) &&
                _footFoundation.LoadedKneeLedger(f.Step,f.Local,out var ledger) &&
                RightThighTracking.Same(ledger.KneeWorld,c.KneeImpulse) && RightThighTracking.Same(ledger.LowerKnownWorld,c.KnownImpulse);
        }

        void Brake.IPair.AddLower(Vector3 acceleration) => _kneeCharacterJointResponseIsolation.AddLoadedBrake(_lowerBody,acceleration);
        void Brake.IPair.AddUpper(Vector3 force) => _kneeSupportReaction.AddBrakeReaction(_upperBody,force);

        void Brake.IPair.Publish(in Brake.Context c,Vector3 net,Vector3 upperNetForce)
        {
            _kneeCharacterJointResponseIsolation.PublishLoadedBrake(net,_report);
            _kneeSupportReaction.PublishBrake(upperNetForce,c.Mass*Vector3.Dot(net,c.Normal),c.Frame.Step.Dt);
            if (!_footFoundation.PublishLoadedKnee(c.Frame.Local,net,upperNetForce) || !DynamicKneeCouplingMatches())
                throw new System.InvalidOperationException("LOADED_KNEE_PAIR_PUBLICATION_FAILED");
        }
    }
}
