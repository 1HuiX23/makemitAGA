using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private Audit _handoffAudit;
        private Audit.Row _controlHandoff;
        internal LeftHandoffActuation HeightControl { get; private set; } = new LeftHandoffActuation();

        internal bool TryGetHandoff(in PhysicsStepContext step, out Audit.Row row)
        {
            row=_controlHandoff;
            if (!row.Frame.Step.Matches(step) || row.Frame.Local!=LastCompletedControlFixedSequence) return false;
            var guard=_stanceContactLifecycle.Retention;
            if (row.Phase==Audit.Phase.Retained) return guard.ReadyForSolve(step);
            return guard.FollowingFormal && row.Formal &&
                (row.Phase==Audit.Phase.Ordinary || row.Phase==Audit.Phase.Formal || row.Phase==Audit.Phase.Recovery);
        }
        private Vector3 _handoffAnchorDelta;
        private PhysicsStepContext _handoffGeometryStep;
        private int _handoffGeometryLocal;
        private FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry _handoffGateGeometry;

        private void ConfirmHandoffProposal(in PhysicsStepContext step, bool retained)
        {
            if (_controlHandoff.Phase==Audit.Phase.Proposal && _controlHandoff.Frame.Step.Matches(step))
                _controlHandoff.Phase=retained ? Audit.Phase.Retained : Audit.Phase.None;
            if (_handoffAudit == null) return;
            try { _handoffAudit.Confirm(step, retained); }
            catch { _handoffAudit.Fault(); }
        }

        // Only called in the left Retain arm after all same-step serial commands are available.
        private void AuditLeftHandoff(in PhysicsStepContext step, int local, bool exact, bool retainedLoad,
            SingleLegChainReport leg, Rigidbody upper, bool upperApplied, bool lowerTransfer, string sourcePhase)
        {
            _controlHandoff=default;
            try
            {
                var life = _stanceContactLifecycle;
                var guard = life.Retention;
                bool formal = FormalStanceContactActive;
                bool stop = exact && sourcePhase == "STOP" && !guard.FollowingFormal && !guard.Physical;
                var audit = _handoffAudit ??= new Audit(physicalComparison: true, arm: LandingObservationTiming.Run.HipArmLabel);
                Audit.Phase phase = Audit.Phase.None;
                if (guard.Physical) phase = guard.Pending ? Audit.Phase.Proposal : Audit.Phase.Retained;
                else if (guard.FollowingFormal && formal)
                    phase = life.OrdinaryEnabledThisStep ? Audit.Phase.Ordinary :
                        life.RecoveryEnabledThisStep ? Audit.Phase.Recovery : Audit.Phase.Formal;
                else if (audit.Tracking && !formal && !life.UnloadedCollider) phase = Audit.Phase.Boundary;
                else if (!audit.Tracking && stop && audit.NeedsControl) phase = Audit.Phase.StopControl;
                if (phase == Audit.Phase.None && !audit.NeedsNext) return;

                var f = life.RetentionFrame;
                int floor = _supportSurface != null && _supportSurface.MainRoomBox ? _supportSurface.SelectedId : 0;
                if (!f.Step.Matches(step) || f.Local != local) { audit.Fault(); return; }
                // On the release boundary the selected static floor remains measurable with the collider off.
                // Keep its identity separate from actual collision authority.
                f.Floor = floor;
                var row = new Audit.Row {
                    Frame = f, Phase = phase, Origin = phase == Audit.Phase.StopControl ? local : guard.Release.Local,
                    Authorized = _contactShadow.Active ? _contactShadow.AuthorizedColliderId : 0,
                    SourcePhase = sourcePhase, Gait = _gameNativeGaitPhase.CurrentEvidence, GaitState = _gameNativeGaitPhase.State,
                    Formal = formal, Strong = _gameNativeGaitPhase.CurrentStrongStanceSample, Delta = _handoffAnchorDelta,
                    KnownGap = IsFinite(_handoffAnchorDelta),
                    Life = _report.StanceContactLifecycleLastReason,
                    Base = !formal ? "FORMAL_OFF" : life.AwaitingFormalCallback ? "AWAIT_FRESH_FORMAL_CALLBACK" :
                        !_report.ContactShadowCurrentContactActive ? "NO_ACTIVE_CALLBACK" : !CurrentAuthorizedSupportNormalValid() ? "NO_AUTHORIZED_NORMAL" :
                        !_stanceContactFrictionIsolation.ZeroFriction ? "FRICTION" : "READY",
                    HasLiveLoad = guard.FollowingFormal, LiveLoaded = retainedLoad
                };
                if (_loadAdmission.Matches(step, local))
                {
                    row.Gate = _loadAdmission.CurrentReason; row.Ready = _loadAdmission.CurrentReady;
                    row.GateEligible = _loadAdmission.Eligible;
                }
                row.Loads = ReadScheduledFootLoads(local, exact, leg, upper, upperApplied, lowerTransfer);

                bool gateRead = _handoffGeometryLocal == local && _handoffGeometryStep.Matches(step) &&
                    _handoffGateGeometry.SupportId == floor && floor != 0;
                var g = gateRead ? _handoffGateGeometry : ReadAdmissionGeometry(step, local, floor, f.Gap, f.Age);
                row.Measured = floor != 0 && g.SupportId == floor && g.Valid;
                row.Predicted = row.Measured && g.MotionValid;
                row.Geometry = gateRead ? "GATE" : row.Measured ? "OBSERVER" : "UNAVAILABLE";
                row.Min = g.MinClearance; row.Pred = g.PredictedMinClearance; row.Inside = g.FullFootprint;
                if (guard.Physical || guard.FollowingFormal) _controlHandoff=row;
                if (row.Measured && (audit.NeedsNext || phase==Audit.Phase.Proposal || phase==Audit.Phase.StopControl))
                    row.Material=CaptureHandoffMaterial(g);
                audit.Pre(row);
                if (phase == Audit.Phase.Ordinary && guard.FollowingFormal)
                    LandingObservationTiming.Run.RightFormal?.LandingPhase?.Begin(guard.Release.Local, f);
                if (audit.ClosedOrdinaryOrigin > 0)
                    LandingObservationTiming.Run.RightFormal?.NoteLeftRelease(audit.ClosedOrdinaryOrigin, row.Frame);
            }
            catch { _handoffAudit?.Fault(); }
        }

        private Audit.Load ReadScheduledFootLoads(int local, bool exact, SingleLegChainReport leg,
            Rigidbody upper, bool upperApplied, bool lowerTransfer)
        {
            var loads = leg.LeftStaticWeightCommand.Reduced ? Audit.Load.ReducedTransfer : Audit.Load.None;
            if (exact) loads |= Audit.Load.Exact;
            if (_collider.enabled) loads |= Audit.Load.Collider;
            if (_body.useGravity && _report.StanceFootNativeGravityCurrentApplied &&
                _report.StanceFootNativeGravityCurrentScheduledFixed == local) loads |= Audit.Load.Foot;
            if (_lowerBody.useGravity && leg.StanceLowerNativeGravityCurrentApplied &&
                leg.StanceLowerNativeGravityCurrentScheduledFixed == local) loads |= Audit.Load.Lower;
            if (upper != null && upper.useGravity && upperApplied) loads |= Audit.Load.Upper;
            if (lowerTransfer && leg.StanceLowerSelfWeightTransferCurrentFixed == local) loads |= Audit.Load.LowerPair;
            if (UpperSelfWeightSupportNormalLoadTransferIsolation.DynamicCommandMatches(leg.UpperSelfWeightSupport,
                leg, _report, local, true)) loads |= Audit.Load.UpperPair;
            if (leg.KneeSupportReaction != null && leg.KneeSupportReaction.CurrentApplied &&
                leg.KneeSupportReaction.CurrentNormalConstraint && leg.KneeSupportReaction.CurrentFixed == local) loads |= Audit.Load.Knee;

            return loads;
        }

        // Optional transform access must not discard the native load/callback ledger.
        private HandoffMaterial CaptureHandoffMaterial(in FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry g)
        {
            try
            {
                var matrix=_collider.transform.localToWorldMatrix;
                var half=g.LocalBoxSize*.5f;
                return new HandoffMaterial {
                    Collider=_collider.GetInstanceID(), LocalCenter=g.LocalBoxCenter, LocalHalf=half,
                    Center=matrix.MultiplyPoint3x4(g.LocalBoxCenter),
                    X=matrix.MultiplyVector(Vector3.right*half.x), Y=matrix.MultiplyVector(Vector3.up*half.y),
                    Z=matrix.MultiplyVector(Vector3.forward*half.z)
                };
            }
            catch { return new HandoffMaterial { Fault=true }; }
        }
    }
}
