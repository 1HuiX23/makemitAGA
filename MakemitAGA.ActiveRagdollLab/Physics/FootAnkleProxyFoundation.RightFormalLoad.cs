using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private RightFormalLoadAudit RightFormalTrace => _traceEnabled && RetentionRole == LeftReleaseContact.Role.Peer
            ? LandingObservationTiming.Run.RightFormal : null;

        private void ObserveRightFormal(RightFormalLoadAudit audit, in PhysicsStepContext step, int local, bool exact,
            SingleLegChainReport leg, Rigidbody upper, bool upperApplied, bool lowerTransfer, string motion)
        {
            var life = _stanceContactLifecycle;
            bool formal = FormalStanceContactActive;
            if (!formal && !audit.Following && !life.FirstMissThisStep) return;
            using var cost = LandingObservationTiming.Run.MeasureRight(LandingObservationTiming.Stage.RightFormalLoad,step,local);
            try
            {
                var f = life.RetentionFrame;
                if (!f.Step.Matches(step) || f.Local != local) { audit.Fault(); return; }
                f.Floor = _supportSurface != null && _supportSurface.MainRoomBox ? _supportSurface.SelectedId : 0;
                if (life.FirstMissThisStep || life.OrdinaryEnabledThisStep)
                    audit.NoteRightOpportunity(f, life.FirstMissThisStep);
                if (!formal && !audit.Following) return;

                var row = new RightFormalLoadAudit.Step {
                    Frame = f, Authorized = formal ? _contactShadow.AuthorizedColliderId : 0, Formal = formal,
                    LinkedPrecontact = life.PrecontactEventOrigin, Motion = motion, Gait = _gameNativeGaitPhase.State,
                    Life = _report.StanceContactLifecycleLastReason,
                    Strong = f.CurrentGait && _gameNativeGaitPhase.CurrentStrongStanceSample,
                    Identity = f.Floor != 0 && _report.ContactIdentityCurrentQualified &&
                        _report.ContactIdentityCurrentColliderInstanceId == f.Floor,
                    FivePoints = f.Floor != 0 && _report.GroundGeometryReady && _report.GroundProbeHitCount == 5 &&
                        _report.GroundFootprintSameSurface && _report.GroundColliderInstanceId == f.Floor &&
                        !_report.GroundColliderHasAttachedRigidbody,
                    GapY = _handoffAnchorDelta.y,
                    GapXZ = Mathf.Sqrt(_handoffAnchorDelta.x * _handoffAnchorDelta.x + _handoffAnchorDelta.z * _handoffAnchorDelta.z),
                    Min = float.NaN, Pred = float.NaN
                };
                var start = life.OrdinaryEnabledThisStep ? RightFormalLoadAudit.Start.Ordinary :
                    life.RecoveryEnabledThisStep ? RightFormalLoadAudit.Start.Recovery : RightFormalLoadAudit.Start.None;
                if (formal && row.Authorized != 0 && row.Authorized == f.Floor)
                {
                    if (_loadAdmission.Matches(step, local))
                    {
                        row.Base = _admissionBase; row.Gate = _loadAdmission.CurrentReason;
                        row.Ready = _loadAdmission.CurrentReady; row.Eligible = _loadAdmission.Eligible;
                    }
                    row.LoadsKnown = leg != null && leg.RuntimeContext.Matches(step) && upper != null &&
                        leg.KneeSupportReaction != null && leg.KneeSupportReaction.CurrentFixed == local &&
                        leg.UpperSelfWeightSupport != null && leg.UpperSelfWeightSupport.CurrentFixed == local;
                    if (row.LoadsKnown)
                    {
                        try { row.Loads = ReadScheduledFootLoads(local, exact, leg, upper, upperApplied, lowerTransfer); }
                        catch { row.LoadsKnown = false; }
                    }
                    CaptureRightFormalGeometry(ref row, audit.WantsDetail(start != RightFormalLoadAudit.Start.None));
                }
                else if (!formal && audit.Listening && f.Floor != 0)
                    CaptureRightFormalGeometry(ref row, true);
                audit.Pre(row,start,life.PrecontactProof);
            }
            catch { audit.Fault(); }
        }

        private void CaptureRightFormalGeometry(ref RightFormalLoadAudit.Step row, bool allowExtraRead)
        {
            var f = row.Frame;
            FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry g;
            string kind;
            if (_handoffGeometryLocal == f.Local && _handoffGeometryStep.Matches(f.Step))
            { g = _handoffGateGeometry; kind = "GATE"; }
            else
            {
                g = _stanceContactLifecycle.DiagnosticEntryGeometry;
                if (g.Valid && !g.DiagnosticSelectedBox && g.SupportId == f.Floor) kind = "ENTRY";
                else
                {
                    if (!allowExtraRead) return;
                    // A missing observer-only transform must not discard a real solver or callback receipt.
                    try { g = ReadAdmissionGeometry(f.Step, f.Local, f.Floor, f.Gap, f.Age); }
                    catch { row.GeometryReadFault = true; return; }
                    kind = "OBSERVER";
                }
            }
            if (!g.Valid || g.DiagnosticSelectedBox || g.SupportId != f.Floor) return;
            row.Geometry = kind; row.Inside = g.FullFootprint; row.Min = g.MinClearance;
            if (g.MotionValid) row.Pred = g.PredictedMinClearance;
        }
    }
}
