using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        // Native entry and the existing two-sample preview have already had first refusal.
        // Read the issued shoe wrench here, after all free-shoe writers and before PhysX.
        private bool CompleteRightCrossing(in PhysicsStepContext step, int local, Vector3 foot, Vector3 lower,
            Quaternion rotation, in LegTurnStepEvidence leg)
        {
            var life = _stanceContactLifecycle;
            var preview = life.Precontact;
            if (!preview.WantsIssuedCrossing(step,local) || life.UnloadedCollider || _contactShadow.Active ||
                life.OrdinaryEnabledThisStep || life.RecoveryEnabledThisStep || life.FirstMissThisStep ||
                preview.ClosedOn(step,local,out _) != RightFootPrecontact.End.None || life.MissInProgress || life.CurrentDepthLatch != 0 || !life.HasSelectedEntryGeometry(local) ||
                LastCompletedControlFixedSequence != local || !_report.RuntimeContext.Matches(step) ||
                !leg.Matches(step,local) || !leg.Source.Matches(_report.RuntimeSourceContext) || leg.SourcePhase != "STEADY")
                return true;

            Collider ground;
            float issued;
            bool inside;
            preview.NoteCrossingReadAttempt();
            try
            {
                if (!TryReadFreeShoeCrossing(step, local, foot, lower, rotation, out ground, out issued, out inside))
                    return true;
            }
            catch (System.Exception)
            {
                // Losing an optional prediction leaves the pair off. Native writes occur below this boundary.
                preview.NoteCrossingReadFault();
                return true;
            }
            preview.NoteCrossingProjection();
            if (issued > 0f || !inside) return true;
            return life.FinishIssuedCrossing(step, local, issued, inside, ground, _contactShadow, _collider,
                _targetRoot, _report, _stanceContactFrictionIsolation);
        }

        private bool TryReadFreeShoeCrossing(in PhysicsStepContext step, int local, Vector3 foot, Vector3 lower,
            Quaternion rotation, out Collider ground, out float issuedMin, out bool inside)
        {
            var life = _stanceContactLifecycle;
            issuedMin = float.NaN;
            inside = false;
            ground = _soleRequalification.CurrentGroundCollider;
            ref readonly var g = ref life.SelectedEntryGeometry;
            var identity = life.RetentionFrame;
            if (_supportSurface == null || !_supportSurface.MainRoomBox || ground == null || ground != _supportSurface.SelectedCollider ||
                g.SupportId != _supportSurface.SelectedId || !g.FullFootprint || g.DiagnosticSelectedBox || _body == null ||
                _lowerBody == null || _targetRoot == null || identity.Body != _body.GetInstanceID() ||
                identity.Root != _targetRoot.GetInstanceID() || _approachLowerId != _lowerBody.GetInstanceID() ||
                !ReleasedShoeUnloaded || !_ankleDrive.DynamicActive || _ankleConstraint.CharacterJointArm ||
                _ankleJoint != null || _body.isKinematic || _lowerBody.isKinematic ||
                _body.constraints != RigidbodyConstraints.None || _lowerBody.constraints != RigidbodyConstraints.None ||
                !_ankleConstraint.TryReadIssuedAcceleration(local, out var acceleration)) return false;
            var box = new RightKneePivot.Frame {
                Dt = step.Dt, Box = g.MinClearance, FootR = rotation, FootAnkle = foot, LowerAnkle = lower,
                Center = Vector3.Scale(g.LocalBoxCenter-_footAnkleAnchorLocal,g.BoxScale),
                Half = Vector3.Scale(g.LocalBoxSize,g.BoxScale)*.5f, FloorCenter = g.FloorCenter, FloorHalf = g.FloorHalf
            };
            var pose = new RightFootLandingForecast.Pose { Box = box, Com = _body.worldCenterOfMass,
                Velocity = _body.velocity, W = _body.angularVelocity };
            if (!RightFootLandingForecast.ProjectIssued(pose, ReadIssuedFootMotion(pose,acceleration), out var issued)) return false;
            issuedMin = issued.Box;
            inside = FootBoxGeometry.Inside(issued.Foot,issued.R,box.Center,box.Half,box.FloorCenter,box.FloorHalf);
            return true;
        }
    }
}
