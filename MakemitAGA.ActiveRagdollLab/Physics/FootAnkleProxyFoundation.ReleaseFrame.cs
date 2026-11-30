using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private void PrepareReleaseFrame(in PhysicsStepContext step, int local, float age, float gap, Vector3 ankle, bool idle)
        {
            var life = _stanceContactLifecycle;
            var guard = life.Retention;
            if (guard.Selected == LeftReleaseContact.Role.Off) return;
            var gait = _gameNativeGaitPhase.CurrentEvidence;
            var ground = _soleRequalification.CurrentGroundCollider;
            int floor = _contactShadow.AuthorizedColliderId;
            var f = new LeftReleaseContact.Frame {
                Step = step, Source = _report.RuntimeSourceContext, Local = local, Floor = floor, Root = _pulseRootId,
                Body = _pulseBodyId, Continuity = _pulseSourceContinuity, FreshSequence = _pulseSourceReady,
                Age = age, Ankle = ankle, Gap = gap, Min = float.NaN, CornerV = float.NaN,
                CurrentGait = _gameNativeGaitPhase.CurrentPhaseFixed == local &&
                    _gameNativeGaitPhase.State != FootGameNativeLocomotionPhaseObserver.StateUnknown,
                TangentOnly = gait.Swing == FootGaitEvidence.Trigger.Tangential, SourceNormal = gait.SignedNormal
            };
            if (guard.Physical || (_gameNativeGaitPhase.State == FootGameNativeLocomotionPhaseObserver.StateToSwing && FormalStanceContactActive))
                f.Exact = floor != 0 && _supportSurface != null && _supportSurface.MainRoomBox && floor == _supportSurface.SelectedId &&
                    ground != null && ground == _supportSurface.SelectedCollider && ground == _contactShadow.AuthorizedCollider &&
                    _report.ContactIdentityCurrentQualified && _report.ContactIdentityCurrentColliderInstanceId == floor &&
                    _report.GroundGeometryReady && gait.Hits == 5 && gait.Same && gait.Surface == floor &&
                    !_report.GroundColliderHasAttachedRigidbody && _report.GroundFootprintMinNormalDotReferenceUp >= FootGroundIdentityReading.MinDot &&
                    _report.GroundFootprintMinNormalDotReferenceUp <= 1.0001f && _contactShadow.RuntimeContractValid(_collider);
            life.RetentionFrame = f;
            guard.FormalSolve(f, idle && FormalStanceContactActive);
        }
    }
}
