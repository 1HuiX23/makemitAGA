using MakemitAGA.ActiveRagdollLab.Runtime;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private readonly StanceLoadAdmission _loadAdmission = new StanceLoadAdmission();
        internal bool StanceLoadAdmissionSelected => _loadAdmission.Selected;
        private string _admissionBase;
        private bool BaseAuthorizedStanceLoadEligible => ReadAdmissionBase(out _);
        private bool ReadAdmissionBase(out string reason)
        {
            if (!FormalStanceContactActive) reason = "FORMAL_OFF";
            else if (_stanceContactLifecycle.AwaitingFormalCallback) reason = "AWAIT_FRESH_FORMAL_CALLBACK";
            else if (!_report.ContactShadowCurrentContactActive) reason = "NO_ACTIVE_CALLBACK";
            else if (!CurrentAuthorizedSupportNormalValid()) reason = "NO_AUTHORIZED_NORMAL";
            else if (!_stanceContactFrictionIsolation.ZeroFriction) reason = "FRICTION";
            else { reason = "READY"; return true; }
            return false;
        }

        private bool UpdateStanceLoadAdmission(PhysicsStepContext step, int local, float anchorGap, float sourceAge)
        {
            bool eligible = ReadAdmissionBase(out _admissionBase);
            int support = _contactShadow.AuthorizedColliderId;
            FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry geometry = default;
            // Only the pending live gate consumes this geometry. An audit can later reuse the same receipt.
            if (eligible && _loadAdmission.NeedsGeometry(support))
            {
                geometry = ReadAdmissionGeometry(step, local, support, anchorGap, sourceAge);
                if (_traceEnabled && (_stanceContactLifecycle.Retention.Selected == LeftReleaseContact.Role.Retain || RightFormalTrace != null))
                {
                    _handoffGateGeometry = geometry;
                    _handoffGeometryStep = step;
                    _handoffGeometryLocal = local;
                }
            }
            if (_loadAdmission.Step(_traceEnabled, step, local, support, eligible, geometry)) return true;
            _report.Finite = false; _report.Detail = _loadAdmission.Issue;
            return false;
        }

        private FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry ReadAdmissionGeometry(
            PhysicsStepContext step, int local, int support, float anchorGap, float sourceAge)
        {
            var context = new FootStanceOnlyAuthorizedContactLifecycle.EntryContext
            {
                FixedSequence = local, Center = _body.worldCenterOfMass,
                Velocity = _body.velocity, AngularVelocity = _body.angularVelocity,
                AnchorGap = anchorGap, SourceAge = sourceAge
            };
            context.MotionValid = IsFinite(context.Center) && IsFinite(context.Velocity) && IsFinite(context.AngularVelocity);
            return FootStanceOnlyAuthorizedContactLifecycle.CaptureEntryGeometry(
                _collider, _supportSurface, support, context, step.Dt);
        }
    }
}
