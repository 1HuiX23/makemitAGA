using MakemitAGA.ActiveRagdollLab.Runtime;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private BilateralFootTransitionTrace _releaseTrace;
        private BilateralFootTransitionTrace.Tick _releaseTick;
        internal LeftReleaseContact.Role RetentionRole => _stanceContactLifecycle.Retention.Selected;
        internal bool ReleaseReadyForSolve(in PhysicsStepContext step) => _stanceContactLifecycle.Retention.CanEnterSolve(step);
        internal bool NeedsReleasePeer => _stanceContactLifecycle.Retention.NeedsPeer;

        private void SubmitTransitionStep(BilateralFootTransitionTrace trace, int side, in BilateralFootTransitionTrace.Tick tick)
        {
            if (side == 0 && NeedsReleasePeer)
            {
                // The other foot may still be running. Publish the final collision state at bilateral commit.
                _releaseTrace = trace;
                _releaseTick = tick;
            }
            else trace.Submit(side, tick);
        }

        internal bool ResolveReleaseContact(in PhysicsStepContext step, FootAnkleProxyFoundation peer)
        {
            var life = _stanceContactLifecycle;
            if (!life.Retention.IsCurrentProposal(step, life.RetentionFrame, LastCompletedControlFixedSequence))
                return false;

            bool paired = peer != null && peer.RetentionRole == LeftReleaseContact.Role.Peer &&
                peer._stanceContactLifecycle.RetentionFrame.Step.Matches(step) &&
                peer.LastCompletedControlFixedSequence == peer._stanceContactLifecycle.RetentionFrame.Local &&
                peer._stanceContactLifecycle.ReleasedToSwing && !peer._contactShadow.Active &&
                life.Retention.MatchesPeer(step, peer._stanceContactLifecycle.Retention.Release, peer.LastCompletedControlFixedSequence);
            bool ok = life.ResolveRetention(paired, _contactShadow, _report);
            ConfirmHandoffProposal(step, ok && life.Retention.Physical && !life.Retention.Pending && life.Retention.ReadyForSolve(step));
            UpdateStaticState();
            var trace = _releaseTrace;
            _releaseTrace = null;
            if (ok && trace != null && _releaseTick.Step.Matches(step))
            {
                _releaseTick.Precontact = life.UnloadedCollider;
                _releaseTick.EventFloor = life.UnloadedCollider ? _contactShadow.AuthorizedColliderId : 0;
                try { trace.Submit(0, _releaseTick); }
                catch { trace.Fault(); }
            }
            return ok;
        }
    }
}
