using MakemitAGA.ActiveRagdollLab.Runtime;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class BilateralLegCoordinator
    {
        // In DynamicHip, LegPrepare only queues the hip commands. Each continuation runs
        // its foot controller and captures the current solve's unloaded receipt.
        private bool CompleteHipControllersAndRelease(PhysicsStepContext step, SingleLegShadowChain left, SingleLegShadowChain right)
        {
            string failure = "HIP_CONTROLLER_CONTINUATION_FAILED";
            try
            {
                // PhysX has finished the preceding solve. A failure in either continuation can
                // quiesce both feet, so read the actual right endpoint before entering either one.
                right.ObserveCompletedBrakePeer(step);
                if (!_primary.CompleteHipControllerStep(step) || !_secondary.CompleteHipControllerStep(step) ||
                    !DriveEnabled || AnyDriveAborted)
                    return false;

                failure = "LEFT_RELEASE_PAIR_COMMIT_FAILED";
                if (left.NeedsReleasePeer && !left.ResolveReleaseContact(step, right))
                    return false;

                failure = "LEFT_RELEASE_UNVERIFIED_BEFORE_SOLVE";
                if (!left.ReleaseReadyForSolve(step))
                    return false;

                failure = null;
                return true;
            }
            finally
            {
                // A child may have reserved the physical collider before the other child fails.
                if (failure != null) FailCloseStanceContactIsolation(failure);
            }
        }
    }
}
