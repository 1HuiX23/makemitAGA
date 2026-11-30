using System;
using System.Text;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Rejection = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Rejection;
using MissEnd = MakemitAGA.ActiveRagdollLab.Physics.LandingEventHistory.MissEnd;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Event denominators need only the latest qualifying step and a receipt for the open missed hold.
    // Multiple windows preceding the same landing must contribute one observation to that landing.
    internal sealed partial class LandingWindowOutcomes
    {
        internal void Observe(in Sample s, bool ready, bool sameSurface, bool newSwing,
            bool history, Rejection rejects, in RightKneePivot.Frame pivot)
        {
            var replay = s;
            replay.ReplayPivot = pivot;
            Observe(replay, ready, sameSurface, newSwing, history, rejects);
        }
    }
}
