using System;
using System.Globalization;
using MakemitAGA.ActiveRagdollLab.Runtime;
using MakemitAGA.ActiveRagdollLab.Model;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // V142 observes every inactive pre-lifecycle sample, including unadopted
    // preparation. Criteria below are diagnostic screens, NEVER contact permission.
    // No native read, second clock, force, collider operation or per-step formatting.
    internal sealed partial class FootLandingOpportunityAudit
    {
        [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Auto)]
        internal partial struct Sample
        {
            internal RightKneePivot.Frame ReplayPivot;
            internal EarlyLandingWindow.Foot EarlyFoot;
            internal EarlyLandingWindow.Signal EarlySignal;
            internal int EarlyOrigin;
            internal SwingKneeCandidate.Result SwingCandidate;
            internal bool ParentHeightMeasured, ParentHeightRequested;
            internal int RightWarningOrigin;
            internal bool RightLandingObserved;
            internal RightFootLandingWindow.Readback RightLandingRead;
            internal RightThighWindow.Signal RightThigh;
        }

        internal void Observe(in Sample sample, bool history, in RightKneePivot.Frame pivot)
        {
            var replay = sample;
            replay.ReplayPivot = pivot;
            Observe(replay,history);
        }
    }
}
