using MakemitAGA.ActiveRagdollLab.Runtime;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightShinLandingBudget;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class SingleLegShadowChain
    {
        // Both leg controllers, hip pairs and receiver have committed. Only a retained
        // right PRE requests this read; a missing observer receipt never aborts physics.
        internal void ObserveRightShinLanding(in PhysicsStepContext step,Trace trace,bool pulseApplied)
        {
            var replay=trace.PendingRightShin(step,_fixedUpdateSequence,out var t);
            if (replay==null) return;
            using var cost=LandingObservationTiming.Run.Measure(LandingObservationTiming.Stage.RightShinLanding);
            Budget.Receipt read=default;
            try
            {
                var f=_footFoundation.HandoffFrame(t,_legTurnCurrent);
                if (!f.Valid || !f.Anchors.Valid || !_legTurnCurrent.HasChainAnchors(step,t.Source.Clock,t.Local,t.Body,t.Coordination.Lower) ||
                    f.FootId!=t.Body || f.LowerId!=t.Coordination.Lower || f.UpperId!=t.Coordination.Upper ||
                    _legTurnCurrent.ChainParentId!=t.Coordination.Parent ||
                    !RightThighTracking.Same(f.Anchors.LowerKnee-f.Anchors.UpperKnee,t.Coordination.KneeDelta))
                    read.Issue="MissingMatchedAnchors";
                else
                {
                    read.Measured=true; read.UpperHip=f.Anchors.UpperHip;
                    read.UpperKnee=f.Anchors.UpperKnee; read.LowerKnee=f.Anchors.LowerKnee;
                    if (pulseApplied) read.Issue="ConcurrentHipPulse";
                    else if (!_footFoundation.ReadHandoffMotion(t,f,out var m) || !m.MeasuredLowerTransport)
                        read.Issue="MissingFreeMeasuredTransport";
                    else if (t.IssuedShoe?.Matches(t)!=true || !t.IssuedShoe.Predicted || m.Tether.IssuedLocal!=t.Local ||
                        m.Tether.BaseCap!=t.IssuedShoe.Motion.Tether.BaseCap || m.Tether.SelectedCap!=t.IssuedShoe.Motion.Tether.SelectedCap ||
                        m.LinearDrag!=t.IssuedShoe.Motion.LinearDrag || !RightThighTracking.Same(m.Tether.Raw,t.IssuedShoe.Motion.Tether.Raw) ||
                        !RightThighTracking.Same(m.AppliedLinearA,t.IssuedShoe.Motion.AppliedLinearA) ||
                        !RightThighTracking.Same(m.Angular.Drive,t.IssuedShoe.Motion.Angular.Drive))
                        read.Issue="ShoeReceiptChanged";
                    else
                    {
                        read.Shin=ReadUnloadedShinCommand(step,t.Source.Clock,f,m);
                        if (read.Shin.State!=LeftShinForecast.Status.Predicted) read.Issue=read.Shin.State.ToString();
                        else if (!(read.Shin.Knee.Cap>0f)) read.Issue="MissingFreeKneeLaw";
                    }
                }
            }
            catch { read.Issue="CaptureFault"; }
            replay.AttachShin(t,read);
        }
    }
}
