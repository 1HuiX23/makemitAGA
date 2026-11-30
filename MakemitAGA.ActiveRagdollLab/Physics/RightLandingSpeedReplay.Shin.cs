using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightShinLandingBudget;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingSpeedReplay
    {
        private const int ShinLimit=24, ShinRows=9;
        private sealed class ShinWindow
        {
            internal int Count;
            internal string End;
            internal readonly Row[] Rows=new Row[ShinRows];
            internal readonly Budget.Receipt[] Receipts=new Budget.Receipt[ShinRows];
        }
        private readonly List<ShinWindow> _shinWindows=new();
        private readonly int[] _shinGates=new int[(int)Budget.Gate.MissingEntry+1];
        private ShinWindow _openShin, _lateShin;

        internal bool HasShinRequest => _lateShin!=null;

        private void EndShin(string why)
        {
            if (_openShin!=null) _openShin.End=why;
            _openShin=_lateShin=null;
        }
        private void ObserveShin(in Tick previous,in Tick t,in Row r,bool adjacent)
        {
            _lateShin=null;
            bool free=!t.Active && !t.Precontact;
            if (_openShin!=null && (!free || !r.P.Strong || !r.P.Fresh || !SourceStepContext.MeasuredMotionInterval(r.P.Source.Dt)))
                EndShin(!free ? r.P.Owner : !r.P.Strong ? "BoutEnded" : "SourceInterval");
            bool edge=adjacent && free && previous.Motion=="STEADY" && !previous.Active && !previous.Precontact &&
                !RightReleaseIssuedSequence.Strong(previous) && r.P.Strong && r.P.Phase==Phase.Approach;
            if (edge)
            {
                var gate=Budget.Seed(r);
                if (gate==Budget.Gate.Eligible)
                {
                    if (!previous.DescentShoe.Known || !previous.DescentShoe.Free) gate=Budget.Gate.MissingPose;
                    else if (!SourceStepContext.MeasuredMotionInterval(previous.Source.Clock.Dt) ||
                        !(previous.Age>=0f && previous.Age<=StanceLoadAdmission.MaxAgeSeconds)) gate=Budget.Gate.Source;
                    else if (r.Trail.StrongStart!=t.Local) gate=Budget.Gate.MissingEntry;
                }
                _shinGates[(int)gate]++; _freeScan.ShinEdges++;
                if (Budget.Unknown(gate)) _freeScan.ShinUnknown++;
                if (gate==Budget.Gate.Eligible)
                {
                    if (_freeScan.ShinSignals++==0) _freeScan.FirstShin=t.Local;
                    _freeScan.LastShin=t.Local;
                    if (_shinWindows.Count<ShinLimit)
                    {
                        _openShin=new ShinWindow();
                        _shinWindows.Add(_openShin);
                    }
                }
            }
            if (_openShin==null) return;
            var w=_openShin;
            w.Rows[w.Count++]=r; _lateShin=w;
            if (w.Count==ShinRows) { w.End="Horizon"; _openShin=null; }
        }
        internal bool WantsShin(in PhysicsStepContext step,int local)
        {
            var w=_lateShin;
            if (w==null) return false;
            ref readonly var p=ref w.Rows[w.Count-1].P;
            return p.Local==local && p.Step.Matches(step);
        }
        internal bool AttachShin(in Tick t,in Budget.Receipt receipt)
        {
            if (!WantsShin(t.Step,t.Local)) return false;
            var w=_lateShin;
            ref readonly var p=ref w.Rows[w.Count-1].P;
            if (!p.Source.Matches(t.Source.Clock) || t.Body!=p.Body || t.Source.Root!=p.Root || t.Floor!=p.Floor ||
                t.Coordination.Lower!=p.Input.Lower || t.Coordination.Upper!=p.Input.Upper || t.Coordination.Parent!=p.Input.Parent) return false;
            w.Receipts[w.Count-1]=receipt; _lateShin=null;
            return true;
        }
        private static void AppendShinControl(StringBuilder b,Window w,RightFormalLoadAudit ledger)
        {
            ref readonly var p=ref w.Rows[Before].P;
            var s=w.BeforeOwner;
            bool linked=w.Linked || w.Rows[Before-1].Free;
            b.Append("\nRIGHT_SHIN_LANDING_CONTROL_V042390/ordinary-preview=").Append(p.Local).Append('|').Append(w.Preview)
                .Append("/priorFreeSteady-boundary-steps-edges-unknown-signals-first-last=");
            if (linked) b.Append(s.FromBoundary).Append('|').Append(s.Free).Append('|').Append(s.ShinEdges).Append('|')
                .Append(s.ShinUnknown).Append('|').Append(s.ShinSignals).Append('|').Append(s.FirstShin).Append('|').Append(s.LastShin);
            else b.Append("NA");
            b.Append("/actualOutcome-joined-Ns=");
            if (ledger?.AppendIntervalLoad(b,p.Step,p.Source,p.Local,p.Root,p.Body,p.Floor,RightFormalLoadAudit.Start.Ordinary)==null)
                b.Append("Unknown|NA|NA");
        }
        private void AppendShin(StringBuilder b)
        {
            int seen=_shinGates[(int)Budget.Gate.Eligible];
            b.Append("\nRIGHT_SHIN_LANDING_SUMMARY_V042390/eligible-saved-omitted=").Append(seen).Append('|').Append(_shinWindows.Count)
                .Append('|').Append(seen-_shinWindows.Count).Append("/strongApproachEdgesByGate=");
            for (int i=0;i<_shinGates.Length;i++)
            { if (i>0) b.Append(','); b.Append((Budget.Gate)i).Append('=').Append(_shinGates[i]); }
            b.Append("/authority=READ_ONLY");
            foreach (var w in _shinWindows)
            {
                int seed=w.Rows[0].P.Local;
                for (int i=0;i<w.Count;i++)
                {
                    ref readonly var r=ref w.Rows[i]; ref readonly var k=ref w.Receipts[i];
                    var s=k.Shin; var a=s.Knee;
                    AppendInput(b,r,shin:true);
                    b.Append("\nRIGHT_SHIN_LANDING_INPUT_V042390/seed-local=").Append(seed).Append('|').Append(r.P.Local)
                        .Append("/shinVy=").Append(N(r.P.Input.ShinVy)).Append("/receipt=").Append(k.Issue??(k.Measured?s.State.ToString():"NotReceived"))
                        .Append("/nativeUpperHip-upperKnee-lowerKneeM=");
                    if (k.Measured) { V(b,k.UpperHip).Append('|');V(b,k.UpperKnee).Append('|');V(b,k.LowerKnee); } else b.Append("NA");
                    if (s.State!=LeftShinForecast.Status.Predicted) continue;
                    b.Append("/issuedUpperHip-upperKnee-lowerKnee-lowerAnkleM=");
                    V(b,s.Hip).Append('|');V(b,s.UpperKnee).Append('|');V(b,s.LowerKnee).Append('|');V(b,s.LowerAnkle);
                    b.Append("/kneeRaw-applied-cap-kp-kd-drag-hardM=");
                    V(b,a.Raw).Append('|'); V(b,a.Applied).Append('|').Append(N(a.Cap)).Append('|').Append(N(a.Kp)).Append('|')
                        .Append(N(a.Kd)).Append('|').Append(N(a.Drag)).Append('|').Append(N(a.HardGap));
                }
                ScoreShin(b,w,false); ScoreShin(b,w,true);
            }
        }

        private static void ScoreShin(StringBuilder b,ShinWindow w,bool half)
        {
            var start=w.Rows[0]; var trail=start.Trail;
            Budget.State state=default;
            int entry=0,ready1=0,ready2=0,closed=0,last=start.P.Local;
            float residual=0f;
            string result=null;
            for (int i=0;i<w.Count;i++)
            {
                ref readonly var r=ref w.Rows[i]; ref readonly var p=ref r.P; ref readonly var packet=ref w.Receipts[i];
                last=p.Local;
                if (!r.Free || !r.Pose || !p.PoseKnown || !p.Fresh || !p.NativeProbes() || !p.SameShape(start.P))
                { result="NativeSurfaceOrPose"; break; }
                if (!Budget.HealthyJoints(p) || p.Input.Upper!=start.P.Input.Upper || p.Input.Parent!=start.P.Input.Parent)
                { result="NativeJoints"; break; }
                if (i>0)
                {
                    float error=Budget.EndpointError(w.Rows[i-1],w.Receipts[i-1],r,packet);
                    if (!float.IsFinite(error)) { result="MissingEndpoint"; break; }
                    residual=MathF.Max(residual,error);
                    if (error>LandingFootTraction.LandingMargin) { result="NativeEndpointMismatch"; break; }
                    closed++;
                    var ankle=p.Box.FootAnkle+state.Shoe.Position;
                    float bottom=p.Box.Box+state.Shoe.Position.y;
                    float gap=(p.Box.FootAnkle-p.Box.LowerAnkle+state.Shoe.Position-state.Lower.Position).magnitude;
                    float knee=(p.Input.KneeDelta+state.Lower.Position).magnitude;
                    var five=RightReleaseIssuedSequence.Five(p.Box,ankle,p.Box.FootR,p.Input.Up);
                    bool inside=FootBoxGeometry.Inside(ankle,p.Box.FootR,p.Box.Center,p.Box.Half,p.Box.FloorCenter,p.Box.FloorHalf);
                    if (!(knee<KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters) ||
                        !(gap<FootContactGeometryLimits.AnchorValidityMeters) || (half && gap>StanceLoadAdmission.MaxAnchorMeters))
                    { result="ClosedJointGap"; break; }
                    if (!inside || !five.WithinIdentity || !(MathF.Abs(five.Center)+five.Spread*.5f<=FootGaitEvidence.StanceHeight))
                    { result="CandidateSurfaceOrStance"; break; }
                    float pred=RightShoeLoadFollow.AdmissionPrediction(p.Box,ankle,p.Box.FootR,r.Com+state.Shoe.Position,r.V+state.Shoe.Velocity,r.W);
                    string gate="Entry";
                    if (entry!=0)
                    {
                        gate=p.Phase==Phase.Stance && r.Quiet && float.IsFinite(pred) ?
                            RightShoeLoadFollow.GeometryGate(p.Box,ankle,p.Box.FootR,p.Input.Up,bottom,pred,gap,out _) : "LoadMotion";
                        if (last==entry+1 && gate=="Ready") ready1=last;
                        if (last==entry+2)
                        {
                            if (gate=="Ready") ready2=last;
                            result=ready1!=0 && ready2!=0 ? "TwoFreeLoadGeometrySteps" : "IncompleteLoadGeometry";
                        }
                    }
                    else if (!p.HasEntry) result="MissingEntryReceipt";
                    else
                    {
                        var decision=trail.Observe(r.Entry,inside,bottom);
                        if (trail.DepthLatch!=0) result="DepthLatch";
                        else if (decision==OrdinaryFootEntry.Decision.Ordinary) entry=last;
                    }
                    if (half) b.Append("\nRIGHT_SHIN_LANDING_ENDPOINT_V042390/seed-local=").Append(start.P.Local).Append('|').Append(last)
                        .Append("/gate=").Append(gate).Append("/bottom-pred-gap-knee-hip-nativeErrorMm=").Append(Mm(bottom)).Append('|')
                        .Append(Mm(pred)).Append('|').Append(Mm(gap)).Append('|').Append(Mm(knee)).Append('|').Append(Mm(p.Input.HipGap)).Append('|').Append(Mm(error));
                    if (result!=null) break;
                }
                if (i+1==w.Count) break;
                if (r.Prepared || !r.Issued) { result=r.Prepared?"ConcurrentAnklePreparation":"MissingIssuedShoe"; break; }
                string issue=Budget.Advance(start,r,packet,half,ref state,out var d);
                if (half && d.Computed)
                {
                    b.Append("\nRIGHT_SHIN_LANDING_DEMAND_V042390/seed-local=").Append(start.P.Local).Append('|').Append(last)
                        .Append("/target-forecastAnkle-kneeMm=").Append(Mm(d.Target)).Append('|').Append(Mm(d.ForecastGap)).Append('|').Append(Mm(d.ForecastKnee))
                        .Append("/kneeFeedback-net-cap="); V(b,d.KneeFeedback).Append('|'); V(b,d.KneeNet).Append('|').Append(N(d.KneeCap));
                    b.Append("/shoeFeedback-net-cap="); V(b,d.ShoeFeedback).Append('|'); V(b,d.ShoeNet).Append('|').Append(N(d.ShoeCap));
                    b.Append("/gate=").Append(issue??"WithinBudget");
                }
                if (issue!=null) { result=issue; break; }
            }
            b.Append("\nRIGHT_SHIN_LANDING_LANE_V042390/seed-mode=").Append(start.P.Local).Append('|').Append(half?"Half":"Native")
                .Append("/outcome-local=").Append(result??w.End??"Open").Append('|').Append(last)
                .Append("/closed-peakNativeErrorMm=").Append(closed).Append('|').Append(closed>0||result=="NativeEndpointMismatch"?Mm(residual):"NA")
                .Append("/latch-entry-load1-load2=").Append(trail.DepthLatch).Append('|').Append(entry).Append('|').Append(ready1).Append('|').Append(ready2)
                .Append("/authority=FREE_GEOMETRY_ONLY");
        }
    }
}
