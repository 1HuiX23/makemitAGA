using System;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseHeightReplay;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string BoundaryTag="RIGHT_RELEASE_HEIGHT_BOUNDARY_V042190";
        private static void ReleaseBoundaryTests()
        {
            Check.Run("219 two live 218 B free prefixes replay all 25 geometric and signed three-axis command receipts", HalfArchived);
            Check.Run("219 scores the previous solve on first strong and returns the target with zero added speed", StrongBoundary);
            Check.Run("219 unavailable floor, changed probes, missing clock or budget and hard gap retain separate evidence", BoundaryCuts);
            Check.Run("219 untranslated normal landing joins its real signed load across precontact without bridging any candidate", NativeAfterPrecontact);
            Check.Run("219 partial cuts in one lane do not erase the surviving candidate or invent a new contact", IndependentLaneBudget);
        }

        private static float[] Values(string s) => s.Split('|').Select(Num).ToArray();
        private static Vector3 Triple(float[] s) => new Vector3(s[0],s[1],s[2]);
        private static string HeightReport(Replay replay,int origin,string end="Horizon")
        {
            var b=new StringBuilder(); replay.Append(b,origin,end,"Unknown"); return b.ToString();
        }

        private static void HalfArchived()
        {
            foreach (var run in Data("RightReleaseHeight218").GroupBy(r=>int.Parse(r[0])))
            {
                var replay=new Replay(); int origin=run.Key;
                foreach (var r in run)
                {
                    int n=int.Parse(r[1]);var gap=Triple(Values(r[8]))*.001f;
                    var t=HeightTick(n,Num(r[5]),Num(r[6]),0);
                    t.Step.Sequence=int.Parse(r[2]); t.Source.Clock.Sequence=t.Step.SourceSequence=int.Parse(r[3]);
                    t.Step.Dt=Num(r[4])*.001f; t.Foot=gap;
                    var c=t.ReleasedShoeCommand; c.Applied=Triple(Values(r[10])); c.Tether.Raw=Triple(Values(r[9]));
                    c.Tether.VerticalTerms=Triple(Values(r[11]));c.Tether.BaselineAppliedY=c.Applied.y;
                    var budget=Values(r[12]);c.Tether.BaseCap=budget[0];c.Tether.SelectedCap=budget[1];
                    c.Tether.Kp=budget[2];c.Tether.Kd=budget[3];c.Drag=budget[4];t.ReleasedShoeCommand=c;
                    float posExpected=Values(r[13])[0],fullExpected=Values(r[14])[0],native=Num(r[6]);
                    Check.Near(gap.magnitude*1000f,Num(r[7]),.00001f,"logged vector norm");
                    Check.Near(native+replay.Position.Body.Height*1000f,posExpected,.00003f,"same position control at PRE");
                    Check.Near(native+replay.Both.Body.Height*1000f,fullExpected,.00003f,"same full-speed control at PRE");
                    float halfExpected=(posExpected+fullExpected)*.5f;
                    Check.Near(native+replay.Half.Body.Height*1000f,halfExpected,.00003f,"linear offset with unsaturated real commands");
                    float halfGap=(gap+Vector3.up*replay.Half.Body.Height).magnitude*1000f;
                    if (n==3478) Check.Near(halfExpected,-1.52313f,.00004f,"last measured endpoint before 3479");
                    if (n==5718) Check.Near(halfGap,4.64382f,.00005f,"three-dimensional anchor distance");
                    replay.Observe(t,true);
                }
                int command=origin==3467?3473:5712, count=origin==3467?6:9;
                Check.That(replay.Half.FirstCommand==command && replay.Half.Commands==count && replay.Half.FirstMarginLoss==0 &&
                    replay.Half.NewGapOver5==0 && replay.Half.Cut==null,"half speed keeps both margins over measured changed endpoints");
                Check.Near(replay.Half.PeakAlteredGap*1000f,origin==3467?3.79093f:4.64382f,.00008f,"peak gap after a real command");
                Check.That(replay.Both.FirstNewGap==(origin==3467?0:5718),"218 full speed retains its 5 mm crossing");
                Check.That(float.IsNaN(replay.Half.StrongMin) && Records(HeightReport(replay,origin),BoundaryTag).Length==0 &&
                    HeightReport(replay,origin).Contains("/halfCoverage=ConditionedPrefixOnly/"),
                    "archived first strong was never measured in these prefixes");
            }
        }

        private static Replay WithLift()
        {
            var r=new Replay();r.Observe(HeightTick(1,1,0,2),true);r.Observe(HeightTick(2,-2,0,2),true);
            return r;
        }

        private static void StrongBoundary()
        {
            var replay=WithLift();var before=replay.Half.Body;
            var t=HeightTick(3,-3,-2.4f,1,true);t.Phase=Phase.Approach;
            t.RightReference=Trace.Reference.Unavailable;t.QualifiedIdentity=false;
            t.RightIdentity=FootGroundIdentityReading.Read(5,true,42,false,1f,0f,.027f);
            t.RightPose=new Trace.SelectedPose { Center=Vector3.zero,Half=new Vector3(.01f,.01f,.01f),PlaneTop=0f,Source=Quaternion.identity,Control=default };
            t.Target=Vector3.up*.013f;
            replay.Observe(t,true);
            Check.Near(replay.Half.StrongMin,t.BoxMin+before.Height,1e-8f,"closed solve observed with missing current target");
            var predicted=before;
            Replay.Advance(t.ReleasedShoeCommand,3,t.Step.Dt,0f,0f,ref predicted,out _);
            Check.Near(replay.Half.Body.Velocity,predicted.Velocity,1e-7f,"uses native return with zero shifts");
            var decision=HeightTick(4,-4,-1.5f,2,true);decision.Miss=true;decision.QualifiedIdentity=false;
            replay.Observe(decision,true);
            var points=Records(HeightReport(replay,1,"FirstMiss"),BoundaryTag);
            Check.That(points.Length==2 && Val(points[0],"marks")=="FirstStrong" && Val(points[0],"halfEndpoint")=="Conditioned" &&
                Val(points[0],"pairedRef-actualRef")=="Unavailable|SelectedPlane" && Val(points[0],"identityReasons")=="Spread","native entry flags are independent of the measured physical sole");
            var rawAndGoal=Val(points[0],"planeRaw-goalMm").Split('|');
            Check.Near(Num(rawAndGoal[0]),3f,.001f,"source-only plane receipt");Check.That(rawAndGoal[1]=="NA","missing control rotation");
            Check.That(Val(points[0],"raw-goalInside")=="True|NA" && Val(points[1],"nativeDecision-formal-pre")=="FirstMiss|False|False" &&
                replay.Half.Commands==2 && replay.Half.EventMin==decision.BoxMin+predicted.Height,"native miss closes before another command");
        }

        private static void BoundaryCuts()
        {
            foreach(string reason in new[]{"WrongSurface","Outside","Command","Clock","HardGap","Source"})
            {
                var r=WithLift();var t=HeightTick(3,-2,-1,1,true);
                switch (reason)
                {
                    case "WrongSurface":t.Gait=new FootGaitEvidence(5,true,77,0f,Vector3.up,.01f,.1f);break;
                    case "Outside":t.Inside=false;break;
                    case "Command":t.ReleasedShoeCommand=default;break;
                    case "Clock":t.Step.Dt=.11f;break;
                    case "HardGap":t.Foot=Vector3.right*.03f;break;
                }
                r.Observe(t,reason!="Source");
                var row=Records(HeightReport(r,1),BoundaryTag).Single();
                bool hasEndpoint=reason is "WrongSurface" or "Command" or "Source";
                Check.That(Val(row,"marks")=="FirstStrong, LaneCut" && (Val(row,"halfEndpoint")=="Conditioned")==hasEndpoint &&
                    float.IsFinite(r.Half.StrongMin)==hasEndpoint && !r.Active,"separate previous read from candidate eligibility "+reason);
                if(reason=="WrongSurface") Check.That(Val(row,"hits-same-probeFloor-selected-qualified").StartsWith("5|True|77|False|"),"selected vs merely same");
                if(reason=="Command") Check.That(Val(row,"commandStamp")=="NA" && r.Half.Cut=="MissingCommand","missing next free shoe law");
                if(reason=="Outside") Check.That(Val(row,"sourceNear-actualInside")=="True|False","outside projection explicitly marked");
            }
            var stale=WithLift();var next=HeightTick(3,0,0,1,true);next.Precontact=true;stale.Observe(next,true);
            var late=HeightTick(4,0,0,1,true);late.Miss=true;stale.Observe(late,true);
            var decision=Records(HeightReport(stale,1),BoundaryTag).Last();
            Check.That(Val(decision,"halfEndpoint")=="Unavailable" && float.IsNaN(stale.Half.EventMin) && stale.Half.Commands==1,
                "an actual intervening collider prevents carrying altered flight through a later miss");
        }

        private static void NativeAfterPrecontact()
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=3;n++) RenderAt(trace,n,.01f*n,.002f);
            for(int n=1;n<=6;n++)
            {
                RenderAt(trace,n+3,.01f*(n+3),.002f);
                var t=HeightTick(n,1f,.1f,1f,n>=4);t.Source=trace.Source(1).Current;t.Step.SourceSequence=t.Source.Clock.Sequence;
                t.Was=n is 1 or 2 or 6;t.Active=n is 1 or 5 or 6;t.Ordinary=n is 1 or 5;t.Precontact=n is 3 or 4;
                t.ReleaseReason=n==2?StrongExit:null;var s=Ledger(t);
                ledger.Pre(s,t.Ordinary ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.None);
                if(t.Active)ledger.Callback(s.Frame,42,false,"STAY",n==1?3f:4f);
                SendPair(trace,t);
                if (n is 3 or 4) Check.That(trace.WantsReleasedShoeGeometry && !trace.WantsReleasedShoeCommand,
                    "the pending formal window keeps geometry alone after a precontact takes ownership");
                if (n==5) Check.That(!trace.WantsReleasedShoeGeometry && !trace.WantsReleasedShoeCommand,
                    "the native decision closes the request");
            }
            ledger.Seal();trace.Seal();var text=trace.Summary(ledger);var h=Records(text,"RIGHT_RELEASE_HEIGHT_COVERAGE_V042180").Single();
            var points=Records(text,BoundaryTag);
            Check.That(points.Length==3 && Val(points[0],"marks")=="Precontact, LaneCut" &&
                Val(points[0],"halfEndpoint")=="NativeUnchanged" && Val(points[1],"marks")=="FirstStrong" &&
                Val(points[2],"marks")=="NativeDecision" && Val(points[2],"halfEndpoint")=="Unavailable","normal landing after the precontact cut");
            Check.That(Val(points[2],"nativeDecision-formal-pre")=="Ordinary|True|False" && Val(h,"priorFormal")=="CLOSED_LOADED_IMPULSE" && Val(h,"halfCoverage")=="UnchangedToPrecontact" &&
                Val(h,"nextNativeFormal")==Val(Records(text,Interval)[0],"nextFormal-outcome-steps-Ns").Split('|')[0] &&
                Val(h,"nextNativeFormal").Contains("LOADED_IMPULSE"),"next physical load is joined to its own formal epoch after sealing");
        }

        private static void IndependentLaneBudget()
        {
            float low=-FootContactGeometryLimits.OrdinaryPenetrationMeters+LandingFootTraction.LandingMargin;
            float maximum=StanceLoadAdmission.MaxAnchorMeters-LandingFootTraction.LandingMargin;
            foreach(bool depth in new[]{false,true})
            {
                var lane=new Replay.Lane(Replay.Policy.HalfVelocity) { FirstCommand=1 };
                lane.Endpoint(low,Vector3.right*maximum,2,false,false,out _,out _);
                Check.That(lane.FirstMarginLoss==0 && lane.EndpointsAfterCommand==1,"exact reserve boundaries inclusive");
                lane.Endpoint(depth ? low-.000001f : low,Vector3.right*(depth ? maximum : maximum+.000001f),3,false,false,out _,out _);
                Check.That(lane.FirstMarginLoss==3 && lane.NewGapOver5==0,"a lost reserve is distinct from the physical threshold");
            }
            var r=new Replay();r.Observe(HeightTick(1,1,0,1),true);
            var t=HeightTick(2,-1,0,1);var c=ShoeLaw(2,57.8f);t.ReleasedShoeCommand=c;
            r.Observe(t,true);
            Check.That(r.Both.Cut=="ThreeAxisBudget" && r.Half.Cut==null && r.Position.Cut==null,"full speed alone exhausts this actual vector budget");
            var end=HeightTick(3,0,0,1,true);end.Miss=true;r.Observe(end,true);
            Check.That(r.Half.Commands==1 && r.Half.EventGap>0 && float.IsNaN(r.Both.EventGap),"a surviving branch reaches the actual decision");
        }
    }
}
