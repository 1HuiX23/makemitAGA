using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Height = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseVerticalTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using End = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunFallingPreparation()
        {
            Check.Run("226 two actual windows with opposite timing preferences and shared native controls",FallingWindows);
            Check.Run("226 declining forecasts need two adjacent closed free receipts before an intervention",FallingAdmission);
            Check.Run("226 weak preparation cannot earn support time or cross a physical owner boundary",FallingBoundaries);
            Check.Run("226 one prospect per falling streak, immutable first issue and reported limits",FallingStreaks);
            Check.Run("226 signed shoe and lower body displacement on 225 B's deep steady approach",FreeHeightHistory);
            Check.Run("226 late repeated steady events, bounded details and incomplete height receipts",FreeHeightEdges);
        }
        private static string[] FallingRows(string log,string kind) => Records(log,"RIGHT_FALLING_PREP_"+kind+"_V042260");
        private static string[] FreeHeightRows(string log,string kind) => Records(log,"RIGHT_FREE_HEIGHT_"+kind+"_V042260");

        private static Dictionary<int,Trace.Tick> FallingFixture(string[][] rows,int origin)
        {
            var ticks=ReadApproach224(rows,origin);
            var shape=ticks.Values.First(t=>t.IssuedShoe!=null);
            foreach (var r in rows.Where(r=>r[0]=="Step" && int.Parse(r[1])==origin))
            {
                int n=int.Parse(r[2]);var s=r[3];var t=ticks[n];
                if (t.IssuedShoe==null)
                {
                    var shoe=Parts225(s,"shoeCom-ankle-w-r");var shin=Parts225(s,"shinCom-ankle-w-r");
                    t.RightPose.Center=shape.RightPose.Center;t.RightPose.Half=shape.RightPose.Half;
                    t.RightFloorCenter=shape.RightFloorCenter;t.RightFloorHalf=shape.RightFloorHalf;
                    var lever=FootTransitionSource.LowestLever(BudgetQ(shoe[3]),t.RightPose.Center,t.RightPose.Half);
                    t.DescentShoe=new RightReleaseDescent.ShoeReading(shape.DescentShoe.LowerBody,lever.y,BudgetV(shin[0]).y,true);
                }
                if (s.Contains("/pendingMiss-precontact-active-ordinary-recovery="))
                {
                    var flags=Parts225(s,"pendingMiss-precontact-active-ordinary-recovery").Select(bool.Parse).ToArray();
                    t.PendingMiss=flags[0];t.Precontact=flags[1];t.Active=flags[2];t.Ordinary=flags[3];t.Recovery=flags[4];
                    var inside=Parts225(s,"inside-entryInside-entryMinMm");
                    t.Inside=bool.Parse(inside[0]);t.Entry.NativeInside=bool.Parse(inside[1]);
                }
                if (t.Precontact || t.Active || t.Miss) t.EventFloor=t.Floor;
                // This older STEP does not contain foot point velocity. Only import it when the owner printed it.
                t.Velocity.y=float.NaN;
                var height=rows.SingleOrDefault(x=>x[0]=="Height" && int.Parse(x[1])==origin && int.Parse(x[2])==n);
                if (height!=null)
                {
                    var f=t.IssuedShoe;var raw=Values(Val(height[3],"spring-damper-transport-raw-clampDelta-amendDelta-ownerNetAy"));
                    var v=Values(Val(height[3],"com-shinAnkle-shoeAnkleVy"));t.Velocity.y=v[2];
                    t.Vertical=new Height.Sample { Known=true,Lower=f.Lower,ComY=f.Pose.Com.y,Vy=v[0],LowerComY=f.LowerCom.y,LowerAnkleVy=v[1],
                        Command=new Height.Tether { Known=true,Spring=raw[0],Damper=raw[1],Transport=raw[2],Raw=raw[3],Base=raw[3]+raw[4],Net=raw[6] } };
                }
                ticks[n]=t;
            }
            return ticks;
        }
        private static void FallingWindows()
        {
            var rows=Data("RightFallingPrep226");
            foreach (var (origin,seed,strong,end) in new[]{(3530,3536,3538,3541),(2889,2896,2898,2914)})
            {
                var ticks=FallingFixture(rows,origin);
                var w=rows.Single(r=>r[0]=="Window" && int.Parse(r[1])==origin)[3];
                var bound=Parts225(w,"origin-kind-preview-control");
                var prev=ticks[origin];prev.Local--;prev.Step.Sequence--;Preview(ref prev,int.Parse(bound[2]));
                var audit=new Post();
                for(int n=origin;n<=end;n++)
                {
                    var t=ticks[n];if(n==origin) ClosePreview(ref t,int.Parse(bound[2]),Enum.Parse<End>(bound[1]));
                    audit.Observe(prev,t);prev=t;
                }
                audit.Cut("RunEnd");var log=PostText(audit);
                var pair=FallingRows(log,"PAIR").Single();var trial=FallingRows(log,"TRIAL").Single();
                Check.That(Val(pair,"origin-first-seed-nativeControl")==$"{origin}|{seed-1}|{seed}|1" &&
                    Val(pair,"firstStrong-matchedStrongSeed")==$"{strong}|{strong}" && Num(Val(pair,"firstClosureMm"))<=.25f,
                    "online pair and independent strong edge "+origin);
                Check.That(Val(trial,"firstNativeStrong")==strong.ToString() && Val(EarlyRows(log,"TRIAL").Single(),"origin-seed-nativeControl")==$"{origin}|{strong}|1",
                    "both timings share a single native control");
                foreach (var input in new[]{"STEP","INPUT"})
                {
                    var v=FallingRows(log,input).Select(r=>int.Parse(Parts225(r,input=="STEP"?"origin-seed-local-shared-source":"origin-seed-local")[2])).ToArray();
                    Check.That(v.SequenceEqual(Enumerable.Range(seed-1,end-seed+2)),input+" proof, two weak solves and all later inputs");
                }
                var lanes=FallingRows(log,"LANE");var strongLanes=EarlyRows(log,"LANE");
                for(int i=0;i<3;i++)
                {
                    int share=new[]{0,4,5}[i];
                    int first=int.Parse(Parts225(lanes[i],"firstLoss-speedFit50-receiptedConditional")[2]);
                    int late=int.Parse(Parts225(strongLanes[i],"firstLoss-speedFit50-receiptedConditional")[2]);
                    Check.That(first==(origin==2889 && i>0?end:0) && late==(origin==3530 && i>0?end:0),"opposite conditional eligibility "+origin+" share "+share);
                    var issues=FallingRows(log,"ISSUE").Where(r=>Parts225(r,"origin-seed-local-eighths")[3]==share.ToString()).ToArray();
                    Check.That(issues.Length==3 && issues.Select(r=>Val(r,"stage")).SequenceEqual(i==0?new[]{"Native","Native","Native"}:
                        new[]{"Preparation","Preparation","OrdinaryFeedback"}),"two budgeted commands then ordinary feedback");
                    if (i==0) continue;
                    var poses=FallingRows(log,"POSE").Where(r=>Parts225(r,"origin-seed-local-eighths")[3]==share.ToString()).ToArray();
                    Check.That(poses.Where(r=>int.Parse(Parts225(r,"origin-seed-local-eighths")[2])<strong).All(r=>
                        Num(Parts225(r,"identityHeld-confirmed-readyRun-identityOverlapMs")[3])==0),"no early dwell");
                    float h=poses.Where(r=>int.Parse(Parts225(r,"origin-seed-local-eighths")[2])>=strong)
                        .Min(r=>Num(Parts225(r,"bottom-gap-spread-maxAbsRay-comShiftYMm")[0]));
                    Check.Near(h,origin==3530?(i==1?-2.459f:-2.242f):(i==1?-1.154f:.901f),.003f,"minimum from first strong through decision");
                    var latePose=EarlyRows(log,"POSE").Single(r=>Parts225(r,"origin-seed-local-eighths")[2]==(origin==3530?end:2900).ToString() &&
                        Parts225(r,"origin-seed-local-eighths")[3]==share.ToString());
                    Check.Near(Num(Parts225(latePose,"bottom-gap-spread-maxAbsRay-comShiftYMm")[0]),origin==3530?(i==1?-1.565f:-1.111f):(i==1?-2.352f:-2.251f),.003f,"strong reference depth");
                }
                Check.That(Records(log,PostCtl).Length==1 && !log.Contains("CLOSED_LOADED_IMPULSE"),"one physical control with no observed native load in this fragment");
            }
        }
        private static void FallingAdmission()
        {
            foreach (var mode in new[]{"two","one","noFirst","noSecond","staleStamp","priorMiss","pending","openDepth","badFive","gap","oldSource","unknownSource","equal","closure","discontinuous","otherFloor"})
            {
                var audit=new Post();var prev=EarlyTick(1);Preview(ref prev,1);
                for (int n=2;n<=4;n++)
                {
                    float h=n==2?7:n==3?6:5;
                    var t=EarlyTick(n,h,mode=="one" && n==3 || mode=="equal" && n==4?h:h-1,Phase.Lift);
                    t.Entry=default;
                    if (n==2) { ClosePreview(ref t,1,End.Lift);t.IssuedShoe=null;if(mode=="priorMiss") t.Miss=true; }
                    if (n==3 && mode=="noFirst" || n==4 && mode=="noSecond") t.IssuedShoe=null;
                    if (n==4)
                    {
                        if (mode=="staleStamp") t.IssuedShoe.Local--;
                        if (mode=="pending") t.PendingMiss=true;
                        if (mode=="openDepth") t.RightOpenDepth=2;
                        if (mode=="badFive") t.RightIdentity.Collider++;
                        if (mode=="gap") t.Lower.y+=.005f;
                        if (mode=="oldSource") t.Age=.101f;
                        if (mode=="unknownSource") t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,0,float.NaN);
                        if (mode=="closure") t.IssuedShoe.Pose.Com.x+=.001f;
                        if (mode=="discontinuous") t.Step.Sequence++;
                        if (mode=="otherFloor") t.Floor++;
                    }
                    audit.Observe(prev,t);prev=t;
                }
                audit.Cut("RunEnd");var log=PostText(audit);
                Check.That(FallingRows(log,"TRIAL").Length==(mode=="two"?1:0),"two current adjacent commands required: "+mode);
                if(mode=="closure") Check.That(Val(FallingRows(log,"WINDOW").Single(),"firstForecastMismatch")=="1","same height but wrong measured COM");
            }
        }
        private static void FallingBoundaries()
        {
            foreach(var mode in new[]{"precontact","stalePair","noInput","weakOnly","sourceExit","gap"})
            {
                var trace=new Trace();
                for(int n=1;n<=10;n++)
                {
                    bool weak=n<6 || mode=="weakOnly" || mode=="sourceExit" && n>=7;
                    var t=EarlyTick(n,14-n,13-n,weak?Phase.Lift:Phase.Approach);
                    if(weak) t.Entry=default;
                    if(n==1) Preview(ref t,1);
                    if(n==2) ClosePreview(ref t,1,End.Lift);
                    if(n==5 && mode=="precontact") Preview(ref t,n);
                    if(n==3 && mode=="stalePair") { t.IssuedShoe.PairReady=false;t.IssuedShoe.PairIssue="NoActualAngularPair"; }
                    if(n==5 && mode=="noInput") t.IssuedShoe=null;
                    if(n==5 && mode=="gap") t.Step.Sequence++;
                    SendPair(trace,t);
                    if(n==5 && (mode=="precontact" || mode=="gap")) break;
                }
                trace.Seal();var log=trace.Summary();var trial=FallingRows(log,"TRIAL").First();
                var lanes=FallingRows(log,"LANE");var key=Parts225(trial,"origin-seed-nativeControl");
                Check.That(key[0]=="2" && key[1]=="3" && lanes.All(r=>Parts225(r,"firstLoss-speedFit50-receiptedConditional")[2]=="0"),"one early pair, no confirmed native ordinary: "+mode);
                switch(mode)
                {
                    case "precontact":Check.That(Val(trial,"archiveEnd-local")=="Precontact|5" && FallingRows(log,"INPUT").Length==3,"ownership endpoint without free command");break;
                    case "stalePair":Check.That(Val(trial,"replayEnd-local")=="NoActualAngularPair|3" && FallingRows(log,"INPUT").Length>5,"archiving survives missing pair");break;
                    case "noInput":Check.That(Val(trial,"replayEnd-local")=="MissingCurrentPose|5" && int.Parse(Parts225(trial,"samples-free-inputs-missingInput-partialPair")[3])>0,"missing forecast counted");break;
                    case "weakOnly":Check.That(Val(trial,"firstNativeStrong")=="0" && lanes.All(r=>Parts225(r,"maxOverlap-maxRealIdentityOverlapMs")[0]=="0"),"no swing time in support");break;
                    case "sourceExit":Check.That(Val(trial,"archiveEnd-local").EndsWith("|7") && lanes.All(r=>Num(Parts225(r,"maxOverlap-maxRealIdentityOverlapMs")[0])<17),"continuous source clock");break;
                    case "gap":Check.That(Val(trial,"archiveEnd-local").EndsWith("|4"),"unpaired step never joins replay");break;
                }
            }
        }
        private static void FallingStreaks()
        {
            var audit=new Post();var prev=EarlyTick(1);Preview(ref prev,1);
            for(int n=2;n<=33;n++)
            {
                int stage=(n-2)%4;float h=8-stage;
                var t=EarlyTick(n,h,stage==3?8:h-1,Phase.Lift);t.Entry=default;
                if(n==2) ClosePreview(ref t,1,End.Timeout);
                audit.Observe(prev,t);prev=t;
                if(stage==0) t.IssuedShoe.Motion.Tether.Raw.y=12345;
            }
            audit.Cut("RunEnd");string log=PostText(audit);
            Check.That(Val(FallingRows(log,"WINDOW").Single(),"weakFree-qualified-pairs-started-busy-omitted")=="32|24|8|6|0|2",
                "a three-step falling streak contributes one prospect, late starts counted after capacity");
            foreach(var t in FallingRows(log,"TRIAL"))
            {
                int seed=int.Parse(Parts225(t,"origin-seed-nativeControl")[1]);
                Check.That(Val(t,"archiveEnd-local")=="DescentEndedBeforeStrong|"+(seed+2) && Val(t,"firstNativeStrong")=="0","first reversal ends the descent");
                string proof=FallingRows(log,"INPUT").Single(r=>Val(r,"origin-seed-local")=="2|"+seed+"|"+(seed-1));
                Check.That(Val(proof,"rawA")=="0,0,0","first command is independent of the reused owner slot");
            }
        }
        private static string HeightText(RightFreeHeightHistory height,int origin)
        { var b=new StringBuilder();height.Append(b,origin,1);return b.ToString(); }
        private static void FreeHeightHistory()
        {
            var ticks=FallingFixture(Data("RightFallingPrep226"),4473);
            var history=new RightFreeHeightHistory();
            foreach(var n in ticks.Keys.OrderBy(x=>x))
            {
                var t=ticks[n];history.Read(t,t.IssuedShoe,true);
            }
            history.Finish();var log=HeightText(history,4473);
            var events=FreeHeightRows(log,"EVENT");
            string EventAt(int n)=>events.Single(r=>Parts225(r,"origin-endpoint-event")[1]==n.ToString());
            Check.That(Val(EventAt(4496),"origin-endpoint-event").Contains("CrossedDepth") && Val(EventAt(4502),"origin-endpoint-event").Contains("StrongWhileDeep") &&
                Val(EventAt(4505),"origin-endpoint-event").Contains("Miss"),"second descent, subsequent strong and delayed true miss");
            var ceiling=Parts225(EventAt(4502),"min-fixedMeasuredComCeilingMm");Check.Near(Num(ceiling[1]),-6.9946f,.002f,"unrestricted rotation at measured COM");
            var issued=Parts225(EventAt(4502),"previousIssue-predictedMin-fixedIssuedComCeilingMm");
            Check.That(issued[0]=="4501","previous actual issued step");
            Check.Near(Num(issued[1]),Num(ceiling[0]),.002f,"issued minimum settles at next measured pose");
            var rows=FreeHeightRows(log,"STEP").ToDictionary(r=>int.Parse(Parts225(r,"origin-issue-next")[1]));
            var signed=new float[6];
            for(int n=4494;n<4502;n++)
            {
                var r=rows[n];var delta=Values(Val(r,"actualCom-shinCom-shinAnkle-shoeAnkle-leverAtCom-boxDyMm"));
                for(int j=0;j<signed.Length;j++) signed[j]+=delta[j];
                Check.That(Val(r,"comClosure")=="WithinMargin" && Val(r,"tether")=="Missing","true net with unavailable component split "+n);
                var move=Values(Val(r,"inherited-accel-drag-expectedComDyMm"));
                Check.Near(move[0]+move[1]+move[2],delta[0],.003f,"velocity, applied acceleration and drag close");
            }
            foreach(var (i,mm) in new[]{(0,-74.971f),(1,-40.355f),(2,-78.967f),(4,39.105f),(5,-35.867f)})
                Check.Near(signed[i],mm,.005f,"actual independent component "+i);
            var terms=Values(Val(rows[4473],"spring-damper-transport-raw-clampDelta-amendDelta-ownerNetAy"));
            Check.Near(terms[0],-4.70757f,.0001f,"owner spring");
            Check.Near(terms[1],-4.18191f,.0001f,"owner damper");
            Check.Near(terms[2],.811799f,.0001f,"owner transport");
            Check.Near(terms[6],-8.07769f,.0001f,"stamped owner net");
            Check.That(!rows.ContainsKey(4480) && Val(FreeHeightRows(log,"WINDOW").Single(),"missingPrediction-missingTether-comClosureOverMargin").EndsWith("|0"),"archival gap does not create a displacement");
        }
        private static void FreeHeightEdges()
        {
            var history=new RightFreeHeightHistory();
            for(int n=1;n<=420;n++)
            {
                var t=EarlyTick(n);t.Motion="STEADY";t.Miss=n>=112 && n%6==4;
                if(n==111)
                {
                    t.Vertical=new Height.Sample { Known=true,Lower=t.IssuedShoe.Lower,ComY=t.IssuedShoe.Pose.Com.y,Vy=0,
                        LowerComY=t.IssuedShoe.LowerCom.y,Command=new Height.Tether { Known=true,Net=99 } };
                }
                if(n==120)t.IssuedShoe=null;
                history.Read(t,t.IssuedShoe,true);
            }
            history.Finish();var log=HeightText(history,1);
            var rows=FreeHeightRows(log,"STEP").ToDictionary(r=>int.Parse(Parts225(r,"origin-issue-next")[1]));
            var events=FreeHeightRows(log,"EVENT");
            Check.That(events.Length==32 && Val(events[0],"origin-endpoint-event").Contains("112|Miss") && rows.Keys.Min()==80 && rows.Count==192,"32 preceding solves retained for late event and bounded distinct rows");
            Check.That(Val(rows[111],"tether")=="Missing" && Val(rows[120],"comClosure")=="Unknown","unverified tether and unobserved pair remain missing");
            var metrics=Parts225(FreeHeightRows(log,"WINDOW").Single(),"events-omitted-rows-omitted").Select(int.Parse).ToArray();
            Check.That(metrics[0]>32 && metrics[1]==metrics[0]-32 && metrics[3]>0,"bounded detail with total and omission counts");
            var totals=Parts225(FreeHeightRows(log,"WINDOW").Single(),"issues-paired-unpaired-open").Select(int.Parse).ToArray();
            Check.That(totals[0]==420 && totals[0]==totals[1]+totals[2] && totals[2]>=2 && totals[3]==0,"each actual issue accounted exactly once at STOP");
        }
    }
}
