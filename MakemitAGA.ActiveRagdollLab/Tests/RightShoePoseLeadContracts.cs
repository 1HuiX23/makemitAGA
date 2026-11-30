using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using End = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Follow = MakemitAGA.ActiveRagdollLab.Physics.RightShoeLoadFollow;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunShoePoseLead()
        {
            Check.Run("228 archived steady shoe lag triggers before native identity and stops at the first absent motor receipt",PoseLead227);
            Check.Run("228 two real conditional entries followed by immediate lift, separate from the later loaded control",PoseLeadLift227);
            Check.Run("228 genuine 6000 ordinary control and a deep intermediate target of the opposite sign",PoseLeadControl227);
            Check.Run("228 unequal Fixed durations, deep pose, independent ankle target and prospective trigger guards",PoseLeadGuards);
            Check.Run("228 native owner depth and identity hold begin at measured evaluation, including weak interruption",PoseLeadOwner);
            Check.Run("228 complete late raw input archive despite incomplete pair, absent issue and early STOP",PoseLeadArchive);
            Check.Run("228 native impulse requires the exact ordinary entry and sealed receipt",PoseLeadLedger);
            Check.Run("228 subsequent geometry uses PRE corner velocity, two adjacent receipts and physical boundaries",PoseLeadFollow);
        }

        private static string[] LeadRows(string text,string group) => Records(text,"RIGHT_SHOE_POSE_LEAD_"+group+"_V042280");
        private static string[] FollowRows(string text,string group) => Records(text,"RIGHT_SHOE_LOAD_FOLLOW_"+group+"_V042280");
        private static Dictionary<int,Trace.Tick> PoseFixture(string[][] rows,int origin)
        {
            var ticks=ReadApproach224(rows,origin);
            var shape=ticks.Values.First(t=>t.IssuedShoe!=null);
            foreach (var r in rows.Where(r=>r[0]=="Step" && int.Parse(r[1])==origin))
            {
                int n=int.Parse(r[2]);var t=ticks[n];var s=r[3];
                if (t.IssuedShoe==null)
                {
                    // The original segment verifies unchanged body IDs and collider dimensions.
                    // Its STEP holds the measured anchors and rotations, not the missing drive or inertia.
                    var shoe=Parts225(s,"shoeCom-ankle-w-r");var shin=Parts225(s,"shinCom-ankle-w-r");
                    t.RightPose.Center=shape.RightPose.Center;t.RightPose.Half=shape.RightPose.Half;
                    t.RightFloorCenter=shape.RightFloorCenter;t.RightFloorHalf=shape.RightFloorHalf;
                    var lever=FootTransitionSource.LowestLever(BudgetQ(shoe[3]),t.RightPose.Center,t.RightPose.Half);
                    bool free=bool.Parse(Parts225(s,"free-miss-depthLatch")[0]);
                    t.DescentShoe=new RightReleaseDescent.ShoeReading(shape.DescentShoe.LowerBody,lever.y,BudgetV(shin[0]).y,free);
                }
                var h=rows.SingleOrDefault(r=>r[0]=="Height" && int.Parse(r[1])==origin && int.Parse(r[2])==n);
                if (h!=null)
                {
                    var ids=Parts225(h[3],"epoch-shared-source-root-foot-lower-floor").Select(int.Parse).ToArray();
                    var flags=Parts225(h[3],"sole-chain-reference");
                    t.ChainHeight=new RightLandingChainHeight { Epoch=ids[0],Shared=ids[1],Source=ids[2],Root=ids[3],Body=ids[4],Lower=ids[5],Floor=ids[6],
                        Sole=Enum.Parse<RightLandingChainHeight.SoleState>(flags[0]),Reference=Enum.Parse<Trace.Reference>(flags[2]),
                        Minimum=Triple("raw-goal-actualMm"),Ankle=Triple("source-lower-shoeAnkleAboveMm"),Lever=Triple("source-goal-actualLeverMm") };
                    Vector3 Triple(string tag)
                    {
                        var p=Values(Val(h[3],tag));return new Vector3(p[0],p[1],p[2])*.001f;
                    }
                }
                ticks[n]=t;
            }
            return ticks;
        }
        private static string ObservedPoseWindow(string[][] rows,int origin,int last)
        {
            var ticks=PoseFixture(rows,origin);
            var bound=Parts225(rows.Single(r=>r[0]=="Window" && int.Parse(r[1])==origin)[3],"origin-kind-preview-control");
            var previous=ticks[origin];previous.Local--;previous.Step.Sequence--;Preview(ref previous,int.Parse(bound[2]));
            var observer=new Post();
            for (int n=origin;n<=last;n++)
            {
                var t=ticks[n];
                if (n==origin) ClosePreview(ref t,int.Parse(bound[2]),Enum.Parse<End>(bound[1]));
                observer.Observe(previous,t);previous=t;
            }
            observer.Cut("FixtureEnd");return PostText(observer);
        }
        private static void PoseLead227()
        {
            var rows=Data("RightShoePoseLead228");
            string log=ObservedPoseWindow(rows,4441,4472);
            var trigger=LeadRows(log,"TRIGGER").Single();
            Check.That(Val(trigger,"origin-prior-seed-nativeControl")=="4441|4457|4458|1" &&
                Val(trigger,"basis")=="RisingWithinTwoSolves","first prospective trigger on 4458");
            var h=Values(Val(trigger,"goal-atFoot-actualMm"));
            Check.Near(h[0],-4.00f,.02f,"selected shoe on measured shin");
            Check.Near(h[1],-2.60f,.02f,"same selected rotation at measured foot");
            Check.Near(h[2],-13.44f,.02f,"actual shoe");
            var trial=LeadRows(log,"TRIAL").Single();
            Check.That(Val(trial,"replayEnd-local")=="MissingCurrentPose|4461","both missing motor receipts remain missing");
            var issues=LeadRows(log,"ISSUE");
            var poses=LeadRows(log,"POSE");
            foreach (var share in new[]{0,4,5})
            {
                var lane=LeadRows(log,"LANE").Single(r=>Parts225(r,"origin-seed-eighths")[2]==share.ToString());
                var points=poses.Where(r=>Parts225(r,"origin-seed-local-eighths")[3]==share.ToString()).ToArray();
                Check.That(points.Select(r=>int.Parse(Parts225(r,"origin-seed-local-eighths")[2])).SequenceEqual(new[]{4458,4459,4460}) &&
                    Val(lane,"firstLoss-speedFit50-receiptedConditional").EndsWith("|0"),"no bridged endpoints or ordinary verdict "+share);
                var bottom=Num(Parts225(points.Last(),"bottom-gap-spread-maxAbsRay-comShiftYMm")[0]);
                Check.Near(bottom,share switch { 0=>-10.1777f,4=>-8.5608f,_=>-8.1393f },.004f,"PRE 4460 partial response before the missing commands");
                var budget=Values(Val(lane,"peakTorqueNm-relativeA"));
                Check.That(budget[0]<=.35001f && budget[1]<=30.001f && issues.Count(r=>Parts225(r,"origin-seed-local-eighths")[3]==share.ToString())==3,"two impulses and ordinary feedback within the original budget");
            }
            PoseEndpoint4461(rows);
            var captured=LeadRows(log,"INPUT").Select(r=>int.Parse(Parts225(r,"origin-seed-local")[2])).ToArray();
            Check.That(captured.Contains(4460) && !captured.Contains(4461) && !captured.Contains(4462) && captured.Contains(4466),"later native evidence retained across missing archive inputs");
            var control=rows.Single(r=>r[0]=="Control" && r[1]=="4441")[3];
            Check.That(Val(control,"id-nextFormal-kind")=="11|4544|Recovery" && FollowRows(log,"WINDOW").Length==0,"later turn recovery cannot credit 4466");
        }
        private static void PoseEndpoint4461(string[][] rows)
        {
            // STEP 4461 still contains measured poses. Close just the preceding solve's
            // height without inventing root-up, an ankle torque, identity or an issue at 4461.
            var ticks=PoseFixture(rows,4441);var seed=ticks[4458];
            var probe=new Replay(seed,seed.IssuedShoe,Replay.Timing.PoseLead);
            for (int n=4458;n<=4460;n++) probe.Read(ticks[n],ticks[n].IssuedShoe,true);
            var src=rows.Single(r=>r[0]=="Step" && r[2]=="4461")[3];var t=ticks[4461];
            var shoe=Parts225(src,"shoeCom-ankle-w-r");var shin=Parts225(src,"shinCom-ankle-w-r");
            var endpoint=new RightReleaseIssuedSequence.Receipt();endpoint.Start(t);endpoint.Geometry=true;
            var box=seed.IssuedShoe.Pose.Box;
            box.FootAnkle=t.Foot;box.LowerAnkle=t.Lower;box.FootR=BudgetQ(shoe[3]);box.Box=t.BoxMin;box.Dt=t.Step.Dt;
            endpoint.Pose.Box=box;endpoint.Pose.Com=BudgetV(shoe[0]);endpoint.Pose.W=BudgetV(shoe[2]);
            endpoint.LowerR=BudgetQ(shin[3]);endpoint.LowerW=BudgetV(shin[2]);endpoint.LowerCom=BudgetV(shin[0]);
            Check.That(RightReleaseShoeRotation.NativeCornerError(probe.Lanes[0].Solve,endpoint)<=LandingFootTraction.LandingMargin &&
                MathF.Abs(probe.Lanes[0].Solve.PredictedBox-t.BoxMin)<=LandingFootTraction.LandingMargin,"actual COM and eight corners close at PRE 4461");
            foreach (var lane in probe.Lanes)
            {
                Check.That(RightReleaseShoeRotation.CloseSolve(lane.Solve,endpoint,out var pose)==null,"orientation endpoint from last verified command");
                var foot=lane.Move.Position+RightReleaseShoeRotation.Ankle(endpoint.Pose.Com,t.Foot,box.FootR,pose.FootR);
                float bottom=RightFootTorqueForecast.Clearance(box,foot,pose.FootR)*1000;
                Check.Near(bottom,lane.Eighths switch { 0=>-11.2788f,4=>-9.2757f,_=>-8.7453f },.004f,
                    "earlier preparation still deep at last measurable PRE 4461 endpoint");
            }
        }
        private static void PoseLeadLift227()
        {
            var rows=Data("RightShoePoseLead228");var log=ObservedPoseWindow(rows,3726,3738);
            var follows=FollowRows(log,"WINDOW");
            foreach (var (q,mm) in new[]{(4,1.409f),(5,2.814f)})
            {
                var pose=FallingRows(log,"POSE").Single(r=>Val(r,"origin-seed-local-eighths")=="3726|3727|3736|"+q);
                Check.Near(Num(Parts225(pose,"bottom-gap-spread-maxAbsRay-comShiftYMm")[0]),mm,.004f,"height at conditional ordinary");
                var f=follows.Single(r=>Val(r,"origin-seed-entry-eighths")=="3726|3727|3736|"+q && Val(r,"timing")=="TwoForecasts");
                Check.That(Val(f,"end-local")=="SourceReleased|3737" && Val(f,"twoStepResult")=="BoutEndedBeforeTwo" && Val(f,"followingStrong-measured-longestRun-firstReady-secondReady")=="0|0|0|0|0","first subsequent PRE is a physical source exit");
            }
            Check.That(FollowRows(log,"INPUT").Count(r=>Val(r,"origin-local")=="3726|3736")==1,"the two shares retain one copy of the issued command");
            var ctl=rows.Single(r=>r[0]=="Control" && r[1]=="3726")[3];
            Check.That(Val(ctl,"id-nextFormal-kind")=="4|3776|Ordinary" && Val(ctl,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|2|11.860538","different native opportunity gets its own signed load");
        }
        private static void PoseLeadControl227()
        {
            var rows=Data("RightShoePoseLead228");var ticks=PoseFixture(rows,5922);
            var t=ticks[5951];var before=new Post.PoseHeights(ticks[5950]);var now=new Post.PoseHeights(t);
            Check.Near((t.ChainHeight.Minimum.y-t.ChainHeight.Minimum.x)*1000f,-29.71f,.01f,"deep target at 5951");
            Check.That(now.AtFoot<now.Actual && Post.PoseSignal(before,now,out _,out _,out _)==null,"adopting the selected shoe pose there would lower the sole");
            var w=rows.Single(r=>r[0]=="Window" && r[1]=="5922")[3];
            var control=rows.Single(r=>r[0]=="Control" && r[1]=="5922")[3];var formal=rows.Single(r=>r[0]=="Formal" && r[1]=="5922")[3];
            Check.That(Val(w,"origin-kind-preview-control")=="5922|Timeout|5913|15" && Val(w,"end")=="Precontact" &&
                Parts225(w,"last-freeSteps-missingMotion")[0]=="5977" && Val(formal,"kind-motion-priorPrecontact")=="Ordinary|STEADY|5977" &&
                Val(control,"id-nextFormal-kind")=="15|6000|Ordinary","selected floor, re-open and true next formal control");
            Check.That(Val(formal,"firstReady-lostReady-eligible-full-nonzero-joined")=="6004|0|6005|6005|6005|6005" &&
                Val(control,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|4|23.5910368","actual first load-ready, full solves and positive ground impulse");
        }

        private static Trace.Tick LeadTick(int n,float goal=-1f,float shoe=-6f)
        {
            var t=PostTick(n,shoe,shoe);t.Motion="STEADY";t.Phase=Phase.Approach;
            t.ChainHeight=new RightLandingChainHeight { Sole=RightLandingChainHeight.SoleState.Closed,
                Epoch=t.Step.Epoch,Shared=t.Step.Sequence,Source=t.Source.Clock.Sequence,Root=t.Source.Root,
                Body=t.Body,Lower=t.DescentShoe.LowerBody,Floor=t.Floor,Minimum=new Vector3(0,goal*.001f,t.BoxMin),
                Ankle=new Vector3(0,0,0),Lever=new Vector3(0,goal*.001f,t.BoxMin) };
            return t;
        }
        private static void PoseLeadGuards()
        {
            var p=LeadTick(10,-6f);var n=LeadTick(11,-4f);
            p.Step.Dt=.02f;n.Step.Dt=.005f;
            Check.That(Post.PoseSignal(new Post.PoseHeights(p),new Post.PoseHeights(n),out float g,out _,out _)==null,"short new dt cannot borrow two previous long steps");
            Check.Near(g,-.003f,1e-6f,"dt-normalized target projection");
            n.Step.Dt=.02f;
            Check.That(Post.PoseSignal(new Post.PoseHeights(p),new Post.PoseHeights(n),out g,out _,out _)=="RisingWithinTwoSolves","two comparable solves reach the band");
            var fastPrevious=LeadTick(20,-24f,-30f);var fast=LeadTick(21,-4f,-12f);
            Check.That(Post.PoseSignal(new Post.PoseHeights(fastPrevious),new Post.PoseHeights(fast),out g,out _,out int paired)=="RisingWithinTwoSolves" && paired==1,
                "first discrete horizon fits even when the second overshoots the band");
            Check.Near(g,.036f,1e-6f,"archived output still identifies the second horizon");
            fastPrevious=LeadTick(20,-6f,-12f);fast=LeadTick(21,-4f,-12f);
            fastPrevious.ChainHeight.Ankle.z=-.035f;fast.ChainHeight.Ankle.z=.005f;
            Check.That(Post.PoseSignal(new Post.PoseHeights(fastPrevious),new Post.PoseHeights(fast),out _,out _,out _)==null,
                "one current in-band height cannot cover the other at a different solve");
            n.Step.Sequence++;
            Check.That(Post.PoseSignal(new Post.PoseHeights(p),new Post.PoseHeights(n),out _,out _,out _)==null,"no slope across a missing physical solve");
            foreach (string bound in new[]{"clean","oldHeight","wrongBody","oldSource","wrongFloor","deepLatch","pending","wrongMotion","overSpeed","wrongSurface","bigGap","goalStillLow","noPoseGain"})
            {
                var a=new Post();var previous=LeadTick(9);Preview(ref previous,8);
                var t=LeadTick(10);ClosePreview(ref t,8,End.Timeout);
                switch (bound)
                {
                    case "oldHeight": t.ChainHeight.Shared--;break;
                    case "wrongBody": t.ChainHeight.Lower++;break;
                    case "oldSource": t.ChainHeight.Source--;break;
                    case "wrongFloor": t.ChainHeight.Floor++;break;
                    case "deepLatch":t.RightOpenDepth=9;break;
                    case "pending":t.PendingMiss=true;break;
                    case "wrongMotion":t.Motion="TURN";break;
                    case "overSpeed":t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,0,1f);break;
                    case "wrongSurface":t.RightIdentity.Collider++;break;
                    case "bigGap":t.Lower+=Vector3.right*.006f;break;
                    case "goalStillLow":t.ChainHeight.Minimum.y=-.01f;break;
                    case "noPoseGain":t.ChainHeight.Lever.y=-.009f;break;
                }
                a.Observe(previous,t);a.Cut("Stop");
                Check.That(LeadRows(PostText(a),"TRIGGER").Length==(bound=="clean"?1:0),"prospective guard "+bound);
            }
        }
        private static void PoseLeadOwner()
        {
            foreach(string mode in new[]{"preparation","ownerDepth","missingReceipt","weak","wrongMotion"})
            {
                var t=PostTick(10,-6,-6);t.Motion="STEADY";t.Phase=Phase.Stance;
                var lane=new Replay.Lane(Replay.Policy.Native,t.IssuedShoe);
                if (mode!="ownerDepth") { t.QualifiedIdentity=false;t.Entry=default; }
                lane.Measure(t,t.IssuedShoe,true,true,true,true);
                for (int n=11;n<=17;n++)
                {
                    t=PostTick(n,1,1);t.Motion="STEADY";t.Phase=Phase.Stance;
                    t.Entry.Confirmed=t.Entry.IdentityHeld=t.Entry.LegacyReady=true;
                    if (mode=="weak" && n==14) t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,0,.6f);
                    if (mode=="missingReceipt" && n<=15) t.Entry=default;
                    lane.Measure(t,t.IssuedShoe,true,RightReleaseIssuedSequence.Strong(t),false,true);
                }
                if(mode=="preparation") Check.That(lane.Conditional==14,"initial ineligible deep pose can prepare, then hold current native identity for 50 ms");
                if(mode=="ownerDepth") Check.That(lane.Conditional==0,"depth during the real owner evaluation is sticky through the bout");
                if(mode=="missingReceipt" || mode=="weak") Check.That(lane.Conditional==0,"unverified or interrupted hold cannot pass");
                if(mode=="wrongMotion")
                {
                    var start=LeadTick(10);var probe=new Replay(start,start.IssuedShoe,Replay.Timing.PoseLead);
                    start.Motion="TURN";probe.Read(start,start.IssuedShoe,true);
                    Check.That(probe.End=="SourceApproachEnded" && probe.Lanes.All(l=>l.Slots==0),"departure closes before issuing or qualifying");
                }
            }
        }
        private static void PoseLeadArchive()
        {
            var a=new Post();var prev=LeadTick(1,-8);Preview(ref prev,1);
            for(int n=2;n<=103;n++)
            {
                var t=LeadTick(n,n>=95?-1f:-8f);
                t.Entry=default;
                if (n==2) ClosePreview(ref t,1,End.Timeout);
                if (n==100) t.IssuedShoe.PairReady=false;
                if (n==101) t.IssuedShoe.Predicted=false;
                a.Observe(prev,t);prev=t;
            }
            a.Cut("ManualStop");var log=PostText(a);
            var trial=LeadRows(log,"TRIAL").Single();
            Check.That(Val(trial,"origin-seed-nativeControl")=="2|95|1" && Val(trial,"samples-free-inputs-missingInput-partialPair")=="9|9|8|1|1" &&
                Val(trial,"archiveEnd-local")=="ManualStop|103","raw archive continues even after an early replay failure, beyond the 64-step generic prefix");
            var inputs=LeadRows(log,"INPUT");
            Check.That(inputs.Select(s=>int.Parse(Parts225(s,"origin-seed-local")[2])).SequenceEqual(new[]{95,96,97,98,99,100,102,103}) &&
                Val(inputs[5],"pairReady")=="False","eight genuine issues, partial is distinct from absent");
            Check.That(LeadRows(log,"STEP").Length==9 && !log.Contains("TwoFreeGeometrySteps"),"partial grids do not establish admission");
        }
        private static void PoseLeadLedger()
        {
            var rows=Data("RightShoePoseLead228");
            foreach (int ordinary in new[]{3736,3737})
            {
                var ticks=PoseFixture(rows,3726);
                // This constructed ownership test supplies monotonic synthetic source times.
                // The independent archive tests above never fill a missing historical motor issue.
                foreach (int k in ticks.Keys.ToArray())
                {
                    var stamped=ticks[k];
                    stamped.Source.Clock.Time=stamped.Source.Clock.Sequence/60f;
                    stamped.Step.FixedTime=stamped.Step.UnscaledTime=stamped.Step.Sequence/60f;
                    if(stamped.IssuedShoe!=null) { stamped.IssuedShoe.Step=stamped.Step;stamped.IssuedShoe.Source=stamped.Source.Clock; }
                    ticks[k]=stamped;
                }
                var a=new Post();var ledger=new RightFormalLoadAudit();
                var previous=ticks[3726];previous.Local--;previous.Step.Sequence--;Preview(ref previous,3717);
                for (int n=3726;n<=3738;n++)
                {
                    var t=ticks[n];
                    if (n==3726) ClosePreview(ref t,3717,End.Timeout);
                    if (n>=ordinary) { t.Active=true;t.Was=n>ordinary;t.Ordinary=n==ordinary;t.EventFloor=t.Floor;t.Miss=false; }
                    var sample=Ledger(t);ledger.Pre(sample,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                    if(t.Active) ledger.Callback(sample.Frame,t.Floor,false,"STAY",-2.5f);
                    a.Observe(previous,t);previous=t;
                }
                // Close the last scheduled physics step with an adjacent PRE, then seal.
                var tail=previous;tail.Local++;tail.Step.Sequence++;tail.Was=true;tail.Active=tail.Ordinary=false;
                tail.ReleaseReason=StrongExit;ledger.Pre(Ledger(tail),RightFormalLoadAudit.Start.None);
                a.Cut("End");var open=PostText(a,ledger);ledger.Seal();var closed=PostText(a,ledger);
                string[] At3736(string text)=>FollowRows(text,"CONTROL").Where(s=>Parts225(s,"origin-seed-entry-eighths")[2]=="3736" && Val(s,"timing")=="TwoForecasts").ToArray();
                var links=At3736(closed);
                Check.That(links.Length==2 && links.All(s=>Val(s,"relation")==(ordinary==3736?"SameNativeOrdinary":"LaterFormal")),"relative location is explicit");
                var actual=ordinary==3736?"CLOSED_LOADED_IMPULSE|3|-7.5":"NoMatchedOrdinary|NA|NA";
                Check.That(links.All(s=>Val(s,"observedAtEntry-joinedSteps-signedNs")==actual) &&
                    At3736(open).All(s=>Val(s,"observedAtEntry-joinedSteps-signedNs")==(ordinary==3736?"Unknown|NA|NA":"NoMatchedOrdinary|NA|NA")),"ordinary "+ordinary+" sealed "+Val(links[0],"observedAtEntry-joinedSteps-signedNs")+" open "+Val(At3736(open)[0],"observedAtEntry-joinedSteps-signedNs"));
            }
        }
        private static void PoseLeadFollow()
        {
            var calibration=PostTick(1,1,1);var box=calibration.IssuedShoe.Pose.Box;box.Dt=.01f;
            var point=calibration.Foot;
            Check.Near(Follow.AdmissionPrediction(box,point,Quaternion.identity,point,Vector3.zero,new Vector3(3f,0,0)),-.002f,1e-6f,"toe velocity times dt is lower than the center projection");
            foreach (string mode in new[]{"two","gap","restart","nextHigh","owner","source","unknown","wrongStamp","jump","manual"})
            {
                var seed=PostTick(10,1,1);var f=seed.IssuedShoe;
                var follow=new Follow(Replay.Timing.PoseLead,7,seed,new Replay.Lane(Replay.Policy.Native,f));
                follow.Read(seed,f,true);
                if (mode=="manual") follow.Stop("ManualStop",10);
                for (int n=11;n<=14 && follow.End==null;n++)
                {
                    var t=PostTick(n,1,1);t.Phase=Phase.Stance;var current=t.IssuedShoe;
                    if (mode=="gap" || (mode=="restart" && n==12)) t.Lower+=Vector3.right*.006f;
                    if (mode=="nextHigh") current.Pose.Velocity=Vector3.up*.2f;
                    if (mode=="owner") t.Precontact=true;
                    if (mode=="source") t.Phase=Phase.Lift;
                    if (mode=="unknown") t.Age=float.NaN;
                    if (mode=="wrongStamp") current.Source.Sequence++;
                    if (mode=="jump") t.Local++;
                    follow.Read(t,current,!t.Precontact);
                }
                if(follow.End==null) follow.Stop("EndOfFixture",14);
                var b=new StringBuilder();follow.Append(b,5,9);var report=b.ToString();var row=FollowRows(report,"WINDOW").Single();
                string expected=mode switch { "two"=>"TwoFreeGeometrySteps|12","restart"=>"TwoFreeGeometrySteps|14","gap" or "nextHigh"=>"EndOfFixture|14",
                    "owner"=>"NativePrecontact|11","source"=>"SourceReleased|11","unknown"=>"MissingSource|11","wrongStamp"=>"MissingSameSurfacePose|11",
                    "jump"=>"ClockDiscontinuity|12",_=>"ManualStop|10" };
                Check.That(Val(row,"end-local")==expected,"tail closure "+mode+" "+Val(row,"end-local"));
                string result=mode is "two" or "restart"?"TwoObserved":mode=="owner"?"PhysicalBoundary":mode=="source"?"BoutEndedBeforeTwo":"Incomplete";
                Check.That(Val(row,"twoStepResult")==result,"unobserved and proven short bouts remain distinct "+mode);
                var geometry=FollowRows(report,"GEOMETRY");
                if (mode=="nextHigh") Check.That(geometry.All(s=>Val(s,"gate-streak")=="PredictedHeight|0"),"use PRE forecast when the current height and issued height both fit");
                if (mode=="restart") Check.That(geometry.Select(s=>Val(s,"gate-streak")).SequenceEqual(new[]{"Ready|1","AnchorGap|0","Ready|1","Ready|2"}),"two following steps must be adjacent");
                Check.That(geometry.All(s=>int.Parse(Parts225(s,"origin-seed-entry-eighths-local")[4])>10) && Val(row,"evidence")=="FREE_GEOMETRY_ONLY","entry itself cannot earn a step or impulse");
            }
        }
    }
}
