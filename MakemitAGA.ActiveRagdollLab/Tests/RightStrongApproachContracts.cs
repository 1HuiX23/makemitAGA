using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using End = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunStrongApproach()
        {
            Check.Run("225 all archived 224 B strong Approach edges and both native control outcomes",ApproachHistory);
            Check.Run("225 closed 3538 native and two-pulse changed-state replays on original rigid inputs",ApproachReplay224);
            Check.Run("225 same-solve seed boundaries, missing forecasts, sticky depth and owner receipts",ApproachAdmission);
            Check.Run("225 late edge captures all raw commands through a 33ms source exit without crossing",ApproachLateCapture);
            Check.Run("225 evidence cap, interrupted replay, ownership changes and adjacent new bouts",ApproachInterruptions);
        }
        private const string Early="RIGHT_STRONG_APPROACH_";
        private static string[] EarlyRows(string log,string kind) => Records(log,Early+kind+"_V042250");
        private static string[] Parts225(string row,string field) => Val(row,field).Split('|');
        private static Trace.Tick Approach224(string window,string step,string input)
        {
            var ids=Parts225(window,"epoch-root-foot-lower-floor").Select(int.Parse).ToArray();
            var stamp=Parts225(step,"origin-local-shared-source").Select(int.Parse).ToArray();
            var phase=Parts225(step,"motion-phase-strong-swing");
            var five=Parts225(step,"hits-surface-five-qualified-centerMm-spreadMm");
            var stampTime=Parts225(step,"dt-ageMs-fresh");
            var render=Parts225(step,"renderDtMs-heldFixed-openDepth");
            var box=Parts225(step,"min-pred-gap-maxAbsNativeRayMm");
            var speed=Values(Val(step,"sourceTangent-normalMps"));
            var ev=Parts225(step,"free-miss-depthLatch");
            var entry=Parts225(step,"entry-held-ready-confirmed");
            var t=new Trace.Tick { Local=stamp[1],Body=ids[2],Floor=ids[4],Phase=Enum.Parse<Phase>(phase[1]),Motion=phase[0],
                Age=Num(stampTime[1])*.001f,Fresh=bool.Parse(stampTime[2]),Held=int.Parse(render[1]),Inside=bool.Parse(five[2]),
                QualifiedIdentity=bool.Parse(five[3]),RightOpenDepth=int.Parse(render[2]),Miss=bool.Parse(ev[1]),NativeDepthLatch=int.Parse(ev[2]),
                BoxMin=Num(box[0])*.001f,Foot=BudgetV(Parts225(step,"shoeCom-ankle-w-r")[1]),Lower=BudgetV(Parts225(step,"shinCom-ankle-w-r")[1]) };
            t.Step.Epoch=t.Source.Clock.Epoch=ids[0];t.Source.Root=ids[1];
            t.Step.Sequence=stamp[2];t.Step.SourceSequence=t.Source.Clock.Sequence=stamp[3];t.Source.Clock.Dt=Num(render[0])*.001f;
            t.Step.Dt=input==null ? Num(stampTime[0])*.001f : Num(Val(input,"dt"));
            t.Gait=new FootGaitEvidence(int.Parse(five[0]),bool.Parse(five[2]),int.Parse(five[1]),Num(box[3])*.001f,Vector3.up,speed[1],speed[0]);
            if (input!=null)
            {
                ReadFixtureRigidMotion(ref t,ids[3],t.Step.Dt,RigidFields.Select(k=>Val(input,k)).ToArray());
                var f=t.IssuedShoe;
                Check.That(f.Matches(t) && Rot.VerifyNative(f)==null,"issued native shoe/shin pair "+t.Local);
                Check.Near(f.Issued.Box*1000,Num(box[1]),.0005f,"published forecast "+t.Local);
                var law=Values(Val(input,"Kp-Kd-base-selected-baselineY"));
                f.Motion.Tether=new RightAnkleLandingSequence.Tether { IssuedLocal=int.Parse(Val(input,"tetherLocal")),Raw=BudgetV(Val(input,"rawA")),
                    Kp=law[0],Kd=law[1],BaseCap=law[2],SelectedCap=law[3],BaselineAppliedY=law[4],HardGap=FootContactGeometryLimits.AnchorValidityMeters };
            }
            // 224 STEP records measured identity centres, spreads and the owner's actual qualified flag.
            // A STEP without INPUT stays geometry/decision evidence only.
            t.RightIdentity=FootGroundIdentityReading.Read(int.Parse(five[0]),bool.Parse(five[2]),int.Parse(five[1]),false,1f,
                Num(five[4])*.001f,Num(five[5])*.001f);
            if (bool.Parse(entry[0]))
                t.Entry=new OrdinaryFootEntry.Sample { Local=t.Local,Floor=t.Floor,NativeSole=t.BoxMin,NativeInside=t.Inside,
                    IdentityHeld=bool.Parse(entry[1]),LegacyReady=bool.Parse(entry[2]),Confirmed=bool.Parse(entry[3]) };
            Check.That(Seq.Strong(t)==bool.Parse(phase[2]),"native source phase and speed "+t.Local);
            return t;
        }

        private static Dictionary<int,Trace.Tick> ReadApproach224(string[][] rows,int origin)
        {
            var w=rows.Single(r=>r[0]=="Window" && int.Parse(r[1])==origin)[3];
            var inputs=rows.Where(r=>r[0]=="Input" && int.Parse(r[1])==origin).ToDictionary(r=>int.Parse(r[2]),r=>r[3]);
            var ticks=new Dictionary<int,Trace.Tick>();
            foreach (var r in rows.Where(r=>r[0]=="Step" && int.Parse(r[1])==origin))
            {
                int n=int.Parse(r[2]);inputs.TryGetValue(n,out var input);ticks.Add(n,Approach224(w,r[3],input));
            }
            return ticks;
        }
        private static void ApproachHistory()
        {
            var rows=Data("RightStrongApproach224");
            var edges=rows.Where(r=>r[0]=="Edge").ToArray();var eligible=new List<int>();
            Check.That(rows.Count(r=>r[0]=="Window")==28 && edges.Length==12,"all 28 native windows, twelve observed edges");
            foreach (var window in edges.GroupBy(r=>int.Parse(r[1])))
            {
                var ticks=ReadApproach224(rows,window.Key);
                foreach(var r in window)
                {
                    int n=int.Parse(r[2]);var t=ticks[n];var p=ticks[n-1];
                    Check.That(Trace.Next(p,t) && !Seq.Strong(p) && t.Phase==Phase.Approach && Seq.Strong(t),"adjacent native edge "+n);
                    var s=rows.Single(row=>row[0]=="Step" && row[1]==r[1] && row[2]==r[2])[3];
                    float issued=Num(Parts225(s,"min-pred-gap-maxAbsNativeRayMm")[1])*.001f;
                    if (Post.CheckApproach(t,issued)==Post.ApproachReject.None) eligible.Add(n);
                }
            }
            Check.That(eligible.OrderBy(n=>n).SequenceEqual(new[]{3538,5731}),"rising and timeout starts without selecting any subsequent miss");
            var shortBout=ReadApproach224(rows,5697);
            var dwell=new RightLandingDwell();
            for (int n=5731;n<=5734;n++)
            {
                var t=shortBout[n];dwell.Read(n,t.Step.Dt,Seq.Strong(t) && Replay.SourceSpeed(t));
                Check.That(t.IssuedShoe==null,"no archived rigid INPUT at "+n);
            }
            Check.Near((float)dwell.Longest*1000,33.3333f,.002f,"actual continuous source time");
            Check.That(dwell.First50==0 && shortBout[5734].Phase==Phase.Lift,"no 50ms decision before lift");
            var controls=rows.Where(r=>r[0]=="Control").ToArray();
            Check.That(controls.Length==2 && Val(controls[0][3],"id-nextFormal-kind")=="5|3605|Ordinary" &&
                Val(controls[0][3],"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|4|23.6835451" &&
                Val(controls[1][3],"id-nextFormal-kind")=="13|5774|Ordinary" &&
                Val(controls[1][3],"nextActualOutcome-steps-Ns")=="NONZERO_WITHOUT_FULL_LOAD|0|NA","separate actual controls");
        }
        private static void ApproachReplay224()
        {
            var ticks=ReadApproach224(Data("RightStrongApproach224"),3530);
            var start=ticks[3538];var trial=new Replay(start,start.IssuedShoe,Replay.Timing.StrongApproach);
            for(int n=3538;n<=3541;n++)
            {
                var t=ticks[n];trial.Read(t,t.IssuedShoe,true);
                if (n==3540)
                    Check.That(trial.Lanes.Skip(1).All(l=>l.Slots==2 && l.Extra==2 && l.Solve.ExtraTorque.sqrMagnitude==0 && l.Conditional==0),
                        "third command uses ordinary feedback on the changed state");
            }
            Check.That(trial.End=="BothAlternativesConditional" && trial.StopAt==3541 && ticks[3541].Miss,"first actual confirmed miss");
            var h=new[]{-3.365882f,-1.5645f,-1.1106f};
            for(int i=0;i<3;i++)
            {
                var l=trial.Lanes[i];Check.Near(l.Last.Bottom*1000,h[i],.003f,"closed clearance lane "+l.Eighths);
                Check.That(l.Closed==3 && l.Slots==(i==0?0:2) && l.Conditional==(i==0?0:3541),"closed solves and first conditional");
                if (i>0)
                {
                    Check.Near(l.Last.Gap*1000,i==1?1.9644f:2.0542f,.003f,"three-dimensional ankle separation");
                    Check.Near(l.Last.MaxRay*1000,i==1?7.7317f:7.5026f,.004f,"selected five rays");
                    Check.That(l.End=="ConditionalOrdinary" && l.Loss==0 && l.Last.IdentityHeld && l.Last.Confirmed && l.Ready>=2 &&
                        l.PeakA<=30.001f && l.PeakTorque<=.35001f,"identity, native ready run and original caps");
                }
            }
            var output=new StringBuilder();trial.Append(output,3530);var issues=EarlyRows(output.ToString(),"ISSUE");
            Check.That(issues.Length==9,"three issued commands for each policy before the conditional boundary");
            foreach (var row in issues)
            {
                var key=Parts225(row,"origin-seed-local-eighths").Select(int.Parse).ToArray();
                var t=ticks[key[2]];float dt=t.Step.Dt;
                var torque=BudgetV(Val(row,"ankleTorqueNm"));var prep=BudgetV(Val(row,"preparationAboveOwnFeedbackNm"));
                var opposite=BudgetV(Val(row,"oppositeShinDeltaNms"));
                Check.That(((t.IssuedShoe.Motion.Angular.Drive-torque)*dt-opposite).magnitude<1e-7f,"opposing lower impulse on each issued command");
                Check.That(Val(row,"stage")==(key[3]==0?"Native":key[2]==3540?"OrdinaryFeedback":"Preparation") &&
                    (prep.sqrMagnitude>1e-14f)==(key[3]>0 && key[2]<3540),"stored preparation relative to current ordinary feedback");
            }
            var later=ticks[3542];trial.Read(later,later.IssuedShoe,true);
            Check.That(trial.Lanes.All(l=>l.Last.Local==3541),"no free extrapolation after both candidate ordinary outcomes");
        }

        private static Trace.Tick EarlyTick(int n,float h=2f,float next=2f,Phase phase=Phase.Approach)
        {
            var t=PostTick(n,h,next,phase==Phase.Lift?.7f:.1f);t.Phase=phase;
            t.Entry.Confirmed=false;t.Entry.IdentityHeld=false;return t;
        }
        private static void ApproachAdmission()
        {
            foreach (string example in new[]{"inside","heightLow","heightHigh","equalForecast","noForecast","3d","five","ray","age","latch","miss","pending","receipt","confirmed","notYetReady"})
            {
                var t=EarlyTick(10);float pred=t.BoxMin-.0001f;
                var expected=Post.ApproachReject.None;
                switch(example)
                {
                    case "heightLow":t.BoxMin=.000999f;pred=0;expected=Post.ApproachReject.Height;break;
                    case "heightHigh":t.BoxMin=.025001f;expected=Post.ApproachReject.Height;break;
                    case "equalForecast":pred=t.BoxMin;expected=Post.ApproachReject.NotDescending;break;
                    case "noForecast":pred=float.NaN;expected=Post.ApproachReject.ForecastUnavailable;break;
                    case "3d":t.Lower+=new Vector3(.0035f,.0035f,0);expected=Post.ApproachReject.AnkleGap;break;
                    case "five":t.RightIdentity.Collider++;expected=Post.ApproachReject.FivePoints;break;
                    case "ray":t.Gait=new FootGaitEvidence(5,true,t.Floor,.025001f,Vector3.up,0,.1f);expected=Post.ApproachReject.FivePoints;break;
                    case "age":t.Age=.100001f;expected=Post.ApproachReject.SourceAge;break;
                    case "latch":t.RightOpenDepth=9;expected=Post.ApproachReject.DepthOrMiss;break;
                    case "miss":t.Miss=true;expected=Post.ApproachReject.DepthOrMiss;break;
                    case "pending":t.PendingMiss=true;expected=Post.ApproachReject.DepthOrMiss;break;
                    case "receipt":t.Entry.Floor++;expected=Post.ApproachReject.EntryUnavailable;break;
                    case "confirmed":t.Entry.Confirmed=true;expected=Post.ApproachReject.AlreadyConfirmed;break;
                    case "notYetReady":t.Entry.LegacyReady=false;break;
                }
                t.Entry.NativeSole=t.BoxMin;
                Check.That(Post.CheckApproach(t,pred)==expected,"gate "+example);
            }
            foreach(float h in new[]{RightFootPrecontact.MinHeight,FootContactGeometryLimits.RecoveryMaxGapMeters})
            {
                var t=EarlyTick(12);t.BoxMin=t.Entry.NativeSole=h;t.Lower=t.Foot+Vector3.right*RightReleaseDescent.Radius;t.Age=.1f;
                Check.That(Post.CheckApproach(t,h-.0001f)==Post.ApproachReject.None,"inclusive height, age and 3D margin");
            }
        }
        private static void ApproachLateCapture()
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=170;n++)
            {
                bool bout=n>=145 && n<=147;
                var t=EarlyTick(n,n==145?3:2,2,bout?Phase.Approach:Phase.Lift);
                if (n==1) Preview(ref t,1);
                if (n==2) ClosePreview(ref t,1,End.Timeout);
                if (n>=4 && n<140 && n%2==0) t.Miss=true; // Exhaust the legacy crossing observer's INPUT quota.
                t.Active=n==165 || n==166;t.Was=n==166 || n==167;t.Ordinary=n==165;
                var sample=Ledger(t);ledger.Pre(sample,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if (t.Active) ledger.Callback(sample.Frame,t.Floor,false,"STAY",2f);
                SendPair(trace,t);
                if (n==145) t.IssuedShoe.Motion.Tether.Raw.y=12345;
            }
            trace.Seal();ledger.Seal();string log=trace.Summary(ledger);
            var w=EarlyRows(log,"WINDOW").Single();
            Check.That(Val(w,"observedEdges-eligible")=="1|1" && Val(w,"origin-kind-nativeControl")=="2|Timeout|1","one prospective same-segment start");
            var old=Records(log,PostWin).Single();
            Check.That(int.Parse(Parts225(old,"totalSteps-prefix-landmarks-extraLandmarkRequests-inputsOmitted")[4])>0 &&
                Val(old,"seeds-omitted-firstBlock-local").StartsWith("0|0|"),"legacy quota actually exhausted with no crossing seed");
            var trial=EarlyRows(log,"TRIAL").Single();
            Check.That(Val(trial,"archiveEnd-local")=="SourceSpeedOrAgeExit|148" && Val(trial,"samples-free-inputs-missingInput-partialPair")=="4|4|4|0|0",
                "all three strong inputs and the measured source-exit endpoint");
            var input=EarlyRows(log,"INPUT");
            Check.That(input.Select(r=>Val(r,"origin-seed-local")).SequenceEqual(new[]{"2|145|145","2|145|146","2|145|147","2|145|148"}) &&
                Val(input[0],"rawA")=="0,0,0","new archive independent of crossing quota and recycled owner slots");
            var end=EarlyRows(log,"STEP").Last();
            Check.That(Parts225(end,"origin-seed-local-shared-source")[2]=="148" && Val(end,"geometry-net-pair")=="True|True|True" &&
                Val(end,"entry-held-ready-confirmed").EndsWith("|False"),"terminal pose and actual entry state retained");
            var lanes=EarlyRows(log,"LANE");
            Check.That(lanes.Length==3 && lanes.All(r=>Parts225(r,"firstLoss-speedFit50-receiptedConditional")[2]=="0"),"short source never credited");
            var c=Records(log,PostCtl).Single();
            Check.That(Val(c,"id-nextFormal-kind")=="1|165|Ordinary" && Val(c,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|2|4","one physical impulse ledger");
        }

        private static void ApproachInterruptions()
        {
            foreach(string mode in new[]{"cap","pair","endInput","stamp","precontact","ordinary","recovery","lostFloor","quietLift","discontinuity","secondEdge","initialStrong"})
            {
                var a=new Post();var prev=EarlyTick(1);Preview(ref prev,1);
                int end=mode=="cap"?106:10;
                for(int n=2;n<=end;n++)
                {
                    bool seed=n==4 || (mode=="secondEdge" && n==8);
                    bool breakBout=mode=="secondEdge" && n==7;
                    bool early=mode=="initialStrong" || n>=4;
                    var t=EarlyTick(n,seed?3:2,2,early && !breakBout?Phase.Approach:Phase.Lift);
                    if(n==2)ClosePreview(ref t,1,End.Rising);
                    if(n==4 && mode=="stamp") t.IssuedShoe.Local++;
                    if(n==4 && mode=="pair") { t.IssuedShoe.PairReady=false;t.IssuedShoe.PairIssue="NoActualAngularPair"; }
                    if(n==6 && mode=="endInput") t.IssuedShoe=null;
                    if(n==6 && mode=="precontact") Preview(ref t,n);
                    if(n==7 && (mode=="ordinary" || mode=="recovery"))
                    {
                        t.Active=true;t.Ordinary=mode=="ordinary";t.Recovery=!t.Ordinary;
                        t.Entry.Confirmed=t.Entry.IdentityHeld=true;
                    }
                    if(n==6 && mode=="discontinuity")t.Step.Sequence++;
                    if(n==6 && mode=="lostFloor")t.RightIdentity.Collider=0;
                    if(n==7 && mode=="quietLift")t.Phase=Phase.Lift;
                    a.Observe(prev,t);prev=t;
                    if (n==7 && (mode=="ordinary" || mode=="recovery" || mode=="quietLift"))break;
                }
                a.Cut("RunEnd");var text=PostText(a);
                var trial=EarlyRows(text,"TRIAL");
                if (mode=="initialStrong") { Check.That(trial.Length==0 && EarlyRows(text,"EDGE").Length==0,"no predecessor inside window");continue; }
                if (mode=="stamp") { Check.That(trial.Length==0 && Val(EarlyRows(text,"EDGE").Single(),"reject")=="ForecastUnavailable","no stale slot");continue; }
                if (mode=="secondEdge") { Check.That(trial.Length==2 && EarlyRows(text,"INPUT").Any(r=>Val(r,"origin-seed-local")=="2|8|8"),"new bout starts independent archive");continue; }
                var s=trial.Single();
                switch(mode)
                {
                    case "cap":Check.That(Val(s,"archiveEnd-local")=="EvidenceLimit|99" && Parts225(s,"samples-free-inputs-missingInput-partialPair")[0]=="96","explicit bounded horizon");break;
                    case "pair":Check.That(Val(s,"replayEnd-local")=="NoActualAngularPair|4" && Val(s,"samples-free-inputs-missingInput-partialPair")=="7|7|7|0|1","native archiving continues after replay refusal");break;
                    case "endInput":Check.That(Val(s,"replayEnd-local")=="MissingCurrentPose|6" && Val(s,"samples-free-inputs-missingInput-partialPair")=="7|7|6|1|0","missing raw input stays missing");break;
                    case "lostFloor":Check.That(Val(s,"archiveEnd-local")=="SelectedGroundLost|6" && EarlyRows(text,"LANE").All(r=>Parts225(r,"firstLoss-speedFit50-receiptedConditional")[2]=="0"),"identity exit");break;
                    case "quietLift":Check.That(Val(s,"archiveEnd-local")=="StrongSequenceExit|7" && EarlyRows(text,"LANE").All(r=>Num(Parts225(r,"maxOverlap-maxRealIdentityOverlapMs")[0])<34),"quiet lift cannot earn the last 16.7 ms");break;
                    case "discontinuity":Check.That(Val(s,"archiveEnd-local")=="Discontinuity|5" && EarlyRows(text,"STEP").Length==2,"never join across a gap");break;
                    case "precontact":Check.That(Val(s,"archiveEnd-local")=="Precontact|6" && EarlyRows(text,"INPUT").Length==2 && EarlyRows(text,"STEP").Length==3,"measure owner boundary without another free issue");break;
                    default:
                        var lanes=EarlyRows(text,"LANE");
                        Check.That(Val(s,"archiveEnd-local")=="Formal|7" && EarlyRows(text,"INPUT").Length==3 &&
                            lanes.All(r=>Parts225(r,"firstLoss-speedFit50-receiptedConditional")[2]==(mode=="ordinary"?"7":"0")),"only first ordinary PRE can close a conditional "+mode);
                        break;
                }
            }
        }
    }
}
