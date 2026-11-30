using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Rot = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using End = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string PostWin="RIGHT_POST_PRECONTACT_WINDOW_V042240",PostCtl="RIGHT_POST_PRECONTACT_CONTROL_V042240",
            PostRow="RIGHT_POST_PRECONTACT_STEP_V042240",PostSummary="RIGHT_POST_PRECONTACT_SUMMARY_V042240";
        internal static void RunPostPrecontact()
        {
            Check.Run("235 right 4604 conditional entry and immediate two closed geometric endpoints",PreLatch234Following);
            Check.Run("235 right conditional load geometry requires two following free endpoints on one source and floor",DepthLoadBoundaries);
            Check.Run("235 only the same native ordinary interval supplies a conditional window with an actual signed load",DepthLoadLedger);
            Check.Run("233 both live arms inherit the verified post-first command",RightBeforeFirstContracts.SharedContinuation233);
            Check.Run("233 measured pre-latch endpoints and adjacent native control",PreLatch232Archive);
            Check.Run("233 exact native control ledger and three-dimensional knee ownership",PreLatch233ControlLedger);
            Check.Run("233 prospective clock, surface, budget, knee and endpoint guards",PreLatch233Guards);
            Check.Run("232 reconciles all four 231 B steady misses across three free segments",Preparation231Bouts);
            Check.Run("232 per-bout preparation preserves live, sealed, omitted and outside counts",Preparation232Limits);
            Check.Run("231 replays the pre-entry strong bout and actual shoe height for five 230 steady misses",PreparationHistory);
            Check.Run("231 incomplete coverage and native ownership prevent cross-bout attribution",PreparationBoundaries);
            Check.Run("231 free-step and miss observation allocate no managed bytes",PreparationAllocation);
            Check.Run("231 H2 prospective descent and vertical budgets overlap two unaided historical loads",SecondSolveControls);
            Check.Run("224 archived timeout, delayed rising exit, four measured snapshots and eleven original loads",PostHistory);
            Check.Run("224 two real motion sequences and paired frozen/coupled tether sensitivity",PostArchiveMotion);
            Check.Run("224 formal then two precontacts, long free interval, late miss and one signed load via normal trace",PostLifecycle);
            Check.Run("224 missing, stale or conflicting precontact/body/clock/plane ownership",PostContinuity);
            Check.Run("224 source-speed, projected geometry and actual identities require overlapping consecutive solves",PostDwell);
            Check.Run("224 bracketed short source bout, censored boundaries, confirmed late hold and pre-existing latch",PostMissBouts);
            Check.Run("224 rejects unverified native tether, reserve dependence and incomplete native angular closure",PostTether);
            Check.Run("224 late seeds, immutable input snapshots, bounded detail and STOP partial outcomes",PostLateEvents);
        }
        private static string PostText(Post p,RightFormalLoadAudit ledger=null)
        { var b=new StringBuilder();p.Append(b,ledger);return b.ToString(); }
        private static void PostHistory()
        {
            var rows=Data("RightPostPrecontact223");
            var exits=rows.Where(r=>r[0]=="Exit").ToArray();
            Check.That(exits.Length==2 && Val("/"+exits[0][3],"lastCloseOrigin-local-end")=="3401|3410|Timeout" &&
                Val("/"+exits[1][3],"lastCloseOrigin-local-end")=="4853|4859|Rising","both native precontact close origins");
            Check.That(int.Parse(Val("/"+exits[1][3],"depthLocal"))-4859==42 && int.Parse(exits[1][2])-4859==45,"late depth versus first confirmed miss");
            var m=rows.Where(r=>r[0]=="Measured").ToArray();
            var actual=m.Select(r=>Num(Val("/"+r[3],"raw-goal-actual-pred-gapMm").Split('|')[2])).ToArray();
            Check.That(m.Length==4 && actual[0]>1 && actual[1]>-2 && actual[2]<-4.5f && actual[3]<-6.1f &&
                Num(Val("/"+m[1][3],"sourceTangent-normalMps").Split('|')[0])>.62f,"exact timeout descent with only four source samples");
            var controls=rows.Where(r=>r[0]=="Control").ToArray();
            Check.That(controls.Length==11 && controls.Count(r=>Val("/"+r[3],"nextActualOutcome-steps-Ns").StartsWith("CLOSED_LOADED_IMPULSE|"))==10 &&
                controls.Count(r=>Val("/"+r[3],"kind")=="Recovery")==2,"native controls and recovered loads retained");
            Check.That(rows.All(r=>r[0]!="Input" || r[1]=="3532" || r[1]=="5621"),"no synthesized historical motion at the two precontact exits");
        }
        private static readonly string[] RigidFields={"com-v-w-netLinearA","shoeMass-drag-angularDrag-maxW","shoeR-principal-inertia",
            "transport-drive-supportNm","foot-lowerAnkle-center-halfM","floorCenter-half-up","shinCom-w-r-principal-inertia",
            "shinMass-angularDrag-maxW","relativeTarget-targetW-ff-realizedA"};

        // 223 recorded the net acceleration, never the three-dimensional raw tether on these steps.
        // Supply the explicit unsaturated sensitivity assumption only in this geometry comparison.
        private static void ConditionTether(Seq.Receipt f)
        {
            var t=ShoeLaw(f.Local,f.Motion.AppliedLinearA.y).Tether;
            t.Raw=f.Motion.AppliedLinearA;f.Motion.Tether=t;
        }
        private static void PostArchiveMotion()
        {
            var rows=Data("RightPostPrecontact223");
            foreach(int origin in new[]{3532,5621})
            {
                var frames=rows.Where(r=>r[0]=="Input" && int.Parse(r[1])==origin).ToArray();
                string endpoint="/"+rows.Single(r=>r[0]=="Endpoint" && int.Parse(r[1])==origin)[3];
                var endIds=Val(endpoint,"shared-source-foot-lower-floor").Split('|').Select(int.Parse).ToArray();
                Replay replay=null;
                Trace.Tick t=default;
                foreach (var r in frames)
                {
                    int local=int.Parse(r[2]);string fields="/"+r[3];
                    t=DescentTick(local,0,float.NaN);t.Body=endIds[2];t.Floor=endIds[4];
                    ReadFixtureRigidMotion(ref t,endIds[3],Num(Val(fields,"dt")),RigidFields.Select(k=>Val(fields,k)).ToArray(),measureDepth:true);
                    var f=t.IssuedShoe; Check.That(Rot.VerifyNative(f)==null,"archived angular owner reproduces "+local);
                    ConditionTether(f);
                    // Speeds are unobserved in these rows. Use only endpoint geometry, not a dwell verdict.
                    t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,0,.4f);
                    replay??=new Replay(t,f); replay.Read(t,f,true);
                }
                var shoe=Val(endpoint,"shoeCom-ankle-w-r").Split('|');
                var shin=Val(endpoint,"shinCom-ankle-w-r").Split('|');
                var end=new Seq.Receipt();t.Local++;end.Start(t);end.Geometry=true;end.Up=BudgetV(Val(endpoint,"up"));
                end.Pose=t.IssuedShoe.Pose;end.Pose.Com=BudgetV(shoe[0]);end.Pose.Box.FootAnkle=t.Foot=BudgetV(shoe[1]);
                end.Pose.W=BudgetV(shoe[2]);end.Pose.Box.FootR=BudgetQ(shoe[3]);
                end.LowerCom=BudgetV(shin[0]);end.Pose.Box.LowerAnkle=t.Lower=BudgetV(shin[1]);end.LowerW=BudgetV(shin[2]);end.LowerR=BudgetQ(shin[3]);
                t.BoxMin=RightFootTorqueForecast.Clearance(end.Pose.Box,t.Foot,end.Pose.Box.FootR);
                var five=Seq.Five(end.Pose.Box,t.Foot,end.Pose.Box.FootR,end.Up);
                t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1,five.Center,five.Spread);
                replay.Read(t,end,true);
                Check.That(replay.End=="NoIssuedShoeForecast" && replay.Lanes.All(l=>l.Closed==frames.Length && l.Conditional==0),"geometric comparison ends at last real pose");
                var frozen=replay.Lanes[1];var coupled=replay.Lanes[2];
                Check.That(coupled.Slots==4 && frozen.Slots==4 && coupled.MaxShift>0 && frozen.MaxShift==0,"four free-issue slots with separate translation");
                if(origin==5621)
                {
                    Check.Near(frozen.MaxRay*1000,24.991f,.012f,"frozen tether apparent five-point pass");
                    Check.Near(coupled.MaxRay*1000,27.764f,.015f,"coupled tether loses the five-point envelope");
                    Check.Near(frozen.MaxGap*1000,4.714f,.012f,"frozen maximum 3D ankle gap");
                    Check.Near(coupled.MaxGap*1000,3.324f,.015f,"coupled maximum 3D ankle gap");
                }
                else { Check.Near(frozen.MaxRay*1000,24.764f,.012f,"other archived window"); Check.That(coupled.MaxGap<frozen.MaxGap,"coupled path reduces ankle separation"); }
            }
        }

        private static Trace.Tick PostTick(int n,float now=1f,float next=1f,float speed=.1f)
        {
            var t=ShoeTick(n,now,next,0,1f/60f,true);
            t.Gait=new FootGaitEvidence(5,true,t.Floor,0f,Vector3.up,0f,speed);
            t.EventFloor=t.PriorFloor=t.Floor;t.Age=.005f;ConditionTether(t.IssuedShoe);return t;
        }
        private static void Preview(ref Trace.Tick t,int origin)
        { t.Precontact=true;t.RightPrecontactOrigin=origin;t.EventFloor=t.Floor; }
        private static void ClosePreview(ref Trace.Tick t,int origin,End reason)
        { t.RightCloseOrigin=origin;t.RightCloseReason=reason;t.RightTimeoutOrigin=reason==End.Timeout?origin:0; }
        private static void PostLifecycle()
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=74;n++)
            {
                var t=PostTick(n,n==50?-1:n==51?-3:1,n==49?-1:n==50?-3:1,n>=48 && n<=51?.1f:.68f);
                t.Was=n==1 || n==2 || n==73 || n==74;t.Active=n==1 || n==72 || n==73;t.Ordinary=n==1;t.Recovery=n==72;
                if(n==2)t.ReleaseReason=StrongExit;
                if(n==3 || n==5)Preview(ref t,n);
                if(n==4)ClosePreview(ref t,3,End.Timeout);
                if(n==6)ClosePreview(ref t,5,End.Rising);
                if(n==51) { t.Miss=true;t.NativeDepthLatch=51; }
                var s=Ledger(t);ledger.Pre(s,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:t.Recovery?RightFormalLoadAudit.Start.Recovery:RightFormalLoadAudit.Start.None);
                if(t.Active)ledger.Callback(s.Frame,t.Floor,false,"STAY",n==1?3f:-2.5f);
                SendPair(trace,t);
                if(n==4 || n==51 || n==65)Check.That(trace.WantsFreeSegment,"tracks free even beyond the old horizon and first miss");
                if(n==3 || n==5)Check.That(!trace.WantsFreeSegment && trace.WantsReleaseControlBody,"reopen ends free sequence while native control lives");
            }
            trace.Seal();string before=trace.Summary(ledger);ledger.Seal();string text=trace.Summary(ledger);
            var windows=Records(text,PostWin);
            Check.That(windows.Select(x=>Val(x,"origin-kind-preview-control")).SequenceEqual(new[]{"2|FormalRelease|0|1","4|Timeout|3|1","6|Rising|5|1"}),"three separate starts one control");
            string late=windows.Last();
            Check.That(Val(late,"end")=="Formal" && Val(late,"last-freeSteps-missingMotion")=="72|66|0" &&
                Val(late,"firstDeep-strong-miss")=="51|48|51" && Val(late,"missSpeedStart-sameBout50")=="48|51","late true speed opportunity around the miss");
            var native=Records(text,PostCtl).Single();
            Check.That(Val(Records(before,PostCtl).Single(),"nextActualOutcome-steps-Ns")=="Unknown|NA|NA" &&
                Val(native,"id-nextFormal-kind")=="1|72|Recovery" && Val(native,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|2|-5","only the measured, sealed signed load");
            Check.That(Val(Records(text,PostSummary).Single(),"formal-exit-unpaired-ownedExit")=="1|2|0|0","denominators");
        }

        private static void PostContinuity()
        {
            foreach(string bad in new[]{"origin","noPreview","clock","priorFloor","owned","shape","shin","differentSource","floorAfter","gapAfter"})
            {
                var audit=new Post();var pre=PostTick(8);Preview(ref pre,7);var start=PostTick(9);
                ClosePreview(ref start,bad=="origin"?6:7,End.Timeout);
                if(bad=="noPreview")pre.Precontact=false;
                if(bad=="clock")start.Step.Sequence++;
                if(bad=="priorFloor")pre.EventFloor++;
                if(bad=="owned")start.Active=true;
                audit.Observe(pre,start);
                if(bad is "origin" or "noPreview" or "clock" or "priorFloor" or "owned")
                {
                    Check.That(!audit.WantsFrame && Records(PostText(audit),PostWin).Length==0,"reject invalid boundary "+bad);continue;
                }
                var tail=PostTick(10);if(bad=="shape")tail.RightPose.Half.x+=.001f;
                if(bad=="shin")tail.DescentShoe=new RightReleaseDescent.ShoeReading(55,0,0,true);
                if(bad=="floorAfter")tail.RightFloorCenter.y+=.0001f;
                if(bad=="gapAfter")tail.Step.Sequence++;
                if(bad=="differentSource") { tail.Source.Clock.Sequence=start.Source.Clock.Sequence;tail.Step.SourceSequence=tail.Source.Clock.Sequence;tail.Source.Clock.Time+=1; }
                audit.Observe(start,tail);string report=PostText(audit);
                Check.That(!audit.WantsFrame && !audit.WantsControlBody && Val(Records(report,PostCtl).Single(),"nextActualOutcome-steps-Ns")=="NoObservedFormal|NA|NA","no late load join after "+bad);
            }
        }

        private static void PostDwell()
        {
            var w=new RightLandingDwell();
            w.Read(1,.12f,true);w.Read(2,.017f,true);w.Read(3,.032f,true);
            Check.That(!w.Held && w.First50==0,"first observation zero, 49 ms stays short");
            w.Read(4,.001f,true);Check.That(w.Held && w.First50==4 && w.Current50==4,"variable actual Fixed deltas reach 50 ms");
            w.Read(5,.08f,false);w.Read(6,.2f,true);Check.That(w.Start==6 && !w.Held && w.Current50==0,"new bout cannot borrow time");
            var t=PostTick(1);t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,-.22f,.35f);
            Check.That(Replay.SourceSpeed(t),"inclusive two velocity boundaries");
            t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,-.2201f,.1f);
            Check.That(!Replay.SourceSpeed(t),"signed downward speed");
            var lane=new Replay.Lane(Replay.Policy.Native,t.IssuedShoe);
            for(int n=1;n<=13;n++)
            {
                t=PostTick(n);t.Step.Dt=.025f;
                t.Source.Clock.Dt=.2f; // The render interval never supplies dwell.
                if(n<=3)t.RightIdentity.Collider++;
                if(n>=4 && n<=6)t.Gait=new FootGaitEvidence(5,true,t.Floor,0,Vector3.up,0,.5f);
                if(n==9)t.Entry=default;
                if(n==10)t.Entry.Floor++;
                lane.Measure(t,t.IssuedShoe,Replay.SourceSpeed(t),true,n==1);
                if(n<=8)Check.That(lane.FirstOverlap==0,"different intervals do not add");
                if(n==9 || n==10)Check.That(lane.Ready==0,"no ready credit from absent or wrong-floor native entry");
            }
            Check.That(lane.FirstOverlap==9 && lane.Conditional==0,"later geometric fit does not erase earlier loss");
            var good=new Replay.Lane(Replay.Policy.Native,t.IssuedShoe);
            for(int n=1;n<=6;n++)
            {
                t=PostTick(n);t.Step.Dt=.025f;
                if(n==3)t.Entry.Floor++;
                if(n==4)t.Entry.IdentityHeld=false;
                good.Measure(t,t.IssuedShoe,true,true,n==1);
            }
            Check.That(good.FirstOverlap==3 && good.Conditional==5,"two current ready samples and a real identity-held confirmed receipt");
        }
        private static void PostMissBouts()
        {
            foreach(string mode in new[]{"short","clippedStart","clippedEnd","observedLater","speedAtMiss","ageAtMiss","heldByMiss"})
            {
                var pre=PostTick(1);Preview(ref pre,1);var audit=new Post();
                for(int n=2;n<=9;n++)
                {
                    int miss=mode=="heldByMiss"?7:4;
                    bool quiet=n>=3 && n<=5;
                    if(mode=="clippedStart")quiet=n<=4;
                    if(mode=="observedLater" || mode=="heldByMiss")quiet=n>=3 && n<=8;
                    if(mode=="speedAtMiss" && n==miss)quiet=false;
                    var t=PostTick(n,speed:quiet?.1f:.65f);
                    if(n==2)ClosePreview(ref t,1,End.Rising);
                    if(mode=="ageAtMiss" && n==miss)t.Age=.101f;
                    if(n==miss)t.Miss=true;
                    audit.Observe(pre,t);pre=t;
                    if(mode=="clippedEnd" && n==5)break;
                }
                audit.Cut("RunEnd");
                var row=Records(PostText(audit),PostWin).Single();
                string expected=mode switch { "short"=>"BracketedUnder50", "clippedStart"=>"CensoredAtStart","clippedEnd"=>"CensoredAtEnd",
                    "observedLater"=>"Observed50AfterMiss","speedAtMiss"=>"OverSpeedAtMiss","ageAtMiss"=>"UnavailableAtMiss",_=>"Observed50ByMiss" };
                Check.That(Val(row,"missSpeedOutcome-atMissMs-maxBoutMs-breakLocal").Split('|')[0]==expected,"miss-specific source opportunity "+mode);
            }
            foreach(bool setLatch in new[]{false,true})
            {
                var t=PostTick(1);t.RightOpenDepth=setLatch?1:0;
                var r=new Replay(t,t.IssuedShoe);
                for(int n=1;n<=7;n++)
                {
                    t=PostTick(n);
                    if(!setLatch && n==4){t.Miss=true;t.NativeDepthLatch=1;}
                    r.Read(t,t.IssuedShoe,true);
                }
                Check.That(r.Lanes.All(l=>l.FirstOverlap>0 && l.PriorNativeMiss && l.Conditional==0),
                    "a latched miss leaves geometric sensitivity measurable, never retroactively repaired");
            }
        }

        private static void PostTether()
        {
            foreach(string mode in new[]{"native","stamp","raw","baseline","net","cap","torque","endpoint"})
            {
                var t=PostTick(1,0,-3);var f=t.IssuedShoe;var state=Rot.State.Native(f);
                if(mode=="stamp")f.Motion.Tether.IssuedLocal++;
                if(mode=="raw")f.Motion.Tether.Raw.y=float.NaN;
                if(mode=="baseline")f.Motion.Tether.BaselineAppliedY+=.1f;
                if(mode=="net")f.Motion.AppliedLinearA.x+=.1f;
                var move=new Replay.Translation();
                if(mode=="cap")move.Position=Vector3.right;
                if(mode=="torque")f.Motion.Angular.Drive.x+=.1f;
                if(mode=="endpoint" || mode=="torque")
                {
                    var replay=new Replay(t,f);replay.Read(t,f,true);
                    if(mode=="endpoint") { var next=PostTick(2,2,2);replay.Read(next,next.IssuedShoe,true); }
                    Check.That(replay.End==(mode=="torque"?"NativeTorqueReceiptMismatch":"NativeEndpointMismatch") &&
                        replay.Lanes.All(l=>l.Closed==0),"reject mismatched native "+mode);
                }
                else
                {
                    string why=move.Advance(f,state,out var delta);
                    Check.That(mode=="native"?why==null && delta.sqrMagnitude==0 && move.Position.sqrMagnitude==0 :
                        why==(mode=="cap"?"StateDependentTetherCap":"UnverifiedNativeTether"),"guard "+mode);
                }
            }
        }
        private static void PostLateEvents()
        {
            var audit=new Post();var prev=PostTick(1);Preview(ref prev,1);
            for(int n=2;n<=154;n++)
            {
                var t=PostTick(n,n==130?-1:n==131?-3:1,n==129?-1:n==130?-3:1,.42f);
                if(n==2)ClosePreview(ref t,1,End.Rising);
                if(n==134) { t.Miss=true;t.NativeDepthLatch=131; }
                audit.Observe(prev,t);
                // The game's angular/motion receipts are two alternating slots.
                if(n==130)t.IssuedShoe.Motion.Tether.Raw.y=123456;
                prev=t;
            }
            audit.Cut("RunEnd");var report=PostText(audit);
            string w=Records(report,PostWin).Single();
            Check.That(Val(w,"seeds-omitted-firstBlock-local")=="1|0|None|0" && Val(w,"end")=="RunEnd" && Val(w,"firstDeep-strong-miss")=="131|0|134","late seed after more than two seconds");
            var steps=Records(report,PostRow).Select(r=>int.Parse(Val(r,"origin-local-shared-source").Split('|')[1])).ToArray();
            Check.That(steps.Contains(127) && steps.Contains(134) && steps.Contains(154) && steps.Length<115 && steps.Distinct().Count()==steps.Length,"events and tail retained once");
            var input=Records(report,"RIGHT_POST_PRECONTACT_INPUT_V042240").Single(r=>Val(r,"origin-local")=="2|130");
            Check.That(Val(input,"rawA")=="0,0,0" && Val(input,"tetherLocal")=="130","numeric snapshot survives owner reuse");
            Check.That(Records(report,PostCtl).Single().Contains("NoObservedFormal|NA|NA"),"run-end cannot invent an active load");
        }
    }
}
