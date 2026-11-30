using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string TurnPrefixTag="LEFT_SUPPORT_RISE_TURN_PREFIX_V042340/";
        private const string TurnWindowTag="LEFT_SUPPORT_RISE_TURN_WINDOW_V042340/";
        private const string TurnStepTag="LEFT_SUPPORT_RISE_TURN_STEP_V042340/";
        private const string TurnInputTag="LEFT_SUPPORT_RISE_TURN_INPUT_V042340/";

        private static void TurnPrefixTests()
        {
            Check.Run("235 eight observed loads on 83 handoffs retain ordinary releases and all four actual gates",TurnArchive);
            Check.Run("234 reconstructs actual 233 B1 paired commands and both early lanes from the same endpoint stream",TurnGateReplay);
            Check.Run("234 turn prefix uses individual solve durations and rejects gaps, stale history and a returning shoe",TurnHistory);
            Check.Run("234 six-solve knee choice respects drag, joint budgets and non-reversal at every forecast endpoint",TurnBudget);
            Check.Run("234 missing or conflicting receipts and a manual stop cannot certify an early brake",TurnHoles);
            Check.Run("234 a supported release, a release at the seed and the candidate's first hard limit have distinct outcomes",TurnClosure);
        }

        private sealed class TurnCase
        {
            internal string Run,Motion,End;
            internal int Entry,Origin,FirstFull,Last,GateAt;
            internal readonly Dictionary<int,string[]> Steps=new(), Commands=new();
        }

        private static IEnumerable<TurnCase> TurnCases()
        {
            TurnCase w=null;
            foreach (var r in Fixture("LeftTurnPrefix234"))
            {
                if (r[0]=="W")
                {
                    if (w!=null) yield return w;
                    w=new TurnCase { Run=r[1], Entry=int.Parse(r[2]), Origin=int.Parse(r[3]), Motion=r[4],
                        FirstFull=int.Parse(r[5]), Last=int.Parse(r[6]), End=r[7], GateAt=int.Parse(r[9]) };
                }
                else (r[0]=="C" ? w.Commands : w.Steps).Add(int.Parse(r[1]),r);
            }
            if (w!=null) yield return w;
        }

        private static Brake.Context TurnCommand(Frame f,string[] r)
        {
            var c=Command(f);
            c.Raw=Vec(r[2]); c.Issued=Vec(r[3]); c.LowerV=Vec(r[5]); c.KnownImpulse=Vec(r[6]); c.Normal=Vec(r[7]);
            c.Knee=Vec(r[8]); c.KneeV=Vec(r[9]); c.Hip=Vec(r[10]); c.HipV=Vec(r[11]);
            c.UpperMass=F(r[12]); c.Mass=F(r[13]); c.UpperDrag=F(r[14]); c.LowerDrag=F(r[15]);
            c.Cap=F(r[16]); c.KneeLimit=F(r[17]); c.HipLimit=F(r[18]);
            c.KneeImpulse=c.Issued*(c.Mass*f.Step.Dt);
            c.UpperImpulse=-Vector3.Dot(c.KneeImpulse,c.Normal)*c.Normal;
            c.RightMask=(LeftHandoffAudit.Load)int.Parse(r[19]); c.Hips.LeftRatio=F(r[21]); c.Hips.RightRatio=F(r[22]);
            return c;
        }

        private static (string Output,int Writes) RunTurn(TurnCase w,bool watch=true,string fault="",bool peerFirst=true)
        {
            var a=new Audit(physical:Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:Brake.Mode.Apply,turnPrefix:watch);
            var rise=new Rise(); var owner=new Pair();
            var f=Clock.Sample(local:w.Entry,shared:w.Entry+500,source:w.Entry+100,dt:1f/60f);
            int last=w.Steps.Count==0 ? w.Entry : w.Steps.Keys.Max()+1;
            for (int n=w.Entry;n<last || n==w.Entry;n++)
            {
                var pre=Row(f); pre.Ordinary=n==w.Entry; pre.Target=w.Origin; pre.Full=w.Steps.TryGetValue(n,out var r);
                pre.Motion=pre.Full ? r[3] : w.Motion;
                if (pre.Full)
                {
                    pre.Frame.Step.Dt=F(r[2])*.001f; pre.Frame.Age=r[12]=="NA" ? float.NaN : F(r[12])*.001f;
                    pre.Strong=bool.Parse(r[4]); f=pre.Frame;
                }
                rise.Pre(pre); a.Pre(pre);
                if ((w.Run=="233-B1" && n==2574) || (w.Run=="234-l104605" && n is 5179 or 5180))
                {
                    bool requested=a.TrySchedule(f.Step,n,out var scheduled);
                    Check.That(requested==watch && a.NeedsJointPoints==watch &&
                        (!requested || scheduled.Frame.Local==n),"234 requests the actual producer inputs on the previously unrecorded fourth load");
                }
                var next=Clock.Next(f,f.Step.Dt);
                if (!pre.Full) { f=next; continue; }
                var s=new Rise.Solve { From=n,To=n+1,Before=Vec(r[6]),After=Vec(r[7]),LowerY=F(r[8])*.001f,
                    FootY=F(r[9])*.001f,ComY=F(r[10])*.001f,LeverY=F(r[11])*.001f,
                    ReadImpulse=r[5]!="NA", GroundY=r[5]=="NA" ? float.NaN : F(r[5]) };
                var points=default(Audit.Points);
                Frame peer=default; Rise.Solve peerSolve=default;
                bool known=w.Commands.TryGetValue(n,out var record);
                if (known)
                {
                    var c=TurnCommand(f,record);
                    var result=a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,Brake.Mode.Apply);
                    c.OnPhysicalTrajectory=a.PhysicalTrajectory;
                    var final=result==Brake.Issue.Applied ? owner.Net : c.Issued;
                    Check.Near((final-Vec(record[4])).magnitude,0f,.00011f,"original 233 paired command at "+n);
                    if (fault=="stale" && n==2575) c.Frame.Age=.101f;
                    if (fault=="concurrent" && n==2575) c.Concurrent=true;
                    if (fault=="noCommand" && n==2575) c.Commands=false;
                    a.Context(c);
                    points=new Audit.Points { Known=fault!="knee" || n!=2575,Knee=Vec(record[23]),Hip=Vec(record[24]) };
                    peer=next;peer.Body=c.Right.Foot.Body;peer.Continuity=c.Right.Foot.SourceContinuity;peer.Local=c.RightLocal+1;
                    if (fault=="wrongPeer" && n==2575) peer.Floor--;
                    peerSolve=new Rise.Solve { From=c.RightLocal,To=peer.Local,After=Vector3.up*(F(record[20])*.001f) };
                }
                if (known && peerFirst) a.PeerSettled(peer,true,peerSolve);
                var signal=rise.Settle(next,pre.Lower,pre.Authorized,true,s);
                a.Settle(next,pre.Lower,pre.Authorized,true,s,points,signal);
                if (known && !peerFirst) a.PeerSettled(peer,true,peerSolve);
                f=next;
                if (fault=="stop" && n==2577) break;
            }
            var boundary=Row(f);boundary.Ordinary=false;boundary.Formal=false;boundary.Full=false;
            if (fault!="stop" && f.Local==w.Last)
            {
                if (w.End=="RELEASE")
                {
                    boundary.Authorized=0; // The released collider can already be disabled.
                    rise.Lifecycle(boundary);
                    var release=boundary;
                    if (fault=="otherLowerRelease") release.Lower++;
                    if (fault=="otherStepRelease") release.Frame.Step.Sequence++;
                    a.TurnRelease(release);
                }
                if (w.GateAt==f.Local) { rise.Gate(boundary,"ANKLE_TRANSLATION_TETHER_OVER_30MM");a.Gate(f,boundary.Lower); }
                else a.Pre(boundary);
            }
            rise.Seal();a.Seal();
            var b=new StringBuilder();rise.Append(b);a.Append(b);
            Check.That(owner.LowerCalls==owner.UpperCalls && owner.Published==owner.LowerCalls,"native paired ownership");
            return (b.ToString(),owner.Published);
        }

        private static void TurnArchive()
        {
            int windows=0, gates=0, observed=0, alarms=0, confirmed=0, afterFive=0, samePre=0;
            foreach (var w in TurnCases())
            {
                windows++;
                var report=RunTurn(w).Output;
                var row=SeqRows(report,TurnPrefixTag).Single();
                Check.That(SeqField(row,"maxObserved-forecastSolves")=="8|6","observation bound and forecast horizon are independent");
                var stages=SeqField(row,"firstWarning-confirmed-five").Split('|').Select(int.Parse).ToArray();
                var counts=SeqField(row,"positivePrefix-turnPairs-cut").Split('|');
                if (int.Parse(counts[1])>0) observed++;
                if (stages[0]>0) alarms++;
                if (stages[1]>0) confirmed++;
                if (stages[2]>0) afterFive++;
                if (w.GateAt>0)
                {
                    gates++;
                    int[] expected=w.Entry switch { 2568=>new[]{2573,2574,2575},2628=>new[]{2633,2634,2635},
                        5609=>new[]{5618,5619,5619},5169=>new[]{5178,5179,5179},_=>throw new Exception("Unexpected archived gate") };
                    Check.That(stages.SequenceEqual(expected) && stages[2]<w.GateAt,"prospective confirmation in archived gate "+w.Run);
                    if (w.End=="RELEASE") samePre++;
                    var native=w.End=="RELEASE"?"GateAtRelease":"Gate";
                    var lanes=SeqRows(report,TurnWindowTag);
                    Check.That(lanes.Length==2 && lanes.All(l=>SeqField(l,"nativeOutcome")==native),"native lifecycle plus same-step actual safety gate "+w.Run);
                    if (w.Entry==5169 || w.Entry==5609)
                    {
                        Check.That(lanes.All(l=>SeqField(l,"cut-pre")=="MissingCommand|"+expected[1]),"older logs cannot supply the early motor command");
                        if (w.Entry==5169)
                            Check.That(SeqRows(report,TurnInputTag).Length==5,"overlapping signals write each native solve once");
                    }
                }
                if (w.Run=="233-l101924" && w.Entry==3495)
                    Check.That(counts[0]=="8" && stages[0]==0 && row.Contains("RELEASE|3511|0|25.830"),
                        "14-solve healthy turn retained as a negative control");
                if (w.Run.StartsWith("222-") && w.Entry==2554)
                    Check.That(stages.SequenceEqual(new[]{2558,2559,2561}),"natural short support is a real overlap");
            }
            Check.That(windows==83 && gates==4 && samePre==1 && observed==79 && alarms==8 && confirmed==7 && afterFive==5,
                $"paired archive counts {windows}/{gates}/{observed}/{alarms}/{confirmed}/{afterFive}");
        }

        private static void TurnGateReplay()
        {
            var w=TurnCases().Single(x=>x.Run=="233-B1");
            var seen=RunTurn(w); var late=RunTurn(w,peerFirst:false); var baseline=RunTurn(w,watch:false);
            Check.That(seen.Writes==4 && baseline.Writes==seen.Writes && !baseline.Output.Contains(TurnWindowTag),"original brake, both limits and carry written exactly once");
            var lanes=SeqRows(seen.Output,TurnWindowTag);
            Check.That(lanes.SequenceEqual(SeqRows(late.Output,TurnWindowTag)) && lanes.Length==2,"independent lanes regardless of side execution order");
            Check.That(SeqField(lanes[0],"entry-origin-last")=="2568|2574|2581" && SeqField(lanes[0],"cut-pre")=="MissingCommand|2574" &&
                SeqField(lanes[0],"result")=="Incomplete","the old log did not save the early command");
            Check.That(SeqField(lanes[1],"entry-origin-last")=="2568|2575|2581","five-load origin");
            Check.That(SeqField(lanes[1],"firstOver-joint")=="2580|Ankle" && SeqField(lanes[1],"result")=="OverLimit" &&
                SeqField(lanes[1],"cut-pre")=="None|0" && SeqField(lanes[1],"closure-solves-replayed")=="AnkleGate|6|5",
                "the displaced left ankle crosses a solve before the native gate");
            var steps=SeqRows(seen.Output,TurnStepTag);
            var first=SeqField(steps.First(),"native-candidateAnkle-knee-hip-peerMm").Split('|');
            Check.Near(F(first[1]),22.609f,.002f,"first conditional ankle with the smaller measured growth rate");
            Check.Near(F(SeqField(steps.First(),"nativeNet-candidateNet-requestedDownA").Split('|')[2]),7.689f,.002f,"first minimum bounded brake");
            Check.Near(F(SeqField(lanes[1],"lastAnkleMm")),32.183f,.002f,"measured endpoints with changed knee feedback");
            Check.That(steps.Last().Contains("2580") && seen.Output.Contains("LEFT_SUPPORT_RISE_TURN_STEP_V042340/lane=FiveLoads"),
                "endpoint reads carry their actual native clocks");
            var inputs=SeqRows(seen.Output,TurnInputTag);
            Check.That(inputs.Length==7 && inputs.Count(x=>x.Contains("/command=Missing"))==1,"each native input appears once across both candidate windows");
        }

        private static void TurnHistory()
        {
            LeftTurnLoadPrefix History(string problem)
            {
                var prefix=new LeftTurnLoadPrefix();
                var f=Clock.Sample(local:30,dt:.012f);float gap=.002f;
                for (int k=0;k<10;k++)
                {
                    f.Step.Dt=k%2==0 ? .012f : .022f;
                    var p=Row(f);p.Motion="TURN";var s=Solve(f,gap*1000f,(gap+.21f*f.Step.Dt)*1000f);
                    s.LowerY=s.ComY=s.After.y-s.Before.y;
                    if (problem=="shoe") { s.FootY=-s.ComY;s.LowerY=0f; }
                    if (problem=="stale") p.Frame.Age=.11f;
                    if (problem=="missing" && k==1) s.ReadImpulse=false;
                    if (problem=="gap" && k==1) s.From++;
                    if (problem=="reverse" && k%2==1) p.Motion="STEADY";
                    prefix.Observe(20,30,p,s,.02f);gap=s.After.y;f=Clock.Next(f);
                }
                return prefix;
            }
            var good=History("");
            Check.That(good.Count==8 && good.FirstConfirmation>good.FirstWarning && good.FirstFive>=good.FirstConfirmation,"adjacent persistent indication with uneven clocks");
            foreach (string fault in new[]{"shoe","stale","reverse","missing","gap"})
                Check.That(History(fault).FirstWarning==0,"unusable prefix or moving foot: "+fault);
            Check.That(History("missing").Broken && History("gap").Broken,"lost receipts never restart an early prefix");
        }

        private static void TurnBudget()
        {
            var f=Clock.Sample(dt:1f/60f);var c=Command(f);var start=new Vector3(.001f,.018f,0f);
            var t=Brake.ChooseTurnPrefix(c,start,.21f);
            Check.That(t.State==Brake.Status.Feasible && Brake.ValidPair(c,t),"bounded causal six-solve pulse");
            float dt=f.Step.Dt,v=dt,disp=0f;
            for (int h=1;h<=6;h++)
            {
                v*=1f-c.LowerDrag*dt;disp+=v*dt;
                var native=start.normalized*(start.magnitude+h*.21f*dt);
                float gap=(native-Vector3.up*disp*t.DownA).magnitude;
                Check.That(gap<=Brake.BufferedTarget+.000002f,"all six closed-form forecast endpoints");
                if (h==3) Check.Near(t.Ankle3,gap,.000002f,"the original H3 field still identifies solve three on a six-solve trial");
            }
            c.LowerV=-Vector3.up*.3f;
            Check.That(Brake.ChooseTurnPrefix(c,start,.21f).State==Brake.Status.NoUpwardSpeed,"no sign reversal");
            c=Command(f);c.Hip=.026f*Vector3.up;c.HipV=.12f*Vector3.up;
            Check.That(Brake.ChooseTurnPrefix(c,start,.21f).State==Brake.Status.HipLimit,"later hip bound applies beyond three solves");
        }

        private static void TurnHoles()
        {
            var w=TurnCases().Single(x=>x.Run=="233-B1");
            foreach (var fault in new[]{("noCommand","MissingCommand"),("knee","JointEndpoint"),("wrongPeer","PeerMissingOrLoaded"),
                ("stale","NativeClock"),("concurrent","NativeConcurrent")})
            {
                var row=SeqRows(RunTurn(w,fault:fault.Item1).Output,TurnWindowTag).Last();
                Check.That(SeqField(row,"cut-pre")==fault.Item2+"|2575" && SeqField(row,"result")=="Incomplete","no substitute for "+fault.Item1);
            }
            var stopped=SeqRows(RunTurn(w,fault:"stop").Output,TurnWindowTag).Last();
            Check.That(SeqField(stopped,"closure-solves-replayed").StartsWith("Stop|") && SeqField(stopped,"result")=="PrefixOnly","incomplete natural outcome at user stop");
        }

        private static void TurnClosure()
        {
            var releasedAtSeed=TurnCases().Single(w=>w.Run.StartsWith("222-") && w.Entry==2554);
            var atSeed=SeqRows(RunTurn(releasedAtSeed).Output,TurnWindowTag).Last();
            Check.That(SeqField(atSeed,"closure-solves-replayed")=="Release|0|0" &&
                SeqField(atSeed,"result")=="NoSubsequentSolve","the last native endpoint cannot create a further load");

            var samePre=TurnCases().Single(w=>w.Run=="229-l080302" && w.GateAt==5625);
            foreach (string fault in new[]{"otherLowerRelease","otherStepRelease"})
            {
                var wrong=RunTurn(samePre,fault:fault).Output;
                Check.That(SeqRows(wrong,TurnWindowTag).All(s=>SeqField(s,"nativeOutcome")=="Gate") &&
                    SeqRows(wrong,"LEFT_SUPPORT_RISE_TURN_SUMMARY_V042340/").All(s=>SeqField(s,"gatesAtRelease")=="0"),
                    "a release with a different body or clock cannot attach to a genuine ankle gate");
            }

            // Inject an earlier release into the recorded 233 prefix to exercise the distinct
            // completion path. This boundary is a contract fixture, not an archived outcome.
            var shortControl=TurnCases().Single(w=>w.Run=="233-B1");
            shortControl.End="RELEASE";shortControl.GateAt=0;
            shortControl.Last=2578;
            foreach (int n in shortControl.Steps.Keys.Where(n=>n>=shortControl.Last).ToArray())
                shortControl.Steps.Remove(n);
            var report=RunTurn(shortControl).Output;
            var lanes=SeqRows(report,TurnWindowTag);
            Check.That(SeqField(lanes[0],"result")=="Incomplete" && SeqField(lanes[1],"closure-solves-replayed")=="Release|3|3" &&
                SeqField(lanes[1],"result")=="WithinThroughNativeRelease","only the fully evidenced lane closes at the injected release");
            var totals=SeqRows(report,"LEFT_SUPPORT_RISE_TURN_SUMMARY_V042340/").Last();
            Check.That(SeqField(totals,"nativeGates-within-nativeReleases-within")=="0|0|1|1","a native release and a native gate are counted independently");
        }
    }
}
