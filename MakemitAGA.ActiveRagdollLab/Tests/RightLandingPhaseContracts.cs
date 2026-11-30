using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightLandingPhaseAudit;
using Close = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;

namespace ARL.Contracts
{
    internal static partial class RightLandingPhaseContracts
    {
        internal static void Run()
        {
            DivergenceTests();
            Check.Run("206 native 204/205 history: sustained ankle bias, opposite motion and all 22 first right outcomes", History);
            Check.Run("206 two-sample offset protects measured positive controls and rejects a broken gate", PairGuards);
            Check.Run("206 unloaded trial follows its actual endpoint and the updated fixed dt", TwoSolves);
            Check.Run("206 unread or nonzero preview contact cuts altered trajectories", Contact);
            Check.Run("206 a crossing keeps commands from the solve that produced it", Preceding);
            Check.Run("206 same-step foot ordering, censoring, missing commands and bounded capture", Boundaries);
            Check.Run("206 isolated read faults and zero-allocation right PRE after starting a window", Cost);
        }

        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static float F(string s) => s=="NA"?float.NaN:float.Parse(s,CultureInfo.InvariantCulture);
        private static float M(string s) => F(s)*.001f;
        private static Frame Right(int local,int shared,int source,float dt=.016666667f) =>
            LeftReleaseContactContracts.Sample(local,shared,source,-12,dt);
        private static Frame Left(Frame f) { f.Body=-41; return f; }
        private static Sample Pose(in Frame f,float bias=.001f)
        {
            return new Sample { Step=f.Step,Source=f.Source,Fixed=f.Local,SupportId=f.Floor,Gait=Phase.Swing,
                GeometryValid=true,MotionValid=true,FullFootprint=true,FloorHalf=new Vector3(1f,1f,1f),FivePoint=true,Identity=true,
                BoxReferencesValid=true,Min=.003f,PredictedMin=.003f,AnkleHeightsValid=true,
                AnkleHeights=new Vector3(.1f,.1f+bias,.1f+bias),KneeHeightsValid=true };
        }
        private static string Dump(Audit audit)
        {
            var b=new StringBuilder(); audit.Append(b); return b.ToString();
        }
        private static string Field(string s,string key) =>
            s.Split('/').Single(t=>t.StartsWith(key+"=",StringComparison.Ordinal)).Substring(key.Length+1);
        private static void Observe(Audit a,Frame f,Sample s,bool preview=false,Close close=Close.None,int pre=0) =>
            a.Observe(f,s,pre,preview,close,new Vector3(f.Gap,0,0));

        private sealed class Window
        {
            internal string[] Key;
            internal readonly List<string[]> Before=new();
            internal readonly List<Row> Formal=new();
        }
        private static List<Window> Load()
        {
            using var stream=typeof(RightLandingPhaseContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightLandingPhase204205");
            using var reader=new StreamReader(stream);
            var result=new List<Window>();
            for(string line=reader.ReadLine();line!=null;line=reader.ReadLine())
            {
                if (line.StartsWith("#",StringComparison.Ordinal)) continue;
                var d=line.Split('\t');
                if (d[0]=="W") result.Add(new Window { Key=d });
                else if (d[0]=="P") result[^1].Before.Add(d);
                else
                {
                    Check.That(d[0]=="F","known fixture record");
                    var f=Right(I(d[1]),I(d[2]),I(d[3]),M(d[4]));
                    f.Age=M(d[5]); f.Gap=M(d[11]);
                    int flags=I(d[8]);
                    var row=RightNearGroundContracts.Row(f);
                    row.Base=d[6]; row.Gate=d[7]; row.Strong=(flags&1)!=0; row.Identity=(flags&2)!=0;
                    row.FivePoints=(flags&4)!=0; row.Inside=(flags&8)!=0; row.Geometry=(flags&16)!=0?"GATE":"ENTRY";
                    row.Min=M(d[9]); row.Pred=M(d[10]); row.GapY=M(d[12]); row.GapXZ=M(d[13]);
                    row.Next=f.Local+1; row.Eligible=(flags&32)!=0;
                    row.Loads=row.Eligible?LeftHandoffAudit.Load.Full:LeftHandoffAudit.Load.Collider;
                    result[^1].Formal.Add(row);
                }
            }
            return result;
        }

        private static void History()
        {
            var windows=Load();
            var onsets=new Dictionary<int,int> { [5187]=5163,[4170]=4147,[4802]=4779,[3552]=3524 };
            var shifts=new Dictionary<int,float> { [5187]=-15.23053f,[4170]=-16.15074f,[4802]=-19.68452f,
                [3465]=-18.71028f,[2722]=-.78984f };
            int high=0, positive=0, miss=0, earlyMissingFive=0, ordinaryOther=0;
            foreach (var w in windows)
            {
                var k=w.Key; int n=I(k[4]), release=I(k[3]), entry=I(k[12]), closed=I(k[10]);
                var b=new StringBuilder();
                Audit.AppendPairBound(b,w.Formal.ToArray(),0,w.Formal.Count,w.Formal.Count);
                float bound=F(Field(b.ToString(),"commonOffsetPair-mm-local-prefix-total").Split('|')[0]);
                if (shifts.TryGetValue(n,out float expected)) Check.Near(bound,expected,.004f,"minimum joint translation over adjacent real reads");
                if (n==2722 && k[1]=="205B") Check.That(k[13]=="3","near-boundary case had three conditional pairs on original commands");
                if (k[6]=="CLOSED_LOADED_IMPULSE") { positive++; Check.That(I(k[7])>0 && F(k[8])>0f,"real native ground receipt"); Check.Near(bound,0f,1e-6f,"no movement needed on successful control"); }
                else if (k[5]=="FirstMiss")
                {
                    miss++; Check.That(w.Formal.Count==0 && float.IsNaN(bound),"earlier poses cannot grant a formal solve");
                    if (k[11]=="Rising")
                    {
                        var stance=w.Before.First(d=>I(d[1])>=closed && d[5]=="Stance");
                        Check.That(I(stance[1])-closed is 4 or 5 && (I(stance[7])&4)==0 && F(stance[20])>18f,"early stance lacks five-point same-floor coverage");
                        Check.That(n-closed is 25 or 26 && F(w.Before[^1][20])< -4f,"later native decision below floor");
                        earlyMissingFive++;
                    }
                }
                else ordinaryOther++;
                if (!k[1].StartsWith("205",StringComparison.Ordinal) || !onsets.TryGetValue(n,out int onset)) continue;
                var audit=new Audit();
                var rightAtEnd=Right(n,I(w.Before[^1][2]),I(w.Before[^1][3]));
                // The old logs supplied measured relative time, local/shared/source sequence and heights.
                // Synthetic monotone source timestamps only provide the identity wrapper for this replay.
                var firstMeasured=w.Before.First(d=>I(d[1])>=entry);
                // At equal physics time use the actual shared source stamp on both feet.
                int leftSource=I(firstMeasured[3])-(I(firstMeasured[1])==entry ? 0 : 1);
                var l=Left(Right(entry,rightAtEnd.Step.Sequence-(n-entry),leftSource));
                audit.Begin(I(k[2]),l);
                foreach (var d in w.Before.Where(d=>I(d[1])>=entry))
                {
                    int t=I(d[1]); var r=Right(t,I(d[2]),I(d[3])); r.Age=M(d[8]); r.Gap=M(d[22]);
                    if (t==release) audit.Release(I(k[2]),Left(r));
                    var s=Pose(r);
                    s.Gait=Enum.Parse<Phase>(d[5]); int flags=I(d[7]);
                    s.Strong=(flags&1)!=0; s.Identity=(flags&2)!=0; s.FivePoint=(flags&4)!=0; s.FullFootprint=(flags&8)!=0;
                    s.AnkleHeights=new Vector3(M(d[15]),M(d[16]),M(d[17])); s.RawMin=M(d[18]); s.ControlMin=M(d[19]); s.Min=M(d[20]); s.PredictedMin=M(d[21]);
                    s.OrdinaryEnabled=s.NowActive=t==n;
                    Observe(audit,r,s,t>=I(k[9]) && t<closed,t==closed?Enum.Parse<Close>(k[11]):Close.None,I(k[9]));
                }
                audit.Opportunity(rightAtEnd,false);
                var text=Dump(audit);var header=text.Split('\n').Single(t=>t.StartsWith("RIGHT_LANDING_PHASE_V",StringComparison.Ordinal));
                Check.That(Field(header,"above5Since-leftCensored")==onset+"|False","exact continuing start of measured positive shoe bias");
                var origin=text.Split('\n').Single(t=>t.StartsWith("RIGHT_LANDING_PHASE_STEP") && Field(t,"leftOrigin-local-shared-source").Split('|')[1]==onset.ToString());
                var dy=Field(origin,"precedingSource-shin-shoeDyMm").Split('|').Select(F).ToArray();
                Check.That(dy[0]<-7f && dy[1]>6f && dy[2]>6f,"source descending while both physical anchors rise, including successful control");
                if(n!=3552)
                {
                    high++;
                    Check.That(onset-release is 0 or -1 && onset<I(k[9]),"starts by left release before right precontact");
                    Check.That(k[13]=="0","native formal-stage candidate never found a conditional pair in these high windows");
                }
            }
            Check.That(windows.Count==22 && high==3 && positive==7 && miss==8 && earlyMissingFive==5 && ordinaryOther==7,"all keyed first opportunities stay in their cohorts");
        }

        private static void PairGuards()
        {
            var a=RightNearGroundContracts.Row(Right(30,80,40));
            var b=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(a.Frame)); a.Next=b.Frame.Local;
            a.Min=b.Min=.020f; a.Pred=b.Pred=.021f;
            Check.That(Audit.PairBound(a,b,out var shift),"two verified geometry reads");
            Check.Near(shift,-.019f,1e-7f,"optimistic minimum at fixed velocity");
            var bad=b; bad.FivePoints=false; Check.That(!Audit.PairBound(a,bad,out _),"unknown footprint evidence");
            bad=b; bad.Frame.Body--; Check.That(!Audit.PairBound(a,bad,out _),"body break");
            bad=b; bad.Frame.Age=.101f; Check.That(!Audit.PairBound(a,bad,out _),"stale source");
            bad=b; bad.Base="NO_AUTHORIZED_NORMAL"; Check.That(!Audit.PairBound(a,bad,out _),"native callback base");
            bad=b; bad.Frame.Gap=.0051f; Check.That(!Audit.PairBound(a,bad,out _),"a common offset cannot change ankle separation");
            bad=b; bad.Min=-.005f; Check.That(!Audit.PairBound(a,bad,out _),"signed corridors have no common offset");
            bad=b; bad.LoadsKnown=false; Check.That(!Audit.PairBound(a,bad,out _),"censored physical load ledger");
            bad=b; bad.Frame.FreshSequence=false; Check.That(!Audit.PairBound(a,bad,out _),"uncertain source continuity");
            bad=b; bad.Frame.Step.Dt=.11f; Check.That(!Audit.PairBound(a,bad,out _),"unsupported duration");
            bad=b; bad.Frame.Local++; Check.That(!Audit.PairBound(a,bad,out _),"missing intervening solve");
        }

        private static Audit Start(Frame f,bool preview=false)
        {
            var a=new Audit();a.Begin(1,Left(f));a.Release(1,Left(f));
            Observe(a,f,Pose(f),preview,Close.None,preview?f.Local:0);
            return a;
        }
        private static void Attach(Audit a,Frame f,float free=.003f)
        {
            var row=RightNearGroundContracts.Row(f);
            var command=RightNearGroundContracts.Input(row,free,free);
            a.Commands(command,new RightNearGroundCandidate.Parts { FootKnown=true,LowerKnown=true });
        }
        private static void TwoSolves()
        {
            var f=Right(40,90,52,.02f); var a=Start(f);
            Attach(a,f); Check.That(!a.WantsCommands(f.Step,f.Local),"one immutable PRE command");
            var g=LeftReleaseContactContracts.Next(f,.015f);
            var s=Pose(g);s.PredictedMin=.0031f;Observe(a,g,s);
            Check.That(a.WantsCommands(g.Step,g.Local),"one prospective second solve after conditional first");
            Attach(a,g,.001f);
            var h=LeftReleaseContactContracts.Next(g,.022f);var t=Pose(h);t.Min=t.PredictedMin=.001f;t.NowActive=t.OrdinaryEnabled=true;
            Observe(a,h,t);a.Opportunity(h,false);var report=Dump(a);
            var one=report.Split('\n').First(l=>l.Contains("/seed-h-trial-read=40|1|"));
            var read=Field(one,"trialNextMin-proj-gapMm").Split('|').Select(F).ToArray();
            Check.Near(read[1],3.1f-1.05f*(1f+.015f/.02f),.001f,"use actually elapsed dt for the projected corner");
            Check.That(report.Contains("40|2|") && report.Contains("/end=Ordinary/") && !a.Tracking,"physical decision closes the read-only trace");
        }

        private static void Contact()
        {
            foreach (string kind in new[]{"zero","nonzero","cancel","missing","unread","exit","foreign"})
            {
                var f=Right(20,90,54);var a=Start(f,true);Attach(a,f);
                if(kind!="missing")
                {
                    var from=f; if (kind=="foreign") from.Body--;
                    a.PreviewCallback(from,f.Floor,"STAY",kind=="unread"?float.NaN:kind is "nonzero" or "cancel"?1f:0f);
                    if(kind=="cancel")a.PreviewCallback(f,f.Floor,"STAY",-1f);
                    if(kind=="exit")a.PreviewCallback(f,f.Floor,"EXIT",float.NaN);
                }
                var g=LeftReleaseContactContracts.Next(f); Observe(a,g,Pose(g),true,Close.None,f.Local);
                Check.That(Dump(a).Contains(kind=="zero"?"|Shift|GeometryInBand":"|Shift|ContactUnknown"),kind);
            }
        }

        private static void Preceding()
        {
            var f=Right(40,90,52);var audit=Start(f);
            var drive=new Vector3(7f,9f,2f);var terms=new Vector3(2f,3f,4f);
            var bad=f.Source;bad.Sequence++;
            audit.RecordIssued(f.Step,bad,f.Local,drive,terms);
            Check.That(audit.WantsIssued(f.Step,f.Local),"foreign source cannot claim the prior force");
            audit.RecordIssued(f.Step,f.Source,f.Local,drive,terms);
            audit.RecordIssued(f.Step,f.Source,f.Local,new Vector3(90,90,90),terms);
            var next=LeftReleaseContactContracts.Next(f);
            Observe(audit,next,Pose(next,.012f));
            var row=Dump(audit).Split('\n').Single(l=>l.Contains("=Crossing|"));
            Check.That(Field(row,"priorIssuedLocal")=="40" && Field(row,"priorShoe-knee-commonAy")=="7|9|2" &&
                Field(row,"priorKneeSpring-damper-ffAy")=="2|3|4","observed motion uses the immutable preceding command");
            // No receipt is received for this solve. A later crossing cannot borrow an earlier command.
            var lower=LeftReleaseContactContracts.Next(next);Observe(audit,lower,Pose(lower));
            var high=LeftReleaseContactContracts.Next(lower);Observe(audit,high,Pose(high,.012f));
            row=Dump(audit).Split('\n').Last(l=>l.Contains("=Crossing|"));
            Check.That(Field(row,"priorIssuedLocal")=="NA","unread preceding command stays missing");
        }

        private static void Cost()
        {
            var f=Right(40,90,52);
            var audit=Start(f);
            for (int n=0;n<100;n++) { f=LeftReleaseContactContracts.Next(f); Observe(audit,f,Pose(f)); }
            long before=GC.GetAllocatedBytesForCurrentThread();
            for (int n=0;n<2000;n++)
            {
                f=LeftReleaseContactContracts.Next(f);
                Observe(audit,f,Pose(f)); audit.RecordIssued(f.Step,f.Source,f.Local,Vector3.zero,Vector3.zero);
            }
            long bytes=GC.GetAllocatedBytesForCurrentThread()-before;
            Check.That(bytes==0,"unmarked per-step observations allocate "+bytes+" bytes");
            audit.Fault();
            Check.That(!audit.Tracking && Dump(audit).Contains("/readFaults=1/") && Dump(audit).Contains("/end=ReadFault/"),"diagnostic failure ends only this trace");
            audit.Begin(f.Local,Left(f));
            var next=LeftReleaseContactContracts.Next(f);
            Observe(audit,next,Pose(next));
            next=LeftReleaseContactContracts.Next(next); next.Floor--;
            Observe(audit,next,Pose(next));
            Check.That(!audit.Tracking && Dump(audit).Contains("/end=SourceOrFloorBreak/"),"cannot resume on another floor");
        }

        private static void Boundaries()
        {
            var f=Right(40,90,52);
            var a=new Audit();a.Begin(12,Left(f));
            var high=Pose(f,.02f);Observe(a,f,high);a.Opportunity(f,true);
            Check.That(a.Tracking,"same-step right before left release retained");
            a.Release(12,Left(f));a.Seal();var report=Dump(a);
            Check.That(report.Contains("/end=FirstMiss/") && report.Contains("/above5Since-leftCensored=40|True"),"already high at first sample stays censored");
            a=new Audit();a.Begin(12,Left(f));Observe(a,f,Pose(f));
            var later=LeftReleaseContactContracts.Next(f);
            Observe(a,later,Pose(later));
            a.Release(12,Left(later));
            Check.That(a.WantsCommands(later.Step,later.Local) && Dump(a).Contains("=Release|Swing"),"right PRE precedes left release on an otherwise unmarked step");
            a=Start(f);var skip=LeftReleaseContactContracts.Next(LeftReleaseContactContracts.Next(f));
            Observe(a,skip,Pose(skip,.02f));Check.That(Dump(a).Contains("/samples-breaks-crossings-first=2|1|0|0"),"no crossing across missing PRE");
            var other=LeftReleaseContactContracts.Next(skip);other.Body--;Observe(a,other,Pose(other));Check.That(!a.Tracking && Dump(a).Contains("RightContinuityBreak"),"replacement right foot ends interval");
            a=Start(f);
            for(int i=1;i<=200;i++)
            {
                var g=LeftReleaseContactContracts.Next(f);
                var p=Pose(g,i%2==0?.012f:0f);
                Observe(a,g,p); f=g;
            }
            a.Seal();report=Dump(a);
            Check.That(report.Contains("/witnesses-omitted=32|") && report.Contains("/end=Stop/") && report.Contains("/capture=Missing"),"bounded detail and censored solver");
        }
    }
}
