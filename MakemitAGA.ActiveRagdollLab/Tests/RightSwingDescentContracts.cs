using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightLandingPhaseAudit;
using Swing = MakemitAGA.ActiveRagdollLab.Physics.RightSwingDescentAudit;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Formal = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static class RightSwingDescentContracts
    {
        internal static void Run()
        {
            Check.Run("207 B archived five windows: residual speed and ceiling, low misses and real loaded control", History);
            Check.Run("207 three contiguous native poses can seed in air without granting geometry or load", Seed);
            Check.Run("207 uses elapsed solve time and rejects constant speed, discontinuity and repeated pulses", Timing);
            Check.Run("207 brake uses spare three-dimensional budget and never reverses either ascending COM", Budget);
            Check.Run("207 actual descent needs two adjacent qualified reads; forecast and measured low hazards cut independently", Endpoints);
            Check.Run("207 preview missing, mismatched, nonzero, exit and peer release censor an altered path", Contacts);
            Check.Run("207 ordinary bridge binds source, receipts, callback, live writes and the native loaded boundary", Bridge);
            Check.Run("207 capacity, elapsed horizon, stop and repeated snapshots", Limits);
            Check.Run("213 first low landing retains the measured crossing or an explicit coverage gap", FirstLow);
        }

        private static float F(string s) => float.Parse(s,CultureInfo.InvariantCulture);
        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static Near.Parts Parts => new Near.Parts { FootKnown=true, LowerKnown=true, FootCoast=.007f, LowerCoast=.006f };
        private static H.Input Input(Frame f,float min=.035f) => RightNearGroundContracts.Input(RightNearGroundContracts.Row(f),min,min);
        private static Frame Left(Frame f) { f.Body=-41; return f; }
        private static string Dump(Audit a) { var b=new StringBuilder(); a.Append(b); return b.ToString(); }
        private static string Trial(Audit a) => Dump(a).Split('\n').Last(l=>l.StartsWith("RIGHT_SWING_DESCENT_TRIAL",StringComparison.Ordinal));
        private static string Field(string row,string key) => row.Split('/').Single(x=>x.StartsWith(key+"=",StringComparison.Ordinal)).Split('=')[1];

        private sealed class Rig
        {
            internal readonly Audit Audit=new();
            internal Frame F=LeftReleaseContactContracts.Sample();
            internal int Origin=12;
            internal Rig(float dt=.02f)
            {
                F.Step.Dt=dt; Audit.Begin(Origin,Left(F)); Audit.Release(Origin,Left(F));
            }
            internal void Read(float src,float shin,float shoe,float min=.032f,float pred=.033f,
                bool five=false,bool strong=false,bool preview=false,bool ordinary=false,bool native=true,float raw=0f,float control=0f)
            {
                var s=new Sample { Step=F.Step, Source=F.Source, Fixed=F.Local, SupportId=F.Floor,
                    Gait=strong ? Phase.Stance : Phase.Swing, GeometryValid=true, MotionValid=true,
                    FloorHalf=new Vector3(1f,1f,1f), FullFootprint=true,
                    SelectedBoxFallback=!native, Min=min, PredictedMin=pred, RawMin=raw, ControlMin=control, Strong=strong, FivePoint=five, Identity=five,
                    AnkleHeightsValid=true, KneeHeightsValid=true, ParentValid=true, BoxReferencesValid=true,
                    OrdinaryEnabled=ordinary, NowActive=ordinary, AnkleHeights=new Vector3(src,shin,shoe) };
                Audit.Observe(F,s,preview ? 41 : 0,preview,RightFootPrecontact.End.None,new Vector3(F.Gap,0,0));
            }
            internal void Next(float dt=.02f) => F=LeftReleaseContactContracts.Next(F,dt);
            internal void Command(bool five=true)
            {
                var i=Input(F); if (!five) i.State=H.Status.FivePoints;
                Audit.Commands(i,Parts);
            }
            internal void Seed(bool command=true)
            {
                Read(.100f,.101f,.101f); Next(); Read(.096f,.111f,.111f); Next(); Read(.091f,.117f,.117f);
                if (command) Command(false);
            }
        }

        private static void Seed()
        {
            var r=new Rig(); r.Seed(false);
            Check.That(r.Audit.WantsCommands(r.F.Step,r.F.Local),"unmarked airborne seed requests same-solve commands");
            var wrong=Input(r.F); wrong.Source.Sequence++;
            r.Audit.Commands(wrong,Parts);
            Check.That(r.Audit.WantsCommands(r.F.Step,r.F.Local),"foreign source cannot claim the receipt");
            r.Command(false);
            Check.That(!r.Audit.WantsCommands(r.F.Step,r.F.Local),"exactly one capture shared with the old observer");
            string row=Trial(r.Audit);
            Check.Near(F(Field(row,"seedDropMm-kneeAy-shoeAy").Split('|')[0]),3f,1e-5f,"common first displacement");
            Check.That(Field(row,"conditionalFirstPair-pairs")=="0|0","no five, no admission pair");
            Check.That(row.Contains("FivePoints|Hold"),"completed airborne receipt marked as missing five");
            r.Next(); r.Read(.080f,.115f,.115f); r.Next(); r.Read(.078f,.112f,.112f);
            Check.That(Trial(r.Audit).Contains("MissingReceipt|44"),"missing intervening command cannot be filled from another solve");
            r=new Rig(); r.Seed(false); var i=Input(r.F); i.State=H.Status.FootMotion; r.Audit.Commands(i,Parts);
            Check.That(Trial(r.Audit).Contains("Chain|42|FootMotion|MissingReceipt"),"other missing receipt never enters airborne mode");
            r=new Rig(); r.Seed(false); i=Input(r.F); i.Hips.RightRatio=1.01f; r.Audit.Commands(i,Parts);
            Check.That(Trial(r.Audit).Contains("|HipBudget"),"two bounded hip budgets still required in air");
        }

        private static void Timing()
        {
            var r=new Rig(.03f);r.Read(.10f,.12f,.12f); r.Next(.01f);r.Read(.09f,.132f,.132f);
            r.Next(.02f);r.Read(.08f,.136f,.136f); // +.4 m/s over both elapsed intervals.
            Check.That(!Dump(r.Audit).Contains("RIGHT_SWING_DESCENT_TRIAL"),"dt changes don't mimic deceleration");
            r.Next();r.Read(.07f,.142f,.142f);r.Command();
            Check.That(Trial(r.Audit).Contains("=12|43|"),"current .3 m/s is slower than .4");
            r.Next();r.Read(.065f,.146f,.146f);r.Command();r.Next();r.Read(.060f,.148f,.148f);r.Command();
            Check.That(Dump(r.Audit).Split("RIGHT_SWING_DESCENT_TRIAL").Length==2,"same continuous ascent only pulses once");
            r=new Rig();r.Read(.1f,.11f,.11f);r.Next();r.Read(.09f,.12f,.12f);r.Next();r.Next();r.Read(.08f,.125f,.125f);
            Check.That(!Dump(r.Audit).Contains("RIGHT_SWING_DESCENT_TRIAL"),"no inferred impulse across a missing PRE");
            r=new Rig();r.Read(.1f,.11f,.11f);r.Next();r.Read(.09f,.12f,.12f);r.Next();r.Read(.08f,.125f,.125f,native:false);
            Check.That(!Dump(r.Audit).Contains("RIGHT_SWING_DESCENT_TRIAL"),"selected fallback cannot seed airborne motion");
            r=new Rig();r.Read(.1f,.11f,.11f,preview:true);r.Next();r.Read(.09f,.12f,.12f);r.Next();r.Read(.08f,.125f,.125f);
            Check.That(!Dump(r.Audit).Contains("RIGHT_SWING_DESCENT_TRIAL"),"a native contact solve cannot supply either free-flight velocity");
        }

        private static void Budget()
        {
            var f=LeftReleaseContactContracts.Sample(); var i=Input(f); var p=Parts;
            var t=Swing.Project(i,p,default,true,out var a);
            Check.That(t==Swing.End.Open && a.Offset.FootV<0f,"bounded perturbation starts earlier than near-ground corridor");
            Check.Near(a.Offset.FootY,a.Offset.LowerY,1e-7f,"first pulse preserves ankle separation");
            p.LowerCoast=.0004f; p.FootCoast=.02f;
            Swing.Project(i,p,default,true,out a);
            Check.Near(a.Drop,.0004f,1e-7f,"cannot reverse the slower lower COM");
            p.LowerCoast=-.002f;
            Check.That(Swing.Project(i,p,default,true,out _)==Swing.End.NoUpwardRoom,"already descending");
            p=Parts; i.Ankle.Raw=i.Ankle.Issued=new Vector3(36f,0f,48f);
            Check.That(Swing.Project(i,p,default,true,out _)==Swing.End.NoUpwardRoom,"all the shoe budget is lateral");
            i=Input(f); i.Knee.Drag=6f; i.Ankle.Drag=2f;
            Swing.Project(i,p,default,true,out a);
            Check.Near(a.Offset.FootY,a.Offset.LowerY,1e-7f,"different linear drag still gives a common drop");
            f=LeftReleaseContactContracts.Next(f,.01f); i=Input(f);
            Swing.Project(i,p,a.Offset,false,out var b);
            float expectedK=-i.Knee.Kp*a.Offset.LowerY-i.Knee.Kd*a.Offset.LowerV;
            Check.Near(b.KneeAy,expectedK,1e-4f,"next native knee law uses the new displacement and velocity");
            Check.Near(b.ShoeAy,0f,.0001f,"no relative ankle error on the first equal shift");
            Check.Near(b.Offset.FootY,a.Offset.FootY+a.Offset.FootV*.01f,1e-7f,"uses the new dt");
            i.FreeKnee=new Vector3(0f,-.029f,0f);
            Check.That(Swing.Project(i,p,default,true,out _)==Swing.End.HardGap,"cannot spend vertical reserve across the knee hard limit");
        }

        private static void Endpoints()
        {
            var r=new Rig();r.Seed();r.Next();
            r.Read(.087f,.114f,.114f,.0038f,.0068f,true,true);r.Command();r.Next();
            r.Read(.083f,.111f,.111f,.0068f,.0098f,true,true);r.Command();
            Check.That(Field(Trial(r.Audit),"conditionalFirstPair-pairs")=="43|1","two consecutive conditional strong/five endpoints");
            Check.That(Field(Dump(r.Audit).Split('\n').Single(x=>x.StartsWith("RIGHT_SWING_DESCENT_WINDOW")),"nativeFirstStrongFive-firstLow-firstPair-pairs")=="43|0|0|0","native high samples have no real pair");
            r=new Rig();r.Seed();r.Next();r.Read(.087f,.114f,.114f,.0038f,.0068f,true,false);r.Command();r.Next();
            r.Read(.083f,.111f,.111f,.0068f,.0098f,true,true);r.Command();
            Check.That(Field(Trial(r.Audit),"conditionalFirstPair-pairs")=="0|0","one missing strong breaks consecutive qualification");
            r=new Rig();r.Seed();r.Next();r.Read(.08f,.11f,.11f,-.004f,-.004f,true,true);
            Check.That(Trial(r.Audit).Contains("LowReadback|43"),"low native landing cannot be lowered further");
            r=new Rig();r.Seed(false);var limited=Parts;limited.FootCoast=.001f;
            r.Audit.Commands(Input(r.F),limited);
            r.Next();r.F.Gap=.004998f;r.Read(.087f,.114f,.114f,.001f,.001f,true,true);r.Command();r.Next();
            r.F.Gap=.004998f;r.Read(.083f,.111f,.111f,.001f,.001f,true,true);r.Command();
            Check.That(Field(Trial(r.Audit),"matchedNative-both-nativeOnly-trialOnly")=="1|0|1|0",
                "losing an original two-sample pair to ankle separation is visible on the same reads");
            r=new Rig();r.Seed(false);r.Audit.Commands(Input(r.F,.001f),Parts);
            Check.That(Trial(r.Audit).Contains("LowForecast|42") && !Trial(r.Audit).Contains("blockedForecastNative-trialMm=NA"),"upcoming predicted low cuts before carrying a command");
        }

        private static void FirstLow()
        {
            foreach (string mode in new[]{"contiguous","gap","stale","fallback","ordinary","opportunityFirst","censored"})
            {
                var r=new Rig();
                r.Read(.1f,.11f,.12f,-StanceLoadAdmission.MaxPenetrationMeters,-.004f,raw:-.005f,control:.001f);
                r.Next(); if (mode=="gap") r.Next();
                if (mode=="stale") r.F.Age=.2f;
                r.Read(.099f,.108f,.116f,-.004f,-.005f,true,false,native:mode!="fallback",raw:-.006f,control:-.001f);
                r.Next(); r.F.Age=.01f;
                bool miss=mode!="ordinary";
                if (mode=="opportunityFirst" || mode=="censored") r.Audit.Opportunity(r.F,miss);
                if (mode!="censored") r.Read(.098f,.107f,.115f,-.002f,-.002f,true,true,ordinary:!miss);
                if (mode!="opportunityFirst" && mode!="censored") r.Audit.Opportunity(r.F,miss);
                r.Audit.Seal();
                var row=Dump(r.Audit).Split('\n').SingleOrDefault(l=>l.StartsWith("RIGHT_SWING_DESCENT_LOW_V042130/"));
                if (!miss) { Check.That(row==null,"ordinary window has its own formal evidence"); continue; }
                if (mode=="stale" || mode=="fallback")
                    Check.That(row.Contains("/coverage=NoObservedLow/before-firstLow=0|0") && !row.Contains("low-raw"),"missing native geometry");
                else if (mode=="gap")
                    Check.That(row.Contains("coverage=PriorUnavailable/before-firstLow=0|42/before-raw-control-sole-projMm=NA/") &&
                        Field(row,"source-shin-shoeDyMm")=="NA","time gap has no paired motion");
                else
                {
                    Check.That(row.Contains("coverage=MeasuredCrossing/before-firstLow=40|41") &&
                        Field(row,"low-strong-five-identified")=="False|True|True","first deep pose can precede strong stance");
                    Check.Near(F(Field(row,"before-raw-control-sole-projMm").Split('|')[2]),-3f,.00001f,"threshold equality stays on the prior side");
                    Check.Near(F(Field(row,"low-raw-control-sole-projMm").Split('|')[0]),-6f,.00001f,"source box at the crossing");
                    Check.Near(F(Field(row,"source-shin-shoeDyMm").Split('|')[2]),-4f,.00002f,"shoe displacement between measured PREs");
                }
            }
        }

        private static void Contacts()
        {
            foreach (string mode in new[]{"zero","absent","nonzero","cancelled","unknown","exit","foreign","unmatched","peer"})
            {
                var r=new Rig();r.Seed();
                r.Next();r.Read(.087f,.114f,.114f,preview:true);
                var i=Input(r.F);
                if (mode=="peer")
                {
                    i.Right.Foot.Active=true; i.Right.Normal=i.Right.Inside=i.Right.Geometry=i.Right.Loaded=true;
                }
                r.Audit.Commands(i,Parts);
                if (mode!="absent") r.Audit.PreviewCallback(r.F,r.F.Floor,"STAY",mode=="unknown" ? float.NaN : mode=="nonzero" || mode=="cancelled" ? .1f : 0f);
                if (mode=="cancelled") r.Audit.PreviewCallback(r.F,r.F.Floor,"STAY",-.1f);
                if (mode=="exit") r.Audit.PreviewCallback(r.F,r.F.Floor,"EXIT",float.NaN);
                if (mode=="foreign") r.Audit.PreviewCallback(r.F,r.F.Floor-1,"STAY",0f);
                if (mode=="unmatched") r.Audit.UnmatchedPreview();
                r.Next();r.Read(.083f,.111f,.111f);
                var next=Input(r.F);
                if (mode=="peer") next.Right.Foot.Was=true;
                r.Audit.Commands(next,Parts);
                var row=Trial(r.Audit);
                if (mode=="zero") Check.That(row.Contains("solves-reads-elapsedMs-maxDropMm=3|2|"),"known zero can continue conditionally");
                else if (mode=="peer") Check.That(row.Contains("PeerRelease|44"),"don't project through loss of opposite support");
                else Check.That(row.Contains("ContactUnknown|44"),mode);
            }
        }

        private static void Bridge()
        {
            var r=new Rig();r.Seed();r.Next();
            r.Read(.087f,.114f,.114f,.0038f,.0068f,true,true,ordinary:true);
            r.Audit.Opportunity(r.F,false);
            Check.That(r.Audit.FormalSeed(12,r.F,out var cursor),"only a continuous ordinary handoff has a formal continuation");
            var other=r.F;other.Body--;
            Check.That(!r.Audit.FormalSeed(12,other,out _) && !r.Audit.FormalSeed(13,r.F,out _),"matches the named left window and physical foot");
            var row=RightNearGroundContracts.Row(r.F); row.Next=r.F.Local+1;row.Min=.0038f;row.Pred=.0068f;row.Stay=1;
            var input=Input(r.F); var saved=cursor;
            Check.That(Swing.AdvanceFormal(ref cursor,row,true,input,Parts)==Swing.End.Open && cursor.Geometry.Trial==0,"first formal geometry sample");
            r.Next();var b=RightNearGroundContracts.Full(RightNearGroundContracts.Row(r.F));b.Min=.0068f;b.Pred=.0098f;
            var endpoint=Input(r.F);endpoint.State=H.Status.Endpoint;
            Check.That(Swing.AdvanceFormal(ref cursor,b,true,endpoint,default)==Swing.End.NativeLoad && cursor.Geometry.FirstTrial==43 &&
                cursor.Geometry.Trial==1,"second read precedes a newly scheduled native load");
            row.ShoeWriteAttempt=true; cursor=saved;
            Check.That(Swing.AdvanceFormal(ref cursor,row,true,input,Parts)==Swing.End.NativeWrite && cursor.Reads==1,"extra true intervention ends this branch after its PRE");
            row.ShoeWriteAttempt=false;row.Nonzero=1;cursor=saved;
            Check.That(Swing.AdvanceFormal(ref cursor,row,true,input,Parts)==Swing.End.ContactUnknown && cursor.Geometry.Trial==0,"nonzero native solve cannot be borrowed");
            row.Nonzero=0;row.Next=0;cursor=saved;
            Check.That(Swing.AdvanceFormal(ref cursor,row,true,input,Parts)==Swing.End.EndOfRecords,"truncated last formal row");
            row.Next=row.Frame.Local+1;cursor=saved;
            Check.That(Swing.AdvanceFormal(ref cursor,row,false,input,Parts)==Swing.End.MissingReceipt,"no guessed formal command");
            var miss=new Rig();miss.Seed();miss.Next();miss.Read(.08f,.11f,.11f);miss.Audit.Opportunity(miss.F,true);
            Check.That(!miss.Audit.FormalSeed(12,miss.F,out _),"first miss has no formal bridge");
        }

        private static void Limits()
        {
            var r=new Rig();r.Seed();
            for(int n=0;n<42;n++)
            {r.Next();r.Read(.08f,.11f,.11f,.1f,.1f);r.Command();}
            Check.That(Trial(r.Audit).Contains("Horizon|"),"duration bounded in physical time");
            r=new Rig();
            for(int n=0;n<12;n++)
            {r.Read(.1f,.101f,.101f);r.Next();r.Read(.096f,.111f,.111f);r.Next();r.Read(.091f,.117f,.117f);r.Next();}
            r.Audit.Seal();
            Check.That(Dump(r.Audit).Split("RIGHT_SWING_DESCENT_TRIAL").Length==Swing.Limit+1 &&
                Dump(r.Audit).Contains("=36|0|8|4"),"bounded archive, counts dropped episodes");
            Check.That(Dump(r.Audit)==Dump(r.Audit),"snapshots are immutable and repeatable");
            r=new Rig();r.Seed();r.Audit.Seal();Check.That(Trial(r.Audit).Contains("WindowEnd|42"),"manual stop censors pending solve");
        }

        private sealed class Window
        {
            internal string[] W;
            internal readonly List<string[]> Points=new(), Marks=new(), Formal=new();
        }
        private static void NativeHistory(Window w)
        {
            var monitor=new Swing();
            Audit.Point previous=default;
            int decision=I(w.W[4]), origin=I(w.W[1]);
            for (int n=0;n<w.Points.Count;n++)
            {
                var d=w.Points[n];
                float dt=n+1<w.Points.Count ? (F(w.Points[n+1][4])-F(d[4]))*.001f : F(w.Marks[0][2])*.001f;
                var f=LeftReleaseContactContracts.Sample(I(d[1]),I(d[2]),I(d[3]),I(w.W[15]),dt);
                f.Step.Epoch=f.Source.Epoch=I(w.W[11]); f.Root=I(w.W[12]); f.Floor=I(w.W[14]); f.Continuity=I(w.W[16]);
                // The history contains relative fixed time and source sequence. The mesh-independent
                // replay supplies a monotone source clock wrapper, and supplies no command receipts.
                f.Step.FixedTime=f.Step.UnscaledTime=10+F(d[4])*.001f;
                f.Age=F(d[7])*.001f;f.Gap=F(d[17])*.001f;
                int flags=I(d[6]);var gait=Enum.Parse<Phase>(d[5]);
                var current=new Audit.Point { Frame=f,Gait=gait,Heights=true,Fresh=f.Age<=StanceLoadAdmission.MaxAgeSeconds,
                    Inside=(flags&8)!=0,NativeBox=(flags&32)==0,Five=(flags&4)!=0,Identified=(flags&2)!=0,
                    Strong=(flags&1)!=0 && (gait==Phase.Stance || gait==Phase.Approach),
                    Preview=I(d[18])!=0, Free=f.Local!=decision, Ordinary=f.Local==decision && w.W[5]=="Ordinary",
                    SourceAnkle=F(d[12])*.001f,Lower=F(d[13])*.001f,Shoe=F(d[14])*.001f,
                    HipBias=(F(d[9])-F(d[8]))*.001f,KneeBias=(F(d[11])-F(d[10]))*.001f,
                    Sole=F(d[15])*.001f,Pred=F(d[16])*.001f, GapXZ=f.Gap };
                monitor.Observe(previous,current,f.Follows(previous.Frame));previous=current;
            }
            monitor.Finish();var b=new StringBuilder();monitor.Append(b,origin,decision);
            var lines=b.ToString().Split('\n',StringSplitOptions.RemoveEmptyEntries);
            var gate=Field(lines[0],"nativeFirstStrongFive-firstLow-firstPair-pairs").Split('|');
            Check.That(gate[3]==(decision==6025 ? "3" : "0"),"observed pre-entry geometry pairs across real samples");
            if (decision==6025) Check.That(gate[2]=="6022","native support geometry first overlaps during the final preview");
            foreach(string row in lines.Skip(1))
                Check.That(row.Contains("MissingReceipt") && Field(row,"conditionalFirstPair-pairs")=="0|0","historical PRE poses cannot manufacture a force receipt");
            if (decision==5061)
            {
                var row=lines.Single(x=>x.Contains("=5018|5034|"));
                Check.That(Field(row,"nativeFirstDown-strongFive")=="5041|5055" &&
                    row.Contains("/downHip-knee-shoe-shinBias-min-predMm="),"actual apex and first strong/five compared to the earlier seed");
            }
        }

        private static void History()
        {
            using var stream=typeof(RightSwingDescentContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightSwingDescent206");
            using var reader=new StreamReader(stream);
            var windows=new List<Window>();
            for(string line=reader.ReadLine();line!=null;line=reader.ReadLine())
            {
                if (line.StartsWith("#",StringComparison.Ordinal)) continue;
                var d=line.Split('\t');
                switch(d[0])
                {
                    case "W": windows.Add(new Window { W=d }); break;
                    case "P": windows[^1].Points.Add(d);break;
                    case "M": windows[^1].Marks.Add(d);break;
                    case "F": windows[^1].Formal.Add(d);break;
                    default: throw new InvalidDataException(line);
                }
            }
            var firstMarks=new[]{2678,3512,4196,5034,5874};
            int loaded=0, low=0, ordinary=0, historicalSignals=0;
            for(int n=0;n<windows.Count;n++)
            {
                var w=windows[n]; NativeHistory(w); int decision=I(w.W[4]);var m=w.Marks[0];var p=w.Points;
                float dt=F(m[2]);
                var prior=new Vector3(F(m[3]),F(m[4]),F(m[5]))/dt;
                var speed=new Vector3(F(m[6]),F(m[7]),F(m[8]))/dt;
                Check.That(I(m[1])==firstMarks[n] && Swing.Slowing(prior,speed) && F(m[11])>5f && F(m[12])>5f &&
                    m[13]=="True" && m[14]=="False" && m[15]=="Swing" && m[16]=="Evidence",
                    "marked precontact-free kinematic signal, old near-ground evidence absent");
                float shoe=F(m[17])+F(m[18]);
                float shin=m.Skip(19).Take(5).Sum(F);
                Check.That(shoe>3f && shin>3f,"three millimetres fit the observed COM rise before the unarchived 3D force budget");
                historicalSignals++;
                Check.That(p.Count==31 && I(p[^1][1])==decision,"measured H144 prefix length");
                if (w.W[5]=="FirstMiss")
                {
                    low++; Check.That(F(p[^1][15])< -3f && Swing.Deeper(F(p[^1][15])*.001f,(F(p[^1][15])-1)*.001f) &&
                        w.Formal.Count==0,"low and without a formal solve");
                    if (decision==4240)
                    {
                        var q=p.Single(x=>I(x[1])==4234);int flags=I(q[6]);
                        Check.That((flags&7)==6 && Near.InBand(F(q[15])*.001f) && Near.InBand(F(q[16])*.001f),
                            "the 4234 corridor had five and identity but no strong stance sample");
                    }
                }
                else ordinary++;
                if (decision==5061)
                {
                    Check.Near(F(p[^1][15]),21.3554f,.001f,"measured high at ordinary entry");
                    Check.Near(F(m[24])-3f,32.4843f,.001f,"optimistic first endpoint at 5035 before missing cap information");
                    Check.That(F(w.W[10]) < -16f,"formal pair required a large static common offset");
                }
                if (w.W[6]=="CLOSED_LOADED_IMPULSE")
                {
                    loaded++;var joins=w.Formal.Where(x=>x[10]=="255" && x[5]=="True" && F(x[11])!=0).ToList();
                    Check.That(decision==6025 && joins.Count==4 && I(joins[0][1])==6030 && F(w.W[10])==0,
                        "successful native control and first loaded solve");
                    Check.Near(joins.Sum(x=>F(x[11])),23.5728183f,.00002f,"actual signed ground impulse");
                }
                if (decision==2764)
                    Check.That(w.Formal.Count(x=>x[4]=="1")==1 && w.Formal.All(x=>x[10]=="2") &&
                        F(w.Formal[^1][11])>0f,"a real impulse at the last first sample is still unloaded");
            }
            Check.That(windows.Count==5 && historicalSignals==5 && ordinary==3 && low==2 && loaded==1,
                "all matched outcomes, no strong/five or load credited to the airborne ceiling");
        }
    }
}
