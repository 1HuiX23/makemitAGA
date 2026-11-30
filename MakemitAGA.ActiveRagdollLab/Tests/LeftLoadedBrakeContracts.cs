using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Mask = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        internal static void Run()
        {
            TurnPrefixTests();
            PointTests();
            ReserveTests();
            UpwardLimitTests();
            PhysicalTests();
            ReferenceTests();
            LeadTests();
            LeadSequenceTests();
            CarryReturnTests();
            RollingTests();
            Check.Run("196 replays native 193/195 gates and every adjacent printed 194B/195A/195B control pair", Replay);
            Check.Run("196 historical lower COM command bounds distinguish the two failure modes", HistoricalCommands);
            Check.Run("196 one-solve knee amendment keeps XZ and original sphere, returns Upper reaction, minimizes amplitude", Candidate);
            Check.Run("196 rejects a stale body, unmatched normal command, simultaneous write, unknown peer or hip", Ownership);
            Check.Run("196 uses solve rates across mixed durations and requires two positive consecutive intervals", Clocks);
            Check.Run("196 separates native gates at one/two solves, horizon clears, early release, stops and unread solves", Ends);
            Check.Run("196 re-arms a fresh threshold crossing on the closing horizon", Overlap);
            Check.Run("196 does not pair across changed epoch, source, body, floor, lower or broken endpoint vectors", Identity);
            Check.Run("196 real and conditional endpoint geometry, interval force, peer and command clocks stay separate", Outcomes);
            Check.Run("196 evaluates late full-support solves, event detail overflow and allocation-free streaming", Capacity);
        }

        private static float F(string x) => float.Parse(x,CultureInfo.InvariantCulture);
        private static Vector3 Vec(string x) { var v=x.Split(','); return new Vector3(F(v[0]),F(v[1]),F(v[2])); }
        internal static IEnumerable<string[]> Fixture(string name)
        {
            using var stream=typeof(LeftLoadedBrakeContracts).Assembly.GetManifestResourceStream("ARL.Contracts."+name);
            using var reader=new StreamReader(stream);
            for (string line;(line=reader.ReadLine())!=null;) if (line.Length!=0 && line[0]!='#') yield return line.Split('\t');
        }
        private static Rise.PreRow Row(Frame f) => new Rise.PreRow { Frame=f, Lower=-13, Authorized=f.Floor,
            Formal=true, Known=true, Full=true, Strong=true, Motion="STEADY", Gait="STANCE", SourceRotation=Quaternion.identity };
        private static Rise.Solve Solve(Frame f,float fromMm,float toMm) => new Rise.Solve { From=f.Local, To=f.Local+1,
            Before=Vector3.up*(fromMm*.001f), After=Vector3.up*(toMm*.001f), ReadImpulse=true, GroundY=5.7f };
        private static Frame Step(Audit a,Frame f,float before,float after,float nextDt=.0166666675f)
        {
            a.Pre(Row(f)); var n=Clock.Next(f,nextDt);
            a.Settle(n,-13,n.Floor,true,Solve(f,before,after),default);
            return n;
        }
        private static Frame Warning(Audit a,int start=100)
        {
            var f=Clock.Sample(local:start,shared:start+200,source:start,dt:.0166666675f);
            var n=Step(a,f,18,21.5f); return Step(a,n,21.5f,25);
        }
        private static Brake.Context Command(Frame f)
        {
            var peer=new LandingPulseWindow.Foot { Step=f.Step, Source=f.Source, Local=f.Local+40, Age=f.Age,
                Body=-90, Floor=f.Floor, Root=f.Root, SourceContinuity=3 };
            var c=new Brake.Context { Frame=f, Lower=-13, Upper=-14, RightLocal=peer.Local, LeftStrong=true, HistoryGround=true, PeerMaskKnown=true,
                Right=new LeftHandoffHeight.Peer { Foot=peer }, Commands=true, Mass=4f, UpperMass=7f, LowerDrag=.25f,
                UpperDrag=.35f, Cap=60f, KneeLimit=.03f, HipLimit=.03f, Issued=new Vector3(5f,1.25f,-3f), Normal=Vector3.up, LowerV=Vector3.up*.3f,
                Hips=new LeftHandoffHeight.Hip { Known=true, Parent=-60, Left=-14, Right=-70, LeftRatio=.5f, RightRatio=.6f } };
            c.Raw=c.Issued; c.KneeImpulse=c.Issued*(c.Mass*f.Step.Dt);
            c.UpperImpulse=-Vector3.up*c.KneeImpulse.y;
            c.KnownImpulse=c.KneeImpulse;
            return c;
        }

        private static void Replay()
        {
            var expected=new Dictionary<string,int> { {"193B1",9},{"194",68},{"A",60},{"B",61},{"B_1",6} };
            var counts=new Dictionary<string,int>();
            string window=null,run=null; int last=0,pairSum=0,gates=0,warnings=0,rows=0;
            Audit a=null;
            void Close()
            {
                if (a==null) return;
                a.Seal();counts[run]=counts.GetValueOrDefault(run)+a.Pairs;
                warnings+=a.Warnings; gates+=a.Count(Audit.End.Gate2);pairSum+=a.Pairs;
                Check.That(a.Unwarned==0,"native gate needs a preceding risk decision");
                if (a.Warnings>0) Check.That(a.Warnings==1 && a.Positive==2 && a.Count(Audit.End.Gate2)==1,"one warning for consecutive above-threshold estimates");
            }
            foreach (var s in Fixture("LeftLoadedIntervals193195"))
            {
                int pre=int.Parse(s[2]),end=int.Parse(s[3]);
                string id=s[0]+"/"+s[1];
                if (window!=id || last!=pre) { Close(); a=new Audit(); window=id;run=s[0]; }
                float dt=F(s[4])*.001f;
                // Threshold replay uses recorded dt and geometry. Identity and source tokens here
                // only identify one contiguous printed segment; unprinted solves are never synthesized.
                var f=Clock.Sample(local:pre,shared:pre,source:pre,dt:dt);
                var next=Clock.Sample(local:end,shared:end,source:end,dt:dt);
                a.Pre(Row(f)); int n=a.Warnings;
                a.Settle(next,-13,next.Floor,true,Solve(f,F(s[5]),F(s[6])),default);
                if (n!=a.Warnings)
                {
                    Check.That(end==(run=="B_1" ? 2612 : run=="193B1" ? 3458 : -1),"first positive PRE "+id);
                    Check.Near(a.Forecast*1000f,run=="B_1" ? 31.5709f : 31.2475f,.001f,"forecast from two closed solves only");
                }
                if (s[7]=="1") a.Gate(next,-13);
                rows++;last=end;
            }
            Close();
            Check.That(rows==241 && warnings==2 && gates==2 && pairSum==204,"distinct historical intervals, warnings and lead-two gates");
            foreach (var e in expected) Check.That(counts[e.Key]==e.Value,"pre-gate pair count "+e.Key);
        }

        private static void HistoricalCommands()
        {
            foreach (var s in Fixture("LeftLoadedCommands193195"))
            {
                var f=Clock.Sample(local:int.Parse(s[1]),dt:F(s[2]));
                var c=Command(f); var ankle=Vec(s[3]);
                c.LowerV.y=F(s[4]); c.Mass=F(s[5]); c.LowerDrag=F(s[6]); c.KnownImpulse.y=F(s[7]);
                c.KneeImpulse=Vec(s[8]); c.UpperImpulse=Vec(s[9]); c.Issued=c.KneeImpulse/(c.Mass*f.Step.Dt); c.Raw=c.Issued;
                // Only the ankle geometry and listed command components are recorded; permissive
                // synthetic knee/hip/peer values here isolate the upper bound on the lower actuator.
                bool old=s[0]=="193B1";
                float forecast=old ? .0312475f : .0315709f,rate=(forecast-ankle.magnitude)/(2f*f.Step.Dt);
                var t=Brake.Choose(c,ankle,rate);
                Check.That(t.State==(old ? Brake.Status.SpeedLimit : Brake.Status.Feasible),"best-case remaining lower speed budget "+s[0]);
                Check.Near(t.AnkleNeed,old ? 2.44669f : 3.03007f,.0002f,"required Y deceleration from actual 3D ankle");
                Check.Near(1000f*t.VelocityLimit*Brake.Displacement(c.LowerDrag,f.Step.Dt,f.Step.Dt),old ? .95997f : 6.11395f,.0004f,"non-reversing two-solve stroke (mm)");
                c.PeerMaskKnown=false;
                Check.That(Brake.Choose(c,ankle,rate).State==Brake.Status.Peer,"historical missing peer cannot certify a feasible candidate");
            }
        }

        private static void Candidate()
        {
            var c=Command(Clock.Sample(dt:1f/60f)); var ankle=Vector3.up*.025f;
            float rate=.19f; var t=Brake.Choose(c,ankle,rate);
            Check.That(t.State==Brake.Status.Feasible && t.Net.x==c.Issued.x && t.Net.z==c.Issued.z && t.Net.magnitude<c.Cap,"current original sphere, XZ preserved");
            Check.Near(t.Ankle2,Brake.Target,1e-7f,"minimum lies on limiting band");
            Check.Near((t.UpperDeltaA*c.UpperMass-Vector3.up*(t.DownA*c.Mass)).magnitude,0f,1e-5f,"normal pair closes momentum");
            var diag=c;diag.Normal=new Vector3(.25f,.9682458f,0); diag.UpperImpulse=-Vector3.Dot(diag.KneeImpulse,diag.Normal)*diag.Normal;
            var sloped=Brake.Choose(diag,ankle,rate);
            Check.That(sloped.State==Brake.Status.Feasible && sloped.UpperDeltaA.x>0f,"Upper reaction uses real support normal");
            var tight=c;tight.Raw=tight.Issued=new Vector3(60f,0f,0f);tight.KneeImpulse=tight.Issued*(tight.Mass*tight.Frame.Step.Dt);tight.UpperImpulse=default;
            Check.That(Brake.Choose(tight,ankle,rate).State==Brake.Status.Budget,"full tangential sphere leaves no downward room");
            tight=c;tight.LowerV=-Vector3.up; Check.That(Brake.Choose(tight,ankle,rate).State==Brake.Status.NoUpwardSpeed,"cannot reverse the commanded COM");
            tight=c;tight.Knee=-Vector3.up*.0299f; Check.That(Brake.Choose(tight,ankle,rate).State==Brake.Status.KneeLimit,"would transfer gap to knee");
            tight=c;tight.Hip=Vector3.up*.0299f; Check.That(Brake.Choose(tight,ankle,rate).State==Brake.Status.HipLimit,"Upper reaction would open hip");
            Check.That(Brake.Choose(c,Vector3.right*.025f,rate).State==Brake.Status.AnkleDirection,"downward Y cannot close a planar separation");
        }

        private static void Ownership()
        {
            var c=Command(Clock.Sample(dt:1f/60f));
            Brake.Status Test(Brake.Context i) => Brake.Choose(i,Vector3.up*.025f,.19f).State;
            var p=c;p.UpperImpulse.y+=.01f;Check.That(Test(p)==Brake.Status.Command,"rejects missing matched physical Upper reaction");
            p=c;p.Raw.x+=1f;Check.That(Test(p)==Brake.Status.Command,"receipt is not the issued spherical clamp");
            p=c;p.Lower=p.Frame.Body;Check.That(Test(p)==Brake.Status.Command,"lower cannot alias shoe");
            p=c;p.RightMask=Mask.Upper;Check.That(Test(p)==Brake.Status.Peer,"partial peer load unknown");
            p=c;p.Right.Loaded=true;p.RightMask=Mask.Full;Check.That(Test(p)==Brake.Status.Peer,"loaded peer needs valid footprint");
            p.Right.Foot.Active=p.Right.Geometry=p.Right.Normal=p.Right.Inside=true;Check.That(Test(p)==Brake.Status.Feasible,"full supported peer accepted");
            p.Right.Foot.Source.Sequence++;Check.That(Test(p)==Brake.Status.Peer,"wrong peer source");
            p=c;p.Hips.RightRatio=1.1f;Check.That(Test(p)==Brake.Status.Hip,"peer hip exceeds own budget");
            p=c;p.Frame.Age=.12f;Check.That(Test(p)==Brake.Status.Clock,"too old for choosing");
            p=c;p.Concurrent=true;Check.That(Test(p)==Brake.Status.Concurrent,"native peer write blocks a clean comparison");
            p=c;p.LeftStrong=false;Check.That(Test(p)==Brake.Status.Stance,"warning and actuator eligibility distinct");
        }

        private static void Clocks()
        {
            var a=new Audit(); var f=Clock.Sample(dt:.04f);
            var n=Step(a,f,18f,23f,.01f); var m=Step(a,n,23f,24.25f,.025f);
            Check.That(a.Warnings==1 && a.Origin==m.Local,"two rates extrapolated onto the new physical dt");
            Check.Near(a.Forecast,.0305f,.000001f,"mixed timestep forecast");
            a=new Audit();f=Clock.Sample(dt:.01f);n=Step(a,f,18f,24f,.1f);Step(a,n,24f,26f,.02f);
            Check.That(a.Pairs==1 && a.Warnings==0,"long previous interval was slow");
            a=new Audit();f=Clock.Sample(dt:1f/60f);n=Step(a,f,25f,24f);Step(a,n,24f,29f);
            Check.That(a.Pairs==1 && a.Warnings==0,"a single large step after contraction is insufficient");
        }

        private static void Ends()
        {
            var probe=new Audit();var u=Clock.Sample(dt:1f/60f);var v=Step(probe,u,18,21.5f);
            var w=Clock.Next(v,1f/60f);var unread=Solve(v,21.5f,25f);unread.ReadImpulse=false;
            probe.Pre(Row(v));probe.Settle(w,-13,w.Floor,true,unread,default);
            probe.Pre(Row(w));probe.Context(Command(w));
            Check.That(probe.Warnings==1 && probe.Decision==Brake.Status.GroundEvidence,"load schedules still warn, missing force cannot qualify the brake");
            var a=new Audit();var f=Warning(a);
            var n=Step(a,f,25,31);a.Gate(n,-13);a.Gate(n,-13);a.Seal();
            Check.That(a.Count(Audit.End.Gate1)==1 && a.Unwarned==0,"early native gate preserved without another PRE, duplicate suppressed");
            a=new Audit();f=Warning(a);n=Step(a,f,25,27);var m=Step(a,n,27,27.8f);a.Pre(Row(m));
            Check.That(a.Count(Audit.End.Clear2)==1,"healthy warning after two complete solves");
            a=new Audit();f=Warning(a);var row=Row(f);row.Formal=false;a.Pre(row);a.Seal();
            Check.That(a.Count(Audit.End.Release)==1 && a.Count(Audit.End.Clear2)==0,"release is censored");
            a=new Audit();f=Warning(a);row=Row(f);row.Full=false;a.Pre(row);Check.That(a.Count(Audit.End.LoadLost)==1,"partial load breaks history");
            a=new Audit();f=Warning(a);a.Pre(Row(f),true);Check.That(a.Count(Audit.End.Restart)==1,"new admission cannot inherit a candidate");
            a=new Audit();f=Warning(a);a.Pre(Row(f));n=Clock.Next(f);a.Settle(n,-13,n.Floor,false,default,default);
            Check.That(a.Count(Audit.End.MissingSolve)==1,"unread solve is missing");
            a=new Audit();f=Warning(a);a.Pre(Row(f));a.Seal();a.Seal();Check.That(a.Count(Audit.End.Stop)==1,"stop in window, seal idempotent");
            a=new Audit();f=Clock.Sample();n=Step(a,f,10,31);a.Gate(n,-13);Check.That(a.Unwarned==1 && a.Warnings==0,"native jump across threshold without preceding warning");
        }

        private static void Overlap()
        {
            var a=new Audit();var f=Warning(a);var n=Step(a,f,25f,25.5f);
            var m=Step(a,n,25.5f,28.9f,.03f);
            a.Pre(Row(m));
            Check.That(a.Warnings==2 && a.Origin==m.Local && a.Count(Audit.End.Clear2)==1,"new risk at old horizon inherits no command");
            var end=Clock.Next(m);
            a.Settle(end,-13,end.Floor,true,Solve(m,28.9f,31f),default);a.Gate(end,-13);
            Check.That(a.Count(Audit.End.Gate1)==1 && a.Unwarned==0,"gate belongs to more recent warning");
        }

        private static void Identity()
        {
            for (int change=0;change<8;change++)
            {
                var a=new Audit();var f=Warning(a); var r=Row(f); a.Pre(r);a.Pre(r);a.Settle(f,-13,f.Floor,true,default,default);
                var n=Clock.Next(f);int lower=-13,auth=n.Floor;
                switch (change)
                {
                    case 0:n.Step.Epoch++;break;
                    case 1:n.Source.Time=f.Source.Time-.1f;break;
                    case 2:n.Root++;break;
                    case 3:n.Body++;break;
                    case 4:n.Floor++;break;
                    case 5:lower++;break;
                    case 6:n.Continuity++;break;
                    case 7:auth++;break;
                }
                a.Settle(n,lower,auth,true,Solve(f,25f,28f),default);
                Check.That(a.Count(Audit.End.Clock)==1 && !a.WantsSettled,"identity cut "+change);
            }
            var b=new Audit();var at=Warning(b);b.Pre(Row(at));var to=Clock.Next(at);
            b.Settle(to,-13,to.Floor,true,Solve(at,12f,28f),default);
            Check.That(b.Count(Audit.End.Clock)==1 && b.Pairs==1,"old and new native anchor vectors must join");
        }

        private static void Outcomes()
        {
            var a=new Audit();var f=Warning(a);a.Pre(Row(f));var c=Command(f);
            c.Right.Foot.Active=c.Right.Loaded=c.Right.Geometry=c.Right.Inside=c.Right.Normal=true;c.RightMask=Mask.Full;
            a.Context(c);var bad=c;bad.Raw=Vector3.zero;a.Context(bad);
            Check.That(a.Decision==Brake.Status.Feasible && !a.WantsContext(f.Step,f.Local),"decision immutable, cannot reuse future endpoint");
            for (int h=1;h<=2;h++)
            {
                var n=Clock.Next(f,h==1 ? .012f : .02f);var s=Solve(f,h==1 ? 25f : 28f,h==1 ? 28f : 31f);
                s.ReadImpulse=h==2;s.GroundY=5.5f;
                var ep=new Audit.Points { Known=true, Knee=Vector3.up*.002f, Hip=Vector3.up*.005f, SourceRotation=Quaternion.identity };
                a.Settle(n,-13,n.Floor,true,s,ep);
                if (h==2) a.Gate(n,-13); // Right may execute after the left gate on the same shared step.
                var rightEnd=n; rightEnd.Body=c.Right.Foot.Body;rightEnd.Local=c.RightLocal+1;
                var sr=s;sr.From=c.RightLocal;sr.To=rightEnd.Local;sr.ReadImpulse=true;sr.GroundY=-1.25f;
                a.PeerSettled(rightEnd,true,sr);
                if (h==1)
                {
                    a.Pre(Row(n));c=Command(n);c.Right.Foot.Active=c.Right.Loaded=c.Right.Geometry=c.Right.Inside=c.Right.Normal=true;
                    c.Right.Foot.Was=true;c.RightMask=Mask.Full;a.Context(c);
                }
                f=n;
            }
            a.Seal();var b=new StringBuilder();a.Append(b);var text=b.ToString();
            Check.That(a.Count(Audit.End.Gate2)==1 && text.Contains("mask-groundWorldY_Ns=255|NA") &&
                text.Contains("mask-groundWorldY_Ns=255|5.5") && text.Split("peerEndpoint-groundY_Ns=True|-1.25").Length==3 && text.Contains("conditionalGeometry=WithinBoth/nativeComparison=LEFT_IMPULSE_UNKNOWN"),"unread, signed actual left/right results");
            var reading=text.Split('\n').Single(l=>l.Contains("origin-h=102|2/"));
            var mm=reading.Split("conditionalAnkle-knee-hipMm=")[1].Split('|').Select(F).ToArray();
            float y=Brake.Choose(Command(Clock.Sample(dt:1f/60f)),Vector3.up*.025f,.21f).DownA;
            Check.Near(mm[0],31f-1000f*y*Brake.Displacement(.25f,1f/60f,.012f),.001f,"actual h2 dt only at retrospective readback");
            Check.That(mm[1]<2f && mm[2]>5f,"signed effects move the two joints differently");
        }

        private static void Capacity()
        {
            var a=new Audit();var f=Clock.Sample(dt:1f/60f);
            for (int i=0;i<230;i++) f=Step(a,f,4,4);
            f=Step(a,f,4,12);f=Step(a,f,12,22);
            Check.That(a.Origin==f.Local && a.Pairs==231,"late event survives historical ring sizes");
            var r=Row(f);r.Formal=false;a.Pre(r);
            for (int i=0;i<Audit.DetailCapacity+5;i++)
            {
                f=Warning(a,1000+i*10);r=Row(f);r.Formal=false;a.Pre(r);
            }
            a.Seal();var b=new StringBuilder();a.Append(b);
            Check.That(a.Count(Audit.End.Release)==Audit.DetailCapacity+6 && b.ToString().Contains("faults-detailOmitted=0|6"),"bounded details, unlimited counts");
            a=new Audit();f=Clock.Sample(dt:.02f);
            for (int i=0;i<50;i++) f=Step(a,f,3f,3f,.02f);
            long before=GC.GetAllocatedBytesForCurrentThread();
            for (int i=0;i<3000;i++) f=Step(a,f,3f,3f,.02f);
            long bytes=GC.GetAllocatedBytesForCurrentThread()-before;
            Check.That(bytes==0 && a.Pairs==3049,"steady hot path adds no managed allocations: "+bytes);
        }
    }
}
