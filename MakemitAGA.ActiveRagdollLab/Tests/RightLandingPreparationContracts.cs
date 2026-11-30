using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Prep = MakemitAGA.ActiveRagdollLab.Physics.RightLandingPreparation;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Id = MakemitAGA.ActiveRagdollLab.Physics.FootGroundIdentityReading;
using Drive = MakemitAGA.ActiveRagdollLab.Physics.FootAnkleSourceDrivenRelativePdIsolation;
using Angular = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;

namespace ARL.Contracts
{
    internal static class RightLandingPreparationContracts
    {
        internal static void Run()
        {
            Check.Run("184 actual 183 A steady event geometry, physical exits and ordinary controls", Geometry183);
            Check.Run("184 exact production identity reasons and signed normal/center/spread boundaries", Identity);
            Check.Run("184 paired angular impulses, native COM integration and both actuator limits", Dynamics);
            Check.Run("184 geometry, original depth latch and identity hold over a whole sequence", Sequences);
            Check.Run("184 truncation, protected solves, changed identity, duplicates and stop", Boundaries);
        }
        private static string Report(Prep w)
        {
            var b = new StringBuilder(); w.Seal(); w.Append(b); return b.ToString();
        }
        private static Prep.Body Body(float sole = -.00225f)
        {
            var p = RightFootLandingContracts.Pose();
            float shift = sole - p.Box.Box;
            p.Com.y += shift; p.Box.FootAnkle.y += shift; p.Box.LowerAnkle.y += shift;
            p.Box.Box = Angular.Clearance(p.Box, p.Box.FootAnkle, p.Box.FootR);
            p.PresentGoal = Angular.Clearance(p.Box, p.Box.FootAnkle, p.Goal);
            return new Prep.Body { Pose = p, Motion = RightFootLandingContracts.Motion(), LowerR = Quaternion.identity,
                LowerPrincipal = Quaternion.identity, LowerInertia = new Vector3(.09f,.12f,.08f), LowerCom = p.Box.LowerAnkle,
                LowerMaxW = 7f, LowerMass = 1f };
        }
        private static Prep.Frame Frame(int n, in Prep.Body body)
        {
            return new Prep.Frame { Local = n, Floor = 42, Root = 17, Foot = 2, Lower = 1, Gait = Phase.Swing, Steady = true,
                Body = body, Mode = Prep.Input.Free, SourceContinuity = 1,
                Step = new PhysicsStepContext { Epoch=4, Sequence=n+10, SourceSequence=n, Dt=body.Pose.Box.Dt, FixedTime=n/60f, UnscaledTime=n/60f },
                Source = new SourceStepContext { Epoch=4, Sequence=n, Time=n/60f, Dt=1f/60f } };
        }
        private static void Geometry183()
        {
            using var stream = typeof(RightLandingPreparationContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightSteady183");
            using var reader = new StreamReader(stream);
            var rows = reader.ReadToEnd().Split('\n', StringSplitOptions.RemoveEmptyEntries).Skip(1).Select(x => x.Split('\t'));
            int outcomes=0, missed=0, rotationEnters=0, ankleEnters=0, controlsAtRisk=0, handoffs=0, singleHandoffs=0;
            foreach (var ev in rows.GroupBy(x => int.Parse(x[0], CultureInfo.InvariantCulture)))
            {
                var last = ev.Last();
                float V(string[] row, int c) => float.Parse(row[c], CultureInfo.InvariantCulture);
                float FixedAnkle(string[] row) => V(row,13) + (V(row,15)-V(row,14));
                bool InBand(float mm) => mm >= -2f && mm <= 25f;
                outcomes++;
                Check.That(ev.Count()==(ev.Key==4286 ? 16 : 4) && int.Parse(last[9])==ev.Key, "recorded inputs end on native decision");
                if (last[2]=="HoldEnded")
                {
                    missed++;
                    var latch = ev.Single(x => x[9]==x[1]);
                    if (InBand(FixedAnkle(latch))) rotationEnters++;
                    if (InBand(V(latch,12)-(V(latch,15)-V(latch,14)))) ankleEnters++;
                    if (ev.Key==4286)
                    {
                        Check.That(ev.First()[9]=="4271" && V(ev.First(),12)>6f && ev.First(x => V(x,12)<-2f)[9]=="4273" &&
                            ev.TakeLast(4).All(x => (int.Parse(x[11]) & 3) == 3 && InBand(FixedAnkle(x))) &&
                            last[7]=="Timeout" && last[8]=="4271", "the four 4283--4286 native eligibility samples follow a closed physical window");
                        Check.Near(FixedAnkle(latch),-1.034f,.002f,"fixed-ankle ideal only; no historical angular command");
                    }
                    continue;
                }
                bool handoff = last[7]=="Handoff" && int.Parse(last[8])==ev.Key;
                if (ev.Any(x => !InBand(FixedAnkle(x)))) { controlsAtRisk++; Check.That(handoff,"both ordinary negative controls are handoffs"); }
                if (!handoff) continue;
                handoffs++;
                if (int.Parse(last[17]) != 1) continue; // Earlier physical windows require their own exposure accounting.
                singleHandoffs++;
                var w = new Prep(); var body = Body(); var pre = Frame(ev.Key-1, body);
                var original = Frame(ev.Key-2, body); original.Active=true; w.Observe(original);
                pre.Pre=true; pre.Mode=Prep.Input.Protected; w.Observe(pre);
                var terminal=Frame(ev.Key,body); terminal.Ordinary=terminal.Active=true; w.Observe(terminal);
                string report=Report(w);
                Check.That(report.Contains("decision=ProtectedPrecontactHandoff") && !report.Contains("\nP184/"),"actual handoff never gets a trial interval");
            }
            Check.That(outcomes==14 && missed==5 && rotationEnters==4 && ankleEnters==0 && controlsAtRisk==2 && handoffs==8 && singleHandoffs==5,
                "all five missed and all nine ordinary right steady events accounted for");
        }
        private static void Identity()
        {
            float[] v={float.NaN,float.NegativeInfinity,-.025001f,-.025f,0f,.025f,.025001f,float.PositiveInfinity};
            foreach(float c in v) foreach(float spread in v) foreach(float dot in new[]{float.NaN,.89999f,.9f,1f})
            foreach(bool attached in new[]{false,true}) foreach(int hits in new[]{4,5}) foreach(bool same in new[]{false,true})
            foreach(int id in new[]{0,-14568})
            {
                var r=Id.Read(hits,same,id,attached,dot,c,spread);
                bool original=hits==5 && same && id!=0 && !attached && dot>=.9f && float.IsFinite(c) && Math.Abs(c)<=.025f && spread<=.025f;
                Check.That(r.Qualified==original,"identical native predicate");
            }
            var sample=Id.Read(5,true,-14568,false,.91f,-.024f,.026f);
            var b=new StringBuilder(); sample.Append(b,-14568);
            Check.That(sample.Reasons==Id.Reject.Spread && b.ToString().Contains("identityReasons=Spread/probeOnSelected=1") &&
                b.ToString().Contains("centerMm-spreadMm-minNormalDot=-24|26|0.91"),"same collider with excessive spread");
            Check.That(Id.Read(5,true,4,false,.89f,.026f,.015f).Reasons==(Id.Reject.Center|Id.Reject.Normal),"multiple independent causes");
            b.Clear(); default(Id).Append(b,42); Check.That(b.ToString().Contains("Unavailable"),"missing data never defaults to pass");
        }
        private static void Dynamics()
        {
            foreach(float dt in new[]{.01f,1f/60f,.025f})
            {
                var b=Body(); b.Pose.Box.Dt=dt;
                b.Pose.Com+=Vector3.up*.002f; b.Pose.Velocity=Vector3.up*.001f;
                b.Motion.AppliedLinearA=Vector3.up*.13f; b.Motion.LinearDrag=.8f;
                var native=RightFootLandingForecast.Predict(b.Pose,b.Motion);
                Check.That(Prep.Issue(b,Prep.Offset.Zero,out var p),"valid free native command");
                Check.Near(p.Native.At.Sole,native.Box,2e-7f,"same issued baseline COM and rotation");
                Check.That(p.Reason==Prep.Choice.Applied && p.Trial.At.Sole>p.Native.At.Sole,"bounded improvement");
                Check.Near(p.Trial.FootW.x-p.Native.FootW.x,p.AddedTorque.x/.012f*dt,2e-6f,"foot torque sign");
                Check.Near(p.Trial.LowerW.x-p.Native.LowerW.x,-p.AddedTorque.x/.09f*dt,2e-6f,"opposing shin torque");
                Check.That(p.NetTorque<=Drive.MaxInternalTorqueNm && p.RelativeAcceleration<=Drive.MaxRelativeAngularAcceleration &&
                    p.Trial.At.Gap<=Prep.GapLimit,"actuator budget and ankle gap");
                var read=Prep.Read(b,p.Next);
                Check.That(read.Sole>b.Pose.Box.Box && p.Next.Changed,"read on a new measured COM preserves angular effect");
            }
            var gap=Body(); gap.Pose.Box.LowerAnkle-=Vector3.right*.010f; gap.Pose.Gap=(gap.Pose.Box.FootAnkle-gap.Pose.Box.LowerAnkle).magnitude;
            Check.That(Prep.Issue(gap,Prep.Offset.Zero,out var x) && x.Reason==Prep.Choice.AnkleGap && !x.Next.Changed,"5 mm current gap");
            var high=Body(.012f);
            Check.That(Prep.Issue(high,Prep.Offset.Zero,out x) && x.Reason==Prep.Choice.NoRisk && !x.Next.Changed,"in-band ordinary coast");
            var budget=Body(); budget.Motion.Angular.Drive=Vector3.right*-.3499f;
            Check.That(Prep.Issue(budget,Prep.Offset.Zero,out x) && x.Reason!=Prep.Choice.Applied,"no budget above native torque");
            budget.LowerMass=0f; Check.That(!Prep.Issue(budget,Prep.Offset.Zero,out _),"inertia unavailable");
        }
        private static Prep BuildLanding(bool identityHeld, bool shallow, int steps, bool corrupt = false)
        {
            var w=new Prep(); var b=Body(shallow?.004f:-.00225f);
            var start=Frame(1,b);start.Active=true;w.Observe(start);
            for(int i=2;i<=steps;i++)
            {
                var s=Frame(i,b);
                if (i==2) { s.Pre=true; s.Mode=Prep.Input.Protected; }
                if(i>=steps-3)
                {
                    s.Gait = i==steps ? Phase.Stance : Phase.Approach;
                    s.Entry=new OrdinaryFootEntry.Sample { Local=i,Floor=42,NativeSole=b.Pose.Box.Box,NativeInside=true,
                        Confirmed=i==steps,IdentityHeld=identityHeld && i==steps,LegacyReady=true };
                }
                if(i==steps)
                {
                    s.Active=s.Ordinary=shallow; s.Miss=s.PendingMiss=!shallow; s.Depth=shallow?0:steps-3;
                    if(corrupt) s.Depth--;
                }
                w.Observe(s);
            }
            return w;
        }
        private static void Sequences()
        {
            var w=BuildLanding(true,false,10); var recover=Frame(11,Body()); recover.Active=recover.Recovery=true; w.Observe(recover);
            var log=Report(w);
            Check.That(log.Contains("decision=WouldEnter/") && log.Contains("nativeMatch=True") && log.Contains("nativeOutcome=Recovered") &&
                log.Contains("/first-depth-resolved=FirstMiss|7|11"),"native depth reproduced; accumulated correction reaches ordinary on sample four");
            Check.That(Report(BuildLanding(false,false,10)).Contains("decision=WaitingForQualification"),"sole alone cannot replace the identity hold");
            Check.That(Report(BuildLanding(true,true,10)).Contains("decision=NoChange"),"ordinary control unchanged through its eligible samples");
            Check.That(Report(BuildLanding(true,false,10,true)).Contains("decision=NativeMismatch"),"failure to reproduce native depth blocks attribution");
            var incomplete=BuildLanding(true,false,Prep.Capacity+5);Check.That(Report(incomplete).Contains("decision=LeftCensored"),"truncated prefix never counts as a candidate");
            Check.That(log==Report(w),"sealed summary idempotent");
            Check.That(Report(BuildLanding(true,false,7)).Contains("decision=WouldEnterThinMargin/"),
                "an eligible geometry with less than 0.25 mm of calibrated margin remains a thin result");
        }
        private static void Boundaries()
        {
            var b=Body(); var w=BuildLanding(true,false,10);
            var late=Frame(12,b);late.Active=late.Recovery=true;w.Observe(late);
            Check.That(Report(w).Contains("nativeOutcome=Discontinuity"),"no linking across missed solve");
            w=BuildLanding(true,false,10); var changed=Frame(11,b);changed.Floor=61;changed.Active=changed.Recovery=true;w.Observe(changed);
            Check.That(Report(w).Contains("nativeOutcome=Discontinuity"),"different support cannot recover original hold");
            w=new Prep();var start=Frame(1,b);start.Pre=true;w.Observe(start);
            var free=Frame(2,b); free.Mode=Prep.Input.StaleDrive;w.Observe(free);w.Observe(free);w.Observe(start);
            var end=Frame(3,b);end.Miss=true;end.PendingMiss=true;end.Depth=3;w.Observe(end);
            Check.That(Report(w).Contains("cut-local=StaleDrive|2") && Report(w).Contains("breaks-duplicates-stale=0|1|1"),"stale command, duplicate and old packet");
            w=new Prep();start=Frame(1,b);start.Active=true;w.Observe(start);
            var miss=Frame(2,b);miss.Miss=miss.PendingMiss=true;miss.Depth=2;w.Observe(miss);
            Check.That(Report(w).Contains("decision=NoPrecontactExit"),"same-stance formal release has no preceding precontact close");
            w=new Prep();w.Observe(start);
            for (int i=2;i<=6;i++)
            {
                var s=Frame(i,b);
                if(i==2 || i==5) { s.Pre=true;s.Mode=Prep.Input.Protected; }
                if(i==6) s.Active=s.Ordinary=true;
                w.Observe(s);
            }
            string twice=Report(w);
            Check.That(twice.Contains("decision=HandoffAfterEarlierFreeSpan") && twice.Contains("exitLocal-exits-earlierFreeSpans=0|1|1"),
                "a later physical handoff cannot erase possible intervention before an intervening reopened window");
            var conflict=BuildLanding(true,false,10); var repeated=Frame(10,b);
            repeated.Miss=repeated.PendingMiss=true;repeated.Floor=88;conflict.Observe(repeated);
            repeated.Floor=42;conflict.Observe(repeated);
            Check.That(Report(conflict).Contains("steadyOrdinary-miss=0|1/") &&
                Report(conflict).Contains("nativeOutcome=Discontinuity"),"a rejected slot cannot fabricate a second event");
            w=new Prep();var lonePre=Frame(3,b);lonePre.Pre=true;w.Observe(lonePre);
            var loneEnd=Frame(4,b);loneEnd.Active=loneEnd.Ordinary=true;w.Observe(loneEnd);
            Check.That(Report(w).Contains("decision=HandoffWithUnknownPrefix"),"uncaptured earlier interval");
            w=new Prep();
            for(int n=1;n<=2*(Prep.EventsPerKind+2);n++)
            {
                var s=Frame(n,b); if((n&1)==1)s.Pre=true;else s.Active=s.Ordinary=true;w.Observe(s);
            }
            var text=new StringBuilder();w.Append(text);Check.That(!text.ToString().Contains("PREPARATION_EVENT"),"no live replay or formatting");
            Check.That(Report(w).Contains("omittedOrdinary-miss=2|0"),"bounded event storage counts omitted exposures");
        }
    }
}
