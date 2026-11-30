using System;
using System.Linq;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private static void ReserveTests()
        {
            Check.Run("205 A replays the exact 204 B1 first free gate and B selects one pair per solve", () =>
            {
                ReplayReserve204(Brake.Mode.Observe,false);
                ReplayReserve204(Brake.Mode.Apply,false);
                ReplayReserve204(Brake.Mode.Apply,true);
            });
            Check.Run("205 healthy 204 target windows and historical 202/203 risk controls", ReserveControls);
            Check.Run("205 failed or cooled reserve windows never repeat a native pair or lose the actual free solve", ReserveExit);
            Check.Run("205 reserve amount, actual previous dt, guards and uncertain native writes", ReserveBounds);
        }

        private static void ReplayReserve204(Brake.Mode mode,bool extend)
        {
            var data=Fixture("LeftLoaded204").Where(r=>r[1]=="B204").ToArray();
            var commands=data.Where(r=>r[0]=="P").ToArray();
            var ends=data.Where(r=>r[0]=="E").ToArray();
            var peers=data.Where(r=>r[0]=="R").ToArray();
            var rows=data.Where(r=>r[0]=="S").ToArray();
            var audit=new Audit(rolling:true,reference:true,physical:Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:mode);
            var pair=new Pair();
            var f=Clock.Sample(local:2595,shared:5415,source:5258,dt:.0166666679f);
            Vector3 before=Vector3.up*(F(rows[0][4].Split('|')[0])*.001f);
            float lowerY=0f,upperY=0f,lowerV=0f,upperV=0f;
            foreach (var row in rows)
            {
                int h=f.Local-2601;
                Check.That(int.Parse(row[2].Split('|')[0])==f.Local,"recorded solve sequence");
                audit.Pre(Row(f));
                var c=h<0 ? Command(f) : RecordedCommand(f,commands[h]);
                float dt=f.Step.Dt,native=c.Issued.y;
                // Perturb just the two COMs. Recompute the controller from that state before selecting again.
                if (h>=0)
                {
                    c.Knee.y+=lowerY-upperY; c.KneeV.y+=lowerV-upperV; c.LowerV.y+=lowerV;
                    c.Hip.y+=upperY; c.HipV.y+=upperV;
                    var raw=c.Raw;
                    raw.y=-(c.UpperMass/(c.UpperMass+c.Mass))*(400f*c.Knee.y+40f*c.KneeV.y);
                    CommandNet(ref c,raw);
                }
                int writes=pair.Published;
                var issue=audit.DecidePhysical(c,Brake.Mode.Apply,pair,Brake.Mode.Apply,mode);
                var expected=h<0 ? Brake.Issue.None : h==3 && mode==Brake.Mode.Observe ? Brake.Issue.Observed : Brake.Issue.Applied;
                Check.That(issue==expected && pair.Published-writes==(issue==Brake.Issue.Applied ? 1 : 0),"one live paired owner");
                Check.That(audit.DecidePhysical(c,Brake.Mode.Apply,pair,Brake.Mode.Apply,mode)==Brake.Issue.None,"duplicate PRE");
                var next=Clock.Next(f,dt);
                var solve=Solve(f,0f,0f);
                solve.Before=before; solve.GroundY=F(row[6]);
                var points=new Audit.Points();
                if (h>=0)
                {
                    float recorded=h==0 ? native-F(commands[h][9].Split('|')[1]) : h<=2 ? 0f : native;
                    float selected=issue==Brake.Issue.Applied ? pair.Net.y : c.Issued.y;
                    if (mode==Brake.Mode.Apply && h==1) Check.Near(selected,-2.54477f,.00008f,"additional pulse at 2602");
                    float change=selected-recorded;
                    lowerV=(lowerV+change*dt)*(1f-c.LowerDrag*dt);
                    upperV=(upperV-change*c.Mass/c.UpperMass*dt)*(1f-c.UpperDrag*dt);
                    lowerY+=lowerV*dt;upperY+=upperV*dt;
                    var xyz=ends[h][3].Split('|').Select(Vec).ToArray();
                    solve.After=xyz[0]+Vector3.up*lowerY;
                    points=new Audit.Points {Known=true,Knee=xyz[1]+Vector3.up*(lowerY-upperY),Hip=xyz[2]+Vector3.up*upperY};
                    var peer=next;peer.Body=c.Right.Foot.Body;peer.Local=c.RightLocal+1;peer.Continuity=c.Right.Foot.SourceContinuity;
                    var ps=Solve(f,0f,F(peers[h][3]));ps.From=c.RightLocal;ps.To=peer.Local;
                    c.OnPhysicalTrajectory=audit.PhysicalTrajectory; audit.Context(c);
                    audit.PeerSettled(peer,true,ps);
                }
                else
                {
                    solve.After=h==-1 ? Vec(commands[0][3]) : Vector3.up*(F(row[4].Split('|')[1])*.001f);
                    audit.Context(c);
                }
                audit.Settle(next,c.Lower,next.Floor,true,solve,points);
                if (solve.After.magnitude>=Brake.Gate) audit.Gate(next,c.Lower);
                before=solve.After; f=next;
            }
            Check.Near(before.magnitude*1000f,mode==Brake.Mode.Observe ? 32.81009f : 29.64864f,.0004f,"endpoint at native gate");
            if (extend)
            {
                // A separate synthetic successor exercises the readback which the native stop censored.
                audit.Pre(Row(f));var c=RecordedCommand(f,commands[3]);
                Check.That(audit.DecidePhysical(c,Brake.Mode.Apply,pair,Brake.Mode.Apply,mode)==Brake.Issue.None,"no fourth follow-up write");
                audit.Context(c);var next=Clock.Next(f,f.Step.Dt); RightPeer(audit,next,c,0f);
                var free=Solve(f,0f,28f); free.Before=before;
                audit.Settle(next,c.Lower,next.Floor,true,free,new Audit.Points {Known=true,Knee=c.Knee,Hip=c.Hip});
                var release=Row(next); release.Formal=false; audit.Pre(release);
            }
            var report=Finished(audit);
            var early=RollingLine(report,"LEFT_KNEE_RESERVE_V042050","origin-h-local=2601|1|2602");
            var hold=RollingLine(report,"LEFT_KNEE_RESERVE_V042050","origin-h-local=2601|3|2604");
            string receipts=mode==Brake.Mode.Observe ? "NotCalled|NotCalled" : "Returned|Returned";
            Check.That(Field(early,"reserveNative")==receipts && Field(hold,"reserveNative")==receipts,"separate candidate receipts");
            Check.That(Field(early,"actualNative")=="Returned|Returned" && Field(hold,"actualNative")==receipts,"A baseline and B replacement");
            var endpoint=Field(hold,"end-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm").Split('|');
            Check.Near(F(endpoint[2]),mode==Brake.Mode.Observe ? 8.14116f : 12.29008f,.0005f,"knee");
            Check.Near(F(endpoint[3]),mode==Brake.Mode.Observe ? 1.92709f : 2.90955f,.0005f,"hip");
            Check.That(endpoint[5]=="0" && F(endpoint[4])>5.69f,"unloaded peer and retained ground evidence");
            var freeRow=Field(RollingLine(report,"LEFT_KNEE_UPWARD_RECOVERY_V042040"),"firstFreeEnd-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm");
            Check.That(mode==Brake.Mode.Observe ? freeRow.StartsWith("2605|") : extend ? freeRow.StartsWith("2606|") : freeRow=="NA",
                "first actual ordinary solve or explicit censorship");
            var end=Field(RollingLine(report,"LEFT_LOADED_BRAKE_V042030"),"end-local");
            Check.That(end==(extend ? "Release|2606" : mode==Brake.Mode.Observe ? "AnkleGate|2605" : "Stop|2605"),"whole loaded window");
        }

        private static void ReserveControls()
        {
            var targets=Fixture("LeftLoaded204").Where(r=>r[0]=="S" && r[1]!="B204").GroupBy(r=>r[1]).ToArray();
            Check.That(targets.Length==14,"all joined targets in the three completed native runs");
            foreach (var t in targets)
            {
                var a=new Audit(physical:Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:Brake.Mode.Apply);
                var pair=new Pair();var f=Clock.Sample(local:int.Parse(t.First()[2].Split('|')[0]),dt:.0166666679f);
                foreach (var row in t)
                {
                    var gaps=row[4].Split('|');a.Pre(Row(f));var c=Command(f);
                    Check.That(a.DecidePhysical(c,Brake.Mode.Apply,pair,Brake.Mode.Apply,Brake.Mode.Apply)==Brake.Issue.None,"no normal-window intervention");
                    var solve=Solve(f,F(gaps[0]),F(gaps[1]));solve.GroundY=F(row[6]);
                    f=Clock.Next(f,f.Step.Dt);a.Settle(f,c.Lower,f.Floor,true,solve,default);
                }
                Check.That(pair.Published==0 && a.Warnings==0,"short support control");
            }
            var data=Fixture("LeftLoaded202").Concat(Fixture("LeftLoadedFeedback203")).ToArray();
            foreach (string run in new[]{"A01","B01","B1"})
            {
                var p=data.Where(r=>r[0]=="P" && r[1]==run).OrderBy(r=>int.Parse(r[2].Split('|')[2])).ToArray();
                var e=data.Where(r=>r[0]=="E" && r[1]==run).ToArray();
                var normal=FeedbackEndpoint(p,e,run=="B1",2);
                var candidate=FeedbackEndpoint(p,e,run=="B1",2,checkReserve:true);
                Check.Near((candidate-normal).magnitude,0f,.0001f,"early extra exceeds available speed; fallback at recorded gate "+run);
            }
        }

        private static void ReserveExit()
        {
            var recorded=Fixture("LeftLoaded204").Where(r=>r[0]=="P").ToArray();
            foreach (string cause in new[]{"cool","ground","noPeer","skippedSecond","release","otherOwner","staleArm","publish","evidence"})
            {
                var (a,f)=PhysicalEdge(Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:Brake.Mode.Apply);
                int first=f.Local;
                var owner=new Pair();
                var c=RecordedCommand(f,recorded[0]);
                Check.That(a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,Brake.Mode.Apply)==Brake.Issue.Applied,"common origin");
                f=SettleLimit(a,f,c,25f,26.3f);
                a.Pre(Row(f)); c=RecordedCommand(f,recorded[1]);
                Check.That(a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,Brake.Mode.Apply)==Brake.Issue.Applied &&
                    owner.Net.y<0f,"single selected early reserve");
                f=SettleLimit(a,f,c,26.3f,27.5f);
                a.Pre(Row(f));c=RecordedCommand(f,recorded[2]);c.Concurrent=cause=="skippedSecond";
                var second=a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,Brake.Mode.Apply);
                Check.That(second==(c.Concurrent ? Brake.Issue.Rejected : Brake.Issue.Applied),"second still needs a fresh command");
                float after=cause=="cool" ? 27.55f : 28.6f;
                f=SettleLimit(a,f,c,27.5f,after,peer:cause!="noPeer",ground:cause=="ground" ? 0f : 5.7f);
                var row=Row(f);row.Formal=cause!="release";a.Pre(row);c=RecordedCommand(f,recorded[3]);
                if (cause=="otherOwner") owner.Fault="owner";
                if (cause=="publish") owner.Fault="publish";
                int calls=owner.LowerCalls;
                var live=cause=="staleArm" ? Brake.Mode.Observe : Brake.Mode.Apply;
                var issue=a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,live);
                if (cause is "evidence" or "publish")
                {
                    var expected=cause=="evidence" ? Brake.Issue.EvidenceFault : Brake.Issue.PublishFault;
                    if (cause=="evidence")
                    {
                        Check.That(issue==Brake.Issue.Applied,"actual hold before evidence fault");
                        issue=a.FailPhysicalEvidence();
                    }
                    Check.That(issue==expected && a.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,live)==expected &&
                        owner.LowerCalls==calls+1,"partial/evidence fault latches, no retry");
                    var summary=RollingLine(Finished(a),"LEFT_KNEE_RESERVE_SUMMARY_V042050");
                    Check.That(Field(summary,"lower-upper-publish-evidenceFault")==(cause=="evidence" ? "0|0|0|1" : "0|0|1|0"),"fault is attributed to the new control");
                }
                else
                {
                    Check.That(owner.LowerCalls==calls && issue is not Brake.Issue.Applied,"no third write "+cause);
                    if (cause!="release")
                        f=SettleLimit(a,f,c,after,28.7f);
                    var recovery=Field(RollingLine(Finished(a),"LEFT_KNEE_UPWARD_RECOVERY_V042040"),
                        "firstFreeEnd-ankle-knee-hipMm-leftGroundNs-rightMask-ankleMm");
                    Check.That(cause=="release" ? recovery=="NA" : recovery.StartsWith((first+(cause=="skippedSecond" ? 3 : 4))+"|"),
                        "release, denied hold or earlier free solve retained "+cause);
                }
            }
        }

        private static void ReserveBounds()
        {
            var p=Fixture("LeftLoaded204").Where(r=>r[0]=="P").ToArray();
            var f=Clock.Sample(dt:.0166666679f);var c=RecordedCommand(f,p[1]);
            var before=Vec(p[0][3]);var after=Vec(p[1][3]);
            var baseline=Brake.ChooseUpwardLimit(c,before,after);
            var t=Brake.ChooseReserve(c,before,after,f.Step.Dt,baseline,true,out float rate,out _);
            Check.That(t.State==Brake.Status.Feasible && t.DownA<=t.VelocityLimit,"early reserve within the known-command speed bound");
            bool smallerFails=false;
            for (int h=1;h<=4;h++)
            {
                float dt=f.Step.Dt;
                float travel=0f,v=dt;
                for (int i=0;i<h;i++) { v*=MathF.Max(0f,1f-c.LowerDrag*dt);travel+=v*dt; }
                var baselineAnkle=after.normalized*(after.magnitude+rate*(dt*h));
                Check.That((baselineAnkle-c.Normal*(travel*t.ExtraNormalA)).magnitude<=Brake.BufferedTarget+.00000001f,"four forecast endpoints");
                smallerFails|=(baselineAnkle-c.Normal*(travel*(t.ExtraNormalA-.001f))).magnitude>Brake.BufferedTarget;
            }
            Check.That(smallerFails,"a smaller additional pulse leaves the admissible interval");
            Check.That(Brake.ChooseReserve(c,before,after,2f*f.Step.Dt,baseline,true,out _,out _).ExtraNormalA<t.ExtraNormalA,"rate normalized to previous dt");
            Check.That(Brake.ChooseReserve(c,after*.99999f,after,f.Step.Dt,baseline,false,out _,out _).State==Brake.Status.WithinReserve,"cooling needs no third amendment");
            Check.That(Brake.ChooseReserve(c,before,after,float.NaN,baseline,true,out _,out _).State==Brake.Status.Clock,"invalid clock");
            var tilted=c;tilted.Normal=new Vector3(.06f,.997f,.03f).normalized;
            CommandNet(ref tilted,tilted.Raw);
            var tiltedBase=Brake.ChooseUpwardLimit(tilted,before,after);
            var tiltedTrial=Brake.ChooseReserve(tilted,before,after,f.Step.Dt,tiltedBase,true,out _,out _);
            var tiltedOwner=new Pair();
            Check.That(Brake.Submit(Brake.Mode.Apply,Brake.Mode.Apply,tilted,tiltedTrial,tiltedOwner)==Brake.Issue.Applied &&
                Vector3.Cross(tiltedOwner.Lower,tilted.Normal).magnitude<.00001f &&
                (tiltedOwner.Upper+tiltedOwner.Lower*tilted.Mass).magnitude<.00001f,"inclined normal preserves tangent and paired force");
            foreach (string fault in new[]{"lower","upper","publish"})
            {
                var owner=new Pair {Fault=fault};
                Check.That(Brake.Failed(Brake.Submit(Brake.Mode.Apply,Brake.Mode.Apply,c,t,owner)) && owner.LowerCalls==1,"partial reserve pair "+fault);
            }
        }
    }
}
