using System;
using System.Linq;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string CarryStep="LEFT_LEAD_CARRY_STEP_V042120/", CarryWindow="LEFT_LEAD_CARRY_WINDOW_V042120/",
            CarrySummary="LEFT_LEAD_CARRY_SUMMARY_V042120/";

        private static void CarryReturnTests()
        {
            Check.Run("212 measured 211B and 210B1 reproduce physical pairs and independently replay both knee policies", CarryArchive);
            Check.Run("212 B4 rejects full extra speed demand, B2 ends before carry, A never runs the B comparison", CarryRefusals);
            Check.Run("212 ordinary return has measured coverage, growth, rebound and censored tails", CarryRecovery);
            Check.Run("212 subthreshold forecasts, reversal, tilted normals, actual dt and return refusal", CarryBudget);
            Check.Run("212 incomplete commands, peer ordering and compact STOP preserve both branches", CarryIntegrity);
            Check.Run("212 normal 211B near 5842 reaches natural release without starting either early replay", CarryNormal);
        }

        private static Brake.Context CarryCommand(Frame f,string[] s)
        {
            var c=Command(f);
            c.Raw=Vec(s[8]); c.Issued=Vec(s[9]); c.Cap=F(s[10]); c.Normal=Vec(s[11]); c.LowerV=Vec(s[12]);
            c.KnownImpulse=Vec(s[13]); c.KneeImpulse=Vec(s[14]); c.UpperImpulse=Vec(s[15]);
            c.Knee=Vec(s[16]); c.KneeV=Vec(s[17]); c.Hip=Vec(s[18]); c.HipV=Vec(s[19]);
            c.Mass=F(s[20]); c.UpperMass=F(s[21]); c.LowerDrag=F(s[22]); c.UpperDrag=F(s[23]);
            return c;
        }

        private static void ArchivePeer(Audit audit,Frame next,in Brake.Context c,float gapMm)
        {
            var peer=next;
            peer.Body=c.Right.Foot.Body; peer.Local=c.RightLocal+1; peer.Continuity=c.Right.Foot.SourceContinuity;
            var s=Solve(peer,0f,gapMm);
            s.From=c.RightLocal; s.To=peer.Local; s.ReadImpulse=false;
            audit.PeerSettled(peer,true,s);
        }

        // Use the public PRE, owner, context and settle routes. Before the first printed command
        // only the five measured radii/impulses are needed for admission. The reader never
        // substitutes a missing command inside a historical replay. Optional tails are synthetic.
        private static string RecordedCarry(string run,string variation="",int tailCount=0,bool peerFirst=true)
        {
            var rows=Fixture("CarryReturn211").Where(x=>x[1]==run).ToArray();
            var commands=rows.Where(x=>x[0]=="S").ToArray();
            var first=commands[0];
            int origin=int.Parse(first[2]);
            var f=Clock.Sample(local:origin-5,shared:origin+20,source:int.Parse(first[4])-5,dt:F(rows[0][3])*.001f);
            var mode=variation=="armA" ? Brake.Mode.Observe : Brake.Mode.Apply;
            var audit=new Audit(physical:Brake.Mode.Apply,upwardLimit:Brake.Mode.Apply,reserve:mode,leadCohort:true);
            var owner=new Pair();
            foreach (var p in rows.Where(x=>x[0]=="P"))
            {
                var pre=Row(f); pre.Motion=p[4]; audit.Pre(pre);
                var next=Clock.Next(f,F(p[3])*.001f); var s=Solve(f,F(p[5]),F(p[6])); s.GroundY=F(p[7]);
                if (next.Local==origin) s.After=Vec(first[7]);
                audit.Settle(next,pre.Lower,pre.Authorized,true,s,default); f=next;
            }
            bool synthetic=variation is "tail" or "rebound" or "lateGate" or "release" or "riskGone" or "returnRefused" or "tailHole";
            var previousEnd=Vec(first[7]);
            for (int h=0;h<commands.Length+tailCount;h++)
            {
                var x=commands[Math.Min(h,commands.Length-1)];
                if (h<commands.Length)
                {
                    Check.That(f.Local==int.Parse(x[2]) && f.Source.Sequence==int.Parse(x[4]),"clock advances through captured PRE");
                    f.Age=F(x[6])*.001f;
                }
                var pre=Row(f); pre.Motion=x[5]; audit.Pre(pre);
                var c=CarryCommand(f,x);
                if (variation=="returnRefused" && h==4) c.LowerV=Vector3.zero;
                if (variation=="tailHole" && h==6) c.Concurrent=true;
                var issue=audit.DecidePhysical(c,Brake.Mode.Apply,owner,Brake.Mode.Apply,mode);
                if (!synthetic && mode==Brake.Mode.Apply)
                {
                    var net=issue==Brake.Issue.Applied ? owner.Net : c.Issued;
                    Check.That((net-Vec(x[29])).magnitude<.0002f,"native owner reproduces captured final pair "+run+" "+f.Local);
                }
                c.OnPhysicalTrajectory=audit.PhysicalTrajectory;
                audit.Context(c);
                var next=Clock.Next(f,F(x[3])*.001f);
                var solve=Solve(f,0,0); solve.Before=previousEnd; solve.After=Vec(x[24]); solve.GroundY=F(x[27]);
                if (variation=="riskGone" && h==3) solve.After=Vector3.up*.027f;
                if (synthetic && h>=4)
                    solve.After=Vector3.up*(h==4 ? .0295f : variation=="rebound" ? .0298f : .0295f-.002f*(h-4));
                if (variation=="lateGate" && h==5) solve.After=Vector3.up*.036f;
                var points=new Audit.Points { Known=true, Knee=Vec(x[25]), Hip=Vec(x[26]) };
                if (peerFirst) ArchivePeer(audit,next,c,F(x[28]));
                audit.Settle(next,c.Lower,next.Floor,true,solve,points);
                if ((!synthetic && h==commands.Length-1) || (variation=="lateGate" && h==5)) audit.Gate(next,c.Lower);
                if (!peerFirst) ArchivePeer(audit,next,c,F(x[28]));
                previousEnd=solve.After; f=next;
            }
            if (variation=="release") { var released=Row(f); released.Formal=false; audit.Pre(released); }
            audit.Seal();
            int checks=owner.Checks, writes=owner.Published;
            var report=SeqReport(audit);
            Check.That(report==SeqReport(audit) && owner.Checks==checks && owner.Published==writes,"report replay cannot touch an owner");
            return report;
        }

        private static void CarryArchive()
        {
            foreach (var (run,native,reference,newEnd,origin) in new[]{
                ("211B",32.38733f,31.88586f,29.49790f,2909),("210B1",32.39383f,31.9383f,29.5345f,2640)})
            {
                var s=RecordedCarry(run);
                var w=SeqRows(s,CarryWindow).Single(); var steps=SeqRows(s,CarryStep);
                var gaps=SeqField(w,"endMm-native-211-212").Split('|').Select(F).ToArray();
                Check.Near(gaps[0],native,.0003f,"measured native ankle");
                Check.Near(gaps[1],reference,.0005f,"old sequence");
                Check.Near(gaps[2],newEnd,.0005f,"independent double-precision 212 replay");
                Check.That(SeqField(w,"extraPre-suppressedPre")==(origin+3)+"|"+(origin+4) && SeqField(w,"gateResult")=="ConditionallyWithin" &&
                    SeqField(w,"ordinaryCoverage")=="NoOrdinaryEndpoint" && SeqField(w,"ordinaryPeak-lastMm")=="NA|NA","physical gate censors subsequent recovery");
                Check.That(steps.Length==2 && SeqField(steps[0],"action")=="ExtraBrake" && SeqField(steps[1],"action")=="SuppressReturn","each change lasts one solve");
                Check.That(SeqField(SeqRows(s,SeqWindow).Single(),"gateResult")=="OverLimit","independent reference branch");
                if (run=="211B")
                {
                    var budget=SeqField(steps[0],"extra-totalRequired-speedLimit").Split('|').Select(F).ToArray();
                    Check.Near(budget[0],2.3472f,.0003f,"extra at 2912");
                    Check.Near(budget[2],7.15325f,.0003f,"no-reversal ceiling");
                    var joints=SeqField(steps[1],"endKnee-hip-nativeRightAnkleMm").Split('|').Select(F).ToArray();
                    Check.Near(joints[0],11.29652f,.0004f,"paired knee");
                    Check.Near(joints[1],3.33738f,.0004f,"paired hip");
                    Check.Near(joints[2],2.15871f,.0002f,"unloaded right ankle endpoint");
                }
            }
        }

        private static void CarryRefusals()
        {
            var s=RecordedCarry("210B4"); var steps=SeqRows(s,CarryStep);
            var a=SeqField(steps[0],"extra-totalRequired-speedLimit").Split('|').Select(F).ToArray();
            Check.That(SeqField(steps[0],"decision")=="SpeedLimit" && a[1]>a[2] && SeqField(steps[0],"action")=="CarryCancellation" &&
                SeqField(steps[1],"action")=="Ordinary","no clipping, no extension after refusal");
            var w=SeqRows(s,CarryWindow).Single();
            var gaps=SeqField(w,"endMm-native-211-212").Split('|').Select(F).ToArray();
            Check.Near(gaps[2],32.43127f,.0005f,"B4 remains over limit");
            Check.That(gaps[1]==gaps[2] && SeqField(w,"ordinaryCoverage")=="NoExtra","reference fallback");
            var shortRun=RecordedCarry("210B2");
            Check.That(SeqRows(shortRun,CarryStep).Length==0 && SeqField(SeqRows(shortRun,CarrySummary).Single(),"carryChecked-extraApplied-returnSuppressed")=="0|0|0",
                "gate before fork cannot credit a new amendment");
            Check.That(SeqRows(RecordedCarry("211B","armA"),CarrySummary).Length==0,"policy disabled for A");
        }

        private static void CarryRecovery()
        {
            var zero=SeqRows(RecordedCarry("211B","release"),CarryWindow).Single();
            Check.That(SeqField(zero,"closure")=="Release" && SeqField(zero,"ordinaryCoverage")=="NoOrdinaryEndpoint","release truncates both tails");
            var partial=SeqRows(RecordedCarry("211B","tail",1),CarryWindow).Single();
            var full=SeqRows(RecordedCarry("211B","tail",3),CarryWindow).Single();
            Check.That(SeqField(partial,"ordinaryCoverage")=="Partial" && SeqField(full,"ordinaryCoverage")=="ThreeOrMore" &&
                SeqField(full,"ordinaryCount-firstPre-firstPositivePre-firstGrowingEnd").StartsWith("3|2914|"),"one and three actual free endpoints");
            var reboundReport=RecordedCarry("211B","rebound",3);
            var tail=SeqRows(reboundReport,CarryStep);
            var rebound=SeqRows(reboundReport,CarryWindow).Single();
            int growing=int.Parse(SeqField(rebound,"ordinaryCount-firstPre-firstPositivePre-firstGrowingEnd").Split('|')[3]);
            Check.That(growing>0 && tail.Skip(2).All(x=>SeqField(x,"action")=="Ordinary"),"subsequent outward motion visible without further suppression");
            var hole=SeqRows(RecordedCarry("211B","tailHole",3),CarryWindow).Single();
            Check.That(SeqField(hole,"cut")=="NativeConcurrent" && SeqField(hole,"ordinaryCoverage")=="Partial","missing later evidence stays censored");
            var later=SeqRows(RecordedCarry("211B","lateGate",1),CarryWindow).Single();
            Check.That(SeqField(later,"gateResult")=="OverLimit" && SeqField(later,"firstOver")=="2915" &&
                SeqField(later,"firstOverJoint")=="Ankle" && SeqField(later,"ordinaryCoverage")=="Partial","a delayed gate during the first ordinary solve is still counted");
        }

        private static void CarryBudget()
        {
            var within=SeqRows(RecordedCarry("211B","riskGone"),CarryStep).Last();
            Check.That(SeqField(within,"action")=="Ordinary" && SeqField(within,"decision")=="AnkleNotSeparating","no forced timer after falling gap");
            var refused=SeqRows(RecordedCarry("211B","returnRefused"),CarryStep).Last();
            Check.That(SeqField(refused,"action")=="Ordinary" && SeqField(refused,"decision")=="SpeedLimit","return suppression honors its own fresh speed check");
            var c=Command(Clock.Sample(dt:.012f)); c.LowerV=Vector3.up*2f; c.Normal=new Vector3(.12f,.99f,0).normalized;
            CommandNet(ref c,c.Normal*2f);
            var before=c.Normal*.025f; var after=c.Normal*.026f;
            var limit=Brake.ChooseUpwardLimit(c,before,after);
            var slow=Brake.ForecastReserve(c,before,after,.024f,limit,2,true,out _,out float low);
            var fast=Brake.ForecastReserve(c,before,after,.006f,limit,2,true,out _,out float high);
            Check.Near(low,.027f,.000001f,"previous solve duration for slope, next dt for horizon");
            Check.Near(high,.030f,.000001f,"mixed dt");
            Check.That(slow.State==Brake.Status.WithinReserve && fast.State==Brake.Status.Feasible &&
                (fast.Net-c.Issued+fast.DownA*c.Normal).magnitude<.0001f,"strict two-solve trigger and tilted 3D amendment");
        }

        private static void CarryIntegrity()
        {
            var left=RecordedCarry("211B"); var right=RecordedCarry("211B",peerFirst:false);
            foreach (var tag in new[]{CarryStep,CarryWindow,CarrySummary})
                Check.That(SeqRows(left,tag).SequenceEqual(SeqRows(right,tag)),"peer ordering "+tag);
            var missing=SeqRows(SequenceRun("noCommand").Report,CarryWindow).Single();
            Check.That(SeqField(missing,"cut")=="MissingCommand" && SeqField(missing,"endMm-native-211-212").EndsWith("|NA|NA") &&
                SeqField(missing,"gateResult")=="Incomplete","missing input is never replaced by a favorable endpoint");
        }

        private static void CarryNormal()
        {
            var rows=Fixture("CarryReturn211").Where(x=>x[0]=="N").ToArray();
            var audit=new Audit(reserve:Brake.Mode.Apply,leadCohort:true);
            var f=Clock.Sample(local:int.Parse(rows[0][2]),dt:F(rows[0][3])*.001f);
            foreach (var x in rows)
            {
                var pre=Row(f); pre.Motion=x[4]; audit.Pre(pre);
                var s=Solve(f,F(x[5]),F(x[6])); s.GroundY=F(x[7]);
                var next=Clock.Next(f,F(x[3])*.001f);
                audit.Settle(next,pre.Lower,pre.Authorized,true,s,default); f=next;
            }
            var released=Row(f); released.Formal=false; audit.Pre(released); audit.Seal();
            var report=SeqReport(audit);
            var near=SeqRows(report,"LEFT_LEAD_WINDOW_V042080/").Single(x=>SeqField(x,"group")=="Near");
            Check.That(rows.Length==15 && f.Local==5845 && SeqField(near,"bout-origin-source").Split('|')[1]=="5842" &&
                SeqRows(report,CarryStep).Length==0 && SeqRows(report,CarryWindow).Length==0,"normal exposure preserved");
            Check.Near(F(SeqField(near,"gap-two-threeMm").Split('|')[2]),29.3892f,.0005f,"native near forecast on normal run");
            Check.That(SeqField(SeqRows(report,CarrySummary).Single(),"carryChecked-extraApplied-returnSuppressed")=="0|0|0","near samples cannot arm the amendment");
        }
    }
}
