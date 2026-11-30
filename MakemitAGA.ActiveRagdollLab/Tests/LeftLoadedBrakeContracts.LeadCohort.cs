using System;
using System.Collections.Generic;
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
        private const string LeadWindow="LEFT_LEAD_WINDOW_V042080", LeadBook="LEFT_LEAD_COHORT_V042080",
            GateClock="LEFT_ANKLE_GATE_CLOCK_V042080";
        private static void LeadTests()
        {
            Check.Run("208 recorded 207 B/B1/B2 full moving bouts, held sources and real B2 command/successor replay", LeadReplay207);
            Check.Run("208 prospective near-boundary controls, horizon censoring, strict unloaded peer and existing pulse veto", LeadControls);
            Check.Run("208 clock classification requires joined solved PREs and preserves stale data after refresh", LeadClockBoundaries);
            Check.Run("208 five upward moving solves, detail retention and allocation-free active and quiet streaming", LeadCoverage);
        }

        private static void LeadReplay207()
        {
            var fixture=Fixture("LeftLead207").ToArray();
            var commands=fixture.Where(x=>x[0]=="P").ToDictionary(x=>int.Parse(x[2].Split('|')[2]));
            var endpoints=fixture.Where(x=>x[0]=="E").ToDictionary(x=>int.Parse(x[2].Split('|')[0]));
            var owners=fixture.Single(x=>x[0]=="I");
            var reports=new List<(string Name,string Report)>();
            foreach (var w in fixture.Where(x=>x[0]=="W"))
            {
                string name=w[1];
                var rows=fixture.Where(x=>x[0]=="S" && x[1]==name && x[2]==w[2]).ToArray();
                var clocks=fixture.Where(x=>x[0]=="T" && x[1]==name).ToDictionary(x=>int.Parse(x[2]));
                bool gate=w[6]=="ANKLE_GATE";
                // Unpublished clocks on successful controls are used for adjacency only.
                // No fabricated native command, peer or freshness evidence is credited there.
                Frame At(int local,float dt)
                {
                    var f=Clock.Sample(local:local,shared:local+(name=="B2" ? 2711 : name=="B1" ? 3066 : 0),source:local,dt:dt);
                    f.Age=float.NaN;
                    if (!gate) return f;
                    var t=clocks[local]; f.Step.SourceSequence=f.Source.Sequence=int.Parse(t[3]);
                    f.Age=F(t[4])*.001f; f.Source.Dt=F(t[5])*.001f;
                    f.Source.Time=t[6]=="NA" ? F(clocks[local-1][6])+f.Source.Dt : F(t[6]);
                    if (name=="B2") { f.Root=54660; f.Body=-12058; f.Floor=-16886; }
                    return f;
                }

                var audit=new Audit(leadCohort:true);
                var before=Vector3.up*(F(rows[0][7].Split('|')[0])*.001f);
                Frame end=default;
                foreach (var row in rows)
                {
                    int local=int.Parse(row[3]);float dt=F(row[6])*.001f;
                    var f=At(local,dt);end=At(local+1,dt);
                    int lower=name=="B2" ? -12036 : -13;
                    var pre=Row(f);pre.Lower=lower;pre.Motion=row[5]; audit.Pre(pre);
                    var solve=Solve(f,0f,F(row[7].Split('|')[1]));solve.Before=before;solve.GroundY=F(row[8]);
                    var points=new Audit.Points();
                    if (name=="B2" && commands.TryGetValue(local+1,out var nextCommand)) solve.After=Vec(nextCommand[3]);
                    if (name=="B2" && commands.TryGetValue(local,out var command))
                    {
                        var c=RecordedCommand(f,command);
                        var upper=owners[3].Split('|');var hip=owners[4].Split('|');var endpoint=endpoints[local];
                        c.Lower=lower;c.Upper=c.Hips.Left=int.Parse(upper[0]);c.Hips.Parent=int.Parse(upper[1]);c.Hips.Right=int.Parse(upper[2]);
                        c.RightLocal=c.Right.Foot.Local=local;c.Right.Foot.Body=int.Parse(owners[2].Split('|')[1]);
                        c.Hips.LeftRatio=F(hip[4]);c.Hips.RightRatio=F(hip[5]);
                        var force=endpoint[7].Split('|');c.Hips.LeftN=F(force[2]);c.Hips.RightN=F(force[3]);
                        audit.Context(c);
                        var xyz=endpoint[3].Split('|').Select(Vec).ToArray();
                        solve.After=xyz[0];points=new Audit.Points { Known=true, Knee=xyz[1], Hip=xyz[2] };
                        var peer=end;peer.Body=c.Right.Foot.Body;peer.Local=c.RightLocal+1;peer.Continuity=c.Right.Foot.SourceContinuity;
                        var right=Solve(f,0f,F(endpoint[4]));right.ReadImpulse=false;audit.PeerSettled(peer,true,right);
                    }
                    var settled=end;settled.Age=0f; // Production settled geometry has no age receipt.
                    audit.Settle(settled,lower,end.Floor,true,solve,points);before=solve.After;
                    if (solve.After.magnitude>=Brake.Gate) audit.Gate(end,lower);
                }
                if (!gate) {var release=Row(end);release.Formal=false;audit.Pre(release);}
                reports.Add((name,Finished(audit)));
            }
            var normal=reports.Where(x=>x.Name=="B").Select(x=>x.Report).ToArray();
            Check.That(normal.Length==10 && normal.Count(x=>x.Contains("/group=Ordinary/"))==7 &&
                normal.All(x=>!x.Contains("/group=Early/") && !x.Contains("/group=Near/")),"all fully printed B moving segments");
            Check.That(normal.Count(x=>Field(RollingLine(x,LeadBook),"Release-boutsWithoutEarly-withEarly")=="1|0")==7,
                "eligible baseline groups end in native release");
            var b1=reports.Single(x=>x.Name=="B1" && x.Report.Contains(GateClock)).Report;
            var clock=RollingLine(b1,GateClock);
            Check.That(Field(clock,"prior")=="StaleInput" && !b1.Contains("/group=Early/") &&
                Field(RollingLine(b1,LeadBook),"warnedBeforeFive")=="1","B1 live two-step warning predates five-solve authority");
            Check.That(Field(clock,"pre1").StartsWith("4875|6867|153.") && Field(clock,"gate").StartsWith("4876|6868|10.") &&
                Field(clock,"externalCause")=="UNDETERMINED","B1 age is already stale before the refreshed gate");
            var b2=reports.Single(x=>x.Name=="B2").Report; var lead=RollingLine(b2,LeadWindow,"/group=Early/");
            Check.That(Field(lead,"bout-origin-source")=="1|2642|5153" && Field(lead,"end-solves")=="Gate2|2" &&
                Field(RollingLine(b2,GateClock),"prior")=="WithinAgeLimit3","B2 prospective ordinary-clock origin and gate");
            Check.Near(F(Field(lead,"ageMs")),5.59997559f,.00005f,"origin age from native PRE, distinct from settled geometry");
            Check.Near(F(Field(lead,"downA")),4.84421682f,.00008f,"B2 measured commands select the buffered deceleration");
            foreach (int h in new[]{1,2})
            {
                var calculated=Field(lead,"shadowH"+h+"Mm").Split('|').Select(F).ToArray();
                var old=endpoints[2641+h][5].Split('|').Select(F).ToArray();
                for (int j=0;j<3;j++) Check.Near(calculated[j],old[j],.00012f,"native-conditioned ankle, knee, hip");
            }
            Check.That(Field(lead,"matchedMask-withinMask")=="3|3" && Field(lead,"shadowH3Mm")=="NA" &&
                Field(lead,"nativeAnkleH1-H2-H3mm").EndsWith("|NA") &&
                Field(RollingLine(b2,LeadBook),"earlyMatchedWithinThroughGateH1-H2-H3")=="0|1|0" && Field(RollingLine(b2,LeadBook),"Gate-boutsWithoutEarly-withEarly")=="0|1",
                "the real gate censors H3 and closes the same bout");
        }

        private static string LeadExample(string mutation)
        {
            // Forecast3 visits ordinary, [29,30) and >=30 before the two-solve warning.
            float[] gaps={0,2,4,8,12,15,18.5f,21.2f,24f,24.3f,24.5f,24.7f};
            var audit=new Audit(leadCohort:true);
            var f=Clock.Sample(dt:1f/60f);
            for (int i=0;i<gaps.Length-1;i++)
            {
                if (i==9 && mutation=="stop") break;
                var pre=Row(f);audit.Pre(pre);
                var c=Command(f);
                if (mutation=="peerActive") c.Right.Foot.Active=true;
                if (mutation=="existing") c.OnPhysicalTrajectory=true;
                if (mutation=="missing") c.Commands=false;
                audit.Context(c);
                var n=Clock.Next(f,1f/60f);
                var s=Solve(f,gaps[i],gaps[i+1]);
                audit.Settle(n,c.Lower,n.Floor,true,s,new Audit.Points { Known=true,Knee=Vector3.up*.002f,Hip=Vector3.up*.001f });
                if (mutation!="peerAbsent") RightPeer(audit,n,c,0f);
                f=n;
            }
            if (mutation!="stop") {var row=Row(f);row.Formal=false;audit.Pre(row);}
            return Finished(audit);
        }
        private static void LeadControls()
        {
            foreach (var m in new[]{"normal","stop","peerActive","existing","missing","peerAbsent"})
            {
                var report=LeadExample(m);var summary=RollingLine(report,LeadBook);
                var early=RollingLine(report,LeadWindow,"/group=Early/");
                Check.That(Field(early,"choice")==(m=="missing" ? "Missing" : "Feasible"),"same PRE uses existing bounded solver "+m);
                Check.That(Field(RollingLine(report,LeadWindow,"/group=Ordinary/"),"choice")=="NoTrigger" &&
                    Field(RollingLine(report,LeadWindow,"/group=Near/"),"choice")=="NoTrigger","prospective controls stay quiet");
                var counts=Field(summary,"Early-selected-gate-release-clear3-censored-feasibleUnloaded-matchedClear3-shadowWithin3").Split('|');
                Check.That(counts[0]=="1" && counts[5]==(m is "peerActive" or "existing" or "missing" ? "0" : "1"),"one eligible origin and veto "+m);
                Check.That(counts[7]==(m=="normal" ? "1" : "0"),"three independent native endpoints, peer and joint bounds required "+m);
                Check.That(Field(summary,m=="stop" ? "Stop-boutsWithoutEarly-withEarly" : "Release-boutsWithoutEarly-withEarly")=="0|1",
                    "bout outcome retained after horizon "+m);
            }
        }

        private static void LeadClockBoundaries()
        {
            foreach (string mode in new[]{"three","stale","partial","wrongLower","unknown","reset"})
            {
                var audit=new Audit(leadCohort:true);
                var f=Clock.Sample();
                for (int i=0;i<(mode=="partial" ? 2 : 3);i++)
                {
                    f.Age=mode=="stale" && i==0 ? .1001f : mode=="unknown" && i==0 ? float.NaN : .1f;
                    var row=Row(f);audit.Pre(row);var n=Clock.Next(f);
                    var s=Solve(f,10+i,i==2 ? 30 : 11+i);audit.Settle(n,-13,n.Floor,true,s,default);f=n;
                }
                if (mode=="reset") audit.Fault();
                audit.Gate(f,mode=="wrongLower" ? -99 : -13);audit.Gate(f,-13);
                var report=Finished(audit);string expected=mode=="stale" ? "StaleInput" : mode=="three" ? "WithinAgeLimit3" : "Incomplete";
                Check.That(Field(RollingLine(report,GateClock),"prior")==expected,"strict age, observed solve and owner identity "+mode);
                Check.That(Field(RollingLine(report,GateClock),"externalCause")=="UNDETERMINED","clock evidence has no authority");
            }
        }

        private static void LeadCoverage()
        {
            foreach (string mode in new[]{"steady","idle","negative","unread","gap"})
            {
                var audit=new Audit(leadCohort:true);var f=Clock.Sample();
                for (int i=0;i<5;i++)
                {
                    var pre=Row(f); if (mode=="idle" && i==2) pre.Motion="IDLE"; audit.Pre(pre);
                    var n=Clock.Next(f); var s=Solve(f,10+i,11+i);
                    if (mode=="negative" && i==2) s.GroundY=-1;
                    if (mode=="unread" && i==2) s.ReadImpulse=false;
                    audit.Settle(n,-13,n.Floor,mode!="gap" || i!=2,s,default);f=n;
                }
                var report=Finished(audit);
                Check.That(report.Contains(LeadWindow)==(mode=="steady"),"exactly five moving signed upward receipts "+mode);
            }
            var active=new Audit(leadCohort:true);var frame=Clock.Sample();
            void RunBout()
            {
                for (int i=0;i<10;i++)
                {
                    var row=Row(frame);active.Pre(row);
                    var c=Command(frame);active.Context(c);var n=Clock.Next(frame);
                    active.Settle(n,-13,n.Floor,true,Solve(frame,10,10),default);
                    RightPeer(active,n,c,0f);frame=n;
                }
                var release=Row(frame);release.Formal=false;active.Pre(release);
            }
            RunBout();long start=GC.GetAllocatedBytesForCurrentThread();
            for (int i=0;i<100;i++) RunBout();
            long bytes=GC.GetAllocatedBytesForCurrentThread()-start;
            Check.That(bytes==0,"208 intake and active rolling paths allocate zero managed bytes: "+bytes);
            var detailed=Finished(active);var totals=RollingLine(detailed,LeadBook);
            Check.That(Field(totals,"movingPositiveRuns-fiveSolved")=="101|101" && Field(totals,"boutsOmitted")=="69" &&
                Field(totals,"omitted-overflow")=="69|0" && Field(totals,"Release-boutsWithoutEarly-withEarly")=="101|0",
                "aggregate survives detail cap, terminal outcomes retain denominators");
        }
    }
}
