using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleAudit;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static partial class LeftLoadedBrakeContracts
    {
        private const string RefTag="LEFT_LOADED_REFERENCE_V042020", RefStep="LEFT_LOADED_REFERENCE_STEP_V042020",
            RefSummary="LEFT_LOADED_REFERENCE_SUMMARY_V042020";

        private static void ReferenceTests()
        {
            Check.Run("202 earlier left warning on both real 200 gates, original negative controls and missing endpoints", EarlierHistorical);
            Check.Run("202 repeatable eight-solve left references across six recorded moving segments in all three 201 runs", EightHistorical);
            Check.Run("202 steady and idle reference triggers, signed ground history, H3 joints and peer identity", ReferenceEndpoints);
            Check.Run("202 reference stops, restarts, missing and zero solves, same-class continuation and bounded retries", ReferenceBoundaries);
            Check.Run("202 reference acquisition and overlapping warning horizons allocate no managed memory per step", ReferenceAllocations);
        }

        private static void EarlierHistorical()
        {
            foreach (var group in Fixture("LeftLoaded200").Where(x=>x[0]=="S").GroupBy(x=>x[1]))
            {
                var reports=new List<string>();var a=new Audit(rolling:true,reference:true);int prev=0;
                foreach (var z in group)
                {
                    var at=z[3].Split('|').Select(int.Parse).ToArray();
                    if (prev!=0 && prev!=at[0]) {reports.Add(Finished(a));a=new Audit(rolling:true,reference:true);}
                    float dt=F(z[4])*.001f;
                    var f=Clock.Sample(local:at[0],shared:at[0],source:at[0],dt:dt);
                    var end=Clock.Sample(local:at[1],shared:at[1],source:at[1],dt:dt);
                    var g=z[5].Split('|');var solve=Solve(f,F(g[0]),F(g[1]));solve.GroundY=F(z[7]);
                    a.Pre(Row(f));a.Settle(end,-13,end.Floor,true,solve,default);
                    if (F(g[1])>=30f) a.Gate(end,-13);
                    prev=at[1];
                }
                reports.Add(Finished(a));var all=string.Join("\n",reports);
                var leads=all.Split('\n').Where(x=>x.StartsWith(RefTag+"/") && x.Contains("/kind=ThreeStepLead/")).ToArray();
                bool a1=group.Key=="A1";
                if (!a1 && group.Key!="A2") {Check.That(leads.Length==0,"negative control "+group.Key);continue;}
                int n=a1 ? 3277 : 2567;
                Check.That(leads.Length==1 && Field(leads[0],"epoch-shared-local-source-root-lower-foot-floor").Split('|')[2]==n.ToString(),
                    "one PRE earlier than published two-solve screen");
                Check.Near(F(Field(leads[0],"forecast3Mm")),a1 ? 30.78136f : 32.18718f,.0001f,"time-normalized current-source prediction");
                Check.That(Field(leads[0],"closure-solves")== (a1 ? "Clear3|3" : "Gate3|3") &&
                    Field(leads[0],"two-three")=="Missing|Missing","no archived command at the earlier origin");
                var h3=RollingLine(all,RefStep,"origin-h="+n+"|3/");
                var actual=Field(h3,"actualAnkle-knee-hipMm").Split('|');
                Check.Near(F(actual[0]),a1 ? 29.71763f : 32.50436f,.0001f,"measured ankle in third successor");
                Check.That(actual[1]=="NA" && actual[2]=="NA" && Field(h3,"conditionalThreeAnkle-knee-hipMm")=="NA|NA|NA","no invented native joints, impulse or candidate");
            }
        }

        private static void EightHistorical()
        {
            int groups=0;
            foreach (var segment in Fixture("LeftReference201").GroupBy(z=>(z[1],z[2])))
            {
                var rows=segment.ToArray();Check.That(rows.Length==8,"eight measured, contiguous solves");groups++;
                var a=new Audit(reference:true);
                foreach (var p in rows)
                {
                    int n=int.Parse(p[3]);float dt=F(p[5])*.001f;
                    var f=Clock.Sample(local:n,shared:n,source:n,dt:dt);
                    var next=Clock.Sample(local:n+1,shared:n+1,source:n+1,dt:dt);
                    var r=Row(f);r.Motion=p[6];
                    var g=p[7].Split('|');var s=Solve(f,F(g[0]),F(g[1]));s.GroundY=F(p[8]);
                    a.Pre(r);a.Settle(next,-13,next.Floor,true,s,default);
                    if (n==int.Parse(rows[^1][3])) a.Pre(Row(next));
                }
                var report=Finished(a);var origin=RollingLine(report,RefTag,"/kind=MotionControl/");
                var prior=Field(origin,"historyFirstPre-fiveSignedGroundNs").Split('|');
                Check.That(prior[0]==rows[0][3],"recorded five solve origin");
                for (int j=0;j<5;j++) Check.Near(F(prior[j+1]),F(rows[j][8]),.00001f,"five signed native impulses in order");
                for (int h=1;h<=3;h++)
                {
                    var endpoint=RollingLine(report,RefStep,"origin-h="+rows[5][3]+"|"+h+"/");
                    Check.Near(F(Field(endpoint,"actualAnkle-knee-hipMm").Split('|')[0]),F(rows[4+h][7].Split('|')[1]),.00005f,"native right boundary of left loaded interval");
                    Check.That(Field(endpoint,"nativeEvidence")=="Missing" && Field(endpoint,"rightMask-visited-groundY_Ns")=="NA|False|NA","unprinted native peer is unknown");
                }
                Check.That(Field(RollingLine(report,RefSummary),"MotionControl-starts-three-grounded-matched")=="1|1|1|0","measured eight positive solves and no complete archived joint/peer record");
            }
            Check.That(groups==6,"each qualifying printed 201 window reproduced");
        }

        private static string ReferenceStream(string mutation,int length=18,int warm=0)
        {
            var a=new Audit(rolling:true,reference:true);var f=Clock.Sample(local:100,shared:200,source:150,dt:1f/60f);
            long startBytes=0;
            for (int j=0;j<length;j++)
            {
                if (j==warm && warm!=0) startBytes=GC.GetAllocatedBytesForCurrentThread();
                var r=Row(f);r.Motion=mutation=="idle" || mutation=="both" && j<9 || mutation=="class" && j<6 ? "IDLE" : "STEADY";
                if (mutation=="restart" && j==3) r.Ordinary=true;
                if (mutation=="release" && j==3) {r.Full=r.Formal=false;}
                a.Pre(r);
                var c=Command(f);a.Context(c);
                var next=Clock.Next(f,(j%2==0 ? .014f : .021f));var s=Solve(f,4f,4f);
                s.GroundY=mutation.StartsWith("positiveTravel",StringComparison.Ordinal) ? 5.7f : j%2==0 ? 4f+j*.001f : -3f-j*.001f;
                if (mutation=="zero" && j==3 || mutation=="lateZero" && j==7) s.GroundY=0f;
                if (mutation=="unread" && j==3) s.ReadImpulse=false;
                if (mutation=="cut" && j==2) s.To++;
                var points=new Audit.Points { Known=mutation!="noJoints" && mutation!="positiveTravelMissingJoints" && !(mutation=="joints" && j==7), Knee=Vector3.up*.004f,Hip=Vector3.up*.003f };
                if (mutation=="positiveTravelHipGate") points.Hip=Vector3.up*.031f;
                a.Settle(next,-13,next.Floor,true,s,points);
                if (mutation=="gate" && j==7) a.Gate(next,-13);
                if (mutation!="noPeer" && !(mutation=="peer" && j==7)) RightPeer(a,next,c,0f);
                if (j==length-1) a.Pre(Row(next));
                f=next;
            }
            if (warm!=0) Check.That(GC.GetAllocatedBytesForCurrentThread()==startBytes,"reference fixed-step steady state");
            return Finished(a);
        }

        private static void ReferenceEndpoints()
        {
            foreach (string k in new[]{"steady","idle","both"})
            {
                var text=ReferenceStream(k);var summary=RollingLine(text,RefSummary);
                foreach (var name in new[]{"IdleControl","MotionControl"})
                {
                    bool sampled=k=="both" || name==(k=="idle" ? "IdleControl" : "MotionControl");
                    Check.That(Field(summary,name+"-starts-three-grounded-matched")==(sampled ? "1|1|1|1" : "0|0|0|0"),"one actual comparator per source class "+name);
                    if (!sampled) continue;
                    var origin=RollingLine(text,RefTag,"/kind="+name+"/");
                    int n=int.Parse(Field(origin,"epoch-shared-local-source-root-lower-foot-floor").Split('|')[2]);
                    Check.That(Field(origin,"two-three")=="ReferenceOnly|ReferenceOnly","quiet controls are acquisition only");
                    for (int h=1;h<=3;h++)
                    {
                        var row=RollingLine(text,RefStep,"origin-h="+n+"|"+h+"/");
                        Check.That(Field(row,"nativeEvidence")=="Matched" && Field(row,"conditionalThreeAnkle-knee-hipMm")=="NA|NA|NA","real complete comparator with zero credited candidate");
                        var xyz=Field(row,"actualAnkle-knee-hipMm").Split('|');Check.Near(F(xyz[2]),3f,.00001f,"native H3 hip");
                    }
                }
            }
        }
        private static void ReferenceBoundaries()
        {
            foreach (var k in new[]{"zero","unread","cut","restart","release","class","joints","peer","lateZero","gate"})
            {
                var text=ReferenceStream(k,8);var summary=RollingLine(text,RefSummary);
                var count=Field(summary,"MotionControl-starts-three-grounded-matched");
                string expect=k is "peer" or "joints" ? "1|1|1|0" : k=="lateZero" ? "1|1|0|0" : k=="gate" ? "1|1|1|1" :
                    k is "restart" or "cut" ? "1|0|0|0" : "0|0|0|0";
                // The fifth renewed solve can arm a window at the final PRE, even if the run ends there.
                Check.That(count==expect,"missing/cut reference "+k+" got "+count);
                if(k=="gate")Check.That(Field(summary,"earlyGateLeadMasks0to7")=="1|0|0|0|0|0|0|0","control is not counted as a warning");
            }
            var noPeer=RollingLine(ReferenceStream("noPeer",90),RefSummary);
            Check.That(Field(noPeer,"MotionControl-starts-three-grounded-matched")=="8|8|8|0","fixed bound even if peer endpoint is always unavailable");
        }
        private static void ReferenceAllocations()
        {
            ReferenceStream("noJoints",100,70);
            ReferenceStream("steady",1800,50);
        }
    }
}
