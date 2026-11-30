using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Clock = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightLandingPhaseAudit;

namespace ARL.Contracts
{
    internal static partial class RightLandingPhaseContracts
    {
        private const string Trace211="RIGHT_APPROACH_RISE_TRACE_V042110/", Step211="RIGHT_APPROACH_RISE_STEP_V042110/";
        private static Vector3 Triple(string s) { var v=s.Split('|').Select(F).ToArray();return new Vector3(v[0],v[1],v[2]); }
        private static void DivergenceTests()
        {
            Check.Run("211 210 B measured 4228-4230 divergence uses each genuine preceding command and exact height increments", ArchivedOnset);
            Check.Run("211 ordinary and first-miss notifications can precede or follow the same PRE without losing or borrowing the entry pose", DecisionPermutations);
            Check.Run("211 right divergence keeps onset before 5 mm and bounded tail, resets on stale samples, gaps and recovered bias", DivergenceBoundaries);
        }
        private static void ArchivedOnset()
        {
            var data=LeftLoadedBrakeContracts.Fixture("LeadSequence210").ToArray();
            var history=data.Single(x=>x[0]=="R");
            var d=data.Where(x=>x[0]=="D").Take(2).ToArray();
            var audit=new Audit(); var f=Right(4228,6945,6720);
            audit.Begin(4129,Left(f));audit.Release(4129,Left(f));
            var height=new Vector3(0f,0f,M(history[3]));
            var p=Pose(f);p.AnkleHeights=height;Observe(audit,f,p);
            foreach (var row in d)
            {
                audit.RecordIssued(f.Step,f.Source,f.Local,Triple(row[4]),Triple(row[5]));
                f=Clock.Next(f,M(row[2]));height+=Triple(row[3])*.001f;
                p=Pose(f);p.AnkleHeights=height;Observe(audit,f,p);
            }
            // End this test at the last consecutive archived pose. No interpolation over 4231.
            audit.Opportunity(f,false);
            var b=new StringBuilder();audit.AppendRise(b,4129,f,float.NaN);
            var rows=b.ToString().Split('\n').Where(x=>x.StartsWith(Step211)).ToArray();
            Check.That(rows.Length==2 && b.ToString().Contains("decision=Ordinary/coverage=ThroughHighEntry"),"two printed adjacent solves");
            for (int i=0;i<rows.Length;i++)
            {
                var dy=Field(rows[i],"dyMm").Split('|').TakeLast(3).Select(F).ToArray();
                var v=Triple(d[i][3]);Check.Near(dy[0],v.x,.00002f,"source");Check.Near(dy[1],v.y,.00002f,"shin");Check.Near(dy[2],v.z,.00002f,"shoe");
                var commands=Triple(Field(rows[i],"ankle-knee-hipTransportAy"));
                Check.That(commands==Triple(d[i][4]) && Field(rows[i],"precedingCommand")==(4228+i).ToString() &&
                    Field(rows[i],"ankleSpring-damper-parent-limit-otherAy")=="NA","missing archived decomposition remains unknown");
            }
            Check.Near(F(Field(rows[0],"endBias-sole-goalSole-projectedSole-gapYMm").Split('|')[0]),F(history[4]),.00002f,"recorded threshold crossing");
        }

        private static string RightSequence(bool firstNotice,bool miss=false,string change="",int count=12)
        {
            var audit=new Audit();var f=Right(50,90,60);
            audit.Begin(50,Left(f));audit.Release(50,Left(f));
            var height=Vector3.zero;var p=Pose(f);p.AnkleHeights=height;Observe(audit,f,p);
            for (int i=1;i<=count;i++)
            {
                var cmd=new RightAnkleLandingSequence.Tether { IssuedLocal=f.Local,Raw=Vector3.up*6f,
                    VerticalTerms=new Vector3(1f,2f,3f),BaselineAppliedY=5f };
                if (i!=10) audit.RecordIssued(f.Step,f.Source,f.Local,new Vector3(7f,4f,2f),Vector3.up,cmd);
                var next=Clock.Next(f,.016f);
                if (i==10) { next.Source=f.Source;next.Step.SourceSequence=f.Source.Sequence; }
                if (change=="gap" && i==count) next=Clock.Next(next,.016f);
                if (change=="stale" && i==count) next.Age=.101f;
                if (change=="reset" && i==count-1) height=Vector3.zero;
                else height+=new Vector3(-.0004f,.0003f,.0009f);
                p=Pose(next);p.AnkleHeights=height;
                if (i==count)
                {
                    p.OrdinaryEnabled=p.NowActive=!miss;p.FirstMiss=miss;
                    if (firstNotice) audit.Opportunity(next,miss);
                    if (change=="missing")
                    {
                        var newer=Clock.Next(next);var wrong=Pose(newer);wrong.AnkleHeights=height;
                        Observe(audit,newer,wrong);f=next;break;
                    }
                    if (change=="wrongSame")
                    {
                        var wrong=next;wrong.Body--;var wrongPose=Pose(wrong);Observe(audit,wrong,wrongPose);
                    }
                }
                Observe(audit,next,p);
                if (i==count && !firstNotice) audit.Opportunity(next,miss);
                f=next;
            }
            audit.Seal();var b=new StringBuilder();
            if (miss) audit.AppendMissDivergence(b,50,f);else audit.AppendRise(b,50,f,.004f);
            return b.ToString();
        }

        private static void DecisionPermutations()
        {
            foreach (bool miss in new[]{false,true})
            {
                var a=RightSequence(false,miss);var z=RightSequence(true,miss);
                Check.That(a==z && z==RightSequence(true,miss,"wrongSame"),"permutation and an unrelated callback on the entry step");
                Check.That(z.Contains("/decision="+(miss ? "FirstMiss" : "Ordinary")+"/coverage=ThroughHighEntry"),"decision type is preserved");
                var absent=RightSequence(true,miss,"missing");
                Check.That(absent.Contains("/coverage=MissingEntryPose") && !absent.Contains(Step211),"a later PRE cannot stand in for the missing entry");
            }
        }
        private static void DivergenceBoundaries()
        {
            var trace=RightSequence(true);var fields=trace.Split('\n');
            var rows=fields.Where(x=>x.StartsWith(Step211)).ToArray();
            Check.That(rows.Length==8 && fields.Single(x=>x.StartsWith(Trace211)).Contains("12|8|4") &&
                rows.Select(x=>Field(x,"left-entry-from-to").Split('|')[2]).SequenceEqual(new[]{"50","51","52","53","58","59","60","61"}),
                "preserve four original and four most recent transitions");
            var held=rows.Single(x=>Field(x,"left-entry-from-to").EndsWith("59|60"));
            Check.That(Field(held,"precedingCommand")=="NA" && Field(held,"sourceBefore-after").Split('|').Distinct().Count()==1 &&
                Field(rows[0],"ankleSpring-damper-parent-limit-otherAy")=="1|2|3|-1|2","held source, unread preceding command and signed ankle terms");
            var reset=RightSequence(true,change:"reset");
            Check.That(reset.Contains("BelowMarkAtEntry/transitions-retained-omitted=1|1|0") && !reset.Contains("50|62|50|51"),"prior high interval removed");
            Check.That(!RightSequence(true,change:"stale").Contains(Step211) && !RightSequence(true,change:"gap").Contains(Step211),"age or missing fixed step cuts sequence");
        }
    }
}
