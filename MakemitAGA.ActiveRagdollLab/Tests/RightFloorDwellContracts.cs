using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace=MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Dwell=MakemitAGA.ActiveRagdollLab.Physics.RightFloorDwellAudit;
using Formal=MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunFloorDwell241()
        {
            Check.Run("241 measured free-shoe floor dwell and pose in four independent lanes",DwellArchive241);
            Check.Run("241 native control, fresh identity, frozen receipts and discontinuities",DwellContinuity241);
            Check.Run("241 real formal ledger, identity reset, bounded capture and outcome horizon",DwellRealOutcome241);
        }

        private static string DwellText(Dwell audit, Formal ledger=null)
        {
            var b=new StringBuilder();
            audit.Append(b,ledger);
            return b.ToString();
        }

        private static string[] DwellRows(string text,string kind) => Records(text,"RIGHT_FLOOR_DWELL_"+kind+"_V042420");

        private static string DwellExcerpt(IEnumerable<Trace.Tick> ticks)
        {
            var audit=new Dwell();
            Trace.Tick prev=default;
            foreach (var t in ticks) { audit.Observe(prev,t); prev=t; }
            audit.Cut("ExcerptEnd");
            return DwellText(audit);
        }

        private static void DwellArchive241()
        {
            var data=Data("RightFloorDwell240");
            foreach (var origin in new[]{3762,3824,3888,4516,4580,5152,5216,6000,6064})
            {
                var ticks=SpeedTicks(data,origin);
                string text=DwellExcerpt(ticks.OrderBy(x=>x.Key).Select(x=>x.Value));
                var lane=DwellRows(text,"LANE").Single(x=>Parts225(x,"seed-lane")[1]=="PoseAndDwell");
                var window=DwellRows(text,"WINDOW").Single();
                string entry=Val(lane,"entry-ready1-ready2-last");
                Console.WriteLine("  240 B3 origin "+origin+" seed "+Val(window,"seed")+" ordinary/load1/load2/last "+entry+" "+Val(lane,"end"));
                bool direct=origin==3762 || origin==6000;
                Check.That(Val(window,"signal-levelEighths")==(direct ? "Direct|5" : "Early|6"),"first eligible native forecast selects the share");
                if (origin==3762)
                    Check.That(Val(window,"seed")=="3767" && entry=="3773|3774|0|3774","direct onset has only one following eligible step");
                if (origin==6000)
                    Check.That(Val(window,"seed")=="6009" && entry=="0|0|0|6012" && Val(lane,"end")=="DepthLatch","direct onset can still miss");
                if (origin==4516 || origin==6064)
                    Check.That(entry.StartsWith((origin==4516 ? "4529" : "6077")+"|0|0|") && Val(lane,"end")=="CurrentHeight","entry-only result, next PRE outside height band");
                if (origin==3824 || origin==4580)
                    Check.That(entry.StartsWith("0|0|0|"),"do not grant a premature entry to normally load-bearing controls");
                if (origin!=3888) continue;
                Check.That(Val(window,"seed")=="3897" && Parts225(window,"firstMiss-preview-formal-motion")[0]=="3899","forecast leads actual miss by two solves");
                var lanes=DwellRows(text,"LANE").ToDictionary(row=>Parts225(row,"seed-lane")[1]);
                Check.That(Val(lanes["Native"],"end")=="DepthLatch" && Val(lanes["DwellOnly"],"end")=="DepthLatch","credit alone cannot erase the depth latch");
                Check.That(Parts225(lanes["PoseOnly"],"entry-ready1-ready2-last")[0]=="0","pose alone cannot supply the missing dwell");
                Check.That(Val(lanes["PoseAndDwell"],"entry-ready1-ready2-last")=="3900|3901|3902|3902","conditional ordinary and two adjacent load-geometry reads");
                var commands=DwellRows(text,"COMMAND").Select(x=>Parts225(x,"pulse-relativeA-torqueNm-extraTorqueNm-tetherDeltaA")).ToArray();
                Check.That(commands.Length>2 && commands.Count(c=>bool.Parse(c[0]))==2 &&
                    commands.Take(2).All(c=>Num(c[3])>0f) && commands.All(c=>Num(c[1])<=30.001f && Num(c[2])<=.350001f),
                    "two realized preparation requests, then closed-loop native PD, within both limits");
                var rows=DwellRows(text,"STEP").Where(x=>Parts225(x,"seed-prepared-local")[1]=="True")
                    .ToDictionary(x=>int.Parse(Parts225(x,"seed-prepared-local")[2]));
                Check.Near(Num(Parts225(rows[3899],"min-pred-gap-spread-maxRayMm")[0]),-1.098f,.01f,"3899 changed lowest corner");
                Check.Near(Num(Parts225(rows[3900],"min-pred-gap-spread-maxRayMm")[0]),-.517f,.01f,"3900 changed lowest corner");
                Check.Near(Num(Parts225(rows[3901],"min-pred-gap-spread-maxRayMm")[1]),.406f,.01f,"3901 load forecast");
                Check.Near(Num(Parts225(rows[3902],"min-pred-gap-spread-maxRayMm")[1]),.547f,.01f,"3902 load forecast");
                Check.That(Val(window,"actualOutcome-joined-Ns")=="Unknown|NA|NA","a conditional pass never fabricates an impulse");
            }
        }

        private static Trace.Tick DwellLedgerTick(int local,bool lead)
        {
            var t=CrossTick(local,false);
            if (!lead) return t;
            t.Gait=new FootGaitEvidence(5,true,t.Floor,0f,Vector3.up,0f,.45f);
            var f=t.IssuedShoe;
            f.Pose.Velocity=-Vector3.up*.02f;
            f.Predicted=RightFootLandingForecast.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            return t;
        }

        private static void DwellRealOutcome241()
        {
            var audit=new Dwell();var ledger=new Formal();
            Trace.Tick previous=default;
            for (int n=1;n<=63;n++)
            {
                var t=DwellLedgerTick(n,n==5);t.Was=previous.Active;
                if (n==2) t.QualifiedIdentity=false;
                t.EventFloor=t.PriorFloor=t.Floor;t.Miss=n==9;
                t.Precontact=n>=29 && n<54;t.Active=n>=54 && n<59;t.Ordinary=n==54;
                if (n==59) t.ReleaseReason=StrongExit;
                var step=Ledger(t);ledger.Pre(step,t.Ordinary ? Formal.Start.Ordinary : Formal.Start.None);
                if (n==55) ledger.Callback(step.Frame,t.Floor,false,"STAY",6.25f);
                audit.Observe(previous,t);previous=t;
            }
            string row=DwellRows(DwellText(audit,ledger),"WINDOW").Single();
            var prior=Parts225(row,"priorStart-priorMs");
            Check.That(prior[0]=="3" && Math.Abs(Num(prior[1])-20)<.001f,"bad identity resets prior credit; first clean point starts at zero");
            Check.That(Val(row,"actualOutcome-joined-Ns")=="Unknown|NA|NA","unsealed actual owner");
            ledger.Seal();row=DwellRows(DwellText(audit,ledger),"WINDOW").Single();
            Check.That(Val(row,"firstMiss-preview-formal-motion")=="9|29|54|STEADY" &&
                Val(row,"actualOutcome-joined-Ns")=="CLOSED_LOADED_IMPULSE|1|6.25","first miss and independently sealed later load coexist");
            Check.That(Parts225(row,"rows-detailEnd-outcomeEnd").SequenceEqual(new[]{Dwell.MaxRows.ToString(),"SampleLimit","Formal"}),
                "numerical capture stops at capacity and the actual ledger watch continues");

            audit=new Dwell();previous=default;
            for (int n=1;n<=110;n++)
            {
                var t=DwellLedgerTick(n,n==3);
                audit.Observe(previous,t);previous=t;
            }
            row=DwellRows(DwellText(audit),"WINDOW").Single();
            Check.That(Parts225(row,"rows-detailEnd-outcomeEnd")[2]=="Horizon" && !audit.Following,"bounded real-outcome observation");
        }

        private static void DwellContinuity241()
        {
            var data=Data("RightFloorDwell240");
            var ticks=SpeedTicks(data,4580);
            var seed=ticks[4588];
            Check.That(Dwell.Classify(seed,seed.IssuedShoe)==Dwell.Signal.Early,"positive native control also has prospective lead");
            var changed=seed; changed.Age=.2f;
            Check.That(Dwell.Classify(changed,changed.IssuedShoe)==Dwell.Signal.None,"old floor sample");
            changed=seed; changed.Step.SourceSequence++;
            Check.That(Dwell.Classify(changed,changed.IssuedShoe)==Dwell.Signal.None,"wrong source clock");
            var ledger=data.Single(x=>x[0]=="Formal")[3];var control=data.Single(x=>x[0]=="Control")[3];
            Check.That(Val(control,"preview-close-reason")=="4613|4635|Handoff" &&
                Val(control,"actualOutcome-joined-Ns")=="CLOSED_LOADED_IMPULSE|18|105.517856" &&
                Val(ledger,"joinedSignedNs")=="105.517856" && Parts225(ledger,"epoch-shared-origin-source")[2]=="4635",
                "specific matched real load control on the later ordinary window");
            var audit=new Dwell();Trace.Tick prev=default;
            foreach (var t in ticks.Values.OrderBy(x=>x.Local).Where(x=>x.Local<=4589)) { audit.Observe(prev,t);prev=t; }
            string frozen=DwellText(audit);
            seed.IssuedShoe.Pose.Box.Box=1f;
            Check.That(frozen==DwellText(audit),"later use of live receipt cannot change an archived solve");
            var other=ticks[4590];other.Floor++;
            audit.Observe(prev,other);
            var w=DwellRows(DwellText(audit),"WINDOW").Single();
            Check.That(Parts225(w,"rows-detailEnd-outcomeEnd")[2]=="Discontinuity" && Val(w,"actualOutcome-joined-Ns")=="Unknown|NA|NA",
                "unrelated floor cannot complete the control");
        }
    }
}
