using System;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Dwell=MakemitAGA.ActiveRagdollLab.Physics.RightFloorDwellAudit;
using Signal=MakemitAGA.ActiveRagdollLab.Physics.RightFloorDwellAudit.Signal;
using Phase=MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Trace=MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunFloorDwell242()
        {
            Check.Run("242 first eligible issued forecast and both strict threshold boundaries",DwellSignals242);
            Check.Run("242 two direct origins, three early controls and the turn exclusion in 241 B",DwellArchive242);
            Check.Run("242 direct forecast stays separate from the later native load ledger",DwellControls242);
            Check.Run("242 direct origin through bilateral submit, capture request and STOP",DwellTrace242);
            Check.Run("242 a missing receipt cannot rearm a spent or missed free spell",DwellRearm242);
        }

        private static void DwellSignals242()
        {
            var ticks=SpeedTicks(Data("RightFloorDwell241"),2710);
            var seed=ticks[2717];
            var f=seed.IssuedShoe.Snapshot();
            Check.That(Dwell.Classify(seed,f)==Signal.Direct,"the first visible native crossing is already one PRE away");
            float issued=f.Issued.Box;
            f.Issued.Box=-FootContactGeometryLimits.OrdinaryPenetrationMeters;
            Check.That(Dwell.Classify(seed,f)==Signal.Early,"exactly -2 mm is not below the band");
            f.Issued.Box=MathF.BitDecrement(f.Issued.Box);
            Check.That(Dwell.Classify(seed,f)==Signal.Direct,"the next representable deeper height crosses");
            f.Issued.Box=seed.BoxMin;
            Check.That(Dwell.Classify(seed,f)==Signal.None,"a level forecast gives no warning");
            var level=seed; level.BoxMin=0f;
            f.Issued.Box=-.5f*FootContactGeometryLimits.OrdinaryPenetrationMeters;
            Check.That(Dwell.Classify(level,f)==Signal.None,"a repeated displacement ending exactly at -2 mm stays inside");
            f.Issued.Box=MathF.BitDecrement(f.Issued.Box);
            Check.That(Dwell.Classify(level,f)==Signal.Early,"the first repeated displacement below the band is an early warning");
            foreach (float bad in new[]{float.NaN,float.PositiveInfinity,float.NegativeInfinity})
            {
                f.Issued.Box=bad;
                Check.That(Dwell.Classify(seed,f)==Signal.None,"unavailable forecast is ineligible");
            }
            f.Issued.Box=issued;
            var t=seed;t.BoxMin=RightReleaseDescent.Low;
            Check.That(Dwell.Classify(t,f)==Signal.Direct,"the current safety margin is inclusive");
            t.BoxMin=MathF.BitDecrement(t.BoxMin);
            Check.That(Dwell.Classify(t,f)==Signal.None,"a currently too-low shoe cannot start by looking backward");
            t=seed;t.RightOpenDepth=2716;
            Check.That(Dwell.Classify(t,f)==Signal.None,"open depth latch");
            t=seed;t.Precontact=true;
            Check.That(Dwell.Classify(t,f)==Signal.None,"preview already owns the shoe");
            t=seed;t.Active=true;
            Check.That(Dwell.Classify(t,f)==Signal.None,"formal contact already owns the shoe");
            t=seed;t.PendingMiss=true;
            Check.That(Dwell.Classify(t,f)==Signal.None,"pending miss");
            t=seed;t.Miss=true;
            Check.That(Dwell.Classify(t,f)==Signal.None,"same-step miss");
            t=seed;t.Gait=new FootGaitEvidence(5,true,t.Floor,0f,Vector3.up,0f,0f);
            Check.That(Dwell.Classify(t,f)==Signal.None,"source already strong");
            t=seed;t.Phase=Phase.Approach;
            Check.That(Dwell.Classify(t,f)==Signal.None,"confirmed stance required");
            t=seed;t.Motion="TURN";
            Check.That(Dwell.Classify(t,f)==Signal.None,"motion boundary");
            t=seed;t.Floor++;
            Check.That(Dwell.Classify(t,f)==Signal.None,"selected floor changed");
            t=seed;t.Inside=false;
            Check.That(Dwell.Classify(t,f)==Signal.None,"current footprint outside");
            t=seed;t.Step.SourceSequence++;
            Check.That(Dwell.Classify(t,f)==Signal.None,"unmatched source");
            Check.That(Dwell.Classify(seed,null)==Signal.None,"no issued receipt");
            f.ApproachPrepared=true;
            Check.That(Dwell.Classify(seed,f)==Signal.None,"overlap with an actual preparation");
            f.ApproachPrepared=false;f.Pose.Gap=MathF.BitIncrement(RightReleaseDescent.Radius);
            Check.That(Dwell.Classify(seed,f)==Signal.None,"three-dimensional ankle outside the origin margin");
            f.Pose.Gap=RightReleaseDescent.Radius;
            Check.That(Dwell.Classify(seed,f)==Signal.Direct,"origin margin includes exactly 4.75 mm");
            f.Issued.Foot+=new Vector3(100f,0f,0f);
            Check.That(Dwell.Classify(seed,f)==Signal.None,"issued footprint outside");
        }

        private static void DwellArchive242()
        {
            var data=Data("RightFloorDwell241");
            var cases=new[]{
                (2710,2717,"Direct|5","2723|2724|2725|2725","TwoFreeLoadGeometrySteps"),
                (3368,3377,"Direct|5","0|0|0|3382","IdentityLost"),
                (4635,4637,"Early|6","4648|4649|0|4649","PhaseOrMotionExit"),
                (5448,5452,"Early|6","0|0|0|5462","StrongStanceExit"),
                (6218,6226,"Early|6","0|0|0|6232","PhaseOrMotionExit")};
            foreach (var (origin,seed,signal,expected,end) in cases)
            {
                var ticks=SpeedTicks(data,origin);
                string report=DwellExcerpt(ticks.Values.OrderBy(t=>t.Local));
                var window=DwellRows(report,"WINDOW").Single();
                var summary=DwellRows(report,"SUMMARY").Single();
                bool direct=signal=="Direct|5";
                Check.That(Val(window,"seed")==seed.ToString() && Val(window,"signal-levelEighths")==signal &&
                    Val(summary,"early-direct")==(direct ? "0|1" : "1|0"),"one assignment per observed free interval "+seed);
                var heights=Parts225(window,"current-issued-repeatMm").Select(Num).ToArray();
                Check.Near(heights[0],1000f*ticks[seed].BoxMin,.0001f,"current measured height");
                Check.Near(heights[1],1000f*ticks[seed].IssuedShoe.Issued.Box,.0001f,"one-step issued forecast");
                Check.Near(heights[2],heights[1]+(heights[1]-heights[0]),.0001f,"repeat is explicitly an extrapolation");
                Check.That((heights[1]<-2f)==direct,"signal is determined on the seed PRE");
                var lanes=DwellRows(report,"LANE").ToDictionary(s=>Parts225(s,"seed-lane")[1]);
                Check.That(lanes.Count==4 && Val(lanes["PoseAndDwell"],"entry-ready1-ready2-last")==expected &&
                    Val(lanes["PoseAndDwell"],"end")==end,"conditional endpoint "+seed);
                Check.That(Val(window,"actualOutcome-joined-Ns")=="Unknown|NA|NA","an excerpt does not supply an actual load callback");
                if (!direct)
                {
                    var after=ticks[seed+1];
                    Check.That(Dwell.Classify(after,after.IssuedShoe)==Signal.Direct,"direct signal immediately after the selected early signal");
                    continue;
                }
                var steps=DwellRows(report,"STEP").Where(s=>Parts225(s,"seed-prepared-local")[1]=="True")
                    .ToDictionary(s=>int.Parse(Parts225(s,"seed-prepared-local")[2]));
                if (seed==2717)
                {
                    Check.That(Val(lanes["Native"],"end")=="DepthLatch" && Val(lanes["DwellOnly"],"end")=="DepthLatch" &&
                        Parts225(lanes["PoseOnly"],"entry-ready1-ready2-last")[0]=="0","neither component alone enters");
                    foreach (var (local,bottom,pred,gap,spread) in new[]{(2724,1.119f,.956f,3.448f,22.418f),(2725,.733f,.349f,1.658f,24.423f)})
                    {
                        var values=Parts225(steps[local],"min-pred-gap-spread-maxRayMm").Select(Num).ToArray();
                        Check.Near(values[0],bottom,.002f,"changed lowest corner");
                        Check.Near(values[1],pred,.002f,"next admission prediction");
                        Check.Near(values[2],gap,.002f,"3D ankle distance");
                        Check.Near(values[3],spread,.002f,"five-probe spread");
                    }
                    var issues=DwellRows(report,"COMMAND").Select(s=>Parts225(s,"pulse-relativeA-torqueNm-extraTorqueNm-tetherDeltaA")).ToArray();
                    Check.That(issues.Length>2 && issues[0][0]=="True" && issues[1][0]=="True" && issues.Skip(2).All(a=>a[0]=="False") &&
                        issues.All(a=>Num(a[1])<=30.001f && Num(a[2])<=.350001f),"two pulses and ordinary feedback respect the same two budgets");
                }
                else
                {
                    Check.Near(Num(Parts225(steps[3381],"min-pred-gap-spread-maxRayMm")[4]),26.730f,.002f,"entry ray outside 25 mm");
                    Check.Near(Num(Parts225(steps[3382],"min-pred-gap-spread-maxRayMm")[3]),25.157f,.002f,"identity spread exceeds 25 mm on the following PRE");
                }
            }
            var turn=SpeedTicks(data,5512);
            Check.That(turn[5518].Motion=="TURN" && turn[5519].Motion=="STEADY" && OrdinaryFootEntry.TooDeep(turn[5519].BoxMin) &&
                DwellRows(DwellExcerpt(turn.Values.OrderBy(t=>t.Local)),"WINDOW").Length==0,"a crossing during TURN does not seed a later STEADY trial");
        }

        private static void DwellControls242()
        {
            var data=Data("RightFloorDwell241");
            foreach (var (origin,formal,motion,count,ns) in new[]{
                (2710,2765,"STEADY",0,0f),(3368,3422,"TURN",4,23.586896f),
                (4635,4754,"STEADY",12,69.687782f),(5448,5503,"TURN",4,23.611642f),(6218,6339,"TURN",0,0f)})
            {
                var control=data.Single(r=>r[0]=="Control" && r[1]==origin.ToString())[3];
                var actual=data.Single(r=>r[0]=="Formal" && r[1]==origin.ToString())[3];
                var label=count==0 ? "READABLE_ZERO_ONLY" : "CLOSED_LOADED_IMPULSE";
                var link=Parts225(control,"actualOutcome-joined-Ns");
                Check.That(Parts225(control,"formal-last-end")[0]==formal.ToString() && link[0]==label && link[1]==count.ToString() &&
                    Parts225(actual,"epoch-shared-origin-source")[2]==formal.ToString() && Parts225(actual,"kind-motion-priorPrecontact")[1]==motion &&
                    Val(actual,"outcome")==label && Parts225(actual,"seen-closed-incomplete-nonzero-fullScheduled-joined")[5]==count.ToString(),"native formal, motion and joined owner "+formal);
                Check.Near(Num(Val(actual,"joinedSignedNs")),ns,.0001f,"native signed impulse on the later formal window");
                if (count==0) Check.That(link[2]=="NA","a zero-only window has no joined impulse");
                else Check.Near(Num(link[2]),ns,.0001f,"crossing and formal ledger agree");
                var prior=data.SingleOrDefault(r=>r[0]=="Dwell" && r[1]==origin.ToString());
                if (prior!=null)
                    Check.That(Parts225(prior[3],"firstMiss-preview-formal-motion")[2]==formal.ToString() &&
                        Val(prior[3],"actualOutcome-joined-Ns")==Val(control,"actualOutcome-joined-Ns"),"241 native ledger linkage survives the new selector");
            }
        }

        private static void DwellTrace242()
        {
            var ticks=SpeedTicks(Data("RightFloorDwell241"),2710);
            var trace=new Trace();
            for (int n=2714;n<=2726;n++)
            {
                var right=ticks[n];
                right.Source.Valid=true;
                right.Source.Continuity=1;
                var left=Receipt(n,right.Step.Sequence,right.Source.Clock.Sequence,false);
                left.Step=right.Step; left.Source=right.Source;
                left.Body=right.Body-1; left.Floor=left.PriorFloor=left.EventFloor=right.Floor;
                trace.Submit(1,right);
                trace.Submit(0,left);
                if (n==2716 || n==2717)
                    Check.That(trace.WantsDwellCapture==(n==2717),"the live capture request opens on the direct issued forecast");
            }
            trace.Seal();
            var report=trace.Summary();
            var window=DwellRows(report,"WINDOW").Single();
            var lane=DwellRows(report,"LANE").Single(s=>Parts225(s,"seed-lane")[1]=="PoseAndDwell");
            Check.That(Val(window,"signal-levelEighths")=="Direct|5" && Val(lane,"entry-ready1-ready2-last")=="2723|2724|2725|2725" &&
                Val(window,"actualOutcome-joined-Ns")=="Unknown|NA|NA" && !trace.WantsDwellCapture && trace.Summary()==report,
                "same result through coordinated sampling and a sealed, repeatable report");
        }

        private static void DwellRearm242()
        {
            var ticks=SpeedTicks(Data("RightFloorDwell241"),4675);
            var late=ticks[4707];
            Check.That(ticks[4689].Miss && ticks.Values.Any(t=>t.Local>4689 && t.Local<4707 && t.IssuedShoe==null) &&
                Dwell.Classify(late,late.IssuedShoe)==Signal.Early &&
                DwellRows(DwellExcerpt(ticks.Values.OrderBy(t=>t.Local)),"WINDOW").Length==0,
                "the earlier native miss survives missing numerical packets in the same real free spell");

            var audit=new Dwell();
            var first=DwellLedgerTick(1,true);
            audit.Observe(default,first);
            audit.Cut("MissingBilateralStep");
            var same=DwellLedgerTick(4,true);
            audit.Observe(default,same);
            var rows=DwellRows(DwellText(audit),"WINDOW");
            Check.That(rows.Length==1 && Parts225(rows[0],"rows-detailEnd-outcomeEnd")[2]=="MissingBilateralStep",
                "a cut closes the selected replay without reopening the same free shoe");
            var closedPreview=DwellLedgerTick(5,true);
            closedPreview.RightCloseOrigin=3; closedPreview.RightCloseReason=RightFootPrecontact.End.Timeout;
            audit.Observe(same,closedPreview);
            rows=DwellRows(DwellText(audit),"WINDOW");
            Check.That(rows.Length==2 && Val(rows[1],"seed")=="5" && Val(rows[1],"priorStart-priorMs")=="0|0",
                "a matched native preview close rearms the free shoe with fresh floor history");
            var other=DwellLedgerTick(6,true);
            other.Source.Root++; other.IssuedShoe.Root=other.Source.Root;
            audit.Observe(closedPreview,other);
            rows=DwellRows(DwellText(audit),"WINDOW");
            Check.That(rows.Length==3 && Val(rows[2],"seed")=="6" && Val(rows[2],"priorStart-priorMs")=="0|0",
                "a different actor starts with its own spell and empty floor history");
        }
    }
}
