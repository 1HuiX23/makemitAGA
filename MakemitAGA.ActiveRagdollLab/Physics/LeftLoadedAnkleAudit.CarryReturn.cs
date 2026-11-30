using System;
using System.Text;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private sealed partial class LeadSequence
        {
            private struct CarryDecision
            {
                internal bool Checked;
                internal Brake.Trial Request;
                internal float Forecast;
            }

            private static Brake.Trial ChooseCarry(KneePhase phase,in Brake.Context c,in Replay r,out CarryDecision decision)
            {
                bool carry=phase==KneePhase.Carry;
                var cancel=Brake.ChooseUpwardLimit(c,r.Before,r.After);
                var request=Brake.ForecastReserve(c,r.Before,r.After,r.PreviousDt,cancel,carry ? 2 : 1,
                    addExtra:carry,out _,out float forecast);
                decision=new CarryDecision { Checked=true, Request=request, Forecast=forecast };
                // A rejected additional pulse leaves the already feasible 211 carry cancellation
                // in place. It cannot arm a fourth amended solve, even if almost all of it would fit.
                if (carry && cancel.State==Brake.Status.Feasible && forecast>Brake.BufferedTarget &&
                    request.State is Brake.Status.SpeedLimit or Brake.Status.Budget or Brake.Status.KneeLimit
                        or Brake.Status.HipLimit or Brake.Status.AnkleDirection) return cancel;
                return request;
            }

            private struct CarryFollowUp
            {
                internal bool Checked;
                internal int ExtraPre, SuppressedPre, FirstFreePre, FirstPositivePre, FreeCount, FirstGrowingEnd;
                internal float PeakFreeGap, LastFreeGap;

                internal void Observe(KneePhase phase,in CarryDecision decision,bool amended,int pre,int end,
                    float netNormal,float before,float after)
                {
                    if (phase==KneePhase.Carry && decision.Checked)
                    {
                        Checked=true;
                        if (amended && decision.Request.State==Brake.Status.Feasible && decision.Request.ExtraNormalA>0f)
                            ExtraPre=pre;
                    }
                    if (ExtraPre==0 || pre<=ExtraPre) return;
                    if (phase==KneePhase.ReturnCheck && amended) { SuppressedPre=pre; return; }
                    if (FreeCount==0) FirstFreePre=pre;
                    if (FirstPositivePre==0 && netNormal>0f) FirstPositivePre=pre;
                    if (FirstGrowingEnd==0 && after>before) FirstGrowingEnd=end;
                    FreeCount++;
                    PeakFreeGap=MathF.Max(PeakFreeGap,after);
                    LastFreeGap=after;
                }
            }

            private static void AppendCarryStep(StringBuilder b,int origin,int pre,int end,KneePhase phase,
                in CarryDecision decision,bool amended,in Brake.Context c,float net,float before,float ankle,
                float knee,float hip,float rightAnkle)
            {
                var request=decision.Request;
                float ordinary=Vector3.Dot(c.Issued,c.Normal);
                float extra=request.ExtraNormalA;
                string action=!amended ? "Ordinary" : phase==KneePhase.ReturnCheck ? "SuppressReturn" :
                    request.State==Brake.Status.Feasible && extra>0f ? "ExtraBrake" : "CarryCancellation";
                b.Append("\nLEFT_LEAD_CARRY_STEP_V042120/origin-pre-end=").Append(origin).Append('|').Append(pre).Append('|').Append(end)
                    .Append("/phase=").Append(phase).Append("/decision=").Append(decision.Checked ? request.State.ToString() : "NotChecked")
                    .Append("/action=").Append(action)
                    .Append("/forecastMm=").Append(decision.Checked ? Mm(decision.Forecast) : "NA")
                    .Append("/extra-totalRequired-speedLimit=").Append(extra>0f ? N(extra) : "NA").Append('|')
                    .Append(extra>0f ? N(ordinary+extra) : phase==KneePhase.ReturnCheck && request.BudgetKnown &&
                        request.State!=Brake.Status.WithinReserve ? N(ordinary) : "NA").Append('|')
                    .Append(decision.Checked && request.BudgetKnown ? N(request.VelocityLimit) : "NA")
                    .Append("/ordinary-netNormalA=").Append(N(ordinary)).Append('|').Append(N(net))
                    .Append("/pre-endAnkleMm=").Append(Mm(before)).Append('|').Append(Mm(ankle))
                    .Append("/endKnee-hip-nativeRightAnkleMm=").Append(Mm(knee)).Append('|').Append(Mm(hip)).Append('|').Append(Mm(rightAnkle));
            }

            private static string EndGap(in Replay replay,int recorded) =>
                recorded>0 && replay.Count==recorded ? Mm(replay.After.magnitude) : "NA";

            private static void AppendCarryWindow(StringBuilder b,Window w,in Replay reference,in Replay candidate,
                string cut,ref CarryTotals totals)
            {
                var follow=candidate.FollowUp;
                bool through=w.Gate && cut==null && candidate.Count==w.Count && w.Count>0;
                if (w.Gate) totals.Gates++;
                if (through) totals.Through++;
                if (through && candidate.FirstOver==0) totals.Within++;
                if (follow.Checked) totals.Checked++;
                if (follow.ExtraPre!=0) totals.Extra++;
                if (follow.SuppressedPre!=0) totals.Suppressed++;
                if (follow.FreeCount>0) totals.WithFreeEndpoint++;
                if (follow.FreeCount>=3) totals.WithThreeFreeEndpoints++;
                string tail=follow.ExtraPre==0 ? "NoExtra" : follow.FreeCount==0 ? "NoOrdinaryEndpoint" :
                    follow.FreeCount<3 ? "Partial" : "ThreeOrMore";
                b.Append("\nLEFT_LEAD_CARRY_WINDOW_V042120/origin-end=").Append(w.Start.Local).Append('|').Append(w.Last.Local)
                    .Append("/closure=").Append(w.End ?? "Active").Append("/solves-replayed=").Append(w.Count).Append('|').Append(candidate.Count)
                    .Append("/cut=").Append(cut ?? "None").Append("/cutPre=").Append(cut!=null ? w.Rows[candidate.Count].Read.Interval.Pre.Frame.Local : 0)
                    .Append("/firstOver=").Append(candidate.FirstOver).Append("/firstOverJoint=").Append(candidate.FirstOverJoint)
                    .Append("/gateResult=").Append(!w.Gate ? "NoNativeGate" : candidate.FirstOver!=0 ? "OverLimit" : through ? "ConditionallyWithin" : "Incomplete")
                    .Append("/endMm-native-211-212=").Append(w.Count>0 ? Mm(w.Rows[w.Count-1].Read.Interval.Solve.After.magnitude) : "NA")
                    .Append('|').Append(EndGap(reference,w.Count)).Append('|').Append(EndGap(candidate,w.Count))
                    .Append("/extraPre-suppressedPre=").Append(follow.ExtraPre).Append('|').Append(follow.SuppressedPre)
                    .Append("/ordinaryCoverage=").Append(tail)
                    .Append("/ordinaryCount-firstPre-firstPositivePre-firstGrowingEnd=").Append(follow.FreeCount).Append('|')
                    .Append(follow.FirstFreePre).Append('|').Append(follow.FirstPositivePre).Append('|').Append(follow.FirstGrowingEnd)
                    .Append("/ordinaryPeak-lastMm=").Append(follow.FreeCount>0 ? Mm(follow.PeakFreeGap) : "NA").Append('|')
                    .Append(follow.FreeCount>0 ? Mm(follow.LastFreeGap) : "NA");
            }

            private struct CarryTotals
            {
                internal int Gates, Through, Within, Checked, Extra, Suppressed, WithFreeEndpoint, WithThreeFreeEndpoints;

                internal void Append(StringBuilder b,int recorded,int omitted,Brake.Mode reserve)
                {
                    b.Append("\nLEFT_LEAD_CARRY_SUMMARY_V042120/early-recorded-omitted=").Append(recorded+omitted).Append('|').Append(recorded).Append('|').Append(omitted)
                        .Append("/reserveMode=").Append(reserve).Append("/nativeGates-through-within=").Append(Gates).Append('|').Append(Through).Append('|').Append(Within)
                        .Append("/carryChecked-extraApplied-returnSuppressed=").Append(Checked).Append('|').Append(Extra).Append('|').Append(Suppressed)
                        .Append("/extraWithOrdinary-withThree=").Append(WithFreeEndpoint).Append('|').Append(WithThreeFreeEndpoints)
                        .Append("/authority=READ_ONLY/held=CONTACT_IMPULSE_FOOT_PELVIS_ROTATION_OTHER_COMMANDS");
                }
            }
        }
    }
}
