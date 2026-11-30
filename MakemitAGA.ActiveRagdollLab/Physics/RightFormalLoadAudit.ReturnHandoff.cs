using System;
using System.Text;
using Handoff = MakemitAGA.ActiveRagdollLab.Physics.RightReturnHandoff;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFormalLoadAudit
    {
        private struct HandoffTotals
        {
            internal int Windows, Ordinary, Overlap, Rebased, Pairs, CleanZeroPairs, Positive, PositivePairs;
            internal void Add(in Window w,in Handoff.Lane lane)
            {
                Windows++;
                if (lane.OrdinarySolves>0) Ordinary++;
                if (lane.Overlap!=0) Overlap++;
                if (lane.Rebased!=0) Rebased++;
                if (w.Joined>0) Positive++;
                if (lane.Reason!=Handoff.End.Pair) return;
                Pairs++;
                if (!w.AnyRightWrite && Outcome(w)=="READABLE_ZERO_ONLY") CleanZeroPairs++;
                if (w.Joined>0) PositivePairs++;
            }
            internal void Append(StringBuilder b,string scope)
            {
                b.Append("\nRIGHT_RETURN_HANDOFF_SUMMARY_V042150/scope=").Append(scope)
                    .Append("/alteredSeeds-withOrdinary-overlap-rebased=").Append(Windows).Append('|').Append(Ordinary)
                    .Append('|').Append(Overlap).Append('|').Append(Rebased)
                    .Append("/geometryPairs-cleanNativeZeroPairs=").Append(Pairs).Append('|').Append(CleanZeroPairs)
                    .Append("/alteredNativePositive-conditionalPairs=").Append(Positive).Append('|').Append(PositivePairs)
                    .Append("/authority=READ_ONLY/noLoadCredit=True");
            }
        }

        private Handoff.Lane AppendReturnHandoff(StringBuilder b,int index,int seed)
        {
            ref var w=ref _windows[index];
            int start=index*DetailLimit, count=Math.Min(DetailLimit,w.Seen), first=seed-w.First.Local;
            var lane=new Handoff.Lane();
            Sample missing=default;
            if (first>=0 && first<count && _details[start+first].Frame.Local==seed)
            {
                for (int n=first;n<count && lane.Reason==Handoff.End.Open;n++)
                {
                    ref var r=ref _details[start+n];
                    ref readonly var sample=ref (_near==null ? ref missing : ref _near[start+n]);
                    lane.Visit(r,sample.Captured,sample.Input);
                    b.Append("\nRIGHT_RETURN_HANDOFF_STEP_V042150/entry-local-shared-source=").Append(w.First.Local)
                        .Append('|').Append(r.Frame.Local).Append('|').Append(r.Frame.Step.Sequence).Append('|').Append(r.Frame.Source.Sequence);
                    if (lane.CheckedWrite)
                    {
                        b.Append("/closingWriteAt=").Append(lane.Overlap).Append("/removedMm=").Append(Mm(lane.RemovedY))
                            .Append("/nativeMaxResidualMm=").Append(lane.Compared ? Mm(lane.Errors.Max) : "NA");
                        if (lane.Compared)
                            b.Append("/residualSole-pred-ankleY-ankleXZ-kneeMm=").Append(Mm(lane.Errors.Sole))
                                .Append('|').Append(Mm(lane.Errors.Projected)).Append('|').Append(Mm(lane.Errors.AnkleY))
                                .Append('|').Append(Mm(lane.Errors.AnkleXZ)).Append('|').Append(Mm(lane.Errors.Knee));
                    }
                    if (lane.DidRead) { b.Append("/read-min-pred-gapMm="); ReadText(b,lane.Read); }
                    if (lane.DidPlan)
                    {
                        var d=lane.Plan;
                        b.Append("/returnTrial=").Append(d.Selected.State);
                        if (d.Selected.Issued)
                        {
                            b.Append("/preparedGate=").Append(d.Gate).Append("/nativeKnee-shoeAy=").Append(Number(sample.Input.Knee.Issued.y))
                                .Append('|').Append(Number(sample.Input.Ankle.Issued.y))
                                .Append("/pdKnee-shoeAy=").Append(Number(d.PD.KneeAy)).Append('|').Append(Number(d.PD.ShoeAy))
                                .Append("/selectedKnee-shoeAy=").Append(Number(d.Selected.KneeY)).Append('|').Append(Number(d.Selected.FootY))
                                .Append("/pdMin-pred-gapMm=").Append(Mm(d.Min)).Append('|').Append(Mm(d.Pred)).Append('|').Append(Mm(d.Gap))
                                .Append("/extraShin-shoeMm=").Append(Mm(d.ExtraShin)).Append('|').Append(Mm(d.ExtraShoe))
                                .Append("/ordinaryOnly=").Append(d.OrdinaryOnly).Append("/oldTrial=").Append(d.Old.State);
                            if (d.Old.Issued)
                                b.Append("/oldKnee-shoeAy=").Append(Number(d.Old.KneeY)).Append('|').Append(Number(d.Old.FootY));
                            if (lane.Rebased!=0)
                            {
                                var i=sample.Input;
                                b.Append("/nativeMin-pred-free-freePredMm=").Append(Mm(r.Min)).Append('|').Append(Mm(r.Pred))
                                    .Append('|').Append(Mm(i.FreeSole)).Append('|').Append(Mm(i.FreeProjected));
                                b.Append("/kneeXYZ-base-selected="); LawText(b,i.Knee);
                                b.Append("/shoeXYZ-base-selected="); LawText(b,i.Ankle);
                                b.Append("/freeKneeXYZmm="); AppendReturnVector(b,i.FreeKnee);
                                b.Append("/freeAnkleXYZmm="); AppendReturnVector(b,i.FreeDelta);
                            }
                        }
                    }
                    if (r.ShoeWriteAttempt)
                    {
                        var receipt=r.ShoeWrite;
                        b.Append("/nativeWrite=").Append(receipt.By);
                        if (receipt.By!=Handoff.Owner.None)
                            b.Append("/originalXYZ-netY=").Append(Number(receipt.Original.x)).Append('|').Append(Number(receipt.Original.y))
                                .Append('|').Append(Number(receipt.Original.z)).Append('|').Append(Number(receipt.NetY));
                    }
                    b.Append("/end=").Append(lane.Reason);
                }
            }
            bool release=w.End!=null && w.End.StartsWith("RELEASE",StringComparison.Ordinal) && w.Seen==count && count>0 &&
                lane.Last==_details[start+count-1].Frame.Local && _details[start+count-1].Next==w.EndLocal &&
                w.Boundary.Frame.Follows(_details[start+count-1].Frame);
            lane.Close(release);
            b.Append("\nRIGHT_RETURN_HANDOFF_WINDOW_V042150/entry-seed-last=").Append(w.First.Local).Append('|').Append(seed).Append('|').Append(lane.Last)
                .Append("/end=").Append(lane.Reason).Append("/extra-ordinarySolves=").Append(lane.ExtraSolves).Append('|').Append(lane.OrdinarySolves)
                .Append("/closedOverlap-rebasedAt=").Append(lane.Overlap).Append('|').Append(lane.Rebased)
                .Append("/conditionalFirst-second=").Append(lane.First).Append('|').Append(lane.Second)
                .Append("/nativeJoinedSteps-Ns=").Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA")
                .Append("/authority=READ_ONLY/noLoadCredit=True");
            return lane;
        }
    }
}
