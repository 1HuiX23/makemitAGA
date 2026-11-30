using System;
using System.Text;
using Return = MakemitAGA.ActiveRagdollLab.Physics.RightReturnBudget;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFormalLoadAudit
    {
        private struct ReturnCohort
        {
            internal ReturnTotals Original, Projected, Recheck;
            internal int Links, Windows, Low, LowNoWrite, WithWrite, LowCleanZero, LowCleanLoaded;

            internal void Add(int links,in Window w,bool low,in Return.Lane original,in Return.Lane projected,in Return.Lane recheck)
            {
                Links+=links;
                Windows++;
                if (w.AnyRightWrite) WithWrite++;
                if (low)
                {
                    Low++;
                    if (!w.AnyRightWrite)
                    {
                        LowNoWrite++;
                        if (w.Joined>0) LowCleanLoaded++;
                        else if (Outcome(w)=="READABLE_ZERO_ONLY") LowCleanZero++;
                    }
                }
                Original.Add(original,w);
                Projected.Add(projected,w);
                Recheck.Add(recheck,w);
            }

            internal void Append(StringBuilder b,string scope)
            {
                b.Append("\nRIGHT_RETURN_COHORT_V042140/scope=").Append(scope)
                    .Append("/windows-low-lowNoShoeWrite-withShoeWrite=").Append(Windows).Append('|').Append(Low)
                    .Append('|').Append(LowNoWrite).Append('|').Append(WithWrite).Append("/leftLinks=").Append(Links)
                    .Append("/lowNoWrite-nativeZero-nativeJoined=").Append(LowCleanZero).Append('|').Append(LowCleanLoaded);
                Original.AppendPolicy(b,scope,"210");
                Projected.AppendPolicy(b,scope,"213");
                Recheck.AppendPolicy(b,scope,"214");
            }
        }

        private struct ReturnTotals
        {
            private int _seeded, _altered, _pairs, _cleanZeroPairs;
            private int _nativePositive, _positiveAltered, _positiveUnknown;
            private int _vetoedWindows, _vetoedSteps, _nonzeroBefore, _nonzeroAfter;
            private int _reviews, _reboundSeeds;
            internal void Add(in Return.Lane lane,in Window w)
            {
                _reviews+=lane.Reviews;
                if (lane.SeedFromVeto>0) _reboundSeeds++;
                if (lane.Seed>0) _seeded++;
                if (lane.Altered) _altered++;
                if (lane.Vetoes>0) { _vetoedWindows++; _vetoedSteps+=lane.Vetoes; }
                if (lane.Reason==Return.End.NativeNonzero)
                {
                    if (lane.Altered) _nonzeroAfter++; else _nonzeroBefore++;
                }
                if (lane.Reason==Return.End.Pair)
                {
                    _pairs++;
                    if (lane.Altered && !w.AnyRightWrite && Outcome(w)=="READABLE_ZERO_ONLY") _cleanZeroPairs++;
                }
                if (w.Joined<=0) return;
                _nativePositive++;
                if (lane.Altered) _positiveAltered++;
                else if (w.AnyRightWrite || lane.Reason!=Return.End.NativeNonzero && lane.Reason!=Return.End.NativeAdmission && lane.Reason!=Return.End.OutsideEntryBand &&
                    lane.Reason!=Return.End.NoSlowReturn && lane.Reason!=Return.End.OtherMotion) _positiveUnknown++;
            }
            internal void AppendLinked(StringBuilder b,int left,int links,int windows,bool projected)
            {
                b.Append(projected ? "\nRIGHT_RETURN_PROJECTED_SUMMARY_V042130" : "\nRIGHT_RETURN_SUMMARY_V042100")
                    .Append("/leftTargets-ordinaryLinks-uniqueWindows=").Append(left).Append('|').Append(links).Append('|').Append(windows);
                AppendCounts(b,projected);
            }

            internal void AppendPolicy(StringBuilder b,string scope,string policy)
            {
                b.Append("\nRIGHT_RETURN_POLICY_V042140/scope=").Append(scope).Append("/policy=").Append(policy)
                    .Append("/adjacentReviews-reboundSeeds=").Append(_reviews).Append('|').Append(_reboundSeeds);
                AppendCounts(b,policy!="210");
            }

            private void AppendCounts(StringBuilder b,bool projected)
            {
                b.Append("/seeded-altered-pairs-cleanZeroPairs=").Append(_seeded).Append('|').Append(_altered).Append('|').Append(_pairs).Append('|').Append(_cleanZeroPairs)
                    .Append("/nativePositive-altered-unresolved=").Append(_nativePositive).Append('|').Append(_positiveAltered).Append('|').Append(_positiveUnknown)
                    .Append("/nativePositiveUntouched=").Append(_nativePositive-_positiveAltered-_positiveUnknown)
                    .Append("/nativeNonzero-beforeAltered-afterAltered=").Append(_nonzeroBefore).Append('|').Append(_nonzeroAfter);
                if (projected) b.Append("/projectionVeto-windows-steps=").Append(_vetoedWindows).Append('|').Append(_vetoedSteps)
                    .Append("/bothStrictlyAboveMm=").Append(Mm(Return.StartAbove));
                b.Append("/maxSolves=").Append(Return.MaxSolves).Append("/authority=READ_ONLY/noLoadCredit=True");
            }
        }

        private void AppendReturns(StringBuilder b,ReadOnlySpan<int> leftWindows)
        {
            var all=new ReturnCohort();
            var linked=new ReturnCohort();
            var handoffAll=new HandoffTotals();
            var handoffLinked=new HandoffTotals();
            for (int index=0;index<_count;index++)
            {
                ref var w=ref _windows[index];
                bool steady=w.Kind==Start.Ordinary && w.Motion=="STEADY";
                bool hasLink=leftWindows.Contains(index);
                if (!steady && !hasLink) continue;

                var original=ReplayReturn(b,index,Return.Policy.Free);
                bool shared=original.Seed==0 || Return.AboveStart(original.SeedProjected);
                var projected=shared ? original : ReplayReturn(b,index,Return.Policy.Projected);
                // Only a projected veto can give 214 a different decision on the following PRE.
                var recheck=projected.Vetoes==0 ? projected : ReplayReturn(b,index,Return.Policy.Recheck);

                // One handoff trace per altered canonical seed, independent of the number of left links.
                if (recheck.Altered)
                {
                    var handoff=AppendReturnHandoff(b,index,recheck.Seed);
                    if (steady) handoffAll.Add(w,handoff);
                    if (hasLink) handoffLinked.Add(w,handoff);
                }

                int links=0;
                if (hasLink)
                    for (int l=0;l<leftWindows.Length;l++)
                    {
                        if (leftWindows[l]!=index) continue;
                        links++;
                        AppendReturnOutcome(b,_leftEnds[l].Origin,w,original,false,true);
                        AppendReturnOutcome(b,_leftEnds[l].Origin,w,projected,true,shared);
                    }

                ref var entry=ref _details[index*DetailLimit];
                bool hasHeight=RightFirstReadyRescue.Same(entry.Frame,w.First) && entry.Geometry!=null &&
                    !entry.GeometryReadFault && float.IsFinite(entry.Min);
                bool low=hasHeight && Return.LowEntry(entry.Min);
                if (steady) all.Add(links,w,low,original,projected,recheck);
                if (hasLink) linked.Add(links,w,low,original,projected,recheck);
                b.Append("\nRIGHT_RETURN_RECHECK_WINDOW_V042140/entry=").Append(w.First.Local)
                    .Append("/epoch-shared=").Append(w.First.Step.Epoch).Append('|').Append(w.First.Step.Sequence)
                    .Append("/ordinarySteady=").Append(steady).Append("/leftLinks=").Append(links)
                    .Append("/lowEntry=").Append(hasHeight ? low.ToString() : "NA").Append("/nativeShoeWrite=").Append(w.AnyRightWrite);
                string projectedTrace=shared ? "210" : "213";
                b.Append("/detailPolicies=210|").Append(projectedTrace).Append('|').Append(projected.Vetoes==0 ? projectedTrace : "214");
                AppendLane(b,"210",original);
                AppendLane(b,"213",projected);
                AppendLane(b,"214",recheck);
                b.Append("/vetoes-firstVeto-reviews-seedFromVeto=").Append(recheck.Vetoes).Append('|').Append(recheck.FirstVeto)
                    .Append('|').Append(recheck.Reviews).Append('|').Append(recheck.SeedFromVeto);
                if (recheck.Vetoes>0)
                    b.Append("/firstVetoFree-projMm=").Append(Mm(recheck.VetoFree)).Append('|').Append(Mm(recheck.VetoProjected));
                if (recheck.Reason==Return.End.NativeNonzero)
                    b.Append("/nonzeroPre-signedNs=").Append(recheck.NonzeroLocal).Append('|').Append(Number(recheck.NonzeroImpulse));
                b.Append("/lastCommand=").Append(recheck.Trial.State).Append("/lastRead=").Append(recheck.Read.State)
                    .Append("/nativeJoinedSteps-Ns=").Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA")
                    .Append("/nativeOutcome=").Append(Outcome(w)).Append("/authority=READ_ONLY/noLoadCredit=True");
            }
            linked.Original.AppendLinked(b,_leftCount,linked.Links,linked.Windows,false);
            linked.Projected.AppendLinked(b,_leftCount,linked.Links,linked.Windows,true);
            linked.Append(b,"LeftLinkedOrdinary");
            all.Append(b,"AllOrdinarySteady");
            handoffLinked.Append(b,"LeftLinkedOrdinary");
            handoffAll.Append(b,"AllOrdinarySteady");
        }

        // decision | first candidate PRE | last inspected PRE | issued solves | changed | first and second qualifying PRE
        private static void AppendLane(StringBuilder b,string policy,in Return.Lane lane)
        {
            b.Append("/p").Append(policy).Append('=').Append(lane.Reason).Append('|').Append(lane.Seed).Append('|')
                .Append(lane.Last).Append('|').Append(lane.Commands).Append('|').Append(lane.Altered)
                .Append('|').Append(lane.First).Append('|').Append(lane.Second);
        }

        private Return.Lane ReplayReturn(StringBuilder b,int index,Return.Policy policy)
        {
            ref var w=ref _windows[index];
            int count=Math.Min(w.Seen,DetailLimit), start=index*DetailLimit;
            var lane=new Return.Lane();
            Sample missing=default;
            for (int n=0;n<count && lane.Reason==Return.End.Open;n++)
            {
                ref var r=ref _details[start+n];
                if (!r.Frame.ClockValid) break;
                ref readonly var s=ref (_near==null ? ref missing : ref _near[start+n]);
                lane.Visit(r,s.Captured,s.Input,policy);
                if (!lane.DidRead && !lane.DidPlan && lane.ReviewFrom==0) continue;
                b.Append(policy switch { Return.Policy.Projected=>"\nRIGHT_RETURN_PROJECTED_STEP_V042130",
                    Return.Policy.Recheck=>"\nRIGHT_RETURN_RECHECK_STEP_V042140", _=>"\nRIGHT_RETURN_STEP_V042100" })
                    .Append("/entry-local-shared-source=").Append(w.First.Local).Append('|').Append(r.Frame.Local)
                    .Append('|').Append(r.Frame.Step.Sequence).Append('|').Append(r.Frame.Source.Sequence);
                b.Append("/nativeMin-pred-free-freePredMm=").Append(Mm(r.Min)).Append('|').Append(Mm(r.Pred))
                    .Append('|').Append(s.Input.State==LeftHandoffHeight.Status.Captured ? Mm(s.Input.FreeSole) : "NA")
                    .Append('|').Append(s.Input.State==LeftHandoffHeight.Status.Captured ? Mm(s.Input.FreeProjected) : "NA");
                if (lane.ReviewFrom!=0)
                {
                    ref var veto=ref _near[start+n-1].Input;
                    b.Append("/priorVeto-free-projMm=").Append(lane.ReviewFrom).Append('|').Append(Mm(veto.FreeSole)).Append('|').Append(Mm(veto.FreeProjected))
                        .Append("/priorReadableZero=True/base-gate-ready=").Append(r.Base).Append('|').Append(r.Gate).Append('|').Append(r.Ready)
                        .Append("/reboundSeed=").Append(lane.SeedFromVeto==lane.ReviewFrom).Append("/decision=").Append(lane.Reason);
                }
                if (lane.DidRead) { b.Append("/read-min-pred-gapMm="); ReadText(b,lane.Read); }
                if (lane.DidPlan)
                {
                    b.Append("/hipLR-ratio=").Append(Number(s.Input.Hips.LeftRatio)).Append('|').Append(Number(s.Input.Hips.RightRatio));
                    b.Append("/peerLoaded=").Append(s.Input.Right.Loaded);
                    b.Append("/kneeXYZ-base-selected="); LawText(b,s.Input.Knee);
                    b.Append("/shoeXYZ-base-selected="); LawText(b,s.Input.Ankle);
                    if (s.Input.State==LeftHandoffHeight.Status.Captured)
                    {
                        b.Append("/kneeNow-free-hardMm=").Append(Mm(s.Input.KneeGap.magnitude)).Append('|')
                            .Append(Mm(s.Input.FreeKnee.magnitude)).Append('|').Append(Mm(s.Input.Knee.Hard));
                        b.Append("/freeKneeXYZmm="); AppendReturnVector(b,s.Input.FreeKnee);
                        b.Append("/freeAnkleXYZmm="); AppendReturnVector(b,s.Input.FreeDelta);
                    }
                    b.Append("/trial-kneeAy-shoeAy-shinMm-shoeMm-min-pred-gap="); TrialText(b,lane.Trial);
                }
            }
            bool ordinaryEnd=w.End!=null && w.End.StartsWith("RELEASE",StringComparison.Ordinal) &&
                w.Seen==count && count>0 && lane.Last==_details[start+count-1].Frame.Local &&
                _details[start+count-1].Next==w.EndLocal && w.Boundary.Frame.Follows(_details[start+count-1].Frame);
            lane.Close(ordinaryEnd);
            return lane;
        }

        private static void AppendReturnVector(StringBuilder b,in UnityEngine.Vector3 v) =>
            b.Append(Mm(v.x)).Append('|').Append(Mm(v.y)).Append('|').Append(Mm(v.z));

        private static void AppendReturnOutcome(StringBuilder b,int left,in Window w,in Return.Lane lane,bool projected,bool shared)
        {
            b.Append(projected ? "\nRIGHT_RETURN_PROJECTED_WINDOW_V042130" : "\nRIGHT_RETURN_WINDOW_V042100")
                .Append("/left-entry=").Append(left).Append('|').Append(w.First.Local)
                .Append("/outcome=").Append(lane.Reason).Append("/seed-last-solves-first-second=").Append(lane.Seed).Append('|')
                .Append(lane.Last).Append('|').Append(lane.Commands).Append('|').Append(lane.First).Append('|').Append(lane.Second)
                .Append("/evidence=").Append(lane.Read.State).Append("/lastCommand=").Append(lane.Trial.State).Append("/altered=").Append(lane.Altered);
            if (projected)
            {
                b.Append("/sharedWith210=").Append(shared).Append("/vetoes-firstLocal-free-freeProjectedMm=")
                    .Append(lane.Vetoes).Append('|').Append(lane.FirstVeto).Append('|').Append(lane.FirstVeto>0 ? Mm(lane.VetoFree) : "NA")
                    .Append('|').Append(lane.FirstVeto>0 ? Mm(lane.VetoProjected) : "NA")
                    .Append("/seedFree-freeProjectedMm=").Append(lane.Seed>0 ? Mm(lane.SeedFree) : "NA")
                    .Append('|').Append(lane.Seed>0 ? Mm(lane.SeedProjected) : "NA");
            }
            if (lane.Reason==Return.End.NativeNonzero)
                b.Append("/nonzeroPre-signedNs=").Append(lane.NonzeroLocal).Append('|').Append(Number(lane.NonzeroImpulse));
            b.Append("/nativeJoinedSteps-Ns=").Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA")
                .Append("/nativeShoeWrite=").Append(w.AnyRightWrite).Append("/nativeOutcome=").Append(Outcome(w))
                .Append("/authority=READ_ONLY/noLoadCredit=True");
        }
    }
}
