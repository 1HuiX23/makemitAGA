using System.Text;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One decision per ordinary moving window. All fields used to choose exist before its solve.
    internal struct RightHighClearanceChoice
    {
        internal const int Required = 3;
        internal int Streak, Peak, FirstArmed, Armed, Examined, Unread, Pick, PickStreak, MissingNative;
        private LeftReleaseContact.Frame _last;
        private int _examinedAt;
        internal Near.Status LastFeasibility;
        internal void Pre(in Row row)
        {
            var f = row.Frame;
            if (Pick != 0 || (_last.Local == f.Local && _last.Step.Matches(f.Step))) return;
            if (!f.Follows(_last)) Streak = 0;
            _last = f;
            if (row.Base == null || row.Gate == null || !row.LoadsKnown ||
                (row.Gate is "WAIT_CLEARANCE" or "WAIT_PREDICTED_CLEARANCE" &&
                (row.Geometry != "GATE" || row.GeometryReadFault || !float.IsFinite(row.Min) || !float.IsFinite(row.Pred))))
                MissingNative++;
            bool qualified = NativeHigh(row);
            Streak = qualified ? Streak + 1 : 0;
            if (Streak > Peak) Peak = Streak;
            if (Streak < Required) return;
            if (FirstArmed == 0) FirstArmed = f.Local;
            Armed++;
        }

        internal static bool NativeHigh(in Row row)
        {
            var f=row.Frame;
            bool high = row.Gate == "WAIT_CLEARANCE" && row.Min > StanceLoadAdmission.MaxGapMeters ||
                row.Gate == "WAIT_PREDICTED_CLEARANCE" && row.Pred > StanceLoadAdmission.MaxGapMeters;
            return f.ClockValid && f.Continuity > 0 && f.FreshSequence && f.Step.Dt <= .1f &&
                float.IsFinite(f.Age) && f.Age >= 0f && f.Age <= StanceLoadAdmission.MaxAgeSeconds &&
                f.Floor != 0 && row.Formal && row.Authorized == f.Floor && row.Strong && row.Identity &&
                row.FivePoints && row.Geometry == "GATE" && !row.GeometryReadFault && row.Inside &&
                float.IsFinite(row.Min) && float.IsFinite(row.Pred) && row.Base == "READY" && row.Ready == 0 &&
                !row.Eligible && row.LoadsKnown && row.Loads == Load.Collider && high;
        }

        internal static bool Incomplete(Near.Status state) => state is Near.Status.NotExamined or Near.Status.MissingReceipt or Near.Status.Clock or
                Near.Status.Identity or Near.Status.Evidence or Near.Status.Law or Near.Status.Peer or
                Near.Status.HipBudget or Near.Status.Footprint;

        internal void Consider(int local, Near.Status state)
        {
            if (Pick != 0 || Streak < Required || local != _last.Local || local == _examinedAt) return;
            _examinedAt = local;
            Examined++;
            LastFeasibility = state;
            if (state == Near.Status.Shift) { Pick = local; PickStreak = Streak; }
            else if (Incomplete(state)) Unread++;
        }

        internal bool Complete => MissingNative == 0 && Examined == Armed && Unread == 0;
    }

    internal sealed partial class RightFormalLoadAudit
    {
        private readonly RightHighClearanceChoice[] _high;
        internal bool HighClearanceEnabled => _high != null;

        private void AppendHighClearance(StringBuilder b)
        {
            int moving=0, positive=0, protectedPositive=0, touched=0, chosen=0, pairs=0, gains=0, readyLosses=0, unresolved=0;
            int intervened=0;
            for (int i=0; i<_count; i++)
            {
                ref var w=ref _windows[i];
                if (!MovingOrdinary(w)) continue;
                if (w.AnyRightWrite) { intervened++; continue; }
                ref var choice=ref _high[i];
                moving++;
                int start=i*DetailLimit, end=start+System.Math.Min(w.Seen,DetailLimit);
                bool tail=w.Seen>DetailLimit && (w.FirstFull==0 || w.FirstFull>_details[end-1].Frame.Local);
                bool coverage=choice.Complete && (!tail || choice.Pick>0);
                bool nativePositive=w.Joined>0;
                bool nativeKnown=nativePositive || (w.Unknown==0 && w.Closed==w.Seen && w.End!=null);
                if (nativePositive) positive++;
                if (choice.Pick>0)
                {
                    chosen++;
                    if (nativePositive) touched++;
                    int j=start+choice.Pick-w.First.Local;
                    ref var seed=ref _near[j].Seed;
                    var first=Endpoint(j,end,seed);
                    bool continued=first.State==Near.Status.VerifiedGeometry && j+1<end && _near[j+1].HasFollow;
                    var follow=continued ? _near[j+1].Follow : default;
                    var second=continued ? Endpoint(j+1,end,follow) : EmptyRead(Near.Status.NotExamined);
                    bool pair=continued && second.State==Near.Status.VerifiedGeometry;
                    bool lostFirst=j+1<end && BrokeNativeReady(first,_details[j+1]);
                    bool lostSecond=continued && Changed(follow) && j+2<end && BrokeNativeReady(second,_details[j+2]);
                    int losses=(lostFirst ? 1 : 0)+(lostSecond ? 1 : 0);
                    readyLosses+=losses;
                    if (pair) { pairs++; if (nativeKnown && !nativePositive && coverage) gains++; }
                    b.Append("\nRIGHT_HIGH_CLEARANCE_PICK_V041940/origin-local-streak=").Append(w.First.Local).Append('|')
                        .Append(choice.Pick).Append('|').Append(choice.PickStreak).Append("/seed="); TrialText(b,seed);
                    b.Append("/read1="); ReadText(b,first); b.Append("/follow="); TrialText(b,follow);
                    b.Append("/read2="); ReadText(b,second);
                    b.Append("/verifiedLocals=").Append(first.State==Near.Status.VerifiedGeometry ? choice.Pick+1 : 0)
                        .Append('|').Append(pair ? choice.Pick+2 : 0).Append("/twoPRE=").Append(pair ? "CONDITIONAL" : "UNPROVEN").Append("/nativeReadyLosses=").Append(losses);
                }
                else if (nativePositive && coverage) protectedPositive++;
                if (!nativeKnown || !coverage) unresolved++;
                b.Append("\nRIGHT_HIGH_CLEARANCE_WINDOW_V041940/origin=").Append(w.First.Local)
                    .Append("/peakHigh-firstArmed-armed-examined-unread=").Append(choice.Peak).Append('|').Append(choice.FirstArmed)
                    .Append('|').Append(choice.Armed).Append('|').Append(choice.Examined).Append('|').Append(choice.Unread)
                    .Append("/missingNative-prefixOmitted=").Append(choice.MissingNative).Append('|').Append(tail)
                    .Append("/lastExaminedFeasibility=").Append(choice.LastFeasibility)
                    .Append("/end-local=").Append(w.End??"OPEN").Append('|').Append(w.EndLocal)
                    .Append("/pick=").Append(choice.Pick).Append("/nativeFirstJoined-count-Ns=").Append(w.FirstJoined)
                    .Append('|').Append(w.Joined).Append('|').Append(nativeKnown ? Number(w.JoinedImpulse) : "NA")
                    .Append("/nativeOutcome=").Append(nativePositive ? "JOINED" : nativeKnown ? "CLOSED_NO_JOIN" : "INCOMPLETE")
                    .Append("/positiveControl=").Append(!nativePositive ? "NA" : choice.Pick!=0 ? "TOUCHED" : coverage ? "REVIEWED_UNCHANGED" : "INCOMPLETE");
            }
            b.Append("\nRIGHT_HIGH_CLEARANCE_SUMMARY_V041940/moving-chosen-conditional-confirmedNoJoinGain=").Append(moving)
                .Append('|').Append(chosen).Append('|').Append(pairs).Append('|').Append(gains)
                .Append("/nativePositive-touched-reviewedUnchanged-incomplete=").Append(positive).Append('|').Append(touched)
                .Append('|').Append(protectedPositive).Append('|').Append(positive-touched-protectedPositive)
                .Append("/windowsWithIncompleteCoverageOrOutcome-droppedWindows-nativeFaults-nearFaults=")
                .Append(unresolved).Append('|').Append(_dropped).Append('|').Append(_faults).Append('|').Append(_nearFaults)
                .Append("/selectedNativeReadyLosses=").Append(readyLosses)
                .Append("/requiredHigh=3/choice=FIRST_FEASIBLE_SHIFT/noLoadCredit=True").Append("/excludedPhysicalWindows=").Append(intervened);
        }
    }
}
