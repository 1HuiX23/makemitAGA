using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Entry = MakemitAGA.ActiveRagdollLab.Physics.OrdinaryFootEntry;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Capture only value receipts while stepping. Replay the retained steady landings
    // after stop, including ordinary controls. Contact owners never consume these values.
    internal sealed partial class RightLandingPreparation
    {
        internal const int Capacity = 32, EventsPerKind = 48;
        internal enum Input { Missing, Free, Protected, StaleDrive }
        internal struct Frame
        {
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal int Local, Floor, Foot, Lower, Root, SourceContinuity, Depth;
            internal Phase Gait;
            internal Entry.Sample Entry;
            internal bool Steady, Active, Pre, Was, Miss, PendingMiss, Ordinary, Recovery;
            internal Input Mode;
            internal Body Body;
            internal bool Event => Miss || Ordinary;
            internal bool Eligible => Local > 0 && Entry.Local == Local && Entry.Floor == Floor && Floor != 0;
            internal Frame(in Tick t, int lower)
            {
                this = default;
                Step = t.Step; Source = t.Source.Clock; Local = t.Local; Floor = t.Floor; Foot = t.Body; Lower = lower;
                Root = t.Source.Root; SourceContinuity = t.Source.Continuity; Depth = t.NativeDepthLatch;
                Steady = string.Equals(t.Motion, "STEADY", StringComparison.OrdinalIgnoreCase);
                Gait = t.Phase; Entry = t.Entry; Active = t.Active; Was = t.Was; Pre = t.Precontact;
                Miss = t.Miss; PendingMiss = t.PendingMiss; Ordinary = t.Ordinary; Recovery = t.Recovery;
            }
        }
        private sealed class Landing
        {
            internal Frame[] Steps;
            internal bool Complete, Handoff, KnownInterval;
            internal int Exit, EarlierSpans, Exits;
            internal string Result;
            internal int Resolved;
        }

        private readonly Frame[] _history = new Frame[Capacity];
        private readonly List<Landing> _events = new List<Landing>();
        private Frame _last;
        private PhysicsStepContext _lastSlot;
        private int _head, _count, _ordinary, _miss, _droppedOrdinary, _droppedMiss, _breaks, _duplicates, _stale;
        private bool _complete, _sealed, _knownInterval;
        private int _exit, _earlierSpans, _exits;
        private Landing _pendingMiss;
        private string _report;

        private static bool Adjacent(in Frame a, in Frame b) =>
            a.Local + 1 == b.Local && a.Step.Epoch == b.Step.Epoch && a.Step.Sequence + 1 == b.Step.Sequence &&
            a.Floor == b.Floor && a.Foot == b.Foot && a.Lower == b.Lower && a.Root == b.Root &&
            a.SourceContinuity == b.SourceContinuity && b.Step.FixedTime >= a.Step.FixedTime && b.Step.UnscaledTime >= a.Step.UnscaledTime &&
            (b.Source.Sequence == a.Source.Sequence ? b.Source.Matches(a.Source) :
                b.Source.Sequence > a.Source.Sequence && b.Source.Time >= a.Source.Time);

        private void ResetHistory(bool complete) { _head = _count = 0; _complete = complete; }
        // Qualification is observable before the issue: a real precontact pair has closed
        // without handing over to formal contact. A later reopening terminates the free model.
        internal bool NeedsPose(in Frame s) => s.Steady && !s.Pre && !s.Recovery &&
            (_exit != 0 || (_last.Pre && !s.Active)) && (s.Event || (!s.Active && !s.PendingMiss));

        private void DiscardFreeSpan()
        {
            if (_exit != 0 && _count > 0) _earlierSpans++;
            ResetHistory(true);
        }
        private void BeginInterval(bool known)
        {
            ResetHistory(known);
            _knownInterval = known; _exit = _earlierSpans = _exits = 0;
        }
        private void Resolve(string outcome, int local)
        {
            if (_pendingMiss == null) return;
            _pendingMiss.Result = outcome; _pendingMiss.Resolved = local; _pendingMiss = null;
        }
        internal void Reject(in PhysicsStepContext step)
        {
            if (_sealed) return;
            if (step.Valid && _lastSlot.Valid && (step.Epoch < _lastSlot.Epoch ||
                (step.Epoch == _lastSlot.Epoch && step.Sequence < _lastSlot.Sequence))) { _stale++; return; }
            if (step.Valid) _lastSlot = step;
            Cut();
        }
        private void Cut()
        {
            if (_sealed) return;
            if (_last.Local != 0) _breaks++;
            Resolve("Discontinuity", 0);
            BeginInterval(false); _last = default;
        }
        internal void Observe(in Frame s)
        {
            if (_sealed) return;
            if (!s.Step.Valid) { Cut(); return; }
            if (_lastSlot.Valid)
            {
                if (s.Step.Epoch < _lastSlot.Epoch || (s.Step.Epoch == _lastSlot.Epoch && s.Step.Sequence < _lastSlot.Sequence))
                { _stale++; return; }
                if (s.Step.Epoch == _lastSlot.Epoch && s.Step.Sequence == _lastSlot.Sequence)
                {
                    if (_last.Local != 0 && s.Step.Matches(_last.Step) && s.Source.Matches(_last.Source) && s.Local == _last.Local &&
                        s.Foot == _last.Foot && s.Lower == _last.Lower && s.Floor == _last.Floor && s.Root == _last.Root &&
                        s.SourceContinuity == _last.SourceContinuity && s.Gait == _last.Gait && s.Ordinary == _last.Ordinary &&
                        s.Miss == _last.Miss && s.PendingMiss == _last.PendingMiss && s.Recovery == _last.Recovery &&
                        s.Active == _last.Active && s.Pre == _last.Pre)
                        _duplicates++;
                    else Cut();
                    return;
                }
            }
            // Even a conflicting or rejected slot cannot later supply a new landing at the same step.
            _lastSlot = s.Step;
            if (!s.Source.Valid || s.Source.Epoch != s.Step.Epoch || s.Step.SourceSequence != s.Source.Sequence ||
                s.Local <= 0 || s.Floor == 0 || s.Foot == 0 || s.Lower == 0 || s.Foot == s.Lower || s.Root == 0)
            { Cut(); return; }
            bool consecutive = _last.Local != 0 && Adjacent(_last, s);
            if (!consecutive) Cut();
            bool handoff = consecutive && _last.Pre && s.Ordinary && s.Active;
            bool newSwing = consecutive && LandingWindowOutcomes.StartsNewSwing(s.Gait, _last.Gait);
            if (s.Recovery) Resolve("Recovered", s.Local);
            else if (s.Miss || !s.PendingMiss || newSwing) Resolve("HoldEnded", s.Local);
            if (consecutive && (_last.Active || _last.Event || _last.PendingMiss)) BeginInterval(true);
            if (newSwing || s.Pre)
            {
                DiscardFreeSpan();
                _exit = 0;
            }
            if (consecutive && _last.Pre && !s.Pre && !s.Active)
            {
                _exit = s.Local; _exits++;
                ResetHistory(true);
            }
            if (!s.Steady) DiscardFreeSpan();
            if (s.Steady && (s.Event || (_exit != 0 && !s.Active && !s.Pre && !s.PendingMiss)))
            {
                if (_count == Capacity) _complete = false;
                else _count++;
                _history[_head] = s;
                _head = (_head + 1) % Capacity;
                if (s.Event) Save(s, handoff);
            }
            else ResetHistory(_knownInterval || _exit != 0);
            _last = s;
        }

        private void Save(in Frame s, bool handoff)
        {
            int n = s.Miss ? ++_miss : ++_ordinary;
            if (n > EventsPerKind) { if (s.Miss) _droppedMiss++; else _droppedOrdinary++; return; }
            var e = new Landing { Steps = new Frame[_count], Complete = _complete, Handoff = handoff, KnownInterval = _knownInterval,
                Exit = _exit, EarlierSpans = _earlierSpans, Exits = _exits,
                Result = s.Miss ? "Pending" : "Ordinary", Resolved = s.Miss ? 0 : s.Local };
            for (int i = 0; i < _count; i++) e.Steps[i] = _history[(_head - _count + Capacity + i) % Capacity];
            _events.Add(e);
            if (s.Miss) _pendingMiss = e;
        }
        internal void Seal()
        {
            if (_sealed) return;
            Resolve("TraceEnded", 0); _sealed = true;
        }
        internal void Append(StringBuilder b)
        {
            b.Append("\nRIGHT_PREPARATION_V041840/steadyOrdinary-miss=").Append(_ordinary).Append('|').Append(_miss)
                .Append("/omittedOrdinary-miss=").Append(_droppedOrdinary).Append('|').Append(_droppedMiss)
                .Append("/breaks-duplicates-stale=").Append(_breaks).Append('|').Append(_duplicates).Append('|').Append(_stale)
                .Append("/historySteps=").Append(Capacity).Append("/replay=MEASURED_COM_AND_EXTERNAL_RESPONSE/physicalWrites=0");
            if (!_sealed) return;
            if (_report == null)
            {
                var events = new StringBuilder();
                foreach (var e in _events)
                {
                    int start = events.Length;
                    try { Replay(e, events); }
                    catch (Exception ex)
                    {
                        events.Length = start;
                        AppendKey(events, e.Steps[e.Steps.Length - 1]);
                        events.Append("/nativeOutcome=").Append(e.Result).Append("/decision=ReplayFault/reason=").Append(ex.GetType().Name);
                    }
                }
                _report = events.ToString();
            }
            b.Append(_report);
        }

        private static string N(float x) => float.IsFinite(x) ? x.ToString("G7", CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float x) => N(x * 1000f);
        private static void AppendKey(StringBuilder b, in Frame end)
        {
            b.Append("\nRIGHT_PREPARATION_EVENT_V041840/epoch-shared-local-source-floor=").Append(end.Step.Epoch).Append('|')
                .Append(end.Step.Sequence).Append('|').Append(end.Local).Append('|').Append(end.Source.Sequence).Append('|').Append(end.Floor);
        }
        private static bool NativeMatches(Frame[] rows)
        {
            var trail = new Entry.Trail();
            for (int i = 0; i < rows.Length; i++)
            {
                ref var s = ref rows[i];
                if (!s.Eligible) { trail = default; continue; }
                if (!float.IsFinite(s.Entry.NativeSole)) return false;
                var decision = trail.Observe(s.Entry, s.Entry.NativeInside, s.Entry.NativeSole);
                if (decision == Entry.Decision.Waiting) continue;
                return i == rows.Length - 1 && (s.Miss ? decision == Entry.Decision.Miss && trail.DepthLatch == s.Depth :
                    decision == Entry.Decision.Ordinary && s.Ordinary);
            }
            return false;
        }
        private static void Replay(Landing e, StringBuilder b)
        {
            var rows = e.Steps;
            var end = rows[rows.Length - 1];
            AppendKey(b, end);
            b.Append("/first-depth-resolved=").Append(end.Miss ? "FirstMiss" : "Ordinary").Append('|').Append(end.Depth)
                .Append('|').Append(e.Resolved).Append("/nativeOutcome=").Append(e.Result)
                .Append("/firstRetainedLocal=").Append(rows[0].Local).Append("/completeStart=").Append(e.Complete);
            b.Append("/exitLocal-exits-earlierFreeSpans=").Append(e.Exit).Append('|').Append(e.Exits).Append('|').Append(e.EarlierSpans)
                .Append("/historyFromPreviousFormal=").Append(e.KnownInterval);
            if (e.Handoff)
            {
                b.Append("/decision=").Append(e.EarlierSpans > 0 ? "HandoffAfterEarlierFreeSpan" :
                    e.KnownInterval ? "ProtectedPrecontactHandoff" : "HandoffWithUnknownPrefix");
                return;
            }
            if (e.Exit == 0)
            {
                b.Append("/decision=").Append(e.EarlierSpans > 0 ? "EarlierFreeSpanEnded" :
                    e.KnownInterval ? "NoPrecontactExit" : "UnknownPrefix");
                return;
            }
            var state = Offset.Zero;
            bool expected = NativeMatches(rows);
            var trial = new Entry.Trail();
            var trialDecision = Entry.Decision.Waiting;
            int firstTrial = 0, firstAdd = 0, adds = 0, reads = 0, clock = 0;
            float maxError = 0f, peakGapError = 0f;
            float worstMarginAfterError = float.PositiveInfinity;
            string cut = null;
            var details = new StringBuilder();
            for (int i = 0; i < rows.Length; i++)
            {
                ref var s = ref rows[i];
                var observed = new Placement { Inside = s.Entry.NativeInside, Sole = s.Entry.NativeSole };
                bool safeUpper = true;
                if (s.Eligible && (!s.Body.Measured || !RightKneePivot.Near(s.Body.Pose.Box.Box, s.Entry.NativeSole) ||
                    Read(s.Body, Offset.Zero).Inside != s.Entry.NativeInside))
                { cut = "NativeGeometryMismatch"; clock = s.Local; break; }
                if (i > 0)
                {
                    ref var issued = ref rows[i-1];
                    if (issued.Mode != Input.Free || !s.Body.Measured || !SameGeometry(issued.Body, s.Body))
                    { cut = issued.Mode == Input.Free ? "MissingGeometry" : issued.Mode.ToString(); clock = issued.Local; break; }
                    if (!Issue(issued.Body, state, out var prediction))
                    { cut = prediction.Reason == Choice.BudgetExceeded ? "BudgetExceeded" : "InvalidCommand"; clock = issued.Local; break; }
                    state = prediction.Next;
                    observed = Read(s.Body, state);
                    float actual = s.Body.Pose.Box.Box, gap = s.Body.Pose.Gap;
                    float error = Math.Abs(prediction.Native.At.Sole - actual);
                    reads++; maxError = Math.Max(maxError, error);
                    peakGapError = Math.Max(peakGapError, Math.Abs(prediction.Native.At.Gap - gap));
                    if (prediction.Reason == Choice.Applied) { if (firstAdd == 0) firstAdd = issued.Local; adds++; }
                    WriteStep(details, issued, s, prediction, observed);
                    if (state.Changed)
                    {
                        if (!observed.Inside || !prediction.Trial.At.Inside || observed.Gap > GapLimit || prediction.Trial.At.Gap > GapLimit)
                        { cut = "FootprintOrAnkleGap"; clock = s.Local; break; }
                        if (s.Eligible)
                        {
                            float min = Math.Min(observed.Sole, prediction.Trial.At.Sole), max = Math.Max(observed.Sole, prediction.Trial.At.Sole);
                            float heightMargin = Math.Min(min + FootContactGeometryLimits.OrdinaryPenetrationMeters,
                                FootContactGeometryLimits.RecoveryMaxGapMeters - max) - error;
                            float gapMargin = GapLimit - Math.Max(observed.Gap, prediction.Trial.At.Gap) - Math.Abs(prediction.Native.At.Gap - gap);
                            worstMarginAfterError = Math.Min(worstMarginAfterError, Math.Min(heightMargin, gapMargin));
                        }
                        safeUpper = prediction.Trial.At.Sole <= FootContactGeometryLimits.RecoveryMaxGapMeters;
                        // For a changed trajectory both the issued forecast and the read conditioned on
                        // the measured next COM must clear the lower bound during native qualification.
                        safeUpper &= observed.Sole <= FootContactGeometryLimits.RecoveryMaxGapMeters;
                        observed.Sole = Math.Min(observed.Sole, prediction.Trial.At.Sole);
                    }
                }
                if (!s.Eligible) { trial = default; continue; }
                trialDecision = trial.Observe(s.Entry, state.Changed ? observed.Inside && safeUpper : s.Entry.NativeInside,
                    state.Changed ? observed.Sole : s.Entry.NativeSole);
                // A previous hypothetical contact would change all subsequent physical solves.
                if (trialDecision != Entry.Decision.Waiting) { firstTrial = s.Local; break; }
            }
            bool buffered = float.IsFinite(worstMarginAfterError) && worstMarginAfterError >= LandingFootTraction.LandingMargin;
            string verdict;
            if (cut != null) verdict = "Incomplete";
            else if (!e.Complete) verdict = "LeftCensored";
            else if (!expected) verdict = "NativeMismatch";
            else if (adds == 0) verdict = "NoChange";
            else if (trialDecision == Entry.Decision.Ordinary)
                verdict = !end.Miss ? "PreservedOrdinary" : buffered ? "WouldEnter" : "WouldEnterThinMargin";
            else if (firstTrial != 0 && firstTrial < end.Local) verdict = "EarlierMiss";
            else if (end.Ordinary) verdict = "LostOrdinary";
            else verdict = trialDecision == Entry.Decision.Miss ? "DepthLatched" : "WaitingForQualification";
            bool isolated = e.KnownInterval && e.EarlierSpans == 0;
            b.Append("/decision=").Append(!isolated && verdict == "WouldEnter" ? "WouldEnterWithPriorUncertainty" : verdict)
                .Append("/isolatedWindow=").Append(isolated)
                .Append("/cut-local=").Append(cut ?? "None").Append('|').Append(clock)
                .Append("/reads-adds-firstAdd=").Append(reads).Append('|').Append(adds).Append('|').Append(firstAdd)
                .Append("/nativeMatch=").Append(expected).Append("/trialFirst-depth-ready=").Append(firstTrial)
                .Append('|').Append(trial.DepthLatch).Append('|').Append(trial.ReadySamples)
                .Append("/minEligibleMarginAfterErrorMm=").Append(Mm(worstMarginAfterError))
                .Append("/maxIssuedSole-gapErrorMm=").Append(reads != 0 ? Mm(maxError) : "NA").Append('|')
                .Append(reads != 0 ? Mm(peakGapError) : "NA").Append(details);
        }
        private static bool SameGeometry(in Body a, in Body b) =>
            RightThighTracking.Same(a.Pose.Box.Center, b.Pose.Box.Center) && RightThighTracking.Same(a.Pose.Box.Half, b.Pose.Box.Half) &&
            RightThighTracking.Same(a.Pose.Box.FloorCenter, b.Pose.Box.FloorCenter) && RightThighTracking.Same(a.Pose.Box.FloorHalf, b.Pose.Box.FloorHalf) &&
            RightThighTracking.Same(Quaternion.Inverse(a.Pose.Box.FootR) * (a.Pose.Box.FootAnkle - a.Pose.Com),
                Quaternion.Inverse(b.Pose.Box.FootR) * (b.Pose.Box.FootAnkle - b.Pose.Com)) &&
            RightThighTracking.Same(Quaternion.Inverse(a.LowerR) * (a.Pose.Box.LowerAnkle - a.LowerCom),
                Quaternion.Inverse(b.LowerR) * (b.Pose.Box.LowerAnkle - b.LowerCom));

        private static void WriteStep(StringBuilder d, in Frame issue, in Frame read, in Prediction p, in Placement conditioned)
        {
            d.Append("\nP184/issue-read=").Append(issue.Local).Append('|').Append(read.Local)
                .Append("/choice=").Append(p.Reason).Append("/delta-netNm-relativeA=").Append(N(p.AddedTorque.magnitude)).Append('|')
                .Append(N(p.NetTorque)).Append('|').Append(N(p.RelativeAcceleration))
                .Append("/native-trialForecastMm=").Append(Mm(p.Native.At.Sole)).Append('|').Append(Mm(p.Trial.At.Sole))
                .Append("/actual-conditionedMm=").Append(Mm(read.Body.Pose.Box.Box)).Append('|').Append(Mm(conditioned.Sole))
                .Append("/native-trialForecastGapMm=").Append(Mm(p.Native.At.Gap)).Append('|').Append(Mm(p.Trial.At.Gap))
                .Append("/forecastGain-readGainMm=").Append(Mm(p.Trial.At.Sole - p.Native.At.Sole)).Append('|')
                .Append(Mm(conditioned.Sole - read.Body.Pose.Box.Box))
                .Append("/actual-conditionedGapMm=").Append(Mm(read.Body.Pose.Gap)).Append('|').Append(Mm(conditioned.Gap))
                .Append("/entry-held-legacy=").Append(read.Eligible ? 1 : 0).Append('|')
                .Append(read.Eligible && read.Entry.IdentityHeld ? 1 : 0).Append('|').Append(read.Eligible && read.Entry.LegacyReady ? 1 : 0);
        }
    }
}
