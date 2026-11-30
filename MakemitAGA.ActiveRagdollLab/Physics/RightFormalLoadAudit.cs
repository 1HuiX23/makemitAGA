using System;
using System.Globalization;
using System.Text;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // PRE is captured after all leg loads have been scheduled. Callbacks belong to that PRE.
    // Only the next adjacent PRE on the same body and floor closes its solve.
    internal sealed partial class RightFormalLoadAudit
    {
        internal const int WindowLimit = 64, DetailLimit = 32;
        internal enum Start { None, Ordinary, Recovery, CarryIn }
        internal struct Step
        {
            internal Frame Frame;
            internal int Authorized, LinkedPrecontact, Ready;
            internal bool Formal, Eligible, Strong, Identity, FivePoints, Inside, GeometryReadFault, ShoeWriteAttempt;
            internal RightReturnHandoff.Write ShoeWrite;
            internal string Motion, Gait, Life, Base, Gate, Geometry;
            internal float Min, Pred, GapY, GapXZ;
            internal Load Loads;
            internal bool LoadsKnown;
            internal int Enter, Stay, Exit, Unread, Nonzero, Rejected, Next;
            internal double Impulse;
            internal bool HasReading => Enter + Stay > Unread;
            internal bool Full => LoadsKnown && Loads == Load.Full && Eligible && Gate != null && Base == "READY";
            internal bool ClosedFullHit => Next > 0 && Full && Nonzero > 0 && Unread == 0 && Rejected == 0 && Exit == 0;
            internal bool Joined => ClosedFullHit && Impulse != 0d;
        }

        private struct Window
        {
            internal bool RightWriteAttempt, EarlyWriteAttempt;
            internal bool AnyRightWrite => RightWriteAttempt || EarlyWriteAttempt;
            internal Start Kind;
            internal Frame First;
            internal int PriorPrecontact, Seen, Closed, Unknown, WithNonzero, Full, Joined, CancelledFull;
            internal int FirstCallback, FirstBaseReady, FirstBase, FirstBlock, FirstReady, FirstLostReady, FirstEligible, FirstFull, FirstNonzero, FirstJoined;
            internal int PreviousReady, EndLocal;
            internal string Motion, End, FirstBaseReason, FirstBlockReason;
            internal double JoinedImpulse;
            internal Step Last, Boundary, BlockWitness, LostWitness, JoinedWitness;
        }

        private struct Event
        {
            internal Frame Frame;
            internal string Kind;
            internal int Origin;
        }

        private readonly Window[] _windows = new Window[WindowLimit];
        private readonly Step[] _details = new Step[WindowLimit * DetailLimit];
        private readonly Event[] _leftEnds = new Event[LeftHandoffAudit.MaxWindows];
        private readonly Event[] _rightEntries = new Event[2 * WindowLimit];
        private int _count, _active = -1, _dropped, _invalid, _faults;
        private int _leftCount, _rightCount, _leftOmitted, _rightOmitted;
        private Step _pending;
        private Frame _lastPre, _lastRightOpportunity;
        private bool _lastPreFormal;
        private int _lastPreAuthorized;
        private bool _inside, _sealed;
        internal bool Following => !_sealed && _inside;
        internal bool Listening => !_sealed && _active >= 0;
        internal RightFirstReadyRescue FirstReady { get; }
        internal RightBeforeFirstAudit BeforeFirst { get; }
        internal RightLandingPhaseAudit LandingPhase { get; }
        internal bool ListeningForCallbacks => Listening || FirstReady?.Tracking==true || BeforeFirst?.Tracking==true;
        internal void UnmatchedCallback()
        {
            if (Listening) _pending.Rejected++;
            FirstReady?.UnmatchedCallback();
            BeforeFirst?.UnmatchedCallback();
        }
        internal void NoteFirstReady(in MakemitAGA.ActiveRagdollLab.Runtime.PhysicsStepContext step,int local, RightFirstReadyRescue.Result result)
        {
            BeforeFirst?.NotePhysical(step,local,result);
            if (RightFirstReadyRescue.WroteOrAttempted(result))
                NoteShoeWrite(step,local,false,result==RightFirstReadyRescue.Result.Applied && FirstReady!=null ?
                    FirstReady.AppliedShoe(_pending.Frame) : default);
        }
        internal void NoteShoeWrite(in MakemitAGA.ActiveRagdollLab.Runtime.PhysicsStepContext step,int local,bool beforeFirst,in RightReturnHandoff.Write write)
        {
            if (!Listening || _pending.Frame.Local!=local || !_pending.Frame.Step.Matches(step)) return;
            if (beforeFirst) _windows[_active].EarlyWriteAttempt=true;
            else _windows[_active].RightWriteAttempt=true;
            // Ambiguous multiple attempts, absent ownership and failed publication keep no usable receipt.
            _pending.ShoeWrite=_pending.ShoeWriteAttempt ? default : write;
            _pending.ShoeWriteAttempt=true;
        }
        internal bool WantsDetail(bool starts) => !_sealed && (starts || !_inside
            ? _count < WindowLimit : _active >= 0 && _windows[_active].Seen < DetailLimit);

        internal void NoteLeftRelease(int origin, in Frame frame)
        {
            if (_sealed || origin <= 0) return;
            if (_leftCount == _leftEnds.Length) { _leftOmitted++; return; }
            LandingPhase?.Release(origin,frame);
            _leftEnds[_leftCount++] = new Event { Frame = frame, Origin = origin };
        }

        private static bool Earlier(in Frame frame,in Frame last) => last.ClockValid &&
            (frame.Step.Epoch<last.Step.Epoch || frame.Step.Epoch==last.Step.Epoch && frame.Step.Sequence<last.Step.Sequence);

        internal void NoteRightOpportunity(in Frame frame, bool firstMiss)
        {
            if (_sealed) return;
            // First misses may be reported without a formal PRE. The opposite-foot lookup consumes
            // these events in time order, including after its fixed-size detail buffer fills.
            if (frame.ClockValid)
            {
                if (Earlier(frame,_lastPre) || Earlier(frame,_lastRightOpportunity) ||
                    RightFirstReadyRescue.Same(frame,_lastRightOpportunity)) return;
                _lastRightOpportunity=frame;
                LandingPhase?.Opportunity(frame,firstMiss);
            }
            if (_rightCount == _rightEntries.Length) { _rightOmitted++; return; }
            _rightEntries[_rightCount++] = new Event { Frame = frame, Kind = firstMiss ? "FirstMiss" : "Ordinary" };
        }

        internal void Pre(in Step row, Start start = Start.None, RightFootPrecontact.EntryProof entryProof=default)
        {
            if (_sealed) return;
            // All ledgers consume the same monotonic PRE. Keep the last stamp even after a release
            // or the detail cap, so an older PRE cannot reopen the closed ordinary window.
            ref readonly var f=ref row.Frame;
            if (f.ClockValid)
            {
                if (Earlier(f,_lastPre)) return;
                if (RightFirstReadyRescue.Same(f,_lastPre) && row.Formal==_lastPreFormal && row.Authorized==_lastPreAuthorized) return;
                _lastPre=f; _lastPreFormal=row.Formal; _lastPreAuthorized=row.Authorized;
            }
            FirstReady?.Pre(row,start,entryProof);
            BeforeFirst?.Pre(row,start,entryProof);
            bool newEntry = start == Start.Ordinary || start == Start.Recovery;
            bool valid = row.Frame.ClockValid && row.Frame.Floor != 0 &&
                (!row.Formal || row.Authorized == row.Frame.Floor);
            if (_active >= 0)
            {
                bool follows = valid && row.Frame.Follows(_pending.Frame);
                FinishSolve(follows && !newEntry ? row.Frame.Local : 0);
                if (!follows) End("IDENTITY_OR_CLOCK_BREAK", row.Frame.Local);
                else if (newEntry) End("RESTART", row.Frame.Local);
                else if (!row.Formal)
                {
                    _windows[_active].Boundary = row;
                    End(row.Life ?? "RELEASE", row.Frame.Local);
                }
            }
            if (!row.Formal) { _inside = false; return; }
            if (!valid) { _invalid++; _inside = false; return; }
            if (_active < 0)
            {
                if (_inside && !newEntry) return; // The whole over-capacity window was counted on entry.
                _inside = true;
                if (_count == WindowLimit) { _dropped++; return; }
                _active = _count++;
                _windows[_active] = new Window {
                    Kind = newEntry ? start : Start.CarryIn, First = row.Frame,
                    Motion = row.Motion, PriorPrecontact = row.LinkedPrecontact
                };
            }
            _pending = row;
            ref var window = ref _windows[_active];
            window.Seen++;
            if (HighClearanceEnabled && window.Seen <= DetailLimit && window.FirstFull == 0 && !row.Full && MovingOrdinary(window))
                _high[_active].Pre(row);
        }

        private static bool SameBodySource(in Frame a, in Frame b) =>
            a.Root == b.Root && a.Body == b.Body && a.Continuity == b.Continuity && a.Source.Matches(b.Source);

        internal void Callback(in Frame receipt, int support, bool preview, string phase, float signedNormalNs)
        {
            FirstReady?.Callback(receipt,support,preview,phase,signedNormalNs);
            BeforeFirst?.Callback(receipt,support,preview,phase,signedNormalNs);
            if (Listening) RegisterCallback(ref _pending,receipt,support,preview,phase,signedNormalNs);
        }

        internal static void RegisterCallback(ref Step pending,in Frame receipt,int support,bool preview,string phase,float signedNormalNs)
        {
            // receipt.Floor was sampled before the lifecycle. A new formal pair can have had
            // no former authority. Match its actual callback collider against the post-lifecycle PRE.
            if (preview || support == 0 || support != pending.Authorized || support != pending.Frame.Floor ||
                receipt.Local != pending.Frame.Local || !receipt.Step.Matches(pending.Frame.Step) ||
                !SameBodySource(receipt, pending.Frame))
            { pending.Rejected++; return; }
            if (phase == "EXIT") { pending.Exit++; return; }
            if (phase == "ENTER") pending.Enter++;
            else if (phase == "STAY") pending.Stay++;
            else return;
            if (!float.IsFinite(signedNormalNs)) { pending.Unread++; return; }
            pending.Impulse += signedNormalNs;
            if (signedNormalNs != 0f) pending.Nonzero++;
        }

        private void FinishSolve(int next)
        {
            ref var w = ref _windows[_active];
            ref var s = ref _pending;
            s.Next = next;
            int local = s.Frame.Local;
            if (w.FirstCallback==0 && s.Enter+s.Stay>0) w.FirstCallback=local;
            if (w.FirstBaseReady==0 && s.Base=="READY") w.FirstBaseReady=local;
            if (next > 0) w.Closed++;
            if (next == 0 || s.Gate == null || !s.LoadsKnown || !s.HasReading || s.Unread > 0 || s.Rejected > 0 || s.Exit > 0)
                w.Unknown++;
            if (s.Base != null && s.Base != "READY" && w.FirstBase == 0)
            { w.FirstBase = local; w.FirstBaseReason = s.Base; }
            if (s.Base == "READY" && s.Gate != null && s.Gate.StartsWith("WAIT_", StringComparison.Ordinal) &&
                s.Gate != "WAIT_TWO_FIXED_SAMPLES" && w.FirstBlock == 0)
            { w.FirstBlock = local; w.FirstBlockReason = s.Gate; w.BlockWitness = s; }
            if (s.Gate != null && s.Ready == 1 && w.FirstReady == 0) w.FirstReady = local;
            if (s.Gate != null && s.Ready == 0 && w.PreviousReady == 1 && w.FirstLostReady == 0)
            { w.FirstLostReady = local; w.LostWitness = s; }
            w.PreviousReady = s.Gate != null ? s.Ready : -1;
            if (s.Eligible && w.FirstEligible == 0) w.FirstEligible = local;
            if (s.Full) { w.Full++; if (w.FirstFull == 0) w.FirstFull = local; }
            if (s.Nonzero > 0) { w.WithNonzero++; if (w.FirstNonzero == 0) w.FirstNonzero = local; }
            if (s.ClosedFullHit && s.Impulse == 0d) w.CancelledFull++;
            if (s.Joined)
            {
                w.Joined++; w.JoinedImpulse += s.Impulse;
                if (w.FirstJoined == 0) { w.FirstJoined = local; w.JoinedWitness = s; }
            }
            if (w.Seen <= DetailLimit) _details[_active * DetailLimit + w.Seen - 1] = s;
            w.Last = s;
        }

        private void End(string reason, int local)
        {
            ref var w = ref _windows[_active];
            w.End = reason; w.EndLocal = local;
            _active = -1; _inside = false;
        }

        internal void Fault()
        {
            if (_sealed) return;
            FirstReady?.Break(false);
            BeforeFirst?.Break(false);
            _faults++;
            if (_active >= 0) { FinishSolve(0); End("READ_FAULT", 0); }
            _inside = false;
        }

        internal void Seal()
        {
            if (_sealed) return;
            LandingPhase?.Seal();
            FirstReady?.Break(true);
            BeforeFirst?.Break(true);
            if (_active >= 0) { FinishSolve(0); End("OPEN_AT_STOP", 0); }
            _sealed = true;
        }

        internal static string Number(double v) => double.IsFinite(v) ? v.ToString("G9", CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => Number(v * 1000f);
        private static void AppendGeometryAndIdentity(StringBuilder b, in Step s)
        {
            b.Append("/epoch-shared-local-source=").Append(s.Frame.Step.Epoch).Append('|').Append(s.Frame.Step.Sequence)
                .Append('|').Append(s.Frame.Local).Append('|').Append(s.Frame.Source.Sequence)
                .Append("/stepMs-ageMs=").Append(Mm(s.Frame.Step.Dt)).Append('|').Append(Mm(s.Frame.Age))
                .Append("/motion-gait-strong-identity-five=").Append(s.Motion ?? "NA").Append('|').Append(s.Gait ?? "NA")
                .Append('|').Append(s.Strong).Append('|').Append(s.Identity).Append('|').Append(s.FivePoints)
                .Append("/geometry-inside-minMm-predMm=").Append(s.Geometry ?? "NONE").Append('|')
                .Append(s.Geometry == null ? "NA" : s.Inside.ToString()).Append('|').Append(Mm(s.Min)).Append('|').Append(Mm(s.Pred))
                .Append("/geometryReadFault=").Append(s.GeometryReadFault)
                .Append("/ankleGapMm=").Append(Mm(s.Frame.Gap)).Append("/ankleSignedYmm=").Append(Mm(s.GapY))
                .Append("/anklePlanarMm=").Append(Mm(s.GapXZ));
        }

        private static void AppendStep(StringBuilder b, int origin, in Step s, string witness = null)
        {
            b.Append(witness == null ? "\nRIGHT_FORMAL_LOAD_STEP_V041920/origin=" : "\nRIGHT_FORMAL_LOAD_WITNESS_V041920/origin=").Append(origin)
                .Append("/detail=").Append(witness ?? "STEP");
            AppendGeometryAndIdentity(b, s);
            b.Append("/base=").Append(s.Base ?? "NA")
                .Append("/gate-ready-eligible=").Append(s.Gate ?? "NA").Append('|')
                .Append(s.Gate == null ? "NA" : s.Ready.ToString(CultureInfo.InvariantCulture)).Append('|')
                .Append(s.Gate == null ? "NA" : s.Eligible.ToString())
                .Append("/loadMask=").Append(s.LoadsKnown ? ((int)s.Loads).ToString(CultureInfo.InvariantCulture) : "NA")
                .Append("/enter-stay-exit-nonzero-unread-rejected=").Append(s.Enter).Append('|').Append(s.Stay).Append('|')
                .Append(s.Exit).Append('|').Append(s.Nonzero).Append('|').Append(s.Unread).Append('|').Append(s.Rejected)
                .Append("/readableSignedNormalNs=").Append(s.HasReading ? Number(s.Impulse) : "NA")
                .Append("/nextLocal-closedJoined=").Append(s.Next).Append('|').Append(s.Joined);
        }

        private static string Outcome(in Window w)
        {
            if (w.Joined > 0) return "CLOSED_LOADED_IMPULSE";
            if (w.Kind == Start.CarryIn || w.Unknown > 0 || w.End == null) return "INCOMPLETE";
            if (w.WithNonzero == 0) return "READABLE_ZERO_ONLY";
            if (w.CancelledFull > 0) return "NET_ZERO_AT_FULL_LOAD";
            return "NONZERO_WITHOUT_FULL_LOAD";
        }

        // Match a measured paired-foot boundary to the native ledger only after sealing.
        // The two observers own independent continuity counters; compare both exact clocks,
        // body, root, floor and local solve instead of equating their generation numbers.
        internal string AppendIntervalLoad(StringBuilder b,in MakemitAGA.ActiveRagdollLab.Runtime.PhysicsStepContext step,
            in MakemitAGA.ActiveRagdollLab.Runtime.SourceStepContext source,int local,int root,int body,int floor,Start entry)
        {
            if (!_sealed || local<=0 || root==0 || body==0 || floor==0) return null;
            for (int i=0;i<_count;i++)
            {
                ref readonly var w=ref _windows[i];
                bool release=entry==Start.None;
                if (release ? w.End!="RELEASE_ON_STRONG_STANCE_EXIT" : w.Kind!=entry) continue;
                var f=release ? w.Boundary.Frame : w.First;
                if (!f.ClockValid || f.Local!=local || f.Body!=body || f.Root!=root || f.Floor!=floor ||
                    !f.Step.Matches(step) || !f.Source.Matches(source)) continue;
                var outcome=Outcome(w);
                b.Append(outcome).Append('|').Append(w.Joined).Append('|').Append(w.Joined>0 ? Number(w.JoinedImpulse) : "NA");
                return outcome;
            }
            return null;
        }

        internal void Append(StringBuilder b)
        {
            b.Append("\nRIGHT_FORMAL_LOAD_SUMMARY_V041920/windows-dropped-invalidSteps-readFaults=").Append(_count)
                .Append('|').Append(_dropped).Append('|').Append(_invalid).Append('|').Append(_faults)
                .Append("/leftEnds-omitted-rightOpportunities-omitted=").Append(_leftCount).Append('|').Append(_leftOmitted)
                .Append('|').Append(_rightCount).Append('|').Append(_rightOmitted)
                .Append("/maxWindows-firstRows=").Append(WindowLimit).Append('|').Append(DetailLimit)
                .Append("/loadBits=exact1,collider2,foot4,lower8,upper16,lowerPair32,upperPair64,knee128");
            for (int i = 0; i < _count; i++)
            {
                ref var w = ref _windows[i];
                b.Append("\nRIGHT_FORMAL_LOAD_WINDOW_V041920/epoch-shared-origin-source=").Append(w.First.Step.Epoch)
                    .Append('|').Append(w.First.Step.Sequence).Append('|').Append(w.First.Local).Append('|').Append(w.First.Source.Sequence)
                    .Append("/root-body-floor-continuity=").Append(w.First.Root).Append('|').Append(w.First.Body)
                    .Append('|').Append(w.First.Floor).Append('|').Append(w.First.Continuity)
                    .Append("/kind-motion-priorPrecontact=").Append(w.Kind).Append('|').Append(w.Motion ?? "NA").Append('|').Append(w.PriorPrecontact)
                    .Append("/end-local=").Append(w.End ?? "OPEN").Append('|').Append(w.EndLocal)
                    .Append("/seen-closed-incomplete-nonzero-fullScheduled-joined=").Append(w.Seen).Append('|').Append(w.Closed)
                    .Append('|').Append(w.Unknown).Append('|').Append(w.WithNonzero).Append('|').Append(w.Full).Append('|').Append(w.Joined)
                    .Append("/firstBaseWait-local=").Append(w.FirstBaseReason ?? "NONE").Append('|').Append(w.FirstBase)
                    .Append("/firstGateBlock-local=").Append(w.FirstBlockReason ?? "NONE").Append('|').Append(w.FirstBlock)
                    .Append("/firstReady-lostReady-eligible-full-nonzero-joined=").Append(w.FirstReady).Append('|').Append(w.FirstLostReady)
                    .Append('|').Append(w.FirstEligible).Append('|').Append(w.FirstFull).Append('|').Append(w.FirstNonzero).Append('|').Append(w.FirstJoined)
                    .Append("/joinedSignedNs=").Append(Number(w.JoinedImpulse)).Append("/outcome=").Append(Outcome(w))
                    .Append("/middleRowsOmitted=").Append(Math.Max(0, w.Seen - DetailLimit - 1)).Append("/rightFirstReadyPhysicalAttempt=").Append(w.RightWriteAttempt)
                    .Append("/rightBeforeFirstPhysicalAttempt=").Append(w.EarlyWriteAttempt);
                for (int n = 0; n < Math.Min(w.Seen, DetailLimit); n++)
                    AppendStep(b, w.First.Local, _details[i * DetailLimit + n]);
                if (w.Seen > DetailLimit)
                {
                    AppendStep(b, w.First.Local, w.Last);
                    int lastPrefix = _details[i * DetailLimit + DetailLimit - 1].Frame.Local;
                    if (w.FirstBlock > lastPrefix && w.FirstBlock < w.Last.Frame.Local) AppendStep(b, w.First.Local, w.BlockWitness, "FIRST_GATE_BLOCK");
                    if (w.FirstLostReady > lastPrefix && w.FirstLostReady < w.Last.Frame.Local) AppendStep(b, w.First.Local, w.LostWitness, "FIRST_LOST_READY");
                    if (w.FirstJoined > lastPrefix && w.FirstJoined < w.Last.Frame.Local) AppendStep(b, w.First.Local, w.JoinedWitness, "FIRST_JOINED");
                }
                if (w.Boundary.Frame.Local > 0)
                {
                    b.Append("\nRIGHT_FORMAL_LOAD_RELEASE_V041920/origin=").Append(w.First.Local)
                        .Append("/reason=").Append(w.End);
                    AppendGeometryAndIdentity(b, w.Boundary);
                }
            }
            // One left release may point at the same right window as another. Keep the links
            // for the report, and replay each native window once regardless of cohort overlap.
            Span<int> returnLinks=stackalloc int[_leftCount];
            returnLinks.Fill(-1);
            for (int i = 0; i < _leftCount; i++)
            {
                ref var left = ref _leftEnds[i];
                b.Append("\nLEFT_NEXT_RIGHT_V041920/leftOrigin-releaseLocal-shared=").Append(left.Origin).Append('|')
                    .Append(left.Frame.Local).Append('|').Append(left.Frame.Step.Sequence).Append("/nextKind-local-shared=");
                int j = 0;
                while (j < _rightCount)
                {
                    var step = _rightEntries[j].Frame.Step;
                    if (step.Epoch > left.Frame.Step.Epoch ||
                        (step.Epoch == left.Frame.Step.Epoch && step.Sequence >= left.Frame.Step.Sequence)) break;
                    j++;
                }
                if (j == _rightCount)
                {
                    b.Append(_rightOmitted > 0 ? "CAPACITY" : "NOT_OBSERVED").Append("|0|0/rightOutcome=UNOBSERVED");
                    continue;
                }
                ref var right = ref _rightEntries[j];
                bool same = IsOppositeOpportunity(left.Frame, right.Frame);
                b.Append(same ? right.Kind : "IDENTITY_BREAK").Append('|').Append(right.Frame.Local).Append('|').Append(right.Frame.Step.Sequence);
                b.Append("/leftEpoch-root-body-floor=").Append(left.Frame.Step.Epoch).Append('|').Append(left.Frame.Root)
                    .Append('|').Append(left.Frame.Body).Append('|').Append(left.Frame.Floor).Append("/rightOutcome=");
                if (!same) b.Append("UNMATCHED");
                else if (right.Kind == "FirstMiss")
                {
                    b.Append("NO_FORMAL_AT_FIRST");
                    LandingPhase?.AppendMissDivergence(b,left.Origin,right.Frame);
                }
                else returnLinks[i]=AppendOrdinaryResult(b,left.Origin,right.Frame);
            }
            if (LandingPhase!=null) AppendReturns(b,returnLinks);
            if (NearGroundEnabled) AppendNearGround(b);
            if (HighClearanceEnabled) AppendHighClearance(b);
            if (_entryRebound) AppendEntryRebounds(b);
            FirstReady?.Append(b);
            BeforeFirst?.Append(b);
            LandingPhase?.Append(b);
        }

        internal static bool IsOppositeOpportunity(in Frame left, in Frame right)
        {
            if (!left.ClockValid || !right.ClockValid || left.Step.Epoch != right.Step.Epoch ||
                left.Root != right.Root || left.Body == right.Body || left.Floor == 0 || left.Floor != right.Floor) return false;
            if (left.Step.Sequence == right.Step.Sequence)
                return left.Step.Matches(right.Step) && left.Source.Matches(right.Source);
            return right.Step.Sequence > left.Step.Sequence && right.Step.FixedTime >= left.Step.FixedTime &&
                right.Step.UnscaledTime >= left.Step.UnscaledTime && (right.Source.Matches(left.Source) ||
                    (right.Source.Sequence > left.Source.Sequence && right.Source.Time > left.Source.Time));
        }

        private int AppendOrdinaryResult(StringBuilder b,int leftOrigin,in Frame entry)
        {
            for (int i = 0; i < _count; i++)
            {
                ref var w = ref _windows[i];
                if (w.Kind != Start.Ordinary || w.First.Local != entry.Local || w.First.Floor != entry.Floor ||
                    !w.First.Step.Matches(entry.Step) || !SameBodySource(w.First, entry)) continue;
                b.Append(Outcome(w)).Append("/firstJoined-joinedSteps-signedNs=").Append(w.FirstJoined)
                    .Append('|').Append(w.Joined).Append('|').Append(w.Joined > 0 ? Number(w.JoinedImpulse) : "NA");
                if (LandingPhase != null)
                    RightLandingPhaseAudit.AppendPairBound(b,_details,i*DetailLimit,Math.Min(w.Seen,DetailLimit),w.Seen);
                if (LandingPhase!=null)
                {
                    if (LandingPhase.FormalSeed(leftOrigin,entry,out var tail))
                        AppendSwingFormal(b,tail,i*DetailLimit,Math.Min(w.Seen,DetailLimit));
                    else b.Append("/swingFormalEnd=NoContinuousAirborneTrial");
                    AppendCallbackWindow(b,leftOrigin,i);
                    ref var first=ref _details[i*DetailLimit];
                    LandingPhase.AppendRise(b,leftOrigin,entry,RightFirstReadyRescue.Same(first.Frame,entry) ? first.Min : float.NaN);
                }
                return i;
            }
            b.Append("FORMAL_WINDOW_UNAVAILABLE");
            return -1;
        }
    }
}
