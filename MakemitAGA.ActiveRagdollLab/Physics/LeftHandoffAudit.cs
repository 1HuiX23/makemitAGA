using System;
using MakemitAGA.ActiveRagdollLab.Runtime;
using System.Globalization;
using System.Text;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Bounded, trace-only receipts. Capture PRE after the serial layer writes. Seal solve N
    // from a matching PRE N+1 without borrowing that next step's admission or callback.
    internal sealed class LeftHandoffAudit
    {
        internal enum Phase { None, Proposal, Retained, Ordinary, Recovery, Formal, Boundary, StopControl }
        [Flags] internal enum Load { None=0, Exact=1, Collider=2, Foot=4, Lower=8, Upper=16, LowerPair=32, UpperPair=64, Knee=128, ReducedTransfer=256,
            Full=Exact|Collider|Foot|Lower|Upper|LowerPair|UpperPair|Knee }
        internal const int MaxWindows = 16, RowsPerWindow = 64;
        internal struct Row
        {
            internal Frame Frame;
            internal Phase Phase;
            internal int Origin, Authorized, Ready;
            internal string SourcePhase, GaitState, Life, Gate, Base, Geometry;
            internal FootGaitEvidence Gait;
            internal bool Formal, Strong, KnownGap, Measured, Predicted, Inside, GateEligible, LiveLoaded, HasLiveLoad;
            internal float Min, Pred, SoleTravel, AnkleTravel, Impulse;
            internal Vector3 Delta;
            internal HandoffMaterial Material;
            internal HandoffMaterial.Reason MaterialReason;
            internal LeftHandoffHeight.Input Height;
            internal LeftHandoffActuation.Receipt Actuation;
            internal Load Loads;
            internal int Enter, Stay, Exit, Nonzero, Unread, Next;
            internal bool HasSoleTravel, HasAnkleTravel;
            internal bool Hit => Enter + Stay != 0;
            internal bool ControlEligible => Phase == Phase.StopControl && SourcePhase == "STOP" && Loads == Load.Full && GateEligible;

            internal bool Accepts(in Frame f, int support, bool unloaded)
            {
                bool retained = Phase == Phase.Retained;
                return (retained || Phase == Phase.Ordinary || Phase == Phase.Recovery || Phase == Phase.Formal || Phase == Phase.StopControl) &&
                    retained == unloaded && support != 0 && Authorized == support && Frame.Floor == support && f.Floor == support &&
                    Frame.Step.Matches(f.Step) && Frame.Source.Matches(f.Source) && Frame.Local == f.Local &&
                    Frame.Root == f.Root && Frame.Body == f.Body && Frame.Continuity == f.Continuity;
            }

            internal void After(in Row next)
            {
                Next = 0;
                HasSoleTravel = HasAnkleTravel = false;
                MaterialReason = HandoffMaterial.Reason.Clock;
                if (!next.Frame.Follows(Frame)) return;
                Next = next.Frame.Local;
                Vector3 translation = next.Frame.Ankle - Frame.Ankle;
                AnkleTravel = FootTransitionSource.Planar(translation).magnitude;
                HasAnkleTravel = HipPointPairMobility.V(translation) && float.IsFinite(AnkleTravel);
                MaterialReason = Measured && next.Measured ? Material.Follow(next.Material, out SoleTravel) : HandoffMaterial.Reason.Geometry;
                HasSoleTravel = MaterialReason == HandoffMaterial.Reason.Measured;
            }

            internal void Callback(string phase, float impulse)
            {
                if (phase == "EXIT") { Exit++; return; }
                if (phase == "ENTER") Enter++;
                else if (phase == "STAY") Stay++;
                else return;
                if (!float.IsFinite(impulse)) { Unread++; return; }
                Impulse += impulse;
                if (impulse != 0f) Nonzero++;
            }

            private string JoinedLoadImpulse()
            {
                if (Phase == Phase.Boundary) return "NA";
                if (!Formal || Loads != Load.Full || (HasLiveLoad && !LiveLoaded)) return "False";
                if (Nonzero > 0) return "True";
                return Unread == 0 && Next > 0 ? "False" : "NA";
            }

            private string StrongBlocker()
            {
                if (!Frame.CurrentGait) return "UNKNOWN";
                if (Strong) return "READY";
                if (Gait.Hits != 5) return "HITS";
                if (!Gait.Same) return "SURFACE";
                if (!float.IsFinite(Gait.Clearance) || !float.IsFinite(Gait.Tangent) || !float.IsFinite(Gait.SignedNormal)) return "INVALID";
                if (Gait.Clearance > FootGaitEvidence.StanceHeight) return "HEIGHT";
                if (Math.Abs(Gait.SignedNormal) > FootGaitEvidence.StanceNormal) return "NORMAL_SPEED";
                if (Gait.Tangent > FootGaitEvidence.StanceTangent) return "TANGENT_SPEED";
                return "UNRESOLVED";
            }

            internal string Describe() =>
                "LEFT_HANDOFF_STEP_V041860/origin=" + Origin + "/phase=" + Phase +
                "/epoch-shared-local-source=" + Frame.Step.Epoch + "|" + Frame.Step.Sequence + "|" + Frame.Local + "|" + Frame.Source.Sequence +
                "/dtMs-ageMs=" + M(Frame.Step.Dt) + "|" + M(Frame.Age) +
                "/sourceTimeSec-dtMs=" + N(Frame.Source.Time) + "|" + M(Frame.Source.Dt) +
                "/root-body-selectedFloor-authorized-continuity=" + Frame.Root + "|" + Frame.Body + "|" + Frame.Floor + "|" + Authorized + "|" + Frame.Continuity +
                "/sourcePhase-gait-strong=" + (SourcePhase ?? "NA") + "|" + (GaitState ?? "NA") + "|" + (Frame.CurrentGait ? Strong.ToString() : "NA") +
                "/strongFirst=" + StrongBlocker() + "/sourceHits-same-id-clearanceMm-vt-vn=" + (Frame.CurrentGait ? Gait.Hits + "|" + Gait.Same + "|" + Gait.Surface + "|" + M(Gait.Clearance) + "|" + N(Gait.Tangent) + "|" + N(Gait.SignedNormal) : "NA") +
                "/footMinusLowerXYZmm=" + (KnownGap ? M(Delta.x) + "|" + M(Delta.y) + "|" + M(Delta.z) : "NA") +
                "/gap3d-horizontal-verticalMm=" + (KnownGap ? M(Delta.magnitude) + "|" + M(FootTransitionSource.Planar(Delta).magnitude) + "|" + M(Delta.y) : "NA") +
                "/geometry-inside-minMm-predMm=" + (Geometry ?? "NA") + "|" + (Measured ? Inside.ToString() : "NA") + "|" + (Measured ? M(Min) : "NA") + "|" + (Predicted ? M(Pred) : "NA") +
                "/formal=" + Formal + "/lifecycle=" + (Life ?? "NA") + "/base=" + (Base ?? "NA") + "/admission-ready-eligible=" + (Gate == null ? "NA|NA|NA" : Gate + "|" + Ready + "|" + GateEligible) +
                "/loadMask-liveRetainedFull=" + (int)Loads + "|" + (HasLiveLoad ? LiveLoaded.ToString() : "NA") +
                "/solve=" + (Phase == Phase.Boundary ? "BOUNDARY" : Next > 0 ? "CLOSED" : "CENSORED") +
                "/enter-stay-exit-nonzero-unread=" + Enter + "|" + Stay + "|" + Exit + "|" + Nonzero + "|" + Unread +
                "/fullScheduleAndNonzero=" + JoinedLoadImpulse() +
                "/sumReadableSignedNormalNs=" + (Hit && Enter + Stay > Unread ? N(Impulse) : "NA") +
                "/nextLocal-ankleXZmm-soleMaterialXZmm=" + (Next == 0 ? "NA" : Next.ToString(CultureInfo.InvariantCulture)) + "|" +
                    (HasAnkleTravel ? M(AnkleTravel) : "NA") + "|" + (HasSoleTravel ? M(SoleTravel) : "NA") + "/soleMaterialReason=" + MaterialReason;
        }

        private sealed class Window
        {
            internal readonly Row[] Rows = new Row[RowsPerWindow];
            internal readonly int Origin;
            internal int Count, Omitted, HandoffLocal;
            internal string End;
            internal Phase Handoff;
            internal Row Boundary;
            internal Window(int origin) { Origin = origin; }
            internal void Add(in Row r)
            {
                if (Count < Rows.Length) Rows[Count++] = r;
                else Omitted++;
            }
        }

        private readonly bool _physicalComparison;
        private readonly string _arm;
        internal int ClosedOrdinaryOrigin { get; private set; }
        internal LeftHandoffAudit(bool physicalComparison=false, string arm=null) { _physicalComparison=physicalComparison; _arm=arm; }

        private readonly Window[] _windows = new Window[MaxWindows];
        private Window _active;
        private Row _pending, _proposal, _control, _positive;
        private int _count, _dropped, _lastDroppedOrigin, _faults, _unmatched, _censoredControls, _orphanHandoffs;
        private string _summary;
        private bool _havePositive, _sealed;
        internal bool Tracking => _active != null;
        internal bool NeedsNext => Tracking || _control.ControlEligible;
        internal bool NeedsControl => !_havePositive;
        private static string N(float v) => float.IsFinite(v) ? v.ToString("G9", CultureInfo.InvariantCulture) : "NA";
        private static string M(float v) => N(v * 1000f);

        // Pending left-only proposals have no physical standing until the bilateral commit.
        internal void Confirm(in PhysicsStepContext step, bool retained)
        {
            if (_sealed || _proposal.Phase != Phase.Proposal) return;
            var row = _proposal;
            _proposal = default;
            if (!retained || !row.Frame.Step.Matches(step)) return;
            row.Phase = Phase.Retained;
            Start(row);
        }

        private void Start(in Row row)
        {
            if (_active != null || !row.Frame.ClockValid || row.Frame.Floor == 0 || row.Authorized != row.Frame.Floor || row.Origin <= 0) return;
            if (_count == MaxWindows)
            {
                if (row.Origin != _lastDroppedOrigin) { _dropped++; _lastDroppedOrigin = row.Origin; }
                return;
            }
            _windows[_count++] = _active = new Window(row.Origin);
            _pending = row;
        }

        internal void Pre(in Row row)
        {
            ClosedOrdinaryOrigin = 0;
            if (_sealed) return;
            _proposal = default;
            FinishControl(row);
            if (_active != null)
            {
                bool follows = row.Frame.Follows(_pending.Frame);
                _pending.After(row);
                _active.Add(_pending);
                // A formal release can also be the next pair's provisional first step.
                bool boundary = row.Phase == Phase.Boundary ||
                    (row.Phase == Phase.Proposal && !row.Formal && row.Origin != _active.Origin);
                if (!follows) End("IDENTITY_OR_CLOCK_BREAK");
                else if (boundary)
                {
                    _active.Boundary = row;
                    _active.Boundary.Origin = _active.Origin;
                    _active.Boundary.Phase = Phase.Boundary;
                    if (_active.Handoff == Phase.Ordinary) ClosedOrdinaryOrigin = _active.Origin;
                    End("RELEASE");
                }
                else if (row.Origin != _active.Origin || row.Authorized != row.Frame.Floor ||
                    !(row.Phase == Phase.Retained || row.Phase == Phase.Ordinary || row.Phase == Phase.Recovery || row.Phase == Phase.Formal))
                    End("OWNERSHIP_BREAK");
                else
                {
                    if ((row.Phase == Phase.Ordinary || row.Phase == Phase.Recovery) && _active.HandoffLocal == 0)
                    { _active.Handoff = row.Phase; _active.HandoffLocal = row.Frame.Local; }
                    _pending = row;
                    return;
                }
            }
            if (row.Phase == Phase.Proposal && row.Origin == row.Frame.Local) _proposal = row;
            else if ((row.Phase == Phase.Ordinary || row.Phase == Phase.Recovery) && row.Origin != _lastDroppedOrigin) _orphanHandoffs++;
            else if (row.ControlEligible && NeedsControl && row.Frame.ClockValid && row.Frame.Floor != 0 && row.Authorized == row.Frame.Floor) _control = row;
        }

        internal bool WantsHeight(in PhysicsStepContext step) => _active != null && _active.Count < RowsPerWindow &&
            _pending.Frame.Step.Matches(step) && (_pending.Phase == Phase.Retained ||
            (_active.Handoff == Phase.Ordinary && _pending.Frame.Local - _active.HandoffLocal <= 2));

        internal bool CanRecordPhysical(in PhysicsStepContext step) => _active!=null && _active.Count<RowsPerWindow &&
            _pending.Frame.Step.Matches(step);

        internal bool HeightReadbackOnly => _active != null && _active.HandoffLocal > 0 &&
            _pending.Frame.Local == _active.HandoffLocal + 2;

        internal void AttachHeight(in PhysicsStepContext step, in LeftHandoffHeight.Input input)
        {
            if (WantsHeight(step)) _pending.Height = input;
        }

        internal void AttachPhysical(in PhysicsStepContext step, in LeftHandoffHeight.Input input, in LeftHandoffActuation.Receipt receipt)
        {
            if (_active==null || !_pending.Frame.Step.Matches(step)) return;
            _pending.Height=input;
            _pending.Actuation=receipt;
        }

        private struct BrakeTotals
        {
            internal int Ordinary, Complete, Gate, Strict, Triggered, Written, Joined, JoinedAfterWrite;
            internal int RadialExposed, RadialFeasible, RadialWritten, RadialCarried, JoinedAfterRadial;
        }

        private void AppendPhysical(StringBuilder b, Window w,ref BrakeTotals totals)
        {
            int formal=0, loaded=0, joined=0, firstLoad=0, firstJoined=0, currentRun=0, longestRun=0;
            int withWrite=0, noChange=0, unknown=0, materialCount=0, nativePair=0;
            int lastFull=0, lastJoined=0, fullRun=0, longestFull=0, joinedMaterialCount=0;
            float currentTime=0f, longestTime=0f, joinedImpulse=0f, loadedTravel=0f;
            float fullTime=0f, fullLongestTime=0f, joinedTravel=0f;
            bool bothReady=true, bothMeasured=true, pair5=true, strict=true;
            int brakeTriggers=0, brakeWrites=0, carried=0, firstWrite=0, firstClosedJoined=0;
            int radialExposed=0, radialFeasible=0, radialWrites=0, radialCarries=0, firstRadialWrite=0;
            bool joinedAfterWrite=false, joinedAfterRadial=false;
            for (int n=0;n<w.Count;n++)
            {
                ref var r=ref w.Rows[n];
                var d=r.Actuation;
                if (d.State!=LeftHandoffActuation.Result.None)
                {
                    if (d.State==LeftHandoffActuation.Result.Applied) withWrite++;
                    if (d.State==LeftHandoffActuation.Result.Unchanged) noChange++;
                    b.Append("\nLEFT_HANDOFF_PHYSICAL_STEP_V041880/origin=").Append(w.Origin).Append("/local=").Append(r.Frame.Local)
                        .Append("/shared=").Append(r.Frame.Step.Sequence).Append("/phase=").Append(r.Phase).Append(d.Describe(_arm));
                    LeftHandoffHeight.AppendEnvironment(b,r.Height);
                    if (w.Handoff==Phase.Ordinary && (r.Frame.Local==w.HandoffLocal || r.Frame.Local==w.HandoffLocal+1))
                    {
                        b.Append("\nLEFT_HANDOFF_BRAKE_LIVE_V041900/origin=").Append(w.Origin).Append("/local=").Append(r.Frame.Local)
                            .Append("/shared=").Append(r.Frame.Step.Sequence).Append(d.DescribeBrake());
                        if (d.Known)
                        {
                            var h=r.Height;
                            b.Append("/freeFootMinusLowerXYZmm=").Append(M(h.FreeDelta.x)).Append('|').Append(M(h.FreeDelta.y)).Append('|').Append(M(h.FreeDelta.z))
                                .Append("/freeLowerMinusUpperXYZmm=").Append(M(h.FreeKnee.x)).Append('|').Append(M(h.FreeKnee.y)).Append('|').Append(M(h.FreeKnee.z));
                        }
                        if (d.Radial!=LeftHandoffActuation.RadialDecision.None) radialExposed++;
                        if (d.Radial==LeftHandoffActuation.RadialDecision.Available) radialFeasible++;
                        if (d.CommittedRadial)
                        {
                            radialWrites++;
                            if (firstRadialWrite==0) firstRadialWrite=r.Frame.Local;
                        }
                        if (d.UsedRadialCarry) radialCarries++;
                        if (d.BrakeEvaluated && (d.Decision==LeftHandoffBrake.Decision.Brake ||
                            d.Decision==LeftHandoffBrake.Decision.BrakeLimited)) brakeTriggers++;
                        if (d.CommittedBrake) { brakeWrites++; if (firstWrite==0) firstWrite=r.Frame.Local; }
                        if (d.CarriedBrake && d.Planned && d.Safe) carried++;
                    }
                }
                if (!r.Formal || (r.Phase!=Phase.Ordinary && r.Phase!=Phase.Formal && r.Phase!=Phase.Recovery)) continue;
                formal++;
                bool full=r.HasLiveLoad && r.LiveLoaded && r.Loads==Load.Full && r.Authorized==r.Frame.Floor && r.Authorized!=0;
                if (w.Handoff==Phase.Ordinary && (r.Frame.Local==w.HandoffLocal+1 || r.Frame.Local==w.HandoffLocal+2))
                {
                    nativePair++;
                    bothMeasured &= r.Measured && r.Predicted && r.KnownGap && r.Frame.CurrentGait &&
                        float.IsFinite(r.Min) && float.IsFinite(r.Pred) && HipPointPairMobility.V(r.Delta);
                    bool eligible=r.Frame.ClockValid && r.Frame.Age>=0f && r.Frame.Age<=StanceLoadAdmission.MaxAgeSeconds &&
                        r.Phase==Phase.Formal && r.Formal && r.HasLiveLoad && r.Frame.CurrentGait && r.Strong &&
                        r.Gait.Hits==5 && r.Gait.Same && r.Gait.Surface==r.Authorized && r.Authorized!=0 &&
                        r.Authorized==r.Frame.Floor && r.Base=="READY" && r.Geometry=="GATE" && r.Gate!=null &&
                        r.Measured && r.Predicted && r.KnownGap && r.Inside &&
                        r.Min<=StanceLoadAdmission.MaxGapMeters && r.Pred<=StanceLoadAdmission.MaxGapMeters;
                    pair5 &= eligible && r.Min>=-StanceLoadAdmission.MaxPenetrationMeters &&
                        r.Pred>=-StanceLoadAdmission.MaxPenetrationMeters && r.Delta.magnitude<=StanceLoadAdmission.MaxAnchorMeters;
                    strict &= eligible && r.Min>=0f && r.Pred>=0f && r.Delta.magnitude<=LeftHandoffHeight.GuardGap;
                    bothReady &= r.Formal && r.Frame.CurrentGait && r.Strong && r.Gait.Hits==5 && r.Gait.Same &&
                        r.Gait.Surface==r.Authorized && r.Base=="READY" && r.Measured && r.Predicted && r.KnownGap && r.Inside &&
                        r.Min>=0f && r.Min<=StanceLoadAdmission.MaxGapMeters && r.Pred>=0f &&
                        r.Pred<=StanceLoadAdmission.MaxGapMeters && r.Delta.magnitude<=LeftHandoffHeight.GuardGap;
                }
                if (full)
                {
                    loaded++; if (firstLoad==0) firstLoad=r.Frame.Local;
                    if (r.HasSoleTravel) { loadedTravel+=r.SoleTravel; materialCount++; }
                }
                bool closes=r.Next==r.Frame.Local+1;
                if (closes && full)
                {
                    if (lastFull+1!=r.Frame.Local) { fullRun=0; fullTime=0f; }
                    fullRun++; fullTime+=r.Frame.Step.Dt; lastFull=r.Frame.Local;
                    longestFull=Math.Max(longestFull,fullRun); fullLongestTime=Math.Max(fullLongestTime,fullTime);
                }
                if (full && r.Nonzero>0)
                {
                    if (firstJoined==0) firstJoined=r.Frame.Local;
                    joined++; joinedImpulse+=r.Impulse;
                    if (r.HasSoleTravel) { joinedTravel+=r.SoleTravel; joinedMaterialCount++; }
                }
                if (!closes || (full && r.Unread>0 && r.Nonzero==0)) unknown++;
                if (closes && full && r.Nonzero>0)
                {
                    if (r.GateEligible && r.Hit && float.IsFinite(r.Impulse))
                    {
                        if (firstClosedJoined==0) firstClosedJoined=r.Frame.Local;
                        joinedAfterWrite |= firstWrite>0 && r.Frame.Local>firstWrite;
                        joinedAfterRadial |= firstRadialWrite>0 && r.Frame.Local>firstRadialWrite;
                    }
                    if (lastJoined+1!=r.Frame.Local) { currentRun=0; currentTime=0f; }
                    currentRun++; currentTime+=r.Frame.Step.Dt; lastJoined=r.Frame.Local;
                    longestRun=Math.Max(longestRun,currentRun); longestTime=Math.Max(longestTime,currentTime);
                }
                else { currentRun=0; currentTime=0f; }
            }
            if (w.Handoff==Phase.Ordinary)
            {
                bool complete=nativePair==2 && bothMeasured;
                totals.Ordinary++;
                if (radialExposed>0) totals.RadialExposed++;
                if (radialFeasible>0) totals.RadialFeasible++;
                if (radialWrites>0) totals.RadialWritten++;
                if (radialCarries>0) totals.RadialCarried++;
                if (joinedAfterRadial) totals.JoinedAfterRadial++;
                if (complete) { totals.Complete++; if (pair5) totals.Gate++; if (strict) totals.Strict++; }
                if (brakeTriggers>0) totals.Triggered++;
                if (brakeWrites>0) totals.Written++;
                if (firstClosedJoined>0) totals.Joined++;
                if (joinedAfterWrite) totals.JoinedAfterWrite++;
                b.Append("\nLEFT_HANDOFF_BRAKE_OUTCOME_V041900/origin=").Append(w.Origin).Append("/handoff=").Append(w.HandoffLocal)
                    .Append("/trigger-directWrite-carriedSteps=").Append(brakeTriggers).Append('|').Append(brakeWrites).Append('|').Append(carried)
                    .Append("/firstWrite-firstClosedJoined=").Append(firstWrite).Append('|').Append(firstClosedJoined)
                    .Append("/pairActual5-actualStrict=").Append(complete ? pair5.ToString()+"|"+strict : "NA")
                    .Append("/radialExposed-feasible-direct-carriedSteps=").Append(radialExposed).Append('|').Append(radialFeasible)
                    .Append('|').Append(radialWrites).Append('|').Append(radialCarries)
                    .Append("/firstRadialWrite-closedJoinedAfterRadial=").Append(firstRadialWrite).Append('|').Append(joinedAfterRadial)
                    .Append("/closedJoinedAfterWrite=").Append(joinedAfterWrite).Append("/end-omitted=").Append(w.End).Append('|').Append(w.Omitted);
            }
            b.Append("\nLEFT_HANDOFF_PHYSICAL_V041880/origin=").Append(w.Origin).Append("/handoff=").Append(w.HandoffLocal)
                .Append("/formal-full-fullWithImpulse=").Append(formal).Append('|').Append(loaded).Append('|').Append(joined)
                .Append("/firstFull-firstJoined=").Append(firstLoad).Append('|').Append(firstJoined)
                .Append("/longestClosedFullSteps-ms=").Append(longestFull).Append('|').Append(M(fullLongestTime))
                .Append("/longestClosedJoinedSteps-ms=").Append(longestRun).Append('|').Append(M(longestTime))
                .Append("/joinedSignedNs=").Append(N(joinedImpulse))
                .Append("/fullMaterialIntervals-mm=").Append(materialCount).Append('|').Append(materialCount>0 ? M(loadedTravel) : "NA")
                .Append("/joinedMaterialIntervals-mm=").Append(joinedMaterialCount).Append('|').Append(joinedMaterialCount>0 ? M(joinedTravel) : "NA")
                .Append("/H1H2StrictGeometry=").Append(nativePair==2 && bothMeasured ? bothReady.ToString() : "NA")
                .Append("/applied-zeroDelta=").Append(withWrite).Append('|').Append(noChange)
                .Append("/unclosedOrUnread-omitted=").Append(unknown).Append('|').Append(w.Omitted).Append("/end=").Append(w.End);
        }

        private void End(string reason)
        {
            _active.End = reason;
            _active = null;
            _pending = default;
        }

        private void FinishControl(in Row next)
        {
            if (!_control.ControlEligible) return;
            if (_control.Nonzero > 0)
            {
                if (next.Frame.Follows(_control.Frame) && next.Formal && next.Authorized == _control.Authorized &&
                    next.Phase != Phase.Proposal && next.Phase != Phase.Retained && next.Phase != Phase.Boundary)
                {
                    _control.After(next);
                    _positive = _control; _havePositive = true;
                }
                else _censoredControls++;
            }
            _control = default;
        }

        internal bool Listening => Tracking || _control.ControlEligible;
        internal void Callback(in Frame f, int support, bool unloaded, string phase, float impulse)
        {
            if (_sealed) return;
            if (Tracking && _pending.Accepts(f, support, unloaded)) _pending.Callback(phase, impulse);
            else if (_control.ControlEligible && _control.Accepts(f, support, unloaded)) _control.Callback(phase, impulse);
            else if (Listening) _unmatched++;
        }

        internal void Fault()
        {
            _faults++;
            if (Tracking) { _active.Add(_pending); End("OBSERVATION_FAULT"); }
            _control = _proposal = default;
        }

        internal string Seal()
        {
            if (_summary != null) return _summary;
            if (!_sealed)
            {
                if (Tracking) { _active.Add(_pending); End("TRACE_STOP"); }
                FinishControl(default); _proposal = default; _sealed = true;
            }
            var text = new StringBuilder();
            text.Append("\nLEFT_HANDOFF_AUDIT_V041860/windows-dropped-positiveSTOP-unmatched-faults=").Append(_count).Append('|').Append(_dropped)
                .Append('|').Append(_havePositive ? 1 : 0).Append('|').Append(_unmatched).Append('|').Append(_faults)
                .Append("/untrackedHandoffs=").Append(_orphanHandoffs).Append("/censoredSTOP=").Append(_censoredControls)
                .Append("/nativePoint=UNAVAILABLE/material=PREVIOUS_LOWEST_POINT_XZ_STATIC_MAIN/loadBits=exact1,collider2,foot4,lower8,upper16,lowerPair32,upperPair64,knee128,reducedTransfer256");
            int ordinary=0, complete=0, basePairs=0, guarded=0, clear=0;
            BrakeTotals live=default;
            for (int i=0; i<_count; i++)
            {
                var w = _windows[i];
                text.Append("\nLEFT_HANDOFF_WINDOW_V041860/origin=").Append(w.Origin).Append("/end=").Append(w.End)
                    .Append("/rows-omitted=").Append(w.Count).Append('|').Append(w.Omitted).Append("/handoff=").Append(w.Handoff);
                for (int n=0; n<w.Count; n++) text.Append('\n').Append(w.Rows[n].Describe());
                if (_physicalComparison) AppendPhysical(text,w,ref live);
                else
                {
                    var height=LeftHandoffHeight.AppendWindow(text, w.Origin, w.Rows, w.Count, w.End, w.Omitted,
                        w.Handoff==Phase.Ordinary ? w.HandoffLocal : 0, w.Boundary);
                    if (height.Ordinary) ordinary++;
                    if (height.Complete) complete++;
                    if (height.BasePair) basePairs++;
                    if (height.GuardPair) guarded++;
                    if (height.ClearPair) clear++;
                }
                if (w.Boundary.Phase == Phase.Boundary) text.Append('\n').Append(w.Boundary.Describe());
            }
            if (!_physicalComparison) text.Append("\nLEFT_HANDOFF_HEIGHT_SUMMARY_V041870/windows-ordinary-complete-basePair-guardPair-clearPair=").Append(_count)
                .Append('|').Append(ordinary).Append('|').Append(complete).Append('|').Append(basePairs).Append('|').Append(guarded).Append('|').Append(clear);
            if (_physicalComparison)
                text.Append("\nLEFT_HANDOFF_BRAKE_PHYSICAL_SUMMARY_V041900/windows-dropped-ordinary-pairMeasured=").Append(_count).Append('|').Append(_dropped)
                    .Append('|').Append(live.Ordinary).Append('|').Append(live.Complete)
                    .Append("/pairActual5-actualStrict=").Append(live.Gate).Append('|').Append(live.Strict)
                    .Append("/windowsTriggered-directWrite-closedJoined-closedJoinedAfterWrite=").Append(live.Triggered).Append('|')
                    .Append(live.Written).Append('|').Append(live.Joined).Append('|').Append(live.JoinedAfterWrite)
                    .Append("\nLEFT_HANDOFF_RADIAL_SUMMARY_V041910/ordinary-measured-strict-closedJoined=").Append(live.Ordinary).Append('|')
                    .Append(live.Complete).Append('|').Append(live.Strict).Append('|').Append(live.Joined)
                    .Append("/windowsExposed-feasible-direct-carried-closedJoinedAfterRadial=").Append(live.RadialExposed).Append('|')
                    .Append(live.RadialFeasible).Append('|').Append(live.RadialWritten).Append('|').Append(live.RadialCarried).Append('|').Append(live.JoinedAfterRadial);
            if (_havePositive) text.Append('\n').Append(_positive.Describe());
            Array.Clear(_windows, 0, _windows.Length);
            return _summary = text.ToString();
        }
    }
}
