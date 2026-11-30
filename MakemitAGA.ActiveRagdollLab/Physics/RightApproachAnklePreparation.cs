using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Receipt = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Rotation = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One right-ankle command after an unloaded preview times out. Entry, collision and load
    // remain with the stance owner. A receipt for a later stance cannot complete this bout.
    internal sealed class RightApproachAnklePreparation
    {
        internal const int Share = 5;
        internal enum Block { Footprint, Height, Entry, Identity, Chain, Actuator, Receipt, StaleTarget }
        internal readonly string Arm;
        internal RightApproachAnklePreparation(string arm) { Arm = arm; }

        internal struct Sample
        {
            internal Frame Frame;
            internal int Lower, Preview, ClosedPreview, Authorized;
            internal bool Free, Strong, Steady, Ordinary, Recovery, Miss;
            internal Phase Phase;
            internal float Sole, PredictedSole;
        }

        private sealed class Window
        {
            internal Frame Seed, Entry;
            internal SourceStepContext PreviousSource;
            internal int Timeout, Lower, Next, EndAt;
            internal string Action, End;
            internal float Min, Native, Trial = float.NaN, Measured = float.NaN, Gap;
            internal Vector3 NativeTorque, TrialTorque;
            internal readonly List<Sample> Following = new(5);
        }

        private readonly List<Window> _windows = new();
        private readonly int[] _blocked = new int[(int)Block.StaleTarget + 1];
        private Sample _last;
        private SourceStepContext _edgePrior;
        private Window _follow;
        private int _timeout, _edges, _examined, _crossings, _applied, _omitted;
        private int _readFaults;
        internal void NoteReadFault() => _readFaults++;
        internal Request Reject(Block why)
        {
            _edge = false;
            _blocked[(int)why]++;
            return null;
        }
        private bool _edge, _oneUsed, _shortSource, _conflicted, _sealed;

        internal bool Read(in Sample now)
        {
            if (_sealed) return false;
            var frame = now.Frame;
            var previous = _last;
            var prior = previous.Frame;
            if (prior.Step.Valid && frame.Step.Valid)
            {
                if (frame.Step.Epoch < prior.Step.Epoch || (frame.Step.Epoch == prior.Step.Epoch && frame.Step.Sequence < prior.Step.Sequence))
                    return false;
                if (frame.Step.Epoch == prior.Step.Epoch && frame.Step.Sequence == prior.Step.Sequence)
                {
                    if (!frame.Step.Matches(prior.Step) || !frame.Source.Matches(prior.Source) ||
                        frame.Local != prior.Local || frame.Floor != prior.Floor || frame.Root != prior.Root || frame.Body != prior.Body ||
                        frame.Continuity != prior.Continuity || now.Lower != previous.Lower || now.Free != previous.Free ||
                        now.Authorized != previous.Authorized || now.Preview != previous.Preview || now.Strong != previous.Strong ||
                        now.Steady != previous.Steady || now.Phase != previous.Phase || now.Miss != previous.Miss)
                    {
                        _edge = false;
                        _timeout = 0;
                        _conflicted = true;
                        End("ConflictingStep", frame.Local);
                    }
                    return false;
                }
            }
            _last = now;
            _edge = false;
            bool continuous = !_conflicted && frame.Follows(previous.Frame) && now.Lower != 0 && now.Lower == previous.Lower;
            _conflicted = false;
            if (_follow != null)
            {
                if (continuous && _follow.Following.Count < 5) _follow.Following.Add(now);
                if (continuous && frame.Local == _follow.Seed.Local + 1)
                {
                    _follow.Next = frame.Local;
                    _follow.Measured = now.Sole;
                }
                if (!continuous) End("Discontinuity", frame.Local);
                else if (now.Ordinary && now.Authorized == frame.Floor && frame.CurrentGait && now.Strong && now.Steady)
                {
                    _follow.Entry = frame;
                    End("Ordinary", frame.Local);
                }
                else if (now.Miss || now.Recovery || !now.Free || !now.Strong || !now.Steady || !frame.CurrentGait)
                    End(now.Miss ? "FirstMiss" : now.Recovery ? "Recovery" : "BoutEnded", frame.Local);
            }
            if (!continuous || !now.Free)
            {
                _timeout = 0; _oneUsed = false;
                return false;
            }
            if (now.ClosedPreview > 0 && !previous.Free && previous.Preview == now.ClosedPreview && previous.Authorized == frame.Floor)
            {
                _timeout = frame.Local;
                _oneUsed = false;
            }
            if (_timeout == 0 || _oneUsed || !previous.Free || !previous.Frame.CurrentGait || previous.Strong || !now.Strong ||
                !now.Steady || now.Phase != Phase.Approach || now.Miss || !frame.CurrentGait) return false;
            _edges++;
            _edgePrior = previous.Frame.Source;
            _shortSource = frame.Source.Sequence == previous.Frame.Source.Sequence + 1 &&
                SourceStepContext.MeasuredMotionInterval(frame.Source.Dt) &&
                SourceStepContext.MeasuredMotionInterval(frame.Source.Time - previous.Frame.Source.Time);
            _edge = true;
            return true;
        }

        private void End(string reason, int local)
        {
            if (_follow == null) return;
            _follow.End = reason;
            _follow.EndAt = local;
            _follow = null;
        }

        internal static bool Shallow(float y) => y >= RightReleaseDescent.Low && y < RightFootPrecontact.MinHeight;

        // Built while the foot is free, before the existing motor writes its equal and opposite pair.
        internal sealed class Request
        {
            private readonly RightApproachAnklePreparation _owner;
            private readonly Tick _tick;
            private readonly Receipt _frame;
            private Window _window;
            private bool _attempted;
            internal Request(RightApproachAnklePreparation owner, in Tick tick, Receipt frame)
            { _owner = owner; _tick = tick; _frame = frame; }

            internal bool Select(Vector3 nativeTorque, Vector3 realizedWorld, Quaternion target, Vector3 targetW,
                Vector3 feedforward, out Rotation.Solve solve)
            {
                solve = default;
                if (_attempted) return false;
                _attempted = true;
                try { return _owner.Select(_tick, _frame, nativeTorque, realizedWorld, target, targetW, feedforward, out solve, out _window); }
                catch (Exception)
                {
                    _owner.NoteReadFault();
                    if (_window != null) _window.Action = "ForecastReadFault";
                    return false;
                }
            }

            internal void StaleTarget() => _owner.Reject(Block.StaleTarget);
            internal void MotorReadFault()
            {
                _owner.NoteReadFault();
                if (_window?.Action == "Selected") _window.Action = "MotorReadFault";
            }

            internal void Finish(bool issued, bool writeFault = false)
            {
                if (_window?.Action != "Selected") return;
                _window.Action = issued ? "Applied" : writeFault ? "WriteFailed" : "MotorBudgetVeto";
                if (issued) _owner._applied++;
            }
        }

        internal Request Prepare(in Tick t, Receipt f)
        {
            if (!_edge || _sealed || !PelvisDynamicReceiverIsolation.IsDynamicHipArm(Arm) || f == null ||
                !_last.Frame.Step.Matches(t.Step) || !_last.Frame.Source.Matches(t.Source.Clock) ||
                _last.Frame.Local != t.Local || _last.Frame.Root != t.Source.Root || _last.Frame.Body != t.Body ||
                _last.Frame.Floor != t.Floor || !f.Matches(t) || f.Lower != _last.Lower || !t.DescentShoe.Free ||
                f.Foot == f.Lower || f.Pose.Box.Dt != t.Step.Dt ||
                !Shallow(t.BoxMin) || !t.Entry.LegacyReady || !t.Entry.NativeInside || t.Entry.IdentityHeld ||
                t.PendingMiss || t.Miss || t.NativeDepthLatch != 0 || t.Active || t.Precontact || !f.Geometry || !f.PairReady) return null;
            return new Request(this, t, f);
        }

        private bool Select(in Tick t, Receipt f, Vector3 torque, Vector3 realized, Quaternion target, Vector3 targetW,
            Vector3 ff, out Rotation.Solve solve, out Window window)
        {
            solve = default; window = null;
            if (!_edge || _sealed || !_last.Frame.Step.Matches(t.Step) || !_last.Frame.Source.Matches(t.Source.Clock)) return false;
            _edge = false;
            _examined++;
            f.Motion.Angular.Drive = torque;
            f.Pair.RealizedRelativeA = realized;
            f.RelativeTarget = target; f.TargetW = targetW; f.TargetFF = ff;
            f.Predicted = RightFootLandingForecast.ProjectIssued(f.Pose, f.Motion, out f.Issued);
            if (!f.Predicted || !OrdinaryFootEntry.TooDeep(f.Issued.Box) ||
                RightPostPrecontactAudit.CheckApproach(t, f.Issued.Box) != RightPostPrecontactAudit.ApproachReject.Height ||
                !RightReleaseIssuedSequence.SameProbes(t, RightReleaseIssuedSequence.Five(f.Pose.Box, t.Foot, f.Pose.Box.FootR, f.Up)))
                return false;

            _crossings++;
            _oneUsed = true;
            window = new Window { Seed = _last.Frame, PreviousSource = _edgePrior, Timeout = _timeout, Lower = f.Lower, Min = t.BoxMin,
                Native = f.Issued.Box, Gap = (t.Foot-t.Lower).magnitude, NativeTorque = torque, Action = "SourceInterval" };
            if (_windows.Count < BilateralFootTransitionTrace.MaxPerSideKind)
            {
                _windows.Add(window);
                _follow = window;
            }
            else _omitted++;
            if (!_shortSource) return false;
            string issue = Rotation.VerifyNative(f);
            if (issue == null) issue = Rotation.IssueVerified(f, Rotation.State.Native(f), true, Share, out solve);
            if (issue != null) { window.Action = issue; return false; }
            window.Trial = solve.PredictedBox; window.TrialTorque = solve.Torque;
            var box = f.Pose.Box;
            var ankle = Rotation.ProjectedAnkle(f, solve.TrialR, Vector3.zero);
            var five = RightReleaseIssuedSequence.Five(box, ankle, solve.TrialR, f.Up);
            if (solve.ExtraTorque.sqrMagnitude <= 1e-14f || !(solve.PredictedBox >= RightReleaseDescent.Low &&
                solve.PredictedBox <= StanceLoadAdmission.MaxGapMeters) || !five.WithinIdentity ||
                !(MathF.Abs(five.Center) + five.Spread*.5f <= FootGroundIdentityReading.MaxCenter) ||
                !FootBoxGeometry.Inside(ankle, solve.TrialR, box.Center, box.Half, box.FloorCenter, box.FloorHalf))
            { window.Action = "ForecastMargin"; return false; }
            // Both 243 arms use the previously measured 242 B right ankle.
            window.Action = "Selected";
            return true;
        }

        internal void Seal()
        {
            _sealed = true; _edge = false;
            End("Stopped", _last.Frame.Local);
        }

        private static string Milli(float metres) => RightFormalLoadAudit.Number(metres * 1000d);
        private static string Torque(Vector3 value) => RightFormalLoadAudit.Number(value.x) + "," +
            RightFormalLoadAudit.Number(value.y) + "," + RightFormalLoadAudit.Number(value.z);
        internal void Append(StringBuilder b, RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_APPROACH_ANKLE_SUMMARY_V042370/arm=").Append(Arm)
                .Append("/edges-examined-crossings-observed-applied-omitted=").Append(_edges).Append('|').Append(_examined)
                .Append('|').Append(_crossings).Append("|0|").Append(_applied).Append('|').Append(_omitted).Append("/readFaults=").Append(_readFaults);
            for (int i = 0; i < _blocked.Length; i++)
                if (_blocked[i] > 0) b.Append("/blocked").Append((Block)i).Append('=').Append(_blocked[i]);
            foreach (var w in _windows)
            {
                var s = w.Seed;
                b.Append("\nRIGHT_APPROACH_ANKLE_WINDOW_V042370/epoch-shared-local-source=").Append(s.Step.Epoch).Append('|')
                    .Append(s.Step.Sequence).Append('|').Append(s.Local).Append('|').Append(s.Source.Sequence)
                    .Append("/timeout-root-foot-lower-floor=").Append(w.Timeout).Append('|').Append(s.Root).Append('|')
                    .Append(s.Body).Append('|').Append(w.Lower).Append('|').Append(s.Floor)
                    .Append("/sourceDt-ageMs=").Append(Milli(s.Source.Dt)).Append('|').Append(Milli(s.Age))
                    .Append("/previousSource-elapsedMs=").Append(w.PreviousSource.Sequence).Append('|').Append(Milli(s.Source.Time-w.PreviousSource.Time))
                    .Append("/action=").Append(w.Action).Append("/native-trialNm=").Append(Torque(w.NativeTorque)).Append('|')
                    .Append(float.IsFinite(w.Trial) ? Torque(w.TrialTorque) : "NA")
                    .Append("/min-gap-nativeNext-trialNextMm=").Append(Milli(w.Min)).Append('|').Append(Milli(w.Gap)).Append('|')
                    .Append(Milli(w.Native)).Append('|').Append(Milli(w.Trial)).Append("/next-local-minMm=").Append(w.Next).Append('|').Append(Milli(w.Measured))
                    .Append("/bout-end=").Append(w.End ?? "Open").Append('|').Append(w.EndAt);
                var e = w.Entry;
                if (e.Local > 0) b.Append("/ordinary-shared-local-source=").Append(e.Step.Sequence).Append('|').Append(e.Local).Append('|').Append(e.Source.Sequence);
                b.Append("/actualOutcome-joined-Ns=");
                if (e.Local == 0) b.Append("NoSameBoutOrdinary|0|NA");
                else if (ledger?.AppendIntervalLoad(b,e.Step,e.Source,e.Local,e.Root,e.Body,e.Floor,RightFormalLoadAudit.Start.Ordinary) == null)
                    b.Append("NoMatchingLedger|NA|NA");
                foreach (var row in w.Following)
                {
                    b.Append("\nRIGHT_APPROACH_ANKLE_STEP_V042370/seed-local-shared-source=").Append(s.Local).Append('|')
                        .Append(row.Frame.Local).Append('|').Append(row.Frame.Step.Sequence).Append('|').Append(row.Frame.Source.Sequence)
                        .Append("/phase-free-ordinary-miss=").Append(row.Phase).Append('|').Append(row.Free).Append('|')
                        .Append(row.Ordinary).Append('|').Append(row.Miss).Append("/min-velocityPred-gapMm=")
                        .Append(Milli(row.Sole)).Append('|').Append(Milli(row.PredictedSole)).Append('|').Append(Milli(row.Frame.Gap));
                }
            }
        }
    }
}
