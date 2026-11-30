using System;
using System.Globalization;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A live pair may stay enabled across an unload. This owner has no OFF->ON operation.
    // Local authorization and bilateral confirmation both occur before the upcoming Unity solve.
    internal sealed class LeftReleaseContact
    {
        internal enum Role { Off, Observe, Retain, Peer }
        internal enum End { None, PeerMismatch, Clock, Geometry, Stale, Height, Depth, Gap, Lift, Timeout, Handoff, Miss, Stop, Fault }
        internal const float MaxSeconds = .350f;
        internal const float LiftHeight = .002f;
        internal struct Frame
        {
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal int Local, Floor, Root, Body, Continuity;
            internal bool Exact, CurrentGait, Footprint, TangentOnly, FreshSequence;
            internal float Age, Min, Gap, CornerV, SourceNormal;
            internal Vector3 Ankle;
            internal bool ClockValid => Step.Valid && Source.Valid && Step.Epoch == Source.Epoch &&
                Step.SourceSequence == Source.Sequence && Local > 0 && Root != 0 && Body != 0;
            internal bool Follows(in Frame before) => ClockValid && before.ClockValid &&
                Step.Epoch == before.Step.Epoch && Step.Sequence == before.Step.Sequence + 1 && Local == before.Local + 1 &&
                Step.FixedTime >= before.Step.FixedTime && Step.UnscaledTime >= before.Step.UnscaledTime &&
                Floor != 0 && Floor == before.Floor && Body == before.Body && Root == before.Root &&
                Continuity == before.Continuity && (Source.Matches(before.Source) ||
                    (Source.Sequence > before.Source.Sequence && Source.Time > before.Source.Time));
        }

        internal static Role SelectRole(string arm, string side)
        {
            if (!PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm)) return Role.Off;
            if (string.Equals(side, "RIGHT", StringComparison.OrdinalIgnoreCase)) return Role.Peer;
            if (!string.Equals(side, "LEFT", StringComparison.OrdinalIgnoreCase)) return Role.Off;
            return Role.Retain;
        }

        private readonly Action<string> _log;
        internal LeftReleaseContact(Action<string> log = null) { _log = log; }
        internal Role Selected { get; private set; }
        internal bool Left => Selected == Role.Observe || Selected == Role.Retain;
        internal bool Pending { get; private set; }
        internal bool Physical { get; private set; }
        internal bool NeedsPeer => Pending && Left;
        internal bool FollowingFormal => _handoffOrigin > 0;
        internal Frame Release { get; private set; }
        private Frame _last, _idleHit, _formalSolve, _formalReadback;
        private Role _summaryRole;
        private int _proposed, _peerRejected;
        private bool _windowAtTraceStart, _formalAtTraceStart;
        private End _entry;
        private double _elapsed;
        private int _verifiedLocal, _origin, _steps, _callbacks, _nonzero, _unread, _pairs, _eligible, _starts, _totalSteps, _violations;
        private float _min, _maxGap, _travel, _contactTravel, _normalImpulse, _peakImpulse;
        private int _lastHitLocal, _contactIntervals;
        private int _handoffOrigin, _handoffFloor, _loadedLocal;
        private bool _sawCallback, _sawNonzero, _sawLoad, _sawLoadedImpulse;

        internal void Select(Role role)
        {
            if (Physical || Pending) throw new InvalidOperationException("LEFT_RELEASE_CONTACT_LIVE_AT_SELECTION");
            ClearLive();
            Selected = _summaryRole = role;
            ResetTrace();
        }

        internal void ResetTrace()
        {
            _windowAtTraceStart = Physical;
            _formalAtTraceStart = FollowingFormal;
            _proposed = _peerRejected = 0;
            _pairs = _eligible = _starts = _totalSteps = _violations = 0;
        }

        internal void ClearLive()
        {
            Pending = Physical = false;
            Release = _idleHit = _formalSolve = _formalReadback = _last = default;
            _origin = _verifiedLocal = _handoffOrigin = _loadedLocal = 0;
        }

        internal void DisableSelection()
        {
            ClearLive();
            Selected = Role.Off;
        }

        internal void FormalSolve(in Frame frame, bool idle)
        {
            // A callback is useful for the next release only if it belongs to a completed idle formal solve.
            _formalSolve = idle && Selected != Role.Off ? frame : default;
        }

        internal void FormalHit(in PhysicsStepContext step, int local, int floor)
        {
            if (_formalSolve.Step.Matches(step) && _formalSolve.Local == local && _formalSolve.Floor == floor)
                _idleHit = _formalSolve;
        }

        internal void FormalExit(in PhysicsStepContext step, int local, int floor)
        {
            if (_idleHit.Step.Matches(step) && _idleHit.Local == local && _idleHit.Floor == floor) _idleHit = default;
        }

        // Called only at the original formal -> TRANSITION_TO_SWING release, before any new solve.
        internal bool Propose(in Frame f)
        {
            if (Selected == Role.Off || Pending || Physical || Release.Step.Matches(f.Step) || !f.Follows(_idleHit) || !f.FreshSequence ||
                !f.CurrentGait || !f.TangentOnly || !f.Exact || !float.IsFinite(f.Age) ||
                f.Age < 0f || f.Age > FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds) return false;
            Release = f;
            if (Selected == Role.Peer) return false;
            _proposed++;
            _entry = EntryReason(f);
            Pending = true;
            Physical = Selected == Role.Retain && _entry == End.None;
            _last = f;
            _verifiedLocal = 0;
            return Physical;
        }

        private static End Geometry(in Frame f)
        {
            if (!f.Exact || !f.CurrentGait || !f.Footprint || !float.IsFinite(f.Min) || !float.IsFinite(f.Gap) ||
                f.Gap < 0f || !float.IsFinite(f.CornerV) || !float.IsFinite(f.SourceNormal) ||
                !float.IsFinite(f.Ankle.x) || !float.IsFinite(f.Ankle.y) || !float.IsFinite(f.Ankle.z)) return End.Geometry;
            if (!f.FreshSequence || !float.IsFinite(f.Age) || f.Age < 0f ||
                f.Age > FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds) return End.Stale;
            if (f.Min < -FootContactGeometryLimits.OrdinaryPenetrationMeters) return End.Depth;
            if (f.Min > FootContactGeometryLimits.RecoveryMaxGapMeters) return End.Height;
            if (f.Gap >= FootContactGeometryLimits.AnchorValidityMeters) return End.Gap;
            return End.None;
        }

        private static End EntryReason(in Frame f)
        {
            var reason = Geometry(f);
            if (reason != End.None) return reason;
            if (f.Gap > FootContactGeometryLimits.RecoveryMaxAnchorGapMeters) return End.Gap;
            if (f.Min > LiftHeight || f.SourceNormal > 0f) return End.Lift;
            return f.Step.Dt <= MaxSeconds ? End.None : End.Timeout;
        }

        internal bool IsCurrentProposal(in PhysicsStepContext step, in Frame current, int completedLocal) =>
            NeedsPeer && Release.Step.Matches(step) && current.Step.Matches(step) &&
            Release.Local == completedLocal && current.Local == completedLocal && Release.Source.Matches(current.Source) &&
            Release.Body == current.Body && Release.Root == current.Root && Release.Floor == current.Floor &&
            Release.Continuity == current.Continuity;

        internal bool MatchesPeer(in PhysicsStepContext step, in Frame r, int peerLocal) => NeedsPeer && Release.Step.Matches(step) &&
            r.Step.Matches(step) && Release.Source.Matches(r.Source) && Release.Root == r.Root &&
            r.Body != 0 && r.Body != Release.Body && r.Floor == Release.Floor && r.Local > 0 && r.Local == peerLocal;

        // Called once between leg completion and PhysX. A rejected provisional pair is physically disabled by the caller first.
        internal bool Resolve(bool paired)
        {
            if (!NeedsPeer) return false;
            if (paired && Physical && _verifiedLocal != Release.Local) return false;
            Pending = false;
            if (!paired) { _peerRejected++; Physical = false; return true; }
            _pairs++;
            bool eligible = _entry == End.None;
            if (eligible) _eligible++;
            Write("PAIR", Release, "entry=" + _entry + "/retained=" + Physical +
                "/min-gapMm=" + Mm(Release.Min) + "|" + Mm(Release.Gap));
            if (!Physical) return true;
            _starts++;
            _steps = 1; _totalSteps++;
            _origin = Release.Local; _elapsed = Release.Step.Dt;
            _callbacks = _nonzero = _unread = _lastHitLocal = _contactIntervals = 0;
            _travel = _contactTravel = _normalImpulse = _peakImpulse = 0f;
            _min = Release.Min; _maxGap = Release.Gap;
            return true;
        }

        internal End Advance(in Frame f)
        {
            if (!Physical || Pending || _verifiedLocal != _last.Local) return End.Fault;
            if (!f.Follows(_last)) return End.Clock;
            // Compare the PRE poses on either side of the last completed solve, including an exit boundary.
            // The callback tags that interval even when the next PRE pose is already above the lift threshold.
            if (float.IsFinite(f.Ankle.x) && float.IsFinite(f.Ankle.z))
            {
                float dx = f.Ankle.x - _last.Ankle.x, dz = f.Ankle.z - _last.Ankle.z;
                float distance = (float)Math.Sqrt(dx * dx + dz * dz);
                _travel += distance;
                if (_lastHitLocal == _last.Local) { _contactTravel += distance; _contactIntervals++; }
            }
            var reason = Geometry(f);
            if (reason != End.None) return reason;
            if (f.Min > LiftHeight && f.Min > _last.Min && f.CornerV > 0f) return End.Lift;
            if (_elapsed + f.Step.Dt > MaxSeconds + 0.0000001) return End.Timeout;
            _min = Math.Min(_min, f.Min); _maxGap = Math.Max(_maxGap, f.Gap);
            _last = f;
            return End.None;
        }

        internal bool CanEnterSolve(in PhysicsStepContext step) => !NeedsPeer && (!Physical || ReadyForSolve(step));

        internal bool ReadyForSolve(in PhysicsStepContext step) => Physical && !Pending && _origin > 0 &&
            _last.Step.Matches(step) && _verifiedLocal == _last.Local;

        internal bool FormalCallbackMatches(in PhysicsStepContext step, int local, int floor) =>
            FollowingFormal && _formalReadback.Step.Matches(step) && _formalReadback.Local == local && _handoffFloor == floor;

        internal bool VerifyUnloaded(in PhysicsStepContext step, int local, bool unloaded)
        {
            if (!Physical || !_last.Step.Matches(step) || local != _last.Local || !unloaded || _verifiedLocal == local)
            { _violations++; return false; }
            _verifiedLocal = local;
            if (!Pending) { _steps++; _totalSteps++; _elapsed += step.Dt; }
            return true;
        }

        internal void EndWindow(End why, in Frame end)
        {
            if (_origin != 0)
            {
                Write("END", end, "origin=" + _origin + "/end=" + why + "/unloadedSolves=" + _steps +
                    "/elapsedMs=" + N((float)(_elapsed * 1000.0)) + "/callbacks-nonzero-unread=" + _callbacks + "|" + _nonzero + "|" + _unread +
                    "/signedNormalNs=" + N(_normalImpulse) + "/minSole-peakGap-ankleTravelMm=" + Mm(_min) + "|" + Mm(_maxGap) + "|" + Mm(_travel) +
                    "/callbackIntervals-ankleTravelMm-peakAbsNormalNs=" + _contactIntervals + "|" + Mm(_contactTravel) + "|" + N(_peakImpulse) +
                    "/endSole-gapMm=" + Mm(end.Min) + "|" + Mm(end.Gap));
                if (why == End.Handoff)
                {
                    _handoffOrigin = _origin; _handoffFloor = Release.Floor; _loadedLocal = 0;
                    _formalReadback = default;
                    _sawCallback = _sawNonzero = _sawLoad = _sawLoadedImpulse = false;
                }
            }
            _origin = _verifiedLocal = 0;
            Physical = Pending = false;
        }

        internal void Callback(in Frame f, float normalImpulse)
        {
            if (Physical && !Pending && _origin > 0 && f.Step.Matches(_last.Step) && f.Local == _verifiedLocal && f.Floor == Release.Floor)
            {
                _callbacks++; _lastHitLocal = f.Local;
                if (!float.IsFinite(normalImpulse)) _unread++;
                else
                {
                    _normalImpulse += normalImpulse;
                    _peakImpulse = Math.Max(_peakImpulse, Math.Abs(normalImpulse));
                    if (normalImpulse != 0f) _nonzero++;
                }
            }
            else if (!Physical && FormalCallbackMatches(f.Step, f.Local, f.Floor) && f.Source.Matches(_formalReadback.Source) &&
                f.Body == Release.Body && f.Root == Release.Root)
            {
                if (!_sawCallback) { _sawCallback = true; NoteFormal("Callback", f, normalImpulse); }
                if (float.IsFinite(normalImpulse) && normalImpulse != 0f)
                {
                    if (!_sawNonzero) { _sawNonzero = true; NoteFormal("Nonzero", f, normalImpulse); }
                    if (_loadedLocal == f.Local && !_sawLoadedImpulse)
                    { _sawLoadedImpulse = true; NoteFormal("LoadedImpulse", f, normalImpulse); }
                }
            }
        }

        internal void ObserveLoad(in Frame f, bool loaded)
        {
            if (!FollowingFormal) return;
            if (!f.ClockValid || f.Step.Epoch != Release.Step.Epoch || f.Local <= _handoffOrigin ||
                f.Step.Sequence - Release.Step.Sequence != f.Local - _handoffOrigin || f.Floor != _handoffFloor ||
                f.Body != Release.Body || f.Root != Release.Root)
            { EndFormal(f); return; }
            _formalReadback = f;
            _loadedLocal = loaded ? f.Local : 0;
            if (loaded && !_sawLoad) { _sawLoad = true; NoteFormal("Loaded", f, float.NaN); }
        }

        internal void EndFormal(in Frame f)
        {
            if (FollowingFormal) NoteFormal("Released", f, float.NaN);
            _handoffOrigin = _loadedLocal = 0;
            _formalReadback = default;
        }

        internal string Summary() => (_summaryRole != Role.Retain && _summaryRole != Role.Observe) ? "" : "\nLEFT_RELEASE_CONTACT_V041850/role=" + _summaryRole +
            "/proposed-rejectedByPeer=" + _proposed + "|" + _peerRejected +
            "/paired-eligible-retained=" + _pairs + "|" + _eligible + "|" + _starts + "/verifiedSolves-violations=" + _totalSteps + "|" + _violations +
            "/window-formalAtTraceStart=" + _windowAtTraceStart + "|" + _formalAtTraceStart;
        private void NoteFormal(string outcome, in Frame f, float impulse) => Write("FORMAL", f, "origin=" + _handoffOrigin +
            "/event=" + outcome + "/signedNormalNs=" + N(impulse));
        private void Write(string kind, in Frame f, string detail) => _log?.Invoke("[ARL][LEFT_RELEASE_" + kind +
            "_V041850] role=" + Selected + "/epoch-shared-local-source-floor=" + f.Step.Epoch + "|" + f.Step.Sequence +
            "|" + f.Local + "|" + f.Step.SourceSequence + "|" + f.Floor + "/" + detail);
        private static string N(float value) => float.IsFinite(value) ? value.ToString("G8", CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float value) => N(1000f * value);
    }
}
