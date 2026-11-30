using System;
using System.Collections.Generic;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One experiment per verified paired handoff. Endpoint N is read before the N lifecycle.
    // Only that lifecycle can authorize the upcoming solve. No callback grants a new contact.
    internal sealed class LeftTurnWeightRelief
    {
        internal const int MaxSolves = LeftTurnLoadPrefix.Lookahead;
        internal const float RetainedFraction = .5f;
        private const int ReportCapacity = 16;

        internal readonly struct Command
        {
            internal readonly Frame Frame;
            internal readonly int Lower, Upper;
            internal bool Reduced => Frame.Local > 0;
            internal float Fraction => Reduced ? RetainedFraction : 1f;

            internal Command(in Frame frame, int lower, int upper)
            { Frame = frame; Lower = lower; Upper = upper; }

            internal bool LowerForceMatches(float mass, Vector3 gravity, Vector3 applied) =>
                (applied + (mass * Fraction) * gravity).magnitude <= .0001f;

            internal bool Matches(in PhysicsStepContext step, int local, string side, int lower, int foot) =>
                Frame.ClockValid && Frame.Step.Matches(step) && Frame.Local == local && side == "LEFT" &&
                Lower == lower && Frame.Body == foot && lower != 0 && lower != foot && Upper != 0 &&
                Upper != lower && Upper != foot && Frame.Floor != 0;
        }

        private struct Sample
        {
            internal Frame Pre;
            internal bool Receipt, Reduced, Geometry, Ground;
            internal float LowerN, UpperN, FootGravityN, Gap, J;
        }

        private sealed class Window
        {
            internal int Entry, Origin, Lower, Upper, Selected, EndLocal, Gate, Missing, FullCount, ReducedCount;
            internal Frame Start, LastPre, Endpoint;
            internal bool Pending, ReceiptSeen, Forward, Authorized, PreviousReduced;
            internal float Peak;
            internal double FullJ, ReducedJ;
            internal string CommandEnd, End;
            internal readonly Sample[] Samples = new Sample[MaxSolves];
        }

        internal readonly bool Apply;
        private readonly List<Window> _saved = new(ReportCapacity);
        private Window _active, _lastClosed;
        private int _seeds, _selected, _issued, _settled;
        internal bool Tracking => _active != null;
        internal bool NeedsEndpoint => _active?.Pending == true;

        internal LeftTurnWeightRelief(bool apply) { Apply = apply; }

        private static bool Same(in Frame a, in Frame b) => a.ClockValid && b.ClockValid && a.Local == b.Local &&
            a.Step.Matches(b.Step) && a.Source.Matches(b.Source) && a.Root == b.Root && a.Body == b.Body &&
            a.Floor == b.Floor && a.Continuity == b.Continuity;

        internal void Seed(in LeftTurnLoadPrefix.Signal signal, in Frame end, int lower, float gap)
        {
            if (!signal.FiveLoaded || signal.Local != end.Local || signal.Target <= 0 || signal.Target >= signal.Entry ||
                signal.Entry >= end.Local || !end.ClockValid || end.Floor == 0 || end.Continuity <= 0 ||
                lower == 0 || lower == end.Body || !float.IsFinite(gap) || gap < 0f || gap >= LeftLoadedAnkleBrake.Gate) return;
            if (_active != null && Same(_active.Start, end)) return;
            Close("Restart", end.Local);
            _active = new Window { Entry = signal.Entry, Origin = signal.Target, Lower = lower, Start = end,
                Endpoint = end, Peak = gap, Forward = true };
            _seeds++;
            if (_saved.Count < ReportCapacity) _saved.Add(_active);
        }

        private static bool CurrentSupport(in Rise.PreRow p, bool eligible) => eligible && p.Strong &&
            p.Frame.CurrentGait && LeftTurnLoadPrefix.TurnOrStart(p.Motion) && p.Frame.Age >= 0f &&
            p.Frame.Age <= FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds && p.Frame.Gap >= 0f &&
            p.Frame.Gap < LeftLoadedAnkleBrake.Gate;

        internal Command Select(in Rise.PreRow p, int upper, bool eligible)
        {
            var w = _active;
            if (w == null) return default;
            var f = p.Frame;
            if (w.LastPre.ClockValid && Same(w.LastPre, f))
            {
                // The writers own the single physical commit. Re-reading an identical decision
                // before it is committed must not silently substitute the nominal amount.
                return w.Authorized && Apply && CurrentSupport(p, eligible) && w.Upper == upper && w.Lower == p.Lower &&
                    p.Formal && !p.Ordinary && p.Authorized == f.Floor && p.Target == w.Origin
                    ? new Command(f, p.Lower, upper) : default;
            }
            if (!f.ClockValid || f.Floor != w.Start.Floor || f.Body != w.Start.Body || f.Root != w.Start.Root ||
                f.Continuity != w.Start.Continuity || p.Lower != w.Lower || upper == 0 || upper == p.Lower ||
                upper == f.Body || (w.Upper != 0 && w.Upper != upper) ||
                !(w.LastPre.ClockValid ? f.Follows(w.LastPre) : Same(w.Start, f)))
            { Close("IdentityOrClock", f.Local); return default; }
            if (!p.Formal || p.Ordinary || p.Target != w.Origin || p.Authorized != f.Floor)
            { Close(p.Formal ? "SupportChanged" : "Release", f.Local); return default; }
            w.Upper = upper;
            if (w.Pending) { w.Missing++; w.CommandEnd ??= "MissingEndpoint"; }
            w.Pending = false;
            w.LastPre = f; w.ReceiptSeen = false;
            w.Authorized = false;
            if (w.CommandEnd != null) return default;
            if (!Same(w.Endpoint, f) || !w.Forward || !CurrentSupport(p, eligible))
            { w.CommandEnd = "CurrentSupportOrTrend"; return default; }
            w.Authorized = true;
            w.Samples[w.Selected++].Pre = f;
            _selected++;
            if (w.Selected == MaxSolves) w.CommandEnd = "Horizon";
            return Apply ? new Command(f, p.Lower, upper) : default;
        }

        // Called after both existing force owners return. The input mask distinguishes an audited
        // partial write from all nominal transfers. Unknown receipts cannot authorize continuation.
        internal void Receipt(in Rise.PreRow p, LeftHandoffAudit.Load loads, float lowerN, float upperN, float footGravityN)
        {
            var w = _active;
            if (w == null || !Same(w.LastPre, p.Frame) || w.Lower != p.Lower || w.ReceiptSeen) return;
            w.ReceiptSeen = true;
            bool reduced = loads == (LeftHandoffAudit.Load.Full | LeftHandoffAudit.Load.ReducedTransfer);
            bool matched = (reduced || loads == LeftHandoffAudit.Load.Full) && p.Formal && p.Authorized == p.Frame.Floor &&
                p.Target == w.Origin && reduced == (w.Authorized && Apply) &&
                float.IsFinite(lowerN) && lowerN > 0f && float.IsFinite(upperN) && upperN > 0f &&
                float.IsFinite(footGravityN) && footGravityN < 0f;
            if (!matched) { w.CommandEnd ??= "LoadReceipt"; w.Missing++; w.Forward = false; return; }
            w.Pending = true;
            w.PreviousReduced = reduced;
            if (!w.Authorized) return;
            ref var row = ref w.Samples[w.Selected - 1];
            row.Receipt = true; row.Reduced = reduced;
            row.LowerN = lowerN; row.UpperN = upperN; row.FootGravityN = footGravityN;
            if (reduced) _issued++;
        }

        internal void Settle(in Frame end, int lower, int authorized, bool captured, in Rise.Solve solve)
        {
            var w = _active;
            if (w == null || !w.Pending || Same(w.LastPre, end)) return;
            w.Pending = false;
            if (!end.Follows(w.LastPre) || w.Lower != lower || authorized != end.Floor || !captured ||
                solve.From != w.LastPre.Local || solve.To != end.Local || !HipPointPairMobility.V(solve.After) ||
                !HipPointPairMobility.V(solve.Before))
            { w.Missing++; w.CommandEnd ??= "MissingEndpoint"; return; }
            float gap = solve.After.magnitude;
            w.Endpoint = end;
            w.Peak = Math.Max(w.Peak, gap);
            bool read = solve.ReadImpulse && float.IsFinite(solve.GroundY);
            w.Forward = read && solve.GroundY > 0f && solve.PointPairKnown && solve.LowerY > 0f &&
                gap > solve.Before.magnitude && gap < LeftLoadedAnkleBrake.Gate;
            if (w.Authorized)
            {
                ref var row = ref w.Samples[w.Selected - 1];
                row.Geometry = true; row.Gap = gap; row.Ground = read; row.J = solve.GroundY;
            }
            if (!read) { w.Missing++; w.CommandEnd ??= "MissingImpulse"; return; }
            if (w.PreviousReduced)
            { w.ReducedJ += solve.GroundY; if (solve.GroundY > 0f) w.ReducedCount++; _settled++; }
            else { w.FullJ += solve.GroundY; if (solve.GroundY > 0f) w.FullCount++; }
        }

        // The real ankle gate can be observed on the same PRE as a natural release.
        internal void Boundary(in Rise.PreRow p, bool gate)
        {
            var w = _active ?? _lastClosed;
            if (w == null || (!Tracking && (!gate || w.End != "Release" || w.EndLocal != p.Frame.Local))) return;
            var previous = w.LastPre.ClockValid ? w.LastPre : w.Start;
            if (p.Lower != w.Lower || !(Same(previous, p.Frame) || p.Frame.Follows(previous))) return;
            if (gate) { w.Gate = p.Frame.Local; if (float.IsFinite(p.Frame.Gap)) w.Peak = Math.Max(w.Peak, p.Frame.Gap); }
            if (gate && _active == null)
            {
                w.End = "AnkleGate";
                if (w.CommandEnd == "Release") w.CommandEnd = "AnkleGate";
                return;
            }
            if (gate || !p.Formal) Close(gate ? "AnkleGate" : "Release", p.Frame.Local);
        }

        internal void Close(string reason, int local)
        {
            if (_active == null) return;
            if (_active.Pending) _active.Missing++;
            _active.End = reason; _active.EndLocal = local;
            _active.CommandEnd ??= reason;
            _lastClosed = _active; _active = null;
        }

        private static string N(double x) => RightFormalLoadAudit.Number(x);

        internal void Append(StringBuilder b)
        {
            b.Append("\nLEFT_SUPPORT_RISE_WEIGHT_SUMMARY_V042430/mode=").Append(Apply ? "Apply" : "Observe")
                .Append("/signals-saved-omitted=").Append(_seeds).Append('|').Append(_saved.Count).Append('|').Append(_seeds - _saved.Count)
                .Append("/selected-reducedIssued-reducedSettled=").Append(_selected).Append('|').Append(_issued).Append('|').Append(_settled);
            foreach (var w in _saved)
            {
                b.Append("\nLEFT_SUPPORT_RISE_WEIGHT_WINDOW_V042430/release-entry-seed=").Append(w.Origin).Append('|').Append(w.Entry).Append('|').Append(w.Start.Local)
                    .Append("/epoch-root-shoe-lower-upper-floor=").Append(w.Start.Step.Epoch).Append('|').Append(w.Start.Root).Append('|').Append(w.Start.Body)
                    .Append('|').Append(w.Lower).Append('|').Append(w.Upper).Append('|').Append(w.Start.Floor)
                    .Append("/selected-commandEnd=").Append(w.Selected).Append('|').Append(w.CommandEnd ?? "Open")
                    .Append("/end-local-gate=").Append(w.End ?? "Open").Append('|').Append(w.EndLocal).Append('|').Append(w.Gate)
                    .Append("/peakAnkleMm=").Append(N(w.Peak * 1000d))
                    .Append("/fromSeed-fullPositive-reducedPositive-fullSignedNs-reducedSignedNs-missing=").Append(w.FullCount).Append('|')
                    .Append(w.ReducedCount).Append('|').Append(N(w.FullJ)).Append('|').Append(N(w.ReducedJ)).Append('|').Append(w.Missing);
                for (int i = 0; i < w.Selected; i++)
                {
                    ref var r = ref w.Samples[i];
                    b.Append("\nLEFT_SUPPORT_RISE_WEIGHT_STEP_V042430/seed-local-shared-source=").Append(w.Start.Local).Append('|').Append(r.Pre.Local)
                        .Append('|').Append(r.Pre.Step.Sequence).Append('|').Append(r.Pre.Source.Sequence)
                        .Append("/requestedScale=").Append(Apply ? "0.5" : "1")
                        .Append("/receipt-scale-lowerN-upperN-footGravityN=").Append(r.Receipt)
                        .Append('|').Append(!r.Receipt ? "NA" : r.Reduced ? "0.5" : "1").Append('|').Append(r.Receipt ? N(r.LowerN) : "NA")
                        .Append('|').Append(r.Receipt ? N(r.UpperN) : "NA").Append('|').Append(r.Receipt ? N(r.FootGravityN) : "NA")
                        .Append("/settledAnkleMm-signedGroundNs=").Append(r.Geometry ? N(r.Gap * 1000d) : "NA").Append('|').Append(r.Ground ? N(r.J) : "NA");
                }
            }
        }
    }
}
