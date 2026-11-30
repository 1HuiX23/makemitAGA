using System;
using System.Globalization;
using System.Text;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The schedule belongs to N. Position and impulse are read at N+1, even on an ankle stop.
    // A confirmed prefix can select the next transfer only if that new solve still qualifies.
    internal sealed class LeftSupportAnkleRise
    {
        internal const int Capacity=64, Prefix=16, Tail=6;
        internal struct PreRow
        {
            internal Frame Frame;
            internal int Lower, Authorized, Target;
            internal bool Ordinary, Formal, Known, Full, Reduced, Strong, RawGaitKnown;
            internal FootGaitEvidence RawGait;
            internal Quaternion SourceRotation;
            internal string Motion, Gait, Life;
        }
        internal struct VerticalTravel
        {
            internal bool Sampled;
            internal float LowerCom, LowerLever, FootCom, FootLever;

            // Compare world-Y changes at each ankle, then both relative components.
            // 10 micrometres is the settled ring's scalar projection tolerance.
            internal bool Closes(in Solve s) => Sampled && s.PointPairKnown &&
                Math.Abs((LowerCom+LowerLever)-s.LowerY)<=.00001f &&
                Math.Abs((FootCom+FootLever)-s.FootY)<=.00001f &&
                Math.Abs((LowerCom-FootCom)-s.ComY)<=.00001f &&
                Math.Abs((LowerLever-FootLever)-s.LeverY)<=.00001f &&
                Math.Abs((s.After.y-s.Before.y)-(s.ComY+s.LeverY))<=.00001f;
        }
        internal struct Solve
        {
            internal int From, To;
            internal Vector3 Before, After; // Lower ankle minus foot ankle, world space.
            internal float ComY, LeverY, LowerY, FootY, GroundY;
            internal float KneeImpulseY, PreLowerVy, PostLowerVy;
            internal VerticalTravel Travel;
            internal bool ReadImpulse;
            internal bool PointPairKnown => float.IsFinite(LowerY) && float.IsFinite(FootY);
        }
        private struct Reading
        {
            internal Solve Solve;
            internal float Dt;
            internal string Motion, Gait;
            internal bool Strong, CurrentGait, RawGaitKnown;
            internal FootGaitEvidence RawGait;
        }
        private struct Window
        {
            internal PreRow Entry, Previous;
            internal LeftTurnLoadPrefix Turn;
            internal int Scheduled, UnreadSchedule, Resolved, Missing, PointPairs, ImpulseCount, Nonzero, UnknownImpulse;
            internal int FirstFull, LastFull, Streak, Longest, LastResolved, First10, First20, First25;
            internal int EndLocal, GateAt, FirstWeak, FirstJoined, LastJoinedTo, JoinedStreak, LongestJoined;
            internal double JoinedDuration, LongestJoinedDuration;
            internal string End, EndMotion, EndGait, Life, Gate;
            internal bool EndStrong, EndCurrentGait, EndRawGaitKnown;
            internal float EndGap, EndAge;
            internal FootGaitEvidence EndRawGait;
            internal double Duration, CurrentDuration, LongestDuration, Ground, Com, Lever, Lower, Foot;
            internal Reading Peak;
        }

        private readonly Window[] _windows=new Window[Capacity + 1]; // The scratch slot keeps the live prefix running when the printed archive is full.
        private readonly Reading[] _steps=new Reading[Capacity*Prefix];
        private readonly Reading[] _tail=new Reading[Capacity*Tail];
        private int _count, _active=-1, _lastWindow=-1, _dropped, _faults, _invalid;
        private bool _pending, _sealed;
        internal bool Tracking => !_sealed && _active>=0;
        internal bool WantsSettled => Tracking && _pending;
        internal static bool IsMoving(string motion) =>
            FootLandingOpportunityAudit.ClassifySource(motion)==FootLandingOpportunityAudit.SourceKind.Motion;
        private static bool Valid(in PreRow p) => p.Frame.ClockValid && p.Frame.Floor!=0 && p.Frame.Continuity>0 &&
            p.Lower!=0 && p.Lower!=p.Frame.Body && (!p.Formal || p.Authorized==p.Frame.Floor);

        internal void Pre(in PreRow p)
        {
            if (_sealed) return;
            if (Tracking)
            {
                ref var last=ref _windows[_active].Previous;
                if (p.Frame.Step.Matches(last.Frame.Step) && p.Frame.Local==last.Frame.Local && p.Frame.Source.Matches(last.Frame.Source) &&
                    p.Frame.Root==last.Frame.Root && p.Frame.Body==last.Frame.Body && p.Frame.Floor==last.Frame.Floor &&
                    p.Frame.Continuity==last.Frame.Continuity && p.Lower==last.Lower && p.Formal==last.Formal) return;
                if (!Valid(p) || p.Lower!=last.Lower || !p.Frame.Follows(last.Frame)) End("IDENTITY_OR_CLOCK_BREAK",p);
                else if (!p.Formal) End("RELEASE",p);
                else if (p.Ordinary) End("RESTART",p);
            }
            if (!Tracking)
            {
                if (!p.Ordinary || !p.Formal || (p.Target==0 && !IsMoving(p.Motion))) return;
                if (!Valid(p)) { _invalid++; return; }
                if (_count == Capacity) { _dropped++; _active = Capacity; }
                else _active = _count++;
                _lastWindow = _active;
                _windows[_active] = default;
                _windows[_active].Entry=p;
            }
            ref var w=ref _windows[_active];
            MissPending(ref w);
            w.Previous=p;
            if (p.Frame.CurrentGait && p.Gait!=null && !p.Strong && w.FirstWeak==0) w.FirstWeak=p.Frame.Local;
            if (!p.Known) w.UnreadSchedule++;
            if (!p.Known || (w.FirstFull>0 && !p.Full)) w.Turn.Cut();
            _pending=p.Known && p.Full;
            if (_pending)
            {
                w.Scheduled++;
                if (w.FirstFull==0) w.FirstFull=p.Frame.Local;
                w.LastFull=p.Frame.Local;
            }
            else { w.Streak=0; w.CurrentDuration=0; }
        }

        private void MissPending(ref Window w)
        {
            if (!_pending) return;
            w.Missing++;
            w.Turn.Cut();
            w.Streak=0; w.CurrentDuration=0;
            _pending=false;
        }

        internal LeftTurnLoadPrefix.Signal Settle(in Frame endpoint,int lower,int authorized,bool captured,in Solve s)
        {
            if (!WantsSettled) return default;
            ref var w=ref _windows[_active];
            ref var pre=ref w.Previous;
            if (endpoint.Local==pre.Frame.Local && endpoint.Step.Matches(pre.Frame.Step) &&
                endpoint.Source.Matches(pre.Frame.Source) && endpoint.Body==pre.Frame.Body && endpoint.Root==pre.Frame.Root &&
                endpoint.Floor==pre.Frame.Floor && endpoint.Continuity==pre.Frame.Continuity && lower==pre.Lower &&
                authorized==pre.Authorized) return default; // A repeated settled notification for the preceding solve.
            if (!endpoint.Follows(pre.Frame) || lower!=pre.Lower || authorized!=pre.Authorized ||
                endpoint.Floor!=authorized || !captured || s.From!=pre.Frame.Local || s.To!=endpoint.Local ||
                !HipPointPairMobility.V(s.Before) || !HipPointPairMobility.V(s.After) ||
                !float.IsFinite(s.ComY) || !float.IsFinite(s.LeverY))
            { MissPending(ref w); return default; }
            _pending=false;
            if (s.From!=w.LastResolved) { w.Streak=0; w.CurrentDuration=0; }
            w.LastResolved=s.To;
            w.Duration+=pre.Frame.Step.Dt; w.CurrentDuration+=pre.Frame.Step.Dt;
            w.Streak++; w.Longest=Math.Max(w.Longest,w.Streak);
            w.LongestDuration=Math.Max(w.LongestDuration,w.CurrentDuration);
            w.Com+=s.ComY; w.Lever+=s.LeverY;
            if (s.PointPairKnown) { w.PointPairs++; w.Lower+=s.LowerY; w.Foot+=s.FootY; }
            if (s.ReadImpulse && float.IsFinite(s.GroundY))
            {
                w.ImpulseCount++; w.Ground+=s.GroundY;
                if (s.GroundY!=0f)
                {
                    w.Nonzero++;
                    if (w.FirstJoined==0) w.FirstJoined=s.From;
                    if (w.LastJoinedTo!=s.From) { w.JoinedStreak=0; w.JoinedDuration=0; }
                    w.LastJoinedTo=s.To; w.JoinedStreak++; w.JoinedDuration+=pre.Frame.Step.Dt;
                    w.LongestJoined=Math.Max(w.LongestJoined,w.JoinedStreak);
                    w.LongestJoinedDuration=Math.Max(w.LongestJoinedDuration,w.JoinedDuration);
                }
            }
            else w.UnknownImpulse++;
            var reading=new Reading { Solve=s, Dt=pre.Frame.Step.Dt, Motion=pre.Motion, Gait=pre.Gait, Strong=pre.Strong,
                CurrentGait=pre.Frame.CurrentGait, RawGaitKnown=pre.RawGaitKnown, RawGait=pre.RawGait };
            if (_active < Capacity)
            {
                if (w.Resolved<Prefix) _steps[_active*Prefix+w.Resolved]=reading;
                else _tail[_active*Tail+w.Resolved%Tail]=reading;
            }
            w.Resolved++;
            if (w.Resolved==1 || s.After.sqrMagnitude>w.Peak.Solve.After.sqrMagnitude) w.Peak=reading;
            float gap=s.After.magnitude;
            if (gap>=.010f && w.First10==0) w.First10=s.To;
            if (gap>=.020f && w.First20==0) w.First20=s.To;
            if (gap>=.025f && w.First25==0) w.First25=s.To;
            if (!LeftTurnLoadPrefix.EligibleEntry(w.Entry)) return default;
            var signal = w.Turn.Observe(w.Entry.Frame.Local, w.FirstFull, pre, s, endpoint.Step.Dt);
            signal.Target = w.Entry.Target;
            return signal;
        }

        // This boundary follows the actual native lifecycle, before subsequent controllers may abort.
        internal void Lifecycle(in PreRow boundary)
        {
            if (!Tracking) return;
            ref var last=ref _windows[_active].Previous;
            if (!Valid(boundary) || boundary.Lower!=last.Lower || !boundary.Frame.Follows(last.Frame))
            { End("IDENTITY_OR_CLOCK_BREAK",boundary); return; }
            if (!boundary.Formal) End("RELEASE",boundary);
        }

        // A genuine release and an actual native ankle stop may occur on the same PRE. Preserve both.
        internal void Gate(in PreRow boundary,string reason)
        {
            if (_sealed || _lastWindow<0 || reason!="ANKLE_TRANSLATION_TETHER_OVER_30MM") return;
            ref var w=ref _windows[_lastWindow];
            if (!Valid(boundary) || boundary.Lower!=w.Previous.Lower || !boundary.Frame.Follows(w.Previous.Frame) ||
                (!Tracking && (w.End!="RELEASE" || w.EndLocal!=boundary.Frame.Local))) return;
            w.GateAt=boundary.Frame.Local; w.Gate=reason;
            if (Tracking) End("ANKLE_GATE",boundary);
        }

        internal void Fault()
        {
            if (_sealed) return;
            _faults++;
            if (Tracking) End("READ_FAULT",default);
        }
        internal void Seal()
        {
            if (Tracking) End("OPEN_AT_STOP",default);
            _sealed=true;
        }
        private void End(string reason,in PreRow p)
        {
            ref var w=ref _windows[_active];
            MissPending(ref w);
            w.End=reason; w.EndLocal=p.Frame.Local; w.EndGap=w.EndAge=float.NaN;
            if (reason is "ANKLE_GATE" or "RELEASE" or "RESTART")
            {
                w.EndMotion=p.Motion; w.EndGait=p.Gait; w.EndStrong=p.Strong; w.Life=p.Life;
                w.EndCurrentGait=p.Frame.CurrentGait; w.EndRawGaitKnown=p.RawGaitKnown; w.EndRawGait=p.RawGait;
                w.EndGap=p.Frame.Gap; w.EndAge=p.Frame.Age;
                if (p.Frame.CurrentGait && p.Gait!=null && !p.Strong && w.FirstWeak==0) w.FirstWeak=p.Frame.Local;
            }
            _active=-1;
        }

        private static string N(double n) => double.IsFinite(n) ? n.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(double m) => N(m*1000d);
        private static void AppendGait(StringBuilder b,bool known,in FootGaitEvidence gait)
        {
            b.Append("/sourceHits-same-surface-clearanceMm-tangentMps-normalMps-swingTrigger=");
            if (!known) { b.Append("NA"); return; }
            b.Append(gait.Hits).Append('|').Append(gait.Same).Append('|').Append(gait.Surface).Append('|')
                .Append(Mm(gait.Clearance)).Append('|').Append(N(gait.Tangent)).Append('|')
                .Append(N(gait.SignedNormal)).Append('|').Append(gait.Swing);
        }

        private static void AppendReading(StringBuilder b,int entry,string which,in Reading r)
        {
            var s=r.Solve;
            b.Append("\nLEFT_SUPPORT_RISE_STEP_V041940/entry-kind=").Append(entry).Append('|').Append(which)
                .Append("/pre-settled=").Append(s.From).Append('|').Append(s.To).Append("/dtMs=").Append(Mm(r.Dt))
                .Append("/source-gait-strong=").Append(r.Motion??"NA").Append('|').Append(r.Gait??"NA").Append('|').Append(r.CurrentGait ? r.Strong.ToString() : "NA")
                .Append("/pre-postGapMm=").Append(Mm(s.Before.magnitude)).Append('|').Append(Mm(s.After.magnitude))
                .Append("/preY-postY-postPlanarMm=").Append(Mm(s.Before.y)).Append('|').Append(Mm(s.After.y)).Append('|')
                .Append(Mm(Math.Sqrt((double)s.After.x*s.After.x+(double)s.After.z*s.After.z)))
                .Append("/lowerPoint-footPoint-relativeCom-relativeLeverMm=").Append(Mm(s.LowerY)).Append('|')
                .Append(Mm(s.FootY)).Append('|').Append(Mm(s.ComY)).Append('|').Append(Mm(s.LeverY))
                .Append("/groundWorldY_Ns=").Append(s.ReadImpulse ? N(s.GroundY) : "NA");
            AppendGait(b,r.RawGaitKnown,r.RawGait);
        }
        internal void Append(StringBuilder b)
        {
            int scheduled=0,resolved=0,gates=0;
            for (int i=0;i<_count;i++)
            {
                ref var w=ref _windows[i];
                var f=w.Entry.Frame;
                scheduled+=w.Scheduled; resolved+=w.Resolved; if (w.GateAt>0) gates++;
                b.Append("\nLEFT_SUPPORT_RISE_WINDOW_V041940/entry-targetOrigin=").Append(f.Local).Append('|').Append(w.Entry.Target)
                    .Append("/epoch-shared-root-lower-foot-floor=").Append(f.Step.Epoch).Append('|').Append(f.Step.Sequence).Append('|')
                    .Append(f.Root).Append('|').Append(w.Entry.Lower).Append('|').Append(f.Body).Append('|').Append(f.Floor)
                    .Append("/entryMotion=").Append(w.Entry.Motion??"NA").Append("/firstFull-lastFull-lastSettled=").Append(w.FirstFull)
                    .Append('|').Append(w.LastFull).Append('|').Append(w.LastResolved)
                    .Append("/scheduled-resolved-missing-unreadSchedule=").Append(w.Scheduled).Append('|').Append(w.Resolved)
                    .Append('|').Append(w.Missing).Append('|').Append(w.UnreadSchedule)
                    .Append("/longestConsecutive-totalMs-longestMs=").Append(w.Longest).Append('|').Append(Mm(w.Duration)).Append('|').Append(Mm(w.LongestDuration))
                    .Append("/firstJoined-longestJoined-longestJoinedMs=").Append(w.FirstJoined).Append('|').Append(w.LongestJoined).Append('|').Append(Mm(w.LongestJoinedDuration))
                    .Append("/readable-nonzero-unread-groundWorldY_Ns=").Append(w.ImpulseCount).Append('|').Append(w.Nonzero).Append('|')
                    .Append(w.UnknownImpulse).Append('|').Append(w.ImpulseCount>0 ? N(w.Ground) : "NA")
                    .Append("/pointPairs=").Append(w.PointPairs).Append("/sumLower-foot-relativeCom-relativeLeverMm=");
                if (w.Resolved>0) b.Append(w.PointPairs>0 ? Mm(w.Lower) : "NA").Append('|').Append(w.PointPairs>0 ? Mm(w.Foot) : "NA").Append('|').Append(Mm(w.Com)).Append('|').Append(Mm(w.Lever));
                else b.Append("NA|NA|NA|NA");
                b.Append("/firstSettledAt10-20-25mm=").Append(w.First10).Append('|').Append(w.First20).Append('|').Append(w.First25)
                    .Append("/firstWeak-end-local=").Append(w.FirstWeak).Append('|').Append(w.End??"OPEN").Append('|').Append(w.EndLocal)
                    .Append("/endMotion-gait-strong-life=").Append(w.EndMotion??"NA").Append('|').Append(w.EndGait??"NA").Append('|')
                    .Append(!w.EndCurrentGait || w.EndGait==null ? "NA" : w.EndStrong.ToString()).Append('|').Append(w.Life??"NA")
                    .Append("/endAnkleGapMm-sourceAgeMs=").Append(Mm(w.EndGap)).Append('|').Append(Mm(w.EndAge))
                    .Append("/actualGate-local=").Append(w.Gate??"NONE_OBSERVED").Append('|').Append(w.GateAt)
                    .Append("/peakSettled-gapMm=").Append(w.Peak.Solve.To).Append('|').Append(w.Resolved==0 ? "NA" : Mm(w.Peak.Solve.After.magnitude));
                AppendGait(b,w.EndRawGaitKnown,w.EndRawGait);
                if (LeftTurnLoadPrefix.EligibleEntry(w.Entry))
                    b.Append("\nLEFT_SUPPORT_RISE_TURN_PREFIX_V042340/entry-releaseOrigin=").Append(f.Local).Append('|').Append(w.Entry.Target)
                        .Append("/maxObserved-forecastSolves=").Append(LeftTurnLoadPrefix.ObservedLoads).Append('|').Append(LeftTurnLoadPrefix.Lookahead)
                        .Append("/positivePrefix-turnPairs-cut=").Append(w.Turn.Count).Append('|').Append(w.Turn.EligiblePairs).Append('|').Append(w.Turn.Broken)
                        .Append("/firstWarning-confirmed-five=").Append(w.Turn.FirstWarning).Append('|').Append(w.Turn.FirstConfirmation).Append('|').Append(w.Turn.FirstFive)
                        .Append("/closure-local-nativeGate-peakAnkleMm=").Append(w.End??"OPEN").Append('|').Append(w.EndLocal)
                        .Append('|').Append(w.GateAt).Append('|').Append(w.Resolved>0 ? Mm(w.Peak.Solve.After.magnitude) : "NA");
                int count=Math.Min(w.Resolved,Prefix);
                for (int j=0;j<count;j++) AppendReading(b,f.Local,"PREFIX",_steps[i*Prefix+j]);
                if (w.Resolved>Prefix)
                {
                    int firstTail=Math.Max(Prefix,w.Resolved-Tail);
                    if (w.Peak.Solve.To>_steps[i*Prefix+Prefix-1].Solve.To && w.Peak.Solve.To<_tail[i*Tail+firstTail%Tail].Solve.To)
                        AppendReading(b,f.Local,"PEAK",w.Peak);
                    for (int n=firstTail;n<w.Resolved;n++)
                        AppendReading(b,f.Local,n==w.Resolved-1 ? "LAST" : "TAIL",_tail[i*Tail+n%Tail]);
                }
            }
            b.Append("\nLEFT_SUPPORT_RISE_SUMMARY_V041940/windows-scheduled-resolved-nativeAnkleGates=").Append(_count)
                .Append('|').Append(scheduled).Append('|').Append(resolved).Append('|').Append(gates)
                .Append("/dropped-invalidEntry-readFaults=").Append(_dropped).Append('|').Append(_invalid).Append('|').Append(_faults)
                .Append("/scope=MOVING_ORDINARY_OR_PAIRED_ORDINARY/gapSign=LOWER_ANCHOR_MINUS_FOOT_ANCHOR");
        }
    }
}
