using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;
using Rejection = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Rejection;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One ring per foot, on the same simulation clock as the contact lifecycle.
    // A status read never samples a Transform. Text is built only for a sealed report.
    internal sealed partial class LandingEventHistory
    {
        internal const int RingCapacity = 128, DetailPerKind = 64;
        internal const double Horizon = .5d;
        private const double Epsilon = 1e-6d;
        private enum Trigger { Ordinary, FirstMiss }
        internal enum MissEnd { Recovered, HoldEnded, Discontinuity, TraceEnded }

        private partial struct Point
        {
            internal double Time;
            internal int Local, Source, Flags, Rejections;
            internal FootLandingOpportunityAudit.Phase Phase;
            internal string SourcePhase;
            internal int Epoch, Support;
            internal float Min, Raw, Control, Predicted, Velocity, Age, Gap;
            internal float HipRaw, HipReference, HipActual, KneeRaw, KneeGoal, KneeActual;
            internal float AnkleRaw, AnkleLower, AnkleFoot;

            partial void ReadReplay(in Sample s);
            internal Point(in Sample s, double time, Rejection rejects) : this()
            {
                Epoch = s.Step.Epoch; Support = s.SupportId;
                Time = time; Local = s.Fixed; Source = s.Source.Sequence; Phase = s.Gait; SourcePhase = s.SourcePhase;
                Flags = (s.StrongLanding ? 1 : 0) | (s.Identity ? 2 : 0) | (s.FivePoint ? 4 : 0) |
                    (s.FullFootprint ? 8 : 0) | (s.Adopted ? 16 : 0) | (s.SelectedBoxFallback ? 32 : 0);
                Rejections = (int)rejects;
                ReadReplay(s);
                float floor = s.FloorCenter.y + s.FloorHalf.y;
                Min = s.HeightValid ? s.Min : float.NaN;
                bool references = s.HeightValid && s.BoxReferencesValid;
                Raw = references ? s.RawMin : float.NaN;
                Control = references ? s.ControlMin : float.NaN;
                Predicted = s.VelocityValid ? s.PredictedMin : float.NaN;
                Velocity = s.VelocityValid ? s.CornerVelocity : float.NaN;
                Age = s.SourceAge; Gap = s.AnchorGap;
                bool hip = s.HeightValid && s.ParentReady;
                HipRaw = hip ? s.RawHipY - floor : float.NaN;
                HipReference = hip ? s.ReferenceHipY - floor : float.NaN;
                HipActual = hip ? s.ActualHipY - floor : float.NaN;
                bool knee = s.HeightValid && s.KneeHeightsValid;
                KneeRaw = knee ? s.KneeHeights.x - floor : float.NaN;
                KneeGoal = knee ? s.KneeHeights.y - floor : float.NaN;
                KneeActual = knee ? s.KneeHeights.z - floor : float.NaN;
                bool ankle = s.HeightValid && s.AnkleHeightsValid;
                AnkleRaw = ankle ? s.AnkleHeights.x - floor : float.NaN;
                AnkleLower = ankle ? s.AnkleHeights.y - floor : float.NaN;
                AnkleFoot = ankle ? s.AnkleHeights.z - floor : float.NaN;
            }

            internal void Append(StringBuilder b, double end)
            {
                b.Append("\nH144,").Append(Local).Append(',').Append(Source).Append(',').Append(Number((Time-end)*1000))
                    .Append(',').Append(Phase).Append(',').Append(SourcePhase ?? "NA").Append(',').Append(Flags).Append(',').Append(Rejections);
                Mm(b, Min); Mm(b, Raw); Mm(b, Control); Mm(b, Predicted); Mm(b, Velocity); Mm(b, Age); Mm(b, Gap);
                Mm(b, HipRaw); Mm(b, HipReference); Mm(b, HipActual); Mm(b, KneeRaw); Mm(b, KneeGoal); Mm(b, KneeActual);
                Mm(b, AnkleRaw); Mm(b, AnkleLower); Mm(b, AnkleFoot);
            }
        }

        // These historical probe payloads are large and have no consumer in either formal arm.
        // Keep them out of the half-second physical history, including every saved event copy.
        private sealed partial class Record
        {
            internal Trigger Kind;
            internal MissEnd? End;
            internal int Epoch, Shared, Support;
            internal bool Full, Limited;
            internal int PrecontactOrigin;
            internal string FootSide;
            internal SourceRotationCoverage.Witness SourceRotation, BoundaryRotation;
            internal int BoundaryLocal, BoundaryShared;
            internal Point[] Points;
        }

        private readonly Point[] _ring = new Point[RingCapacity];
        // Native depth can remain latched longer than the 500 ms geometry history.
        // Pin it at the originating PRE and release it with the lifecycle's own latch.
        private SourceRotationCoverage.Witness _latchRotation;
        private int _latchLocal, _latchShared, _latchSupport, _latchEpoch;
        private PhysicsStepContext _lastStep;
        private SourceStepContext _lastSource;
        private readonly List<Record> _records = new List<Record>();
        private readonly int[] _totals = new int[2], _saved = new int[2], _full = new int[2], _limited = new int[2];
        private int _head, _count;
        private double _start, _lastOverwritten = double.NegativeInfinity;
        private Record _openDetail;
        private bool _enabled;

        internal void Reset()
        {
            ClearWindow();
            _records.Clear(); _openDetail = null; _enabled = false; ResetReplay();
            Array.Clear(_totals); Array.Clear(_saved); Array.Clear(_full); Array.Clear(_limited);
        }

        internal void ClearWindow()
        {
            _head = _count = _latchLocal = 0;
            _lastStep=default; _lastSource=default;
            _lastOverwritten = double.NegativeInfinity;
        }

        internal void Add(in Sample s, double time, Rejection rejects)
        {
            _enabled = true;
            if (_count == 0) _start = time;
            // Expire by elapsed Fixed dt, including at a changing solve rate. Keep the exact 500 ms endpoint.
            while (_count > 0 && time - _ring[_head].Time > Horizon + Epsilon)
            {
                _head = (_head + 1) % RingCapacity; _count--;
            }
            if (_count == RingCapacity)
            {
                _lastOverwritten = _ring[_head].Time;
                _head = (_head + 1) % RingCapacity; _count--;
            }
            int slot = (_head + _count) % RingCapacity;
            if (s.CurrentDepthLatch!=_latchLocal || s.SupportId!=_latchSupport || s.Step.Epoch!=_latchEpoch)
                _latchLocal=0;
            if (s.Fixed>0 && s.CurrentDepthLatch==s.Fixed && s.SupportId!=0)
            {
                _latchRotation=ReadRotation(s); _latchLocal=s.Fixed; _latchShared=s.Step.Sequence;
                _latchSupport=s.SupportId; _latchEpoch=s.Step.Epoch;
            }
            _lastStep=s.Step; _lastSource=s.Source;
            _ring[slot] = new Point(s, time, rejects);
            RecordReplayStep(s,slot);
            _count++;
        }

        private static SourceRotationCoverage.Witness ReadRotation(in Sample s) => LandingObservationTiming.Run.Running ?
            LandingObservationTiming.Run.SourceRotation.Capture(s.Source,s.Step,s.SourceAge) : default;

        internal void Capture(in Sample s, bool miss)
        {
            if (_count == 0) return;
            Trigger kind = miss ? Trigger.FirstMiss : Trigger.Ordinary;
            int index = (int)kind;
            double now = _ring[(_head + _count - 1) % RingCapacity].Time;
            bool limited = now - _lastOverwritten <= Horizon + Epsilon;
            bool full = !limited && now - _start + Epsilon >= Horizon;
            _totals[index]++;
            if (limited) _limited[index]++;
            if (full) _full[index]++;
            if (_saved[index] >= DetailPerKind) return;
            var record = new Record { Kind = kind, Epoch = s.Step.Epoch, Shared = s.Step.Sequence,
                Support = s.SupportId, Full = full, Limited = limited,
                PrecontactOrigin = s.PrecontactOrigin, FootSide = s.FootSide, Points = new Point[_count] };
            int first = Math.Min(_count, RingCapacity - _head);
            Array.Copy(_ring, _head, record.Points, 0, first);
            Array.Copy(_ring, 0, record.Points, first, _count - first);
            // Freeze evidence at both clocks. A later source jump cannot explain a depth
            // latch that already rejected the same landing on an earlier solve.
            var lastPoint = record.Points[_count - 1];
            bool current = lastPoint.Local == s.Fixed && lastPoint.Epoch == s.Step.Epoch &&
                lastPoint.Source == s.Source.Sequence && lastPoint.Support == s.SupportId && s.SupportId != 0;
            current &= _lastStep.Matches(s.Step) && _lastSource.Matches(s.Source);
            record.SourceRotation = current ? ReadRotation(s) : default;
            record.BoundaryLocal = miss && s.DepthLatchFixed > 0 ? s.DepthLatchFixed : s.Fixed;
            if (current && record.BoundaryLocal==s.Fixed)
            {
                record.BoundaryRotation=record.SourceRotation;
                record.BoundaryShared=s.Step.Sequence;
            }
            else if (current && _latchLocal>0 && _latchLocal==record.BoundaryLocal &&
                _latchEpoch==record.Epoch && _latchSupport==record.Support)
            {
                record.BoundaryRotation=_latchRotation;
                record.BoundaryShared=_latchShared;
            }
            CaptureReplay(record,s,first);
            _records.Add(record); _saved[index]++;
            if (miss) _openDetail = record;
        }

        internal void EndMiss(MissEnd end)
        {
            if (_openDetail != null) _openDetail.End = end;
            _openDetail = null;
        }

        internal void Append(StringBuilder b)
        {
            b.Append("\nLANDING_HISTORY_V041440/sampledInactive=").Append(_enabled)
                .Append("/horizonMs=500/ringCapacity=").Append(RingCapacity).Append("/detailPerKind=").Append(DetailPerKind)
                .Append("/columns=events-saved-omitted-fullHalfSecond-capacityLimited");
            for (int k = 0; k < _totals.Length; k++)
                b.Append('/').Append((Trigger)k).Append('=').Append(_totals[k]).Append('|').Append(_saved[k])
                    .Append('|').Append(_totals[k]-_saved[k]).Append('|').Append(_full[k]).Append('|').Append(_limited[k]);
            if (_records.Count == 0) return;
            b.Append("\nLANDING_HISTORY_COLUMNS_V041440/local,source,offsetMs,gait,sourcePhase,flags,rejectMask,")
                .Append("boxActualMm,boxSourceMm,boxControlMm,predictedMm,cornerMmPerSec,ageMs,gapMm,")
                .Append("hipSourceMm,hipReferenceMm,hipPhysicalMm,kneeSourceMm,kneeGoalMm,kneePhysicalMm,ankleSourceMm,ankleLowerMm,ankleFootMm")
                .Append("/flags=strong1+identity2+fivePoint4+footprint8+adopted16+fallback32/rejectBits=geometry1+footprint2+motion4+age8+gap16+fivePoint32+identity64+height128+descending256+projection512");
            AppendReplayHeader(b);
            foreach (var r in _records)
            {
                var last = r.Points[r.Points.Length-1];
                b.Append("\nLANDING_HISTORY_EVENT_V041440/kind=").Append(r.Kind).Append("/outcome=")
                    .Append(r.Kind == Trigger.Ordinary ? "Enabled" : r.End?.ToString() ?? "Open")
                    .Append("/epoch-shared-local-source=").Append(r.Epoch).Append('|').Append(r.Shared).Append('|').Append(last.Local).Append('|').Append(last.Source)
                    .Append("/support=").Append(r.Support).Append("/samples=").Append(r.Points.Length)
                    .Append("/coverage=").Append(r.Limited ? "CAPACITY" : r.Full ? "FULL" : "LEFT_CENSORED");
                if (r.FootSide != null) b.Append("/side=").Append(r.FootSide).Append("/rightPrecontactOriginLocal=").Append(r.PrecontactOrigin);
                b.Append("/sourceRotation250ms=").Append(r.SourceRotation.Grade).Append("/sourceMotion=").Append(last.SourcePhase ?? "Unknown")
                    .Append("/rotationBoundaryLocal=").Append(r.BoundaryLocal).Append("/rotationAtBoundary=").Append(r.BoundaryRotation.Grade);
                r.SourceRotation.Append(b,"rotationEventProof236");
                if (r.BoundaryLocal != last.Local)
                {
                    b.Append("/rotationBoundaryShared=").Append(r.BoundaryShared);
                    r.BoundaryRotation.Append(b,"rotationBoundaryProof236");
                }
                foreach (var point in r.Points) point.Append(b, last.Time);
                AppendReplayRecord(b,r);
            }
        }
        // Only the archived 145–153 replay project implements these optional hooks.
        // The game compiler omits the calls and the historic payload from the rolling ring.
        partial void ResetReplay();
        partial void RecordReplayStep(in Sample s,int slot);
        partial void CaptureReplay(Record record,in Sample s,int first);
        partial void AppendReplayHeader(StringBuilder b);
        partial void AppendReplayRecord(StringBuilder b,Record r);
        private static void Mm(StringBuilder b, float v) => b.Append(',').Append(Number(v * 1000d));
        private static string Number(double v) => double.IsFinite(v) ? v.ToString("G8", CultureInfo.InvariantCulture) : "NA";
    }
}
