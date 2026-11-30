using System.Globalization;
using System.Text;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Runtime
{
    // The first 256 raw Render spans are a bounded run archive. Each landing also
    // freezes its own evidence while the current Render sequence is still verifiable.
    internal sealed class SourceRotationCoverage
    {
        internal enum Kind { Unknown, Continuous, Jump }
        private struct Span
        {
            internal Kind Kind;
            internal int Epoch, First, Last, PeakAt;
            internal float Peak, PeakDt, PeakResidual, Time, Threshold;
            internal Vector3 Axis;
        }

        internal const int Capacity = 256;
        internal const float HistorySeconds = .25f;
        internal const float TrendResidualFraction = .5f;
        internal enum Proof { Unavailable, ClockMismatch, SourceAge, UnclassifiedIncrement, Warmup, Covered }
        internal struct Witness
        {
            internal Kind Grade;
            internal Proof Evidence;
            internal bool ArchiveFull;
            internal int Epoch, First, Last, JumpAt;
            internal float StartTime, LastTime, MaxDt, Threshold, Age;
            internal float JumpTime, JumpAngle, JumpDt, JumpPreviousDt, JumpResidual;
            // Disjoint continuous votes AFTER the most recent jump or break.
            internal int BelowAngle, WithinSpeed, FollowsTrend;
            internal float MaxLowAngle, MaxLowSpeed, MaxSmoothResidual;
            internal Vector3 JumpAxis;

            internal void Append(StringBuilder b, string label)
            {
                b.Append('/').Append(label).Append('=').Append(Evidence);
                if (Last==0) return;
                b.Append('|').Append(Epoch).Append('|').Append(First).Append('|').Append(Last)
                    .Append('|').Append(Number(StartTime)).Append('|').Append(Number(LastTime)).Append('|').Append(Number(MaxDt))
                    .Append('|').Append(Number(Age)).Append('|').Append(Number(Threshold)).Append('|').Append(ArchiveFull);
                b.Append('/').Append(label).Append("Tail=").Append(BelowAngle).Append('|').Append(Number(MaxLowAngle))
                    .Append('|').Append(WithinSpeed).Append('|').Append(Number(MaxLowSpeed))
                    .Append('|').Append(FollowsTrend).Append('|').Append(Number(MaxSmoothResidual));
                if (JumpAt==0) return;
                b.Append("/").Append(label).Append("LastJump=").Append(JumpAt).Append('|').Append(Number(JumpTime))
                    .Append('|').Append(Number(JumpAngle)).Append('|').Append(Number(JumpDt)).Append('|').Append(Number(JumpPreviousDt)).Append('|').Append(Number(JumpResidual))
                    .Append('|').Append(Number(JumpAxis.x)).Append('|').Append(Number(JumpAxis.y)).Append('|').Append(Number(JumpAxis.z));
            }
        }

        // [First,Last] is the entire uninterrupted source run, sometimes longer than
        // 250 ms. Every increment AFTER First through Last was checked at this threshold.
        private Witness _live;
        private float _threshold;
        private readonly Span[] _spans = new Span[Capacity];
        private SourceStepContext _previous;
        private Quaternion _rotation, _olderRotation;
        private bool _hasIncrement;
        private float _previousDt;
        private int _smoothOverBudget;
        private bool _hasPose, _full, _break;
        private int _used, _omitted, _continuous, _jump, _unknown;

        internal void Reset()
        {
            _previous=default; _hasPose=_full=_break=_hasIncrement=false; _smoothOverBudget=0;
            _used=_omitted=_continuous=_jump=_unknown=0;
            _live=default; _threshold=float.NaN;
        }

        internal void Observe(in SourceStepContext sample, Quaternion pose, float threshold)
        {
            if (sample.Matches(_previous)) return;
            bool valid=sample.Valid && FiniteRotation(pose);
            float dt=sample.Time-_previous.Time;
            var kind=Kind.Unknown;
            float angle=0f, residual=0f;
            bool measured=false, exceedsSpeed=false;
            if (valid && _hasPose && sample.Epoch==_previous.Epoch && sample.Sequence==_previous.Sequence+1 &&
                SourceStepContext.MeasuredMotionInterval(dt) && SourceStepContext.MeasuredMotionInterval(sample.Dt) &&
                float.IsFinite(threshold) && threshold>0f && threshold<=180f)
            {
                angle=Quaternion.Angle(_rotation,pose);
                if (float.IsFinite(angle))
                {
                    measured = true;
                    exceedsSpeed = angle * Mathf.Deg2Rad > Physics.PelvisAngularReferencePlanner.MaxW * dt;
                    if (angle < threshold || !exceedsSpeed) kind = Kind.Continuous;
                    else if (_hasIncrement)
                    {
                        // At 30 Hz a smooth turn spans twice the angle it does at 60 Hz.
                        // Use the prior world-space increment, scaled by actual elapsed time.
                        var prior = _rotation * Quaternion.Inverse(_olderRotation);
                        var axis = ShortArcVector(prior);
                        float length = axis.magnitude;
                        var expected = _rotation;
                        if (length > .000001f)
                        {
                            float previousAngle = 2f * Mathf.Atan2(length,Mathf.Abs(prior.w)) * Mathf.Rad2Deg;
                            expected = Quaternion.AngleAxis(previousAngle * dt / _previousDt, axis / length) * _rotation;
                        }
                        residual = Quaternion.Angle(expected,pose);
                        if (float.IsFinite(residual))
                        {
                            kind = residual >= threshold * TrendResidualFraction ? Kind.Jump : Kind.Continuous;
                            if (kind == Kind.Continuous) _smoothOverBudget++;
                        }
                    }
                }
            }
            if (kind==Kind.Unknown || threshold!=_threshold)
                _live=new Witness { Epoch=sample.Epoch, First=sample.Sequence, StartTime=sample.Time, Threshold=threshold };
            else
            {
                _live.MaxDt=Mathf.Max(_live.MaxDt,Mathf.Max(dt,sample.Dt));
                if (kind==Kind.Continuous)
                {
                    if (angle<threshold) { _live.BelowAngle++; _live.MaxLowAngle=Mathf.Max(_live.MaxLowAngle,angle); }
                    else if (!exceedsSpeed) { _live.WithinSpeed++; _live.MaxLowSpeed=Mathf.Max(_live.MaxLowSpeed,angle*Mathf.Deg2Rad/dt); }
                    else { _live.FollowsTrend++; _live.MaxSmoothResidual=Mathf.Max(_live.MaxSmoothResidual,residual); }
                }
            }
            _live.Last=sample.Sequence;
            _live.LastTime=sample.Time;
            if (kind==Kind.Jump)
            {
                _live.JumpAt=sample.Sequence; _live.JumpTime=sample.Time; _live.JumpAngle=angle;
                _live.JumpDt=dt; _live.JumpPreviousDt=_previousDt; _live.JumpResidual=residual;
                _live.BelowAngle=_live.WithinSpeed=_live.FollowsTrend=0;
                _live.MaxLowAngle=_live.MaxLowSpeed=_live.MaxSmoothResidual=0f;
                _live.JumpAxis=ShortArcVector(pose*Quaternion.Inverse(_rotation)).normalized;
            }
            _live.Evidence=kind==Kind.Unknown ? Proof.UnclassifiedIncrement :
                sample.Time-_live.StartTime<HistorySeconds ? Proof.Warmup : Proof.Covered;
            _hasIncrement=measured; _previousDt=dt; _olderRotation=_rotation;
            _previous=sample; _rotation=pose; _hasPose=valid; _threshold=threshold;
            if (kind==Kind.Jump) _jump++;
            else if (kind==Kind.Continuous) _continuous++;
            else _unknown++;
            if (!sample.Valid) { _omitted++; _break=true; return; }
            if (kind != Kind.Jump && _used>0 && !_full && !_break)
            {
                ref var last=ref _spans[_used-1];
                if (last.Epoch==sample.Epoch && last.Last+1==sample.Sequence && last.Kind==kind && last.Threshold==threshold)
                {
                    last.Last=sample.Sequence;
                    if (angle>last.Peak) { last.Peak=angle; last.PeakAt=sample.Sequence; last.PeakDt=dt; last.PeakResidual=residual; }
                    return;
                }
            }
            if (_full || _used==Capacity) { _omitted++; _full=true; return; }
            _break=false;
            _spans[_used++]=new Span { Epoch=sample.Epoch, First=sample.Sequence, Last=sample.Sequence, Kind=kind,
                Threshold=threshold, Peak=angle, PeakAt=sample.Sequence, PeakDt=dt, PeakResidual=residual, Time=sample.Time, Axis=kind==Kind.Jump ? _live.JumpAxis : Vector3.zero };
        }

        // Captured at the first ordinary/missed decision before its recovery or final outcome.
        internal Witness Capture(in SourceStepContext source, in PhysicsStepContext step, float age)
        {
            if (!source.Matches(_previous) || !step.Valid || step.Epoch!=source.Epoch || step.SourceSequence!=source.Sequence)
                return new Witness { Evidence=Proof.ClockMismatch };
            var witness=_live;
            witness.Age=age;
            witness.ArchiveFull=_full;
            if (!float.IsFinite(age) || age<0f || age>Physics.FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds)
                witness.Evidence=Proof.SourceAge;
            if (witness.Evidence==Proof.Covered)
                witness.Grade=witness.JumpAt!=0 && (source.Time-witness.JumpTime)+age<=HistorySeconds ?
                    Kind.Jump : Kind.Continuous;
            return witness;
        }

        private static Vector3 ShortArcVector(Quaternion q)
        {
            // q and -q describe the same rotation. At exactly 180 degrees use the
            // angular planner's deterministic axis tie, including for time extrapolation.
            var vector = new Vector3(q.x,q.y,q.z);
            bool flip = q.w < 0f || (q.w == 0f && (q.x < 0f ||
                (q.x == 0f && (q.y < 0f || (q.y == 0f && q.z < 0f)))));
            return flip ? -vector : vector;
        }

        private static bool FiniteRotation(Quaternion q)
        {
            float n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
            return float.IsFinite(n) && Mathf.Abs(n-1f)<.002f;
        }

        internal void Append(StringBuilder b)
        {
            b.Append("\nSOURCE_ROTATION_COVERAGE_V041800/continuous-jump-unknown-omitted=").Append(_continuous).Append('|')
                .Append(_jump).Append('|').Append(_unknown).Append('|').Append(_omitted)
                .Append("/referenceSpeedLimitRadSec=").Append(Number(Physics.PelvisAngularReferencePlanner.MaxW))
                .Append("/trendResidualFraction=").Append(Number(TrendResidualFraction)).Append("/smoothOverBudget=").Append(_smoothOverBudget);
            for (int i=0;i<_used;i++)
            {
                var s=_spans[i];
                b.Append("\nS180/epoch-first-last=").Append(s.Epoch).Append('|').Append(s.First).Append('|').Append(s.Last)
                    .Append("/kind=").Append(s.Kind).Append("/thresholdDeg=").Append(Number(s.Threshold));
                if (s.Kind!=Kind.Unknown) b.Append("/peakAt-deg-dt=").Append(s.PeakAt).Append('|')
                    .Append(Number(s.Peak)).Append('|').Append(Number(s.PeakDt));
                if (s.Kind == Kind.Jump) b.Append("/peakTrendResidualDeg=").Append(Number(s.PeakResidual))
                    .Append("/sourceTime=").Append(Number(s.Time)).Append("/worldAxis=")
                    .Append(Number(s.Axis.x)).Append('|').Append(Number(s.Axis.y)).Append('|').Append(Number(s.Axis.z));
            }
        }

        private static string Number(float x) => x.ToString("R",CultureInfo.InvariantCulture);
    }
}
