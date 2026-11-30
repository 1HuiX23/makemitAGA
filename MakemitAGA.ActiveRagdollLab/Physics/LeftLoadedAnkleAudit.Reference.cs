using System;
using System.Text;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Motion = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.SourceKind;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private sealed partial class Rolling
        {
            internal enum OriginKind { TwoStepWarning, ThreeStepLead, IdleControl, MotionControl }
            private struct FiveGround
            {
                internal int From;
                internal float One, Two, Three, Four, Five;
            }
            private struct ReferenceCount
            {
                internal int Starts, Three, Grounded, Matched, BufferedWithin, WithEvidence;
            }

            private const int HistoryLength=5, MaxControlAttempts=8;
            private readonly bool _referenceMode;
            private readonly float[] _ground;
            private readonly ReferenceCount[] _referenceCounts;
            private int _groundRun;
            private Motion _groundMotion;
            internal Rolling(bool reference=false,bool leadCohort=false,bool pointMode=false)
            {
                _referenceMode=reference;
                _pointMode=pointMode;
                if (leadCohort) _leadBook=new LeadBook();
                else _details=new Window[DetailCapacity];
                if (reference) { _ground=new float[HistoryLength]; _referenceCounts=new ReferenceCount[4]; }
            }
            private static bool IsControl(OriginKind k) => k is OriginKind.IdleControl or OriginKind.MotionControl;

            internal void ObserveGround(in Interval now)
            {
                var motion=FootLandingOpportunityAudit.ClassifySource(now.Pre.Motion);
                if (motion!=_groundMotion) _groundRun=0;
                _groundMotion=motion;
                if (motion==Motion.Unknown || !NonzeroGround(now.Solve)) { _groundRun=0; return; }
                _ground[_groundRun++%HistoryLength]=now.Solve.GroundY;
            }

            // Select before the next solve. Reference controls start on a fixed cadence
            // within one unbroken motion class and stop after a fully witnessed example.
            internal void SelectReference(in Frame f,in Interval previous,in Interval now,float rate,float forecast2)
            {
                float forecast3=now.Solve.After.magnitude+3f*f.Step.Dt*rate;
                if (!float.IsFinite(forecast3) || !(forecast2<Brake.Gate)) return;
                if (forecast3>=Brake.Gate)
                    Open(f,previous,now,rate,forecast2,OriginKind.ThreeStepLead);
                else if (_groundRun>=HistoryLength && (_groundRun-HistoryLength)%8==0)
                {
                    var kind=_groundMotion==Motion.Idle ? OriginKind.IdleControl : OriginKind.MotionControl;
                    ref var counts=ref _referenceCounts[(int)kind];
                    if (counts.Matched==0 && counts.Starts<MaxControlAttempts)
                        Open(f,previous,now,rate,forecast2,kind);
                }
            }

            private void MarkOrigin(ref Window w)
            {
                _referenceCounts[(int)w.Kind].Starts++;
                if (_groundRun<HistoryLength) return;
                int i=_groundRun%HistoryLength;
                w.History=new FiveGround { From=w.Start.Local-HistoryLength, One=_ground[i], Two=_ground[(i+1)%HistoryLength],
                    Three=_ground[(i+2)%HistoryLength], Four=_ground[(i+3)%HistoryLength], Five=_ground[(i+4)%HistoryLength] };
            }

            private void CountReference(ref Window w,bool matched)
            {
                if (w.Solves!=3) return;
                ref var counts=ref _referenceCounts[(int)w.Kind];
                counts.Three++;
                bool positive=true, allPoints=true, bounded=true;
                for (int h=1;h<=3;h++)
                {
                    ref var o=ref At(ref w,h);
                    var i=o.Interval;
                    var motion=FootLandingOpportunityAudit.ClassifySource(i.Pre.Motion);
                    positive &= NonzeroGround(i.Solve) && (w.Kind!=OriginKind.IdleControl || motion==Motion.Idle) &&
                        (w.Kind!=OriginKind.MotionControl || motion==Motion.Motion);
                    allPoints &= i.Points.Known && HipPointPairMobility.V(i.Points.Knee) && HipPointPairMobility.V(i.Points.Hip);
                    if (!IsControl(w.Kind))
                        bounded &= Conditional(ref w,h,w.Three,out var gap) && Within(gap,w.First.Commands);
                }
                if (positive) counts.Grounded++;
                if (positive && matched && allPoints) counts.Matched++;
                if (IsControl(w.Kind) || !bounded) return;
                counts.BufferedWithin++;
                if (positive && matched && allPoints) counts.WithEvidence++;
            }

            private static void AppendOrigin(StringBuilder b,in Window w)
            {
                b.Append("/kind=").Append(w.Kind).Append("/forecast3Mm=").Append(Mm(w.Forecast3))
                    .Append("/historyFirstPre-fiveSignedGroundNs=");
                var x=w.History;
                if (x.From==0) b.Append("NA");
                else b.Append(x.From).Append('|').Append(N(x.One)).Append('|').Append(N(x.Two)).Append('|')
                    .Append(N(x.Three)).Append('|').Append(N(x.Four)).Append('|').Append(N(x.Five));
            }
            private void AppendReferenceSummary(StringBuilder b,int pairs)
            {
                b.Append("\nLEFT_LOADED_REFERENCE_SUMMARY_V042020/pairs=").Append(pairs);
                for (var k=OriginKind.ThreeStepLead;k<=OriginKind.MotionControl;k++)
                {
                    var c=_referenceCounts[(int)k];
                    b.Append('/').Append(k).Append("-starts-three-grounded-matched=").Append(c.Starts).Append('|')
                        .Append(c.Three).Append('|').Append(c.Grounded).Append('|').Append(c.Matched);
                }
                var early=_referenceCounts[(int)OriginKind.ThreeStepLead];
                b.Append("/earlyBufferedWithin-withNativeEvidence=").Append(early.BufferedWithin).Append('|').Append(early.WithEvidence)
                    .Append("/earlyGateLeadMasks0to7=").Append(string.Join("|",_gateMasks))
                    .Append("/omitted-overflow=").Append(Math.Max(0,_origins-DetailCapacity)).Append('|').Append(_overflow)
                    .Append("/authority=READ_ONLY/controls=FIVE_OBSERVED_PLUS_THREE_NATIVE");
            }
        }
    }
}
