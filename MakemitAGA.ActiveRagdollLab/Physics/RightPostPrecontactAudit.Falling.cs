using System;
using System.Collections.Generic;
using System.Text;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        private sealed partial class Segment
        {
            // A missing ordinary ENTRY is expected in swing. Both qualifying samples still need
            // their own verified selected ground, source clock and descending free command.
            private readonly struct FallingProof
            {
                internal readonly int Local;
                internal readonly float Min;
                internal readonly RightFootLandingForecast.Result Issued;
                internal readonly ApproachSample Sample;
                internal readonly Seq.NativeInput Input;
                internal FallingProof(in Tick t,Frame f,Segment window)
                {
                    Local=t.Local;Min=t.BoxMin;Issued=f.Issued;
                    Sample=new ApproachSample(t,f,window,true);Input=new Seq.NativeInput(f);
                }
            }
            private sealed class FallingCase
            {
                internal FallingProof First;
                internal ApproachTrial Trial;
                internal float Closure,SecondMin,SecondPredicted;
            }

            private FallingProof _fallingFirst;
            private ApproachTrial _falling;
            private List<FallingCase> _fallingCases;
            private bool _inFallingRun;
            private int _weakFree,_fallingSamples,_fallingPairs,_fallingMismatch,_fallingBusy,_fallingOmitted;
            private RightFreeHeightHistory _heightHistory;

            private void ReadFalling(in Tick t,Frame f,bool free,bool strong)
            {
                if (free && !strong) _weakFree++;
                bool qualifies=free && !strong && FirstMiss==0 && f?.Geometry==true && f.Predicted &&
                    Replay.SpeedAt(t)!=Replay.Speed.Unknown && PreparationGeometry(t,f.Issued.Box)==ApproachReject.None &&
                    Seq.SameProbes(t,Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up));
                if (qualifies)
                {
                    _fallingSamples++;
                    if (!_inFallingRun) TryFallingPair(t,f);
                }
                else { _inFallingRun=false;_fallingFirst=default; }

                if (_falling==null) return;
                _falling.Read(t,f,free,this);
                if (!_falling.Open) _falling=null;
            }
            private void TryFallingPair(in Tick t,Frame f)
            {
                if (_fallingFirst.Local==0 || _fallingFirst.Local!=t.Local-1)
                {
                    _fallingFirst=new FallingProof(t,f,this);
                    return;
                }
                float closure=MathF.Max(MathF.Abs(_fallingFirst.Issued.Box-t.BoxMin),
                    RightReleaseShoeRotation.NativeCornerError(_fallingFirst.Issued,f));
                if (!(closure<=LandingFootTraction.LandingMargin))
                {
                    _fallingMismatch++;
                    _fallingFirst=new FallingProof(t,f,this);
                    return;
                }
                _inFallingRun=true;_fallingPairs++;
                if (_falling!=null) _fallingBusy++;
                else if ((_fallingCases?.Count??0)>=TrialLimit) _fallingOmitted++;
                else
                {
                    _falling=new ApproachTrial(t,f,Replay.Timing.TwoForecasts);
                    (_fallingCases??=new List<FallingCase>()).Add(new FallingCase { First=_fallingFirst,Trial=_falling,
                        Closure=closure,SecondMin=t.BoxMin,SecondPredicted=f.Issued.Box });
                }
                _fallingFirst=default;
            }
            private void AppendFalling(StringBuilder b)
            {
                b.Append("\nRIGHT_FALLING_PREP_WINDOW_V042260/origin-kind-nativeControl=").Append(Origin).Append('|').Append(Kind).Append('|').Append(ControlId)
                    .Append("/weakFree-qualified-pairs-started-busy-omitted=").Append(_weakFree).Append('|').Append(_fallingSamples)
                    .Append('|').Append(_fallingPairs).Append('|').Append(_fallingCases?.Count??0).Append('|').Append(_fallingBusy).Append('|').Append(_fallingOmitted)
                    .Append("/firstForecastMismatch=").Append(_fallingMismatch).Append("/eighths=0,4,5/pulseSolves=2/authority=READ_ONLY");
                if (_fallingCases==null) return;
                foreach (var entry in _fallingCases)
                {
                    var trial=entry.Trial;var first=entry.First;
                    int comparison=0;
                    if (_approachEdges!=null && trial.FirstStrong!=0)
                        foreach (var edge in _approachEdges)
                            if (edge.Local==trial.FirstStrong && edge.Reject==ApproachReject.None) { comparison=edge.Local;break; }
                    b.Append("\nRIGHT_FALLING_PREP_PAIR_V042260/origin-first-seed-nativeControl=").Append(Origin).Append('|').Append(first.Local)
                        .Append('|').Append(trial.Seed).Append('|').Append(ControlId)
                        .Append("/firstMin-next-secondMin-nextMm=").Append(Mm(first.Min)).Append('|').Append(Mm(first.Issued.Box))
                        .Append('|').Append(Mm(entry.SecondMin)).Append('|').Append(Mm(entry.SecondPredicted))
                        .Append("/firstClosureMm=").Append(Mm(entry.Closure)).Append("/firstStrong-matchedStrongSeed=").Append(trial.FirstStrong).Append('|').Append(comparison)
                        .Append("/proofLocalOutsideTrialCounts=").Append(first.Local);
                    first.Sample.Append(b,Origin,trial.Seed,Replay.Timing.TwoForecasts);
                    first.Input.Append(b,Origin,approachSeed:trial.Seed,timing:Replay.Timing.TwoForecasts);
                    trial.Append(b,Origin,ControlId);
                }
            }
        }
    }
}
