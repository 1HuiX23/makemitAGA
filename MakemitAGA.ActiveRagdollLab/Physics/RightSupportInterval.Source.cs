using System;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightSupportInterval
    {
        // Offsets are relative to the animated foot transform, in exactly the scale of the shoe.
        // The proxy's rotation, vertical position and support qualification are not inputs.
        internal readonly struct SourceBox
        {
            private readonly Quaternion _rotation;
            private readonly Vector3 _center, _half;

            internal SourceBox(Quaternion rotation, Vector3 center, Vector3 half)
            { _rotation=rotation; _center=center; _half=half; }

            internal bool TryClearance(Vector3 foot, Vector3 floorCenter, Vector3 floorHalf, out float min)
            {
                min=float.NaN;
                if (!RightFootTorqueForecast.ValidRotation(_rotation) || !HipPointPairMobility.V(_center) ||
                    !HipPointPairMobility.V(_half) || _half.x<=0f || _half.y<=0f || _half.z<=0f ||
                    !FootBoxGeometry.Inside(foot,_rotation,_center,_half,floorCenter,floorHalf)) return false;
                min=FootBoxGeometry.Minimum(foot,_rotation,_center,_half)-(floorCenter.y+floorHalf.y);
                return float.IsFinite(min);
            }
        }

        // Scan the existing render ring, including packets between two FixedUpdates. A held
        // packet cannot accumulate confirmation time. The release packet is the first sample.
        private sealed class SourceSpan
        {
            internal int Samples, FirstSequence, LastSequence, FirstHigh, ConfirmedHigh, FirstQuiet, ConfirmedQuiet;
            internal float Min=float.NaN, Max=float.NaN, MaxTangent=float.NaN, MaxNormal=float.NaN;
            internal string Gap;
            internal int CompletedCycles;
            private bool _nearBeforeHigh, _awaitingSettle, _settledAtEnd, _allNear=true;
            private int _highStart, _quietStart;
            private float _highTime, _quietTime;
            private SourceStepContext _last;

            internal void Read(FootTransitionSource history, in FootTransitionSource.Sample end, Vector3 center, Vector3 half)
            {
                if (Gap!=null || end.Clock.Matches(_last)) return;
                int first=Samples==0 ? end.Clock.Sequence : LastSequence+1;
                if (end.Clock.Sequence<first || end.Clock.Sequence-first>=FootTransitionSource.RenderCapacity)
                { Gap="RenderHistoryGap"; return; }
                for (int seq=first; seq<=end.Clock.Sequence; seq++)
                {
                    if (!history.TrySource(end,seq,out var packet)) { Gap="MissingRender"; return; }
                    var clock=packet.Clock;
                    if (seq==end.Clock.Sequence && !clock.Matches(end.Clock))
                    { Gap="RenderClockMismatch"; return; }
                    // A valid derivative also needs a recent preceding render, including the
                    // first packet if the source frame interval straddles the release.
                    FootTransitionSource.Sample prior=default;
                    if (Samples==0 && !history.TrySource(end,seq-1,out prior)) { Gap="MissingPredecessor"; return; }
                    float elapsed=clock.Time-(Samples==0 ? prior.Clock.Time : _last.Time);
                    if (!(elapsed>0f && elapsed<=FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds))
                    { Gap="SourceTimeGap"; return; }
                    if (!packet.AnimationBox.TryClearance(packet.Position,center,half,out float min))
                    { Gap="MissingBoxOrOutsideFloor"; return; }
                    if (Samples==0)
                    {
                        FirstSequence=seq;
                        _nearBeforeHigh=prior.AnimationBox.TryClearance(prior.Position,center,half,out float baseline) &&
                            Math.Abs(baseline)<=FootGaitEvidence.StanceHeight;
                    }
                    Add(clock,min,packet.World);
                }
            }

            private void Add(in SourceStepContext clock, float height, Vector3 velocity)
            {
                float tangent=FootTransitionSource.Planar(velocity).magnitude, normal=Math.Abs(velocity.y);
                Min=Samples==0 ? height : Math.Min(Min,height);
                Max=Samples==0 ? height : Math.Max(Max,height);
                MaxTangent=Samples==0 ? tangent : Math.Max(MaxTangent,tangent);
                MaxNormal=Samples==0 ? normal : Math.Max(MaxNormal,normal);
                Samples++; LastSequence=clock.Sequence; _last=clock;
                bool near=Math.Abs(height)<=FootGaitEvidence.StanceHeight;
                _allNear &= near;
                if (near) _nearBeforeHigh=true;
                bool quiet=near && tangent<=FootGaitEvidence.StanceTangent && normal<=FootGaitEvidence.StanceNormal;
                if (!quiet) { _settledAtEnd=false; _quietStart=0; }
                if (height>=FootGaitEvidence.SwingHeight)
                {
                    if (FirstHigh==0) FirstHigh=clock.Sequence;
                    if (_highStart==0) { _highStart=clock.Sequence; _highTime=clock.Time; }
                    if (!_awaitingSettle && _nearBeforeHigh && clock.Time-_highTime>=FootGaitEvidence.PhaseConfirmSeconds)
                    { ConfirmedHigh=clock.Sequence; _awaitingSettle=true; }
                }
                else _highStart=0;

                if (!_awaitingSettle || !quiet) return;
                if (FirstQuiet==0) FirstQuiet=clock.Sequence;
                if (_quietStart==0) { _quietStart=clock.Sequence; _quietTime=clock.Time; }
                if (clock.Time-_quietTime>=FootGaitEvidence.PhaseConfirmSeconds)
                {
                    ConfirmedQuiet=clock.Sequence; CompletedCycles++;
                    _awaitingSettle=false; _settledAtEnd=true; _quietStart=0;
                }
            }

            // Only value data and the immutable first gap label are copied at the native boundary.
            internal SourceSpan Continue() => (SourceSpan)MemberwiseClone();

            internal bool NearSoFar => Gap==null && Samples>0 && _allNear;

            internal string Evidence(bool reachedEvent)
            {
                if (!reachedEvent || Gap!=null || Samples<2) return "Unknown";
                if (_settledAtEnd) return "LiftAndSettle";
                if (_awaitingSettle) return "LiftWithoutConfirmedSettle";
                if (CompletedCycles>0) return "CycleBeforeDecision";
                return _allNear ? "NearPlaneThroughout" : "ExcursionUnresolved";
            }
        }
    }
}
