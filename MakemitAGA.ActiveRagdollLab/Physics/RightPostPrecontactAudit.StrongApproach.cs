using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        [Flags]
        internal enum ApproachReject
        {
            None=0, Height=1, ForecastUnavailable=2, NotDescending=4, AnkleGap=8, FivePoints=16,
            SourceAge=32, DepthOrMiss=64, EntryUnavailable=128, AlreadyConfirmed=256
        }

        // Both preparation timings use the current issued forecast on this shoe and floor.
        // The strong Approach edge additionally requires an ordinary entry receipt.
        private static ApproachReject PreparationGeometry(in Tick t,float predicted)
        {
            var result=ApproachReject.None;
            if (!(t.BoxMin>=RightFootPrecontact.MinHeight && t.BoxMin<=FootContactGeometryLimits.RecoveryMaxGapMeters))
                result|=ApproachReject.Height;
            if (!float.IsFinite(predicted)) result|=ApproachReject.ForecastUnavailable;
            else if (!(predicted<t.BoxMin)) result|=ApproachReject.NotDescending;
            if (!((t.Foot-t.Lower).magnitude<=RightReleaseDescent.Radius)) result|=ApproachReject.AnkleGap;
            if (!t.Full || !t.QualifiedIdentity || !t.RightIdentity.Qualified || t.RightIdentity.Collider!=t.Floor ||
                !(t.Gait.Clearance>=0 && t.Gait.Clearance<=FootGroundIdentityReading.MaxCenter)) result|=ApproachReject.FivePoints;
            if (!(t.Age>=0 && t.Age<=StanceLoadAdmission.MaxAgeSeconds)) result|=ApproachReject.SourceAge;
            if (t.RightOpenDepth!=0 || t.Miss || t.PendingMiss) result|=ApproachReject.DepthOrMiss;
            if (Replay.HasEntry(t) && t.Entry.Confirmed) result|=ApproachReject.AlreadyConfirmed;
            return result;
        }

        internal static ApproachReject CheckApproach(in Tick t,float predicted) =>
            PreparationGeometry(t,predicted) | (Replay.HasEntry(t)?ApproachReject.None:ApproachReject.EntryUnavailable);

        private sealed partial class Segment
        {
            private readonly struct ApproachEdge
            {
                internal readonly int Local;
                internal readonly ApproachReject Reject;
                internal readonly ApproachTrial Trial;
                internal readonly float Min,Pred,Gap,MaxRay;
                internal ApproachEdge(in Tick t,float predicted,ApproachReject reject,ApproachTrial trial)
                {
                    Local=t.Local;Reject=reject;Trial=trial;Min=t.BoxMin;Pred=predicted;
                    Gap=(t.Foot-t.Lower).magnitude;MaxRay=t.Gait.Clearance;
                }
            }

            private readonly struct ApproachSample
            {
                private readonly Point _point;
                private readonly PhysicsStepContext _physical;
                private readonly SourceStepContext _source;
                private readonly int _continuity;
                private readonly bool _pending,_precontact,_active,_ordinary,_recovery,_inside,_entryInside,_geometry;
                private readonly float _entrySole;
                private readonly FootGroundIdentityReading _identity;
                private readonly Vector3 _up;
                private readonly PoseHeights _heights;
                internal ApproachSample(in Tick t,Frame f,Segment window,bool free,bool keepTarget=false)
                {
                    _point=new Point(t,f,window,free,null);
                    _heights=keepTarget && SameHeights(t)?new PoseHeights(t):default;
                    _physical=t.Step;_source=t.Source.Clock;_continuity=t.Source.Continuity;
                    _pending=t.PendingMiss;_precontact=t.Precontact;_active=t.Active;_ordinary=t.Ordinary;_recovery=t.Recovery;
                    _inside=t.Inside;_entryInside=t.Entry.NativeInside;_entrySole=Replay.HasEntry(t)?t.Entry.NativeSole:float.NaN;
                    _identity=t.RightIdentity;_geometry=f?.Geometry==true;_up=_geometry?f.Up:default;
                }
                internal void Append(StringBuilder b,int origin,int seed,Replay.Timing timing,bool follow=false)
                {
                    _point.Append(b,origin,seed,timing,follow);
                    b.Append("/fixed-unscaled-sourceTime-continuity=").Append(N(_physical.FixedTime)).Append('|').Append(N(_physical.UnscaledTime))
                        .Append('|').Append(N(_source.Time)).Append('|').Append(_continuity)
                        .Append("/pendingMiss-precontact-active-ordinary-recovery=").Append(_pending).Append('|').Append(_precontact).Append('|')
                        .Append(_active).Append('|').Append(_ordinary).Append('|').Append(_recovery)
                        .Append("/inside-entryInside-entryMinMm=").Append(_inside).Append('|').Append(_entryInside).Append('|').Append(Mm(_entrySole))
                        .Append("/observed-collider-reasons-normalDot=").Append(_identity.Observed).Append('|').Append(_identity.Collider)
                        .Append('|').Append(_identity.Reasons).Append('|').Append(_identity.Observed?N(_identity.Normal):"NA");
                    if (timing==Replay.Timing.PoseLead || follow)
                    {
                        if (_heights.Local!=0) b.Append("/goal-atFoot-actualMm=").Append(Mm(_heights.Goal)).Append('|').Append(Mm(_heights.AtFoot)).Append('|').Append(Mm(_heights.Actual));
                        else b.Append("/goal-atFoot-actualMm=NA|NA|NA");
                    }
                    if (_geometry) { b.Append("/up=");V(b,_up); }
                }
            }

            // The two owner slots are reused. Copy every actual input and measured endpoint for
            // this bout independently of the crossing observer's prefix, landmarks and input quota.
            private sealed class ApproachTrial
            {
                private const int MaxSamples=96;
                internal readonly int Seed;
                private readonly List<ApproachSample> _points=new();
                private readonly List<Seq.NativeInput> _inputs=new();
                private readonly Replay _replay;
                private readonly string _setupIssue;
                private readonly Replay.Timing _timing;
                internal int FirstStrong { get; private set; }
                private int _free,_missing,_missingPair,_stopAt;
                private string _end;
                private bool _leadEntrySeen;
                internal bool Open => _end==null;
                internal ApproachTrial(in Tick t,Frame f,Replay.Timing timing=Replay.Timing.StrongApproach)
                {
                    _timing=timing; Seed=t.Local;
                    if (f?.Geometry!=true || !Seq.SameProbes(t,Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up)))
                        _setupIssue="MissingSameSurfaceGeometry";
                    else _replay=new Replay(t,f,timing);
                }
                internal void Read(in Tick t,Frame f,bool free,Segment window)
                {
                    if (FirstStrong==0 && Seq.Strong(t)) FirstStrong=t.Local;
                    _points.Add(new ApproachSample(t,f,window,free,keepTarget:_timing==Replay.Timing.PoseLead));
                    if (free)
                    {
                        _free++;
                        if (f?.Predicted==true)
                        {
                            _inputs.Add(new Seq.NativeInput(f));
                            if (!f.PairReady) _missingPair++;
                        }
                        else _missing++;
                    }
                    bool last=_points.Count>=MaxSamples;
                    _replay?.Read(t,f,free,lastApproachSample:last);
                    if (_replay!=null && _timing!=Replay.Timing.StrongApproach)
                        foreach (var lane in _replay.Lanes)
                            if (lane.Conditional==t.Local) window.StartLoadFollow(_timing,Seed,t,lane);
                    var end=Replay.ApproachBoundary(t,f,free,_timing,FirstStrong!=0);
                    if (end==null && _replay?.End=="BothAlternativesConditional") end=_replay.End;
                    // Keep the native archive after a missing shadow command. The missing issue
                    // invalidates the replay, but must not hide the rest of this actual bout.
                    if (_timing==Replay.Timing.PoseLead)
                    {
                        bool entry=Replay.EvaluatingEntry(t);
                        if (end==null && _leadEntrySeen && !entry) end="FirstEntryBoutEnded";
                        _leadEntrySeen|=entry;
                    }
                    if (end==null && last) end="EvidenceLimit";
                    if (end!=null) Stop(end,t.Local);
                }
                internal void Stop(string why,int local)
                {
                    if (!Open) return;
                    _end=why;_stopAt=local;_replay?.Stop(why,local);
                }
                internal void Append(StringBuilder b,int origin,int control)
                {
                    b.Append(Replay.ApproachTag(_timing,"TRIAL")).Append("origin-seed-nativeControl=").Append(origin).Append('|').Append(Seed).Append('|').Append(control)
                        .Append("/samples-free-inputs-missingInput-partialPair=").Append(_points.Count).Append('|').Append(_free)
                        .Append('|').Append(_inputs.Count).Append('|').Append(_missing).Append('|').Append(_missingPair)
                        .Append("/archiveEnd-local=").Append(_end??"Open").Append('|').Append(_stopAt)
                        .Append("/replayEnd-local=").Append(_setupIssue??_replay?.End??"Open").Append('|').Append(_setupIssue!=null?Seed:_replay?.StopAt??0);
                    if (_timing==Replay.Timing.TwoForecasts) b.Append("/firstNativeStrong=").Append(FirstStrong);
                    foreach (var p in _points) p.Append(b,origin,Seed,_timing);
                    foreach (var input in _inputs) input.Append(b,origin,approachSeed:Seed,timing:_timing);
                    _replay?.Append(b,origin);
                }
            }

            private int _lastApproachLocal,_eligibleEdges;
            private bool _previousFree,_previousStrong;
            private List<ApproachEdge> _approachEdges;
            private ApproachTrial _approach;

            private void ReadApproach(in Tick t,Frame f,bool free,bool strong)
            {
                bool edge=_previousFree && _lastApproachLocal+1==t.Local && !_previousStrong && free && strong && t.Phase==Phase.Approach;
                _lastApproachLocal=t.Local;_previousFree=free;_previousStrong=strong;
                if (edge)
                {
                    float predicted=f?.Predicted==true ? f.Issued.Box : float.NaN;
                    var reject=CheckApproach(t,predicted);
                    if (reject==ApproachReject.None) { _eligibleEdges++;_approach=new ApproachTrial(t,f); }
                    (_approachEdges??=new List<ApproachEdge>()).Add(new ApproachEdge(t,predicted,reject,reject==ApproachReject.None?_approach:null));
                }
                if (_approach==null) return;
                _approach.Read(t,f,free,this);
                if (!_approach.Open) _approach=null;
            }
            private void AppendApproaches(StringBuilder b)
            {
                b.Append("\nRIGHT_STRONG_APPROACH_WINDOW_V042250/origin-kind-nativeControl=").Append(Origin).Append('|').Append(Kind).Append('|').Append(ControlId)
                    .Append("/epoch-root-foot-lower-floor=").Append(Epoch).Append('|').Append(Root).Append('|').Append(Foot).Append('|').Append(LowerId).Append('|').Append(Floor)
                    .Append("/observedEdges-eligible=").Append(_approachEdges?.Count??0).Append('|').Append(_eligibleEdges)
                    .Append("/eighths=0,4,5/pulseSolves=2/authority=READ_ONLY");
                if (_approachEdges==null) return;
                foreach (var e in _approachEdges)
                {
                    b.Append("\nRIGHT_STRONG_APPROACH_EDGE_V042250/origin-previous-local=").Append(Origin).Append('|').Append(e.Local-1).Append('|').Append(e.Local)
                        .Append("/reject=").Append(e.Reject).Append("/min-issuedNext-gap-maxAbsRayMm=").Append(Mm(e.Min)).Append('|')
                        .Append(Mm(e.Pred)).Append('|').Append(Mm(e.Gap)).Append('|').Append(Mm(e.MaxRay));
                    e.Trial?.Append(b,Origin,ControlId);
                }
            }
        }
    }
}
