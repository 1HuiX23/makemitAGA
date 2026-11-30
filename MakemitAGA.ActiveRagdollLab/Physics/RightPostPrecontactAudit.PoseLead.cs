using System;
using System.Collections.Generic;
using System.Text;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Reject = MakemitAGA.ActiveRagdollLab.Physics.FootGroundIdentityReading.Reject;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        // All three heights are available at PRE_N. Goal uses the current shin anchor.
        // AtFoot changes only the shoe orientation about the measured foot anchor.
        internal readonly struct PoseHeights
        {
            internal readonly int Local,Shared;
            internal readonly float Goal,AtFoot,Actual,Dt;
            internal PoseHeights(in Tick t)
            {
                Local=t.Local;Shared=t.Step.Sequence;Dt=t.Step.Dt;
                var h=t.ChainHeight;
                Goal=h.Minimum.y;AtFoot=h.Ankle.z+h.Lever.y;Actual=t.BoxMin;
            }
        }

        private static bool SameHeights(in Tick t)
        {
            var h=t.ChainHeight;
            return h.Sole==RightLandingChainHeight.SoleState.Closed && h.Epoch==t.Step.Epoch && h.Shared==t.Step.Sequence &&
                h.Source==t.Source.Clock.Sequence && h.Root==t.Source.Root && h.Body==t.Body && h.Lower==t.DescentShoe.LowerBody &&
                h.Floor==t.Floor && t.Step.Valid && t.Source.Clock.Valid && t.Step.SourceSequence==h.Source &&
                MathF.Abs(h.Minimum.z-t.BoxMin)<=FootBoxGeometry.SupportPlaneToleranceMeters;
        }
        private static bool InOrdinaryBand(float y) => y>=-FootContactGeometryLimits.OrdinaryPenetrationMeters &&
            y<=FootContactGeometryLimits.RecoveryMaxGapMeters;

        // Extrapolate at most the duration of the two existing preparation solves. When the current pair
        // is outside the band, both projections must fit at the same future solve.
        internal static string PoseSignal(in PoseHeights previous,in PoseHeights now,out float goal,out float atFoot,out int pairedSolve)
        {
            goal=atFoot=float.NaN;pairedSolve=-1;
            if (!OrdinaryFootEntry.TooDeep(now.Actual) || !(now.AtFoot-now.Actual>=LandingFootTraction.LandingMargin)) return null;
            if (InOrdinaryBand(now.Goal) && InOrdinaryBand(now.AtFoot)) { pairedSolve=0; return "InBand"; }
            if (now.Goal>FootContactGeometryLimits.RecoveryMaxGapMeters || now.AtFoot>FootContactGeometryLimits.RecoveryMaxGapMeters) return null;
            if (previous.Local<=0 || previous.Local+1!=now.Local || previous.Shared+1!=now.Shared ||
                !(previous.Dt>0f && now.Dt>0f && float.IsFinite(previous.Dt) && float.IsFinite(now.Dt))) return null;
            float scale=now.Dt/previous.Dt;
            float goalChange=(now.Goal-previous.Goal)*scale, footChange=(now.AtFoot-previous.AtFoot)*scale;
            goal=now.Goal+goalChange*Replay.ApproachPulseSteps;
            atFoot=now.AtFoot+footChange*Replay.ApproachPulseSteps;
            for (int solve=1;solve<=Replay.ApproachPulseSteps;solve++)
            {
                if (InOrdinaryBand(now.Goal+solve*goalChange) && InOrdinaryBand(now.AtFoot+solve*footChange))
                { pairedSolve=solve; return "RisingWithinTwoSolves"; }
            }
            return null;
        }

        private sealed partial class Segment
        {
            private sealed class LeadCase
            {
                internal PoseHeights Previous,Now;
                internal float GoalForecast,FootForecast;
                internal string Mode;
                internal int PairedSolve;
                internal ApproachTrial Trial;
            }
            private PoseHeights _priorPose;
            private bool _leadSignal;
            private int _heightClosed,_lagSignals,_leadBusy,_leadOmitted;
            private List<LeadCase> _leadCases;
            private ApproachTrial _poseTrial;

            private void ReadPoseLead(in Tick t,Frame f,bool free)
            {
                bool height=free && SameHeights(t);
                var now=height?new PoseHeights(t):default;
                if (height) _heightClosed++;
                float goal=float.NaN,atFoot=float.NaN;int pairedSolve=-1;
                bool observable=height && FirstMiss==0 && !t.PendingMiss && !t.Miss && t.RightOpenDepth==0 && t.NativeDepthLatch==0 &&
                    t.Motion=="STEADY" && t.Phase is Phase.Approach or Phase.Stance && t.Gait.Swing==FootGaitEvidence.Trigger.None &&
                    Replay.SourceSpeed(t) && t.Full && t.RightIdentity.Observed && t.RightIdentity.Collider==t.Floor &&
                    (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))==0 &&
                    (t.Foot-t.Lower).magnitude<=RightReleaseDescent.Radius;
                string mode=observable ? PoseSignal(_priorPose,now,out goal,out atFoot,out pairedSolve) : null;
                if (mode!=null && !_leadSignal)
                {
                    _lagSignals++;
                    if (_poseTrial!=null) _leadBusy++;
                    else if ((_leadCases?.Count??0)>=TrialLimit) _leadOmitted++;
                    else
                    {
                        _poseTrial=new ApproachTrial(t,f,Replay.Timing.PoseLead);
                        (_leadCases??=new List<LeadCase>()).Add(new LeadCase { Previous=_priorPose,Now=now,
                            GoalForecast=goal,FootForecast=atFoot,Mode=mode,PairedSolve=pairedSolve,Trial=_poseTrial });
                    }
                }
                _leadSignal=mode!=null;
                // A direct in-band reading stands alone. A trend needs two eligible PREs of this same approach.
                _priorPose=observable?now:default;
                if (_poseTrial==null) return;
                _poseTrial.Read(t,f,free,this);
                if (!_poseTrial.Open) _poseTrial=null;
            }

            private void AppendPoseLead(StringBuilder b)
            {
                b.Append("\nRIGHT_SHOE_POSE_LEAD_WINDOW_V042280/origin-kind-nativeControl=").Append(Origin).Append('|').Append(Kind).Append('|').Append(ControlId)
                    .Append("/epoch-root-foot-lower-floor=").Append(Epoch).Append('|').Append(Root).Append('|').Append(Foot).Append('|').Append(LowerId).Append('|').Append(Floor)
                    .Append("/free-missingClosedHeights=").Append(FreeSteps).Append('|').Append(FreeSteps-_heightClosed)
                    .Append("/closedFree-signalEdges-started-busy-omitted=").Append(_heightClosed).Append('|').Append(_lagSignals).Append('|')
                    .Append(_leadCases?.Count??0).Append('|').Append(_leadBusy).Append('|').Append(_leadOmitted)
                    .Append("/pulseSolves=2/eighths=0,4,5/authority=READ_ONLY");
                if (_leadCases==null) return;
                foreach (var c in _leadCases)
                {
                    b.Append("\nRIGHT_SHOE_POSE_LEAD_TRIGGER_V042280/origin-prior-seed-nativeControl=").Append(Origin).Append('|').Append(c.Previous.Local)
                        .Append('|').Append(c.Now.Local).Append('|').Append(ControlId).Append("/basis=").Append(c.Mode)
                        .Append("/priorDt-thisDtMs=").Append(c.Previous.Local>0?Mm(c.Previous.Dt):"NA").Append('|').Append(Mm(c.Now.Dt))
                        .Append("/priorGoal-priorAtFootMm=").Append(c.Previous.Local>0?Mm(c.Previous.Goal):"NA").Append('|').Append(c.Previous.Local>0?Mm(c.Previous.AtFoot):"NA")
                        .Append("/goal-atFoot-actualMm=").Append(Mm(c.Now.Goal)).Append('|').Append(Mm(c.Now.AtFoot)).Append('|').Append(Mm(c.Now.Actual))
                        .Append("/twoSolveGoal-atFootMm=").Append(Mm(c.GoalForecast)).Append('|').Append(Mm(c.FootForecast))
                        .Append("/firstPairedForecastSolve=").Append(c.PairedSolve);
                    c.Trial.Append(b,Origin,ControlId);
                }
            }

            private List<RightShoeLoadFollow> _follows,_openFollows;
            private List<ApproachSample> _followSteps;
            private List<Seq.NativeInput> _followInputs;

            internal void StartLoadFollow(Replay.Timing timing,int seed,in Tick t,Replay.Lane lane)
            {
                var follow=new RightShoeLoadFollow(timing,seed,t,lane);
                (_follows??=new List<RightShoeLoadFollow>()).Add(follow);
                (_openFollows??=new List<RightShoeLoadFollow>()).Add(follow);
            }

            private void ReadLoadFollows(in Tick t,Frame f,bool free)
            {
                if (_openFollows==null || _openFollows.Count==0) return;
                (_followSteps??=new List<ApproachSample>()).Add(new ApproachSample(t,f,this,free,keepTarget:true));
                if (free && f?.Predicted==true) (_followInputs??=new List<Seq.NativeInput>()).Add(new Seq.NativeInput(f));
                for (int i=_openFollows.Count-1;i>=0;i--)
                {
                    var follow=_openFollows[i];
                    follow.Read(t,f,free);
                    if (follow.End!=null) _openFollows.RemoveAt(i);
                }
            }
            private void FinishLoadFollows(string why,int local)
            {
                if (_openFollows==null) return;
                foreach (var follow in _openFollows) follow.Stop(why,local);
                _openFollows.Clear();
            }
            private void AppendLoadFollows(StringBuilder b,Control c,RightFormalLoadAudit ledger)
            {
                if (_follows==null) return;
                foreach (var follow in _follows)
                {
                    follow.Append(b,Origin,ControlId);
                    bool same=c.Kind==RightFormalLoadAudit.Start.Ordinary && c.Local==follow.Entry &&
                        c.Step.Matches(follow.EntryStep) && c.Source.Matches(follow.EntrySource);
                    string link=same?"SameNativeOrdinary":c.Local==0?"NoObservedFormal":c.Local>follow.Entry?"LaterFormal":"OtherFormal";
                    b.Append("\nRIGHT_SHOE_LOAD_FOLLOW_CONTROL_V042280/origin-seed-entry-eighths=").Append(Origin).Append('|').Append(follow.Seed)
                        .Append('|').Append(follow.Entry).Append('|').Append(follow.Eighths).Append("/timing=").Append(follow.Timing)
                        .Append("/nativeControl-formal-kind=").Append(c.Id).Append('|').Append(c.Local).Append('|').Append(c.Kind)
                        .Append("/relation=").Append(link).Append("/evidence=OBSERVED_NATIVE_ONLY").Append("/observedAtEntry-joinedSteps-signedNs=");
                    if (!same) b.Append("NoMatchedOrdinary|NA|NA");
                    else if (ledger?.AppendIntervalLoad(b,c.Step,c.Source,c.Local,c.Root,c.Foot,c.Floor,c.Kind)==null) b.Append("Unknown|NA|NA");
                }
                if (_followSteps!=null) foreach (var step in _followSteps) step.Append(b,Origin,0,Replay.Timing.PoseLead,follow:true);
                if (_followInputs!=null) foreach (var input in _followInputs) input.Append(b,Origin,follow:true);
            }
        }
    }
}
