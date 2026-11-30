using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;
using Replay = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactReplay;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        private const int OriginLimit=Trace.MaxPerSideKind, TrialLimit=6;
        private readonly PreparationLog _preparations=new();
        private readonly List<Segment> _segments=new();
        private readonly List<Control> _controls=new();
        private Segment _free;
        private Control _control;
        private int _formal,_exits,_unpaired,_ownedExit,_droppedFormal,_droppedExit;
        internal bool WantsFrame => _free!=null;
        internal bool WantsControlBody => _control!=null;

        private sealed class Control
        {
            internal int Id,Root,Foot,Lower,Floor,Local;
            internal Vector3 FloorCenter,FloorHalf,Center,Half;
            internal PhysicsStepContext Step;
            internal SourceStepContext Source;
            internal RightFormalLoadAudit.Start Kind;
            internal string End;
        }
        private static bool Same(Vector3 a,Vector3 b) => HipPointPairMobility.V(a) && HipPointPairMobility.V(b) && (a-b).sqrMagnitude<=1e-12f;
        private static int Lower(in Tick t) => t.DescentShoe.Known ? t.DescentShoe.LowerBody : t.RightControlLower;
        internal void Observe(in Tick previous,in Tick t)
        {
            if (t.Miss && t.Motion=="STEADY") _preparations.Seen++;
            bool adjacent=previous.Local>0 && Trace.Next(previous,t);
            if (!adjacent && _control!=null) Cut("Discontinuity");
            if (_control!=null && (_control.Root!=t.Source.Root || _control.Foot!=t.Body || _control.Lower!=Lower(t) ||
                _control.Floor!=t.Floor || !Same(t.RightFloorCenter,_control.FloorCenter) || !Same(t.RightFloorHalf,_control.FloorHalf)))
                Cut("BodyOrFloorChanged");
            if (_control!=null && (!Same(_control.Center,t.RightPose.Center) || !Same(_control.Half,t.RightPose.Half)))
                Cut("ShoeShapeChanged");

            bool formal=t.Released && t.ReleaseReason=="RELEASE_ON_STRONG_STANCE_EXIT";
            bool exit=t.RightCloseOrigin>0 && t.RightCloseReason!=RightFootPrecontact.End.None;
            if (formal || exit)
            {
                bool paired=adjacent && t.DescentShoe.Known && Lower(t)!=0 && Lower(t)!=t.Body &&
                    Same(previous.RightFloorCenter,t.RightFloorCenter) && Same(previous.RightFloorHalf,t.RightFloorHalf) &&
                    (formal ? previous.Active && previous.EventFloor==t.Floor :
                    previous.Precontact && previous.EventFloor==t.Floor && previous.RightPrecontactOrigin==t.RightCloseOrigin && t.RightCloseOrigin<t.Local);
                if (!paired) _unpaired++;
                else if (exit && (t.Active || t.Precontact || !t.DescentShoe.Free)) _ownedExit++;
                else
                {
                    if (formal && _control!=null) Cut("SupersededFormal");
                    StopFree("NextBoundary",previous.Local);
                    bool limit=formal ? ++_formal>OriginLimit : ++_exits>OriginLimit;
                    if (limit) { if (formal) _droppedFormal++; else _droppedExit++; }
                    else Start(t,formal);
                }
            }
            if (_free!=null)
            {
                bool free=!t.Active && !t.Precontact && t.DescentShoe.Free;
                _free.Read(previous,t,free);
                if (!free) StopFree(t.Active?"Formal":t.Precontact?"Precontact":"Constrained",t.Local);
            }
            if (_control!=null && t.Active)
            {
                var c=_control; c.Local=t.Local; c.Step=t.Step; c.Source=t.Source.Clock;
                c.Kind=t.Ordinary ? RightFormalLoadAudit.Start.Ordinary : t.Recovery ? RightFormalLoadAudit.Start.Recovery : RightFormalLoadAudit.Start.None;
                c.End=c.Kind==RightFormalLoadAudit.Start.None?"UnclassifiedFormal":"NativeFormal";
                _control=null;
            }
        }

        private void Start(in Tick t,bool formal)
        {
            if (_control==null)
            {
                _control=new Control { Id=_controls.Count+1,Root=t.Source.Root,Foot=t.Body,Lower=Lower(t),Floor=t.Floor,
                    FloorCenter=t.RightFloorCenter,FloorHalf=t.RightFloorHalf,Center=t.RightPose.Center,Half=t.RightPose.Half };
                _controls.Add(_control);
            }
            _free=new Segment(t,formal,_control.Id,_preparations); _segments.Add(_free);
        }
        private void StopFree(string reason,int local)
        {
            if (_free==null) return;
            _free.Finish(reason,local);_free=null;
        }
        internal void Cut(string reason)
        {
            StopFree(reason,_free?.Last??0);
            if (_control!=null) { _control.End=reason;_control=null; }
        }

        private sealed partial class Segment
        {
            internal readonly int Origin,Preview,ControlId,Epoch,Root,Foot,LowerId,Floor;
            internal readonly string Kind;
            internal readonly Vector3 Center,Half;
            internal int Last,FreeSteps,FirstMiss,FirstDeep,FirstStrong,MissingMotion,Crossings,Hits,FalseAlarms,Missed,Unverified,Attempts,Omitted;
            internal RightLandingDwell Source,NativeStrong;
            internal string End,FirstBlocked;
            internal int BlockAt,MissSourceStart,MissBout50;
            private readonly PreparationLog _preparations;
            private MissPreparation _preparation;
            internal bool OpenPreparation => _preparation.Tracking;
            private Replay.Speed _lastSpeed;
            private bool _leftBounded,_missBoutOpen;
            private string _missSpeedOutcome;
            private int _missBreak;
            private double _atMissSeconds,_missLongest;
            private int _nativeLocal;
            private float _nativeStart,_nativePred;
            private bool _nativeInside,_predInside,_wasDeep,_crossArmed=true;
            private readonly List<Replay> _trials=new();
            private Replay _trial;

            internal Segment(in Tick t,bool formal,int control,PreparationLog preparations)
            {
                _preparations=preparations;
                Origin=t.Local; Preview=formal?0:t.RightCloseOrigin; ControlId=control;
                Kind=formal?"FormalRelease":t.RightCloseReason.ToString();
                Epoch=t.Step.Epoch; Root=t.Source.Root; Foot=t.Body; LowerId=Lower(t); Floor=t.Floor;
                Center=t.RightPose.Center; Half=t.RightPose.Half;
            }
            internal void Read(in Tick previous,in Tick t,bool free)
            {
                Last=t.Local;
                var f=t.IssuedShoe;
                if (f!=null && !f.Matches(t)) f=null;
                bool strong=Seq.Strong(t);
                _preparations.Read(ref _preparation,Origin,t,free);
                ReadDepth(previous,t,f,free);
                ReadSource(t,free);
                NativeStrong.Read(t.Local,t.Step.Dt,free && strong);
                ReadApproach(t,f,free,strong);
                ReadFalling(t,f,free,strong);
                ReadPoseLead(t,f,free);
                ReadLoadFollows(t,f,free);
                (_heightHistory??=new RightFreeHeightHistory()).Read(t,f,free);
                if (free && strong && FirstStrong==0) FirstStrong=t.Local;
                if (free && OrdinaryFootEntry.TooDeep(t.BoxMin) && FirstDeep==0) FirstDeep=t.Local;

                if (_nativeLocal!=0)
                {
                    if (_nativeLocal+1!=t.Local || !_nativeInside || !t.Inside || !float.IsFinite(_nativeStart)) Unverified++;
                    else if (!OrdinaryFootEntry.TooDeep(_nativeStart))
                    {
                        var score=Seq.Compare(_nativeStart,_nativePred,t.BoxMin);
                        if (!_predInside || score is Seq.Score.MissingCross or Seq.Score.MissingClear) Unverified++;
                        else if (score==Seq.Score.Hit) Hits++;
                        else if (score==Seq.Score.FalseAlarm) FalseAlarms++;
                        else if (score==Seq.Score.Miss) Missed++;
                    }
                    _nativeLocal=0;
                }
                bool projectedInside=f?.Predicted==true && FootBoxGeometry.Inside(f.Issued.Foot,f.Issued.R,Center,Half,t.RightFloorCenter,t.RightFloorHalf);
                bool deep=OrdinaryFootEntry.TooDeep(t.BoxMin);
                if (!deep && (_wasDeep || (free && projectedInside && !OrdinaryFootEntry.TooDeep(f.Issued.Box)))) _crossArmed=true;
                bool cross=free && !deep && t.Inside && projectedInside && OrdinaryFootEntry.TooDeep(f.Issued.Box);
                if (cross) Crossings++;
                string issue=null;
                bool trySeed=cross && _crossArmed;
                if (trySeed)
                {
                    issue=SeedIssue(t,f);
                    if (issue!=null && FirstBlocked==null) { BlockAt=t.Local;FirstBlocked=issue; }
                }
                bool seed=trySeed && issue==null;
                if (_trial!=null && _trial.End==null) _trial.Read(t,f,free,seed);
                if (seed)
                {
                    _crossArmed=false;Attempts++;
                    if (_trials.Count>=TrialLimit) { Omitted++;_trial=null; }
                    else { _trial=new Replay(t,f);_trials.Add(_trial);_trial.Read(t,f,true); }
                }
                if (free)
                {
                    FreeSteps++;
                    if (f?.Predicted!=true) MissingMotion++;
                    _nativeLocal=t.Local;_nativeStart=t.BoxMin;_nativeInside=t.Inside;_predInside=projectedInside;
                    _nativePred=f?.Predicted==true?f.Issued.Box:float.NaN;
                }
                Record(t,f,free,cross,issue,seed);
                _wasDeep=deep;
            }
            private List<RightPreLatchReplay> _depthCases;
            private RightPreLatchReplay _depthCase;
            private int _depthSignals;
            private bool _endsInSteadyOrdinary;

            private void ReadDepth(in Tick previous,in Tick t,Frame f,bool free)
            {
                _endsInSteadyOrdinary=t.Ordinary && t.Active && t.Motion=="STEADY" && t.EventFloor==Floor;
                if (previous.Local>=Origin && RightPreLatchReplay.Signal(previous,t,f,free))
                {
                    _depthSignals++;
                    _depthCase?.Finish(t.Local,"NextSwingEdge");
                    _depthCase=null;
                    if (_depthSignals<=TrialLimit)
                    {
                        _depthCase=new RightPreLatchReplay(t.Local);
                        (_depthCases??=new List<RightPreLatchReplay>()).Add(_depthCase);
                    }
                }
                _depthCase?.Read(previous,t,f,free);
                if (_depthCase!=null && !_depthCase.Open) _depthCase=null;
            }

            private void ReadSource(in Tick t,bool free)
            {
                var speed=free?Replay.SpeedAt(t):Replay.Speed.Unknown;
                bool quiet=speed==Replay.Speed.Quiet;
                if (quiet && Source.Start==0) _leftBounded=_lastSpeed is Replay.Speed.Normal or Replay.Speed.Tangential or Replay.Speed.Both;
                Source.Read(t.Local,t.Step.Dt,quiet);
                if (t.Miss && FirstMiss==0)
                {
                    FirstMiss=t.Local; MissSourceStart=Source.Start; _atMissSeconds=Source.Seconds;
                    _missBoutOpen=quiet;
                    _missSpeedOutcome=quiet ? "OpenAtMiss" : speed==Replay.Speed.Unknown ? "UnavailableAtMiss" : "OverSpeedAtMiss";
                }
                if (_missBoutOpen)
                {
                    if (quiet)
                    {
                        _missLongest=Source.Seconds;
                        if (Source.Held && MissBout50==0)
                        {
                            MissBout50=Source.Current50;
                            _missSpeedOutcome=MissBout50<=FirstMiss?"Observed50ByMiss":"Observed50AfterMiss";
                        }
                    }
                    else
                    {
                        _missBreak=t.Local; _missBoutOpen=false;
                        if (MissBout50==0) _missSpeedOutcome=speed==Replay.Speed.Unknown ? "CensoredAtEnd" :
                            _leftBounded ? "BracketedUnder50" : "CensoredAtStart";
                    }
                }
                _lastSpeed=speed;
            }
            private static string SeedIssue(in Tick t,Frame f)
            {
                if (!f.Geometry || !Seq.SameProbes(t,Seq.Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up)) ||
                    (t.RightIdentity.Reasons & ~(FootGroundIdentityReading.Reject.Center|FootGroundIdentityReading.Reject.Spread))!=0)
                    return "MissingSameSurfaceGeometry";
                if (!(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds)) return "SourceAge";
                if ((t.Foot-t.Lower).magnitude>RightReleaseDescent.Radius) return "SeedAnkleOutsideMargin";
                return RightReleaseShoeRotation.VerifyNative(f);
            }
            internal void Finish(string why,int local)
            {
                End=why;
                _depthCase?.Finish(local,why);
                _preparation.Finish(why,local);
                _preparations.Store(ref _preparation,Origin,false);
                if (_missBoutOpen && MissBout50==0) _missSpeedOutcome="CensoredAtEnd";
                _missBoutOpen=false;
                if (_nativeLocal!=0) { Unverified++;_nativeLocal=0; }
                _trial?.Stop(why,local);
                _approach?.Stop(why,local);
                _falling?.Stop(why,local);
                _poseTrial?.Stop(why,local);
                FinishLoadFollows(why,local);
                _heightHistory?.Finish();
            }
        }

        internal void Append(StringBuilder b,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_POST_PRECONTACT_SUMMARY_V042240/formal-exit-unpaired-ownedExit=").Append(_formal).Append('|').Append(_exits).Append('|').Append(_unpaired).Append('|').Append(_ownedExit)
                .Append("/omittedFormal-exit=").Append(_droppedFormal).Append('|').Append(_droppedExit)
                .Append("/scheduleEighths=7,7,7,2/authority=READ_ONLY/clock=SOLVE_DT_FIRST_ZERO");
            _preparations.Append(b,_free?.OpenPreparation==true);
            foreach (var s in _segments) s.Append(b,_controls[s.ControlId-1],ledger);
            foreach (var c in _controls)
            {
                b.Append("\nRIGHT_POST_PRECONTACT_CONTROL_V042240/id-nextFormal-kind=").Append(c.Id).Append('|').Append(c.Local).Append('|').Append(c.Kind)
                    .Append("/end=").Append(c.End??"Open").Append("/nextActualOutcome-steps-Ns=");
                if (c.Kind==RightFormalLoadAudit.Start.None || ledger?.AppendIntervalLoad(b,c.Step,c.Source,c.Local,c.Root,c.Foot,c.Floor,c.Kind)==null)
                    b.Append(c.Local==0?"NoObservedFormal|NA|NA":"Unknown|NA|NA");
            }
        }
        private static string N(double v)=>RightFormalLoadAudit.Number(v);
        private static string Mm(double v)=>N(1000d*v);
    }
}
