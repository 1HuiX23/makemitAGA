using System;
using System.Collections.Generic;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Old = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseDescent.Forecast;
using Rotation = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Reject = MakemitAGA.ActiveRagdollLab.Physics.FootGroundIdentityReading.Reject;
using MakemitAGA.ActiveRagdollLab.Runtime;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseIssuedSequence
    {
        private const int DetailLimit=12;
        internal enum Score { Hit, FalseAlarm, Miss, Clear, MissingCross, MissingClear, StartedDeep, OutsideSupport, NoEndpoint }
        internal static Score Compare(float start,float forecast,float end)
        {
            if (!float.IsFinite(start) || !float.IsFinite(end)) return Score.NoEndpoint;
            if (OrdinaryFootEntry.TooDeep(start)) return Score.StartedDeep;
            bool below=OrdinaryFootEntry.TooDeep(end);
            if (!float.IsFinite(forecast)) return below ? Score.MissingCross : Score.MissingClear;
            if (OrdinaryFootEntry.TooDeep(forecast)) return below ? Score.Hit : Score.FalseAlarm;
            return below ? Score.Miss : Score.Clear;
        }

        private struct PairRow
        {
            internal int Local,Shared,Source,Next;
            internal float Start,Forecast,End;
            internal bool Near,Strong,Qualified,Swing,Inside,NextInside,ProjectedInside;
            internal Phase Phase;
            internal Old Legacy;
            internal Score Score;
            internal string Reason;
        }
        private struct TrialRow
        {
            internal int Local,Ready;
            internal float Native,Box,Gap,Center,Spread,NativeSpread,LowerShift,Torque,Extra,RelativeA,LowerW;
            internal Vector3 LowerImpulse;
            internal bool ProjectedIdentity,GroundEnvelope,NativeIdentity,Strong,Held,Receipt,Inside;
        }

        internal readonly RightReleaseVerticalTrace Vertical=new();
        internal RightReleasePoseBudget Budget;
        internal bool Open => End==null;
        internal int FirstCross,FirstHit,Seed,FirstExtra,FirstMiss,FirstMarginLoss,FirstStrong,FirstProjectedRepair,ConditionalOrdinary;
        internal int FreeSteps,Forecasts,Measured,Missing,PulseSlots,ExtraSteps,ReturnSteps,ClosedTrialSteps;
        internal float MaxError=float.NaN;
        internal string End,TrialEnd;
        private int _firstNativeSpread,_firstTrialSpread,_firstBuffered;
        private int _lastLocal,_lastShared,_epoch,_sourceContinuity,_root,_foot,_lower,_floor,_firstHeld,_trialEndLocal,_censored,_uncertainPrefix;
        private PhysicsStepContext _step;
        private SourceStepContext _source;
        private Vector3 _center,_half,_floorCenter,_floorHalf;
        private PairRow _pending,_lastPair;
        private NativeInput _issueInput;
        private readonly List<NativeInput> _inputs=new();
        private bool _awaiting,_trialPending,_returned;
        private float _issuedTrialBaseline;
        private Rotation.Solve _solve;
        private Rotation.State _state;
        private OrdinaryFootEntry.Trail _entry;
        internal string Exposure => FirstExtra!=0 ? "ConditionalTorque" : Seed!=0 ? "SeedWithoutExtra" :
            Missing!=0 || _censored!=0 ? "IncompleteForecastCoverage" : End is "Formal" or "Precontact" ? "MeasuredToOwnership" : "Partial";
        private int _pairRows,_trialRows,_nativeProbeChecks,_nativeProbeMismatch;
        private readonly int[,] _scores=new int[(int)Old.Warn+1,(int)Score.NoEndpoint+1];
        private readonly int[] _missingByOld=new int[(int)Old.Warn+1];
        private readonly List<PairRow> _pairs=new(), _exceptions=new();
        private readonly List<TrialRow> _trials=new(), _marks=new();
        private TrialRow _lastTrial;
        private float _maxNativeCornerError=float.NaN;
        private float _minBox=float.NaN,_maxGap=float.NaN,_maxSpread=float.NaN,_maxShin=float.NaN;
        private string _firstBlocked;
        private int _firstBlockedLocal;
        internal static bool Strong(in Tick t) => t.Gait.Stance && t.Phase is Phase.Stance or Phase.Approach;
        internal static bool Landing(in Tick t) => t.Gait.Swing==FootGaitEvidence.Trigger.None &&
            (t.Phase==Phase.Stance || (Strong(t) && t.Phase==Phase.Approach));
        private static bool Changed(Vector3 a,Vector3 b) => !HipPointPairMobility.V(a) || !HipPointPairMobility.V(b) || (a-b).sqrMagnitude>1e-12f;
        private string Break(in Tick t)
        {
            if (!t.Step.Valid || !t.Source.Clock.Valid || t.Step.Epoch!=t.Source.Clock.Epoch || t.Step.SourceSequence!=t.Source.Clock.Sequence ||
                !t.DescentShoe.Known || t.DescentShoe.LowerBody==t.Body || t.Body==0 || t.Floor==0 || t.Source.Root==0) return "MissingClockOrBody";
            if (_lastLocal==0) return null;
            if (t.Local!=_lastLocal+1 || t.Step.Sequence!=_lastShared+1 || t.Step.Epoch!=_epoch ||
                t.Source.Continuity!=_sourceContinuity || t.Source.Root!=_root || t.Source.Clock.Sequence<_source.Sequence ||
                (t.Source.Clock.Sequence==_source.Sequence && !t.Source.Clock.Matches(_source)) ||
                t.Source.Clock.Time<_source.Time || t.Step.FixedTime<_step.FixedTime || t.Step.UnscaledTime<_step.UnscaledTime) return "Discontinuity";
            if (t.Body!=_foot || t.DescentShoe.LowerBody!=_lower || t.Floor!=_floor ||
                Changed(t.RightPose.Center,_center) || Changed(t.RightPose.Half,_half) ||
                Changed(t.RightFloorCenter,_floorCenter) || Changed(t.RightFloorHalf,_floorHalf)) return "BodyShapeOrFloorChanged";
            return null;
        }

        internal void Observe(in Tick t,bool near)
        {
            if (!Open) return;
            var broken=Break(t);
            if (broken!=null) { Close(broken); return; }
            _lastLocal=t.Local; _lastShared=t.Step.Sequence; _epoch=t.Step.Epoch; _source=t.Source.Clock; _step=t.Step;
            _sourceContinuity=t.Source.Continuity; _root=t.Source.Root; _foot=t.Body; _lower=t.DescentShoe.LowerBody; _floor=t.Floor;
            _center=t.RightPose.Center; _half=t.RightPose.Half; _floorCenter=t.RightFloorCenter; _floorHalf=t.RightFloorHalf;
            var f=t.IssuedShoe;
            if (f!=null && !f.Matches(t)) f=null;
            float actual=t.BoxMin;
            if (t.Miss && FirstMiss==0) FirstMiss=t.Local;
            if (Budget?.Active==true) Budget.Observe(t,f,near);
            if (_awaiting) CompletePair(t.Local,actual,t.Inside,null);
            if (_trialPending) CompleteTrial(t,f,near);
            if (t.Precontact || t.Active || !t.DescentShoe.Free)
            { Vertical.Observe(t,f,false); Close(t.Precontact ? "Precontact" : t.Active ? "Formal" : "Constrained"); return; }

            var legacy=RightReleaseDescent.Predict(t,near,actual,true);
            bool forecast=f?.Predicted==true;
            float issued=forecast ? f.Issued.Box : float.NaN;
            bool projectedInside=forecast && FootBoxGeometry.Inside(f.Issued.Foot,f.Issued.R,_center,_half,_floorCenter,_floorHalf);
            _pending=new PairRow { Local=t.Local,Shared=t.Step.Sequence,Source=t.Source.Clock.Sequence,
                Start=actual,Forecast=issued,End=float.NaN,Near=near,Strong=Strong(t),Swing=t.Gait.Swing!=FootGaitEvidence.Trigger.None,
                Inside=t.Inside,ProjectedInside=projectedInside,Qualified=t.QualifiedIdentity,Phase=t.Phase,Legacy=legacy,Reason=forecast ? null : f?.Missing??"NoCurrentReceipt" };
            _issueInput=forecast ? new NativeInput(f) : default;
            _awaiting=true; FreeSteps++;
            if (forecast) Forecasts++; else { Missing++; _missingByOld[(int)legacy]++; }
            bool cross=t.Inside && projectedInside && float.IsFinite(actual) && !OrdinaryFootEntry.TooDeep(actual) && forecast && OrdinaryFootEntry.TooDeep(issued);
            if (cross && FirstCross==0) FirstCross=t.Local;
            if (Seed==0 && cross)
            {
                string blocked=!near ? "SourceCoverage" : !Landing(t) ? "Gait" : FirstMiss!=0 || t.PendingMiss ? "AfterNativeMiss" :
                    !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds) ? "SourceAge" :
                    !t.Inside || !t.Full || !t.RightIdentity.Observed ||
                    (t.RightIdentity.Reasons & ~Reject.Spread)!=0 ? "NativeProbeOrSurface" : null;
                if (blocked!=null)
                {
                    if (_firstBlocked==null) { _firstBlocked=blocked; _firstBlockedLocal=t.Local; }
                }
                else
                {
                    Seed=t.Local; _state=Rotation.State.Native(f);
                    if (!f.Geometry || !SameProbes(t,Five(f.Pose.Box,t.Foot,f.Pose.Box.FootR,f.Up))) StopTrial(t.Local,"NativeProbeProjectionMismatch");
                    else if ((t.Foot-t.Lower).magnitude>RightReleaseDescent.Radius) StopTrial(t.Local,"SeedAnkleOutsideMargin");
                }
            }
            bool newSeed=Seed==t.Local;
            Vertical.Observe(t,f,newSeed);
            if (newSeed)
            {
                Budget=new RightReleasePoseBudget(t,f,TrialEnd);
                Budget.Observe(t,f,near);
            }
            if (!forecast && Seed==0) _uncertainPrefix++;
            if (Seed==0 || TrialEnd!=null) return;
            if (!forecast) { StopTrial(t.Local,_pending.Reason); return; }
            bool pulse=!_returned && t.Local-Seed<Rotation.PulseSteps;
            string problem=Rotation.Issue(f,_state,pulse,out _solve);
            if (problem!=null) { StopTrial(t.Local,problem); return; }
            if (pulse) PulseSlots++; else ReturnSteps++;
            if (_solve.ExtraTorque.sqrMagnitude>1e-14f) { if (FirstExtra==0) FirstExtra=t.Local; ExtraSteps++; }
            _issuedTrialBaseline=issued; _trialPending=true;
        }

        private void CompletePair(int local,float end,bool inside,string closure)
        {
            var r=_pending; _awaiting=false;
            r.Next=local; r.End=end; r.NextInside=inside; r.Score=Compare(r.Start,r.Forecast,end);
            if (r.Score!=Score.NoEndpoint && (!r.Inside || !inside || (float.IsFinite(r.Forecast) && !r.ProjectedInside))) r.Score=Score.OutsideSupport;
            if (closure!=null) r.Reason=r.Reason==null ? closure : r.Reason+"+"+closure;
            _scores[(int)r.Legacy,(int)r.Score]++;
            if (r.Score==Score.NoEndpoint) _censored++;
            if (float.IsFinite(r.Forecast) && float.IsFinite(end))
            {
                float error=MathF.Abs(r.Forecast-end);
                MaxError=float.IsNaN(MaxError) ? error : MathF.Max(MaxError,error); Measured++;
            }
            if (r.Score==Score.Hit && FirstHit==0) FirstHit=r.Local;
            bool pulseInput=Seed!=0 && r.Local>=Seed && r.Local<Seed+PulseSlots;
            bool landmark=r.Local==FirstCross || r.Local==FirstHit || r.Local==FirstExtra || r.Local==Seed ||
                (_scores[(int)Old.Hold,(int)r.Score]==1 && r.Legacy==Old.Hold && r.Score is Score.Hit or Score.Miss);
            if (_issueInput.Local==r.Local && (landmark || pulseInput || Budget?.NeedNativeInput(r.Local,local)==true ||
                (_inputs.Count<6 && (r.Score is Score.FalseAlarm or Score.Miss || MathF.Abs(end-r.Forecast)>LandingFootTraction.LandingMargin))))
                _inputs.Add(_issueInput);
            _lastPair=r; _pairRows++;
            if (_pairs.Count<DetailLimit) _pairs.Add(r);
            else
            {
                bool key=r.Local==FirstHit || r.Local==Seed || r.Local==FirstCross ||
                    (_scores[(int)r.Legacy,(int)r.Score]==1 && r.Legacy==Old.Hold && r.Score is Score.Hit or Score.Miss or Score.MissingCross);
                bool exception=r.Score is Score.Hit or Score.FalseAlarm or Score.Miss or Score.MissingCross or Score.NoEndpoint;
                if (key || (_exceptions.Count<DetailLimit && exception)) _exceptions.Add(r);
            }
        }
        private static float Max(float before,float value) => float.IsNaN(before) ? value : MathF.Max(before,value);
        private void CompleteTrial(in Tick t,Receipt f,bool near)
        {
            _trialPending=false;
            if (f==null || !f.Geometry) { StopTrial(t.Local,"MissingNextPose"); return; }
            if (!float.IsFinite(t.BoxMin) || MathF.Abs(t.BoxMin-_issuedTrialBaseline)>LandingFootTraction.LandingMargin)
            { StopTrial(t.Local,"IssuedEndpointMismatch"); return; }
            float cornerError=Rotation.NativeCornerError(_solve,f);
            _maxNativeCornerError=Max(_maxNativeCornerError,cornerError);
            if (!(cornerError<=LandingFootTraction.LandingMargin)) { StopTrial(t.Local,"NativeShoePoseMismatch"); return; }
            string broken=Rotation.CloseSolve(_solve,f,out _state);
            if (broken!=null) { StopTrial(t.Local,broken); return; }
            var p=f.Pose.Box;
            var ankle=Rotation.Ankle(f.Pose.Com,t.Foot,p.FootR,_state.FootR);
            var lower=Rotation.Ankle(f.LowerCom,t.Lower,f.LowerR,_state.LowerR);
            var spread=Five(p,ankle,_state.FootR,f.Up);
            var measured=Five(p,t.Foot,p.FootR,f.Up);
            bool same=SameProbes(t,measured);
            if (t.Full && t.RightIdentity.Observed) { _nativeProbeChecks++; if (!same) _nativeProbeMismatch++; }
            var r=new TrialRow { Local=t.Local,Native=t.BoxMin,Box=RightFootTorqueForecast.Clearance(p,ankle,_state.FootR),
                Gap=(ankle-lower).magnitude,Center=spread.Center,Spread=spread.Spread,NativeSpread=t.RightIdentity.Observed ? t.RightIdentity.Spread : float.NaN,
                LowerShift=(lower-t.Lower).magnitude,LowerW=(_state.LowerW-f.LowerW).magnitude,LowerImpulse=_solve.LowerDeltaImpulse,
                Torque=_solve.Torque.magnitude,Extra=_solve.ExtraTorque.magnitude,RelativeA=_solve.RelativeA,
                ProjectedIdentity=same && (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))==0 && spread.WithinIdentity,
                GroundEnvelope=spread.OnPlane && MathF.Abs(spread.Center)+spread.Spread*.5f<=FootGroundIdentityReading.MaxCenter,
                NativeIdentity=t.QualifiedIdentity,Strong=Strong(t),Held=t.Entry.IdentityHeld,
                Receipt=t.Entry.Local==t.Local && t.Entry.Floor==t.Floor && float.IsFinite(t.Entry.NativeSole) &&
                    MathF.Abs(t.Entry.NativeSole-t.BoxMin)<=FootBoxGeometry.SupportPlaneToleranceMeters,
                Inside=FootBoxGeometry.Inside(ankle,_state.FootR,p.Center,p.Half,p.FloorCenter,p.FloorHalf) };
            ClosedTrialSteps++;
            _minBox=float.IsNaN(_minBox) ? r.Box : MathF.Min(_minBox,r.Box); _maxGap=Max(_maxGap,r.Gap);
            _maxSpread=Max(_maxSpread,r.Spread); _maxShin=Max(_maxShin,r.LowerShift);
            if (FirstMarginLoss==0 && (!r.Inside || r.Box<RightReleaseDescent.Low || r.Box>FootContactGeometryLimits.RecoveryMaxGapMeters ||
                r.Gap>RightReleaseDescent.Radius)) FirstMarginLoss=t.Local;
            if (_firstNativeSpread==0 && (t.RightIdentity.Reasons & Reject.Spread)!=0) _firstNativeSpread=t.Local;
            if (_firstTrialSpread==0 && spread.OnPlane && spread.Spread>FootGroundIdentityReading.MaxSpread) _firstTrialSpread=t.Local;
            if (_firstBuffered==0 && r.Inside && r.Box>=RightReleaseDescent.Low && r.Box<=FootContactGeometryLimits.RecoveryMaxGapMeters && r.Gap<=RightReleaseDescent.Radius) _firstBuffered=t.Local;
            if (FirstProjectedRepair==0 && t.RightIdentity.Reasons==Reject.Spread && r.ProjectedIdentity) FirstProjectedRepair=t.Local;
            if (r.Strong && FirstStrong==0) FirstStrong=t.Local;
            if (r.Receipt && r.Held && _firstHeld==0) _firstHeld=t.Local;
            string stop=null;
            if (r.Gap>=FootContactGeometryLimits.AnchorValidityMeters || (t.Foot-t.Lower).magnitude>=FootContactGeometryLimits.AnchorValidityMeters) stop="HardAnkleGap";
            else if (!near || !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds)) stop="SourceCoverageOrAge";
            else if (!r.Inside || !same || (t.RightIdentity.Reasons & ~(Reject.Center|Reject.Spread))!=0) stop="UnverifiedSurfaceOrProbes";
            else if (!Landing(t) || (_returned && !r.Strong)) stop="GaitExit";
            else if (t.Precontact) stop="Precontact";
            else if (r.Strong)
            {
                _returned=true;
                if (!r.Receipt) stop="MissingNativeEntry";
                else
                {
                    var e=t.Entry;
                    // A projected Spread repair is a geometric result only. Two native
                    // ready/held receipts and the trial's full envelope are still required.
                    e.LegacyReady &= r.ProjectedIdentity && r.NativeIdentity && r.GroundEnvelope;
                    var d=_entry.Observe(e,r.Inside && e.NativeInside,r.Box);
                    r.Ready=_entry.ReadySamples;
                    if (d==OrdinaryFootEntry.Decision.Miss) stop="ConditionalDepthMiss";
                    if (d==OrdinaryFootEntry.Decision.Ordinary)
                    {
                        if (FirstMarginLoss==0 && FirstExtra!=0) { ConditionalOrdinary=t.Local; stop="ConditionalOrdinary"; }
                        else stop=FirstMarginLoss!=0 ? "OrdinaryWithMarginLoss" : "NoExtraOrdinary";
                    }
                }
            }
            if (stop==null && (t.Active || !t.DescentShoe.Free)) stop=t.Active ? "Formal" : "Constrained";
            if (stop!=null) StopTrial(t.Local,stop);
            _lastTrial=r; _trialRows++;
            if (_trials.Count<DetailLimit) _trials.Add(r);
            else if (r.Local==FirstMarginLoss || r.Local==FirstStrong || r.Local==FirstProjectedRepair || r.Local==_firstHeld ||
                r.Local==_firstNativeSpread || r.Local==_firstTrialSpread || r.Local==_firstBuffered || stop!=null) _marks.Add(r);
        }

        private void StopTrial(int local,string why)
        { if (TrialEnd==null) { TrialEnd=why; _trialEndLocal=local; } _trialPending=false; }
        internal void Close(string reason)
        {
            if (!Open) return;
            if (_awaiting) CompletePair(0,float.NaN,false,reason);
            if (Seed!=0 && TrialEnd==null) StopTrial(_lastLocal,reason);
            Budget?.Close(reason); Vertical.Close();
            End=reason;
        }
    }
}
