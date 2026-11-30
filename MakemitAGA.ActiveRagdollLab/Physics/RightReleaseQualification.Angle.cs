using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Forecast = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseQualification
    {
        // Selected at PRE_N, independently of the position rule. An unqualified
        // five-point spread remains visible but can never authorize contact.
        internal static bool AngleRule(in Tick t,float actual,float goal)
        {
            float matched=goal+(t.Foot.y-t.Lower.y);
            return t.DescentShoe.Known && t.DescentShoe.Free && !t.Precontact && !t.Active && t.Full &&
                t.Gait.Swing==FootGaitEvidence.Trigger.None && (t.Phase==Phase.Stance || (t.Phase==Phase.Approach && t.Gait.Stance)) &&
                (actual<RightReleaseDescent.Low || (t.RightPredictionKnown && t.RightPredicted<RightReleaseDescent.Low)) &&
                matched>=RightReleaseDescent.Low && matched-actual>=LandingFootTraction.LandingMargin;
        }
        internal struct AngleReading
        {
            internal bool Captured;
            internal Forecast.Status State;
            internal Forecast.Reject Rejected;
            internal byte Tried, Level;
            internal float Issued, Trial, GoalAtFoot, GoalAtCom, ExtraGap, Gain, Torque, RelativeA, DeltaTorque, DeltaRelativeA;
            internal static AngleReading From(in Forecast.Result r,float torque,float relative) => new AngleReading {
                Captured=true,State=r.State,Rejected=r.Rejected,Tried=r.Tried,Level=r.Level,
                Issued=r.Predicted ? r.Box : float.NaN, GoalAtFoot=r.Predicted ? r.GoalAtFoot : float.NaN,
                GoalAtCom=r.Predicted ? r.GoalAtCom : float.NaN, Trial=r.State==Forecast.Status.Favorable ? r.TrialBox : float.NaN,
                ExtraGap=r.State==Forecast.Status.Favorable ? r.ExtraGapBound : float.NaN,Gain=r.BestSafeGain,
                Torque=torque,RelativeA=relative,DeltaTorque=r.State==Forecast.Status.Favorable ? r.DeltaTorque.magnitude : float.NaN,
                DeltaRelativeA=r.State==Forecast.Status.Favorable ? r.RelativeIncrement : float.NaN };
        }
        private struct AngleRow
        {
            internal int Local, Next;
            internal bool Qualified;
            internal float Actual, Matched, CurrentGap, NextActual, ModelError, Conditional, GapBound;
            internal AngleReading Read;
            internal string Closure;
        }
        private readonly List<AngleRow> _angles=new List<AngleRow>();
        private AngleRow _pendingAngle, _lastAngle, _bestAngle;
        private bool _anglePending, _angleOpen=true;
        private int _angleCount,_angleMeasured,_angleFavorable,_angleBuffered,_angleBufferedClose,_angleMissing;
        private readonly int[] _angleStates=new int[(int)Forecast.Status.Favorable+1];

        private void ObserveAngle(in Tick t,bool near,bool allowIssue,float actual,float goal)
        {
            if (_anglePending)
            {
                var a=_pendingAngle;
                a.Next=t.Local; a.NextActual=actual;
                if (float.IsFinite(a.Read.Issued)) a.ModelError=actual-a.Read.Issued;
                if (a.Read.State==Forecast.Status.Favorable)
                {
                    a.Conditional=actual+(a.Read.Trial-a.Read.Issued);
                    a.GapBound=(t.Foot-t.Lower).magnitude+a.Read.ExtraGap;
                    if (a.Conditional>=RightReleaseDescent.Low && a.Conditional<=FootContactGeometryLimits.RecoveryMaxGapMeters &&
                        a.GapBound<=RightReleaseDescent.Radius)
                    {
                        _angleBuffered++;
                        if (MathF.Abs(a.ModelError)<=LandingFootTraction.LandingMargin) _angleBufferedClose++;
                    }
                }
                a.Closure=t.Precontact ? "NextPreAtPrecontact" : t.Active ? "NextPreAtFormal" : "AdjacentPre";
                _angleMeasured++; StoreAngle(a);
            }
            if (!near || !allowIssue || !AngleRule(t,actual,goal)) return;
            var read=t.ReleaseAngle;
            var row=new AngleRow { Local=t.Local,Qualified=t.QualifiedIdentity,Actual=actual,Matched=goal+(t.Foot.y-t.Lower.y),
                CurrentGap=(t.Foot-t.Lower).magnitude,Read=read,NextActual=float.NaN,ModelError=float.NaN,Conditional=float.NaN,GapBound=float.NaN };
            _angleCount++;
            if (!read.Captured)
            { _angleMissing++; row.Closure="NoIssuedMotion"; StoreAngle(row); return; }
            _angleStates[(int)read.State]++;
            if (read.State==Forecast.Status.Favorable) _angleFavorable++;
            _pendingAngle=row; _anglePending=true;
        }
        private void CutAngle(string reason)
        {
            if (!_anglePending) return;
            var row=_pendingAngle; row.Closure=reason; StoreAngle(row);
        }
        private void StoreAngle(in AngleRow row)
        {
            _anglePending=false;
            if (_angles.Count<DetailLimit) _angles.Add(row);
            _lastAngle=row;
            if (row.Read.Captured && row.Read.State==Forecast.Status.Favorable &&
                (_bestAngle.Local==0 || row.Read.Trial-row.Read.Issued>_bestAngle.Read.Trial-_bestAngle.Read.Issued)) _bestAngle=row;
        }

        private void AppendAngles(StringBuilder b,int origin)
        {
            b.Append("\nRIGHT_RELEASE_QUALIFICATION_TORQUE_V042210/origin=").Append(origin)
                .Append("/opportunities-captured-missing-nextPre-favorable-buffered=").Append(_angleCount).Append('|').Append(_angleCount-_angleMissing)
                .Append('|').Append(_angleMissing).Append('|').Append(_angleMeasured).Append('|').Append(_angleFavorable).Append('|').Append(_angleBuffered)
                .Append("/states=");
            for (int i=0;i<_angleStates.Length;i++) if (_angleStates[i]>0) b.Append((Forecast.Status)i).Append('=').Append(_angleStates[i]).Append(',');
            b.Append("/bufferedAlsoWithinBaselineError025mm=").Append(_angleBufferedClose);
            b.Append("/authority=ONE_SOLVE_FOOT_AND_OPPOSITE_SHIN_CONDITIONED_ON_NATIVE");
            foreach (var a in _angles) AppendAngle(b,origin,a);
            if (_angles.Count>0 && _lastAngle.Local>_angles[_angles.Count-1].Local) AppendAngle(b,origin,_lastAngle);
            if (_bestAngle.Local!=0 && _angles.Count>0 && _bestAngle.Local>_angles[_angles.Count-1].Local && _bestAngle.Local!=_lastAngle.Local)
                AppendAngle(b,origin,_bestAngle);
        }
        private static void AppendAngle(StringBuilder b,int origin,in AngleRow a)
        {
            var r=a.Read;
            b.Append("\nRIGHT_RELEASE_QUALIFICATION_TORQUE_STEP_V042210/origin-pre-next=").Append(origin).Append('|').Append(a.Local).Append('|').Append(a.Next)
                .Append("/qualified=").Append(a.Qualified).Append("/actual-matchedMm=").Append(Mm(a.Actual)).Append('|').Append(Mm(a.Matched))
                .Append("/budget=").Append(r.Captured ? r.State.ToString() : "MissingRead")
                .Append("/tried-level-reject=").Append(r.Tried).Append('|').Append(r.Level).Append('|').Append(r.Rejected)
                .Append("/issuedTorqueNm-relativeA-deltaNm-deltaRelativeA=").Append(N(r.Captured?r.Torque:float.NaN)).Append('|')
                .Append(N(r.Captured?r.RelativeA:float.NaN)).Append('|').Append(N(r.Captured?r.DeltaTorque:float.NaN)).Append('|').Append(N(r.Captured?r.DeltaRelativeA:float.NaN))
                .Append("/issued-trial-bestSafeGainMm=").Append(Mm(r.Captured?r.Issued:float.NaN)).Append('|').Append(Mm(r.Captured?r.Trial:float.NaN)).Append('|').Append(Mm(r.Tried>0?r.Gain:float.NaN))
                .Append("/currentGap-predictedGoalAtFoot-goalAtCom-extraGapBoundMm=").Append(Mm(a.CurrentGap)).Append('|').Append(Mm(r.Captured?r.GoalAtFoot:float.NaN))
                .Append('|').Append(Mm(r.Captured?r.GoalAtCom:float.NaN)).Append('|').Append(Mm(r.Captured?r.ExtraGap:float.NaN))
                .Append("/nextNative-modelError-conditional-gapBoundMm=").Append(Mm(a.NextActual)).Append('|').Append(Mm(a.ModelError)).Append('|').Append(Mm(a.Conditional))
                .Append('|').Append(Mm(a.GapBound)).Append("/closure=").Append(a.Closure);
        }
    }
}
