using System;
using System.Collections.Generic;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The shoe displacement is relative to the real trajectory. PRE_N sees only the
    // result of solve N-1. Ownership of solve N is checked before issuing anything.
    internal sealed partial class RightReleaseQualification
    {
        internal const int MaxOffsetSolves = 4;
        private const int DetailLimit = 16;
        private struct Row
        {
            internal int Local, Shared, Source, Ready;
            internal float Native, Sole, Gap, NativeGap, Offset, DeltaA;
            internal bool Strong, Receipt, Held, Confirmed, Miss;
        }

        private readonly List<Row> _rows = new List<Row>();
        private Row _latest;
        private readonly List<Row> _landmarks = new List<Row>();
        private int _rowCount, _clock, _shared, _epoch, _foot, _root, _floor, _lower, _sourceContinuity;
        private Vector3 _center, _half;
        private RightReleaseHeightReplay.State _body;
        private OrdinaryFootEntry.Trail _entry;
        private bool _returned;
        internal int FirstIssue, Attempt, OffsetSolves, ReturnSolves, FirstMiss, FirstHeld, Eligible, FirstMarginLoss, EndLocal;
        internal int Warnings, RuleMatches, MissingPredictions, MissingStartEvidence;
        internal float MinSole=float.NaN, MaxGap=float.NaN;
        internal string End;
        internal int LastObserved => _clock;
        internal bool Running => FirstIssue!=0 && End==null;
        internal bool WantsSample => End==null || _angleOpen || _anglePending;
        internal bool WantsAngle => _angleOpen;
        internal bool WantsTail => Running || _anglePending;

        internal static bool PositionRule(in Tick t, RightReleaseDescent.Forecast forecast, float actual, float goal)
        {
            if (forecast!=RightReleaseDescent.Forecast.Warn) return false;
            var gap=t.Foot-t.Lower;
            if (t.Gait.Stance || !float.IsFinite(goal) || goal>=0f || !(goal+gap.y<RightReleaseDescent.Low) ||
                !(gap.magnitude<=RightReleaseDescent.Radius)) return false;
            return new RightReleaseDescent.VerticalRoom(actual,gap,t.Inside).Upper>0f;
        }

        private string FrameIssue(in Tick t,float actual)
        {
            var shape=t.RightPose;
            if (_clock!=0 && (t.Local!=_clock+1 || t.Step.Sequence!=_shared+1 || t.Step.Epoch!=_epoch ||
                t.Body!=_foot || t.Floor!=_floor || t.Source.Root!=_root || t.Source.Continuity!=_sourceContinuity))
                return "Discontinuity";
            if (!t.Step.Valid || !(t.Step.Dt>0f && t.Step.Dt<=StanceLoadAdmission.MaxAgeSeconds) ||
                !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds)) return "Clock";
            if (!t.DescentShoe.Known || t.DescentShoe.LowerBody==t.Body ||
                !HipPointPairMobility.V(shape.Center) || !HipPointPairMobility.V(shape.Half) ||
                !(shape.Half.x>0f && shape.Half.y>0f && shape.Half.z>0f)) return "MissingShoe";
            if (_clock!=0 && (t.DescentShoe.LowerBody!=_lower || (_center-shape.Center).sqrMagnitude>1e-12f ||
                (_half-shape.Half).sqrMagnitude>1e-12f)) return "ShoeChanged";
            float projected=t.Foot.y+t.DescentShoe.LowestLeverY-(t.RightFloorCenter.y+t.RightFloorHalf.y);
            if (!t.Inside || !float.IsFinite(t.BoxMin) || !float.IsFinite(actual) || !float.IsFinite(projected) || !HipPointPairMobility.V(t.Foot-t.Lower) ||
                MathF.Abs(projected-t.BoxMin)>FootBoxGeometry.SupportPlaneToleranceMeters ||
                MathF.Abs(actual-t.BoxMin)>FootBoxGeometry.SupportPlaneToleranceMeters) return "MissingOrInconsistentGeometry";
            return null;
        }

        // allowStart is the original formal-release interval. Beyond its first native
        // decision/horizon we can only close an issued forecast or continue an armed trial.
        internal void Observe(in Tick t,bool near,bool allowStart)
        {
            var reference=Trace.ReadRightMinima(t,out _,out float goal,out float actual);
            string issue=FrameIssue(t,actual);
            if (issue!=null) { Close(t.Local,issue); return; }
            _clock=t.Local; _shared=t.Step.Sequence; _epoch=t.Step.Epoch; _foot=t.Body; _root=t.Source.Root;
            _floor=t.Floor; _lower=t.DescentShoe.LowerBody; _sourceContinuity=t.Source.Continuity;
            _center=t.RightPose.Center; _half=t.RightPose.Half;
            _angleOpen &= allowStart && near && !t.Active && !t.Precontact && t.DescentShoe.Free;
            ObserveAngle(t,near,_angleOpen,actual,goal);
            if (End!=null) return;
            if (t.Miss && FirstMiss==0) FirstMiss=t.Local;
            bool strong=t.Gait.Stance && t.Phase is Phase.Stance or Phase.Approach;
            var gap=t.Foot-t.Lower;
            var row=new Row { Local=t.Local,Shared=_shared,Source=t.Source.Clock.Sequence,Native=actual,NativeGap=gap.magnitude,
                Sole=actual+_body.Height,Gap=(gap+Vector3.up*_body.Height).magnitude,Offset=float.NaN,DeltaA=float.NaN,
                Strong=strong,Miss=t.Miss,Receipt=t.Entry.Local==t.Local && t.Entry.Floor==t.Floor && float.IsFinite(t.Entry.NativeSole) &&
                    MathF.Abs(t.Entry.NativeSole-actual)<=FootBoxGeometry.SupportPlaneToleranceMeters,
                Held=t.Entry.IdentityHeld,Confirmed=t.Entry.Confirmed };
            var forecast=allowStart ? RightReleaseDescent.Predict(t,near,actual,t.DescentShoe.Free) : RightReleaseDescent.Forecast.Closed;
            bool match=false;
            if (forecast==RightReleaseDescent.Forecast.MissingPrediction) MissingPredictions++;
            else if (forecast==RightReleaseDescent.Forecast.Warn)
            {
                Warnings++;
                if (reference==Trace.Reference.Unavailable) MissingStartEvidence++;
                match=PositionRule(t,forecast,actual,goal);
                if (match) RuleMatches++;
            }
            if (!Running)
            {
                if (t.Active || t.Precontact || !t.DescentShoe.Free)
                { StopPosition(t.Local,t.Precontact ? "Precontact" : t.Active ? "Formal" : "Constrained"); return; }
                if (!near) { StopPosition(t.Local,"SourceCoverageOrExcursion"); return; }
                if (!allowStart) { StopPosition(t.Local,"NativeWindowEnded"); return; }
                if (!match) return;
                Attempt=t.Local;
            }
            else
            {
                MinSole=float.IsNaN(MinSole) ? row.Sole : MathF.Min(MinSole,row.Sole);
                MaxGap=float.IsNaN(MaxGap) ? row.Gap : MathF.Max(MaxGap,row.Gap);
                if (FirstMarginLoss==0 && (row.Sole<RightReleaseDescent.Low || row.Gap>RightReleaseDescent.Radius)) FirstMarginLoss=t.Local;
            }

            string stop=CheckEndpoint(t,near,ref row);
            if (stop==null) stop=Issue(t,reference,goal,ref row);
            _rowCount++; _latest=row;
            if (_rows.Count<DetailLimit) _rows.Add(row);
            else if (t.Local==FirstMiss || t.Local==_entry.StrongStart || t.Local==FirstHeld || t.Local==FirstMarginLoss) _landmarks.Add(row);
            if (stop!=null) StopPosition(t.Local,stop);
        }

        private string CheckEndpoint(in Tick t,bool near,ref Row row)
        {
            if (row.Gap>=FootContactGeometryLimits.AnchorValidityMeters || row.NativeGap>=FootContactGeometryLimits.AnchorValidityMeters)
                return "HardAnkleGap";
            if (t.Precontact) return "Precontact";
            if (!near) return "SourceCoverageOrExcursion";
            if (t.Gait.Swing!=FootGaitEvidence.Trigger.None || (t.Phase!=Phase.Stance && !(row.Strong && t.Phase==Phase.Approach)) ||
                (_returned && !row.Strong)) return "GaitExit";
            if (!t.Full || !t.QualifiedIdentity) return "FloorIdentityLost";
            if (!row.Strong) return null;

            _returned=true;
            if (!row.Receipt) return t.Active ? "Formal" : "MissingEntryReceipt";
            if (t.Entry.IdentityHeld && FirstHeld==0) FirstHeld=t.Local;
            var decision=_entry.Observe(t.Entry,t.Inside && t.Entry.NativeInside,row.Sole);
            row.Ready=_entry.ReadySamples;
            if (decision==OrdinaryFootEntry.Decision.Miss) return "CandidateDepthMiss";
            if (decision!=OrdinaryFootEntry.Decision.Ordinary) return null;
            if (FirstMarginLoss!=0) return "OrdinaryWithMarginLoss";
            Eligible=t.Local;
            return "ConditionalOrdinary";
        }

        private string Issue(in Tick t,Trace.Reference reference,float goal,ref Row row)
        {
            if (t.Active || !t.DescentShoe.Free) return t.Active ? "Formal" : "Constrained";
            // At most four consecutive issue slots. An early strong receipt releases
            // the offset immediately. The ordinary PD still responds to the accumulated
            // displacement and velocity thereafter, including after a native depth miss.
            bool offset=!_returned && (FirstIssue==0 || t.Local-FirstIssue<MaxOffsetSolves);
            if (offset && reference==Trace.Reference.Unavailable) return "MissingReference";
            row.Offset=offset ? MathF.Max(0f,-goal) : 0f;
            string issue=RightReleaseHeightReplay.Advance(t.ReleasedShoeCommand,t.Local,t.Step.Dt,row.Offset,0f,ref _body,out row.DeltaA);
            if (issue!=null) return issue;
            if (FirstIssue==0) FirstIssue=t.Local;
            if (row.Offset>0f) OffsetSolves++; else ReturnSolves++;
            return null;
        }

        private void StopPosition(int local,string reason)
        { if (End==null) { End=reason; EndLocal=local; } }

        internal void EndNative(int local,string reason)
        { _angleOpen=false; if (!Running) StopPosition(local,reason); }

        internal void Close(int local,string reason)
        {
            StopPosition(local,reason);
            _angleOpen=false; CutAngle(reason);
        }
    }
}
