using System;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One observer per paired formal release. PRE_N has no access to N+1. Only the
    // following submitted bilateral PRE can close its prediction or measure its movement.
    internal sealed partial class RightReleaseDescent
    {
        internal const float Low = -FootContactGeometryLimits.OrdinaryPenetrationMeters + LandingFootTraction.LandingMargin;
        internal const float Radius = StanceLoadAdmission.MaxAnchorMeters - LandingFootTraction.LandingMargin;

        internal readonly struct ShoeReading
        {
            internal readonly int LowerBody;
            internal readonly float LowestLeverY, LowerComY;
            internal readonly bool Free;
            internal ShoeReading(int lowerBody, float lowestLeverY, float lowerComY, bool free)
            { LowerBody=lowerBody; LowestLeverY=lowestLeverY; LowerComY=lowerComY; Free=free; }
            internal bool Known => LowerBody!=0 && float.IsFinite(LowestLeverY) && float.IsFinite(LowerComY);
        }

        internal enum Fit { Unavailable, Fits, HeightShortfall, LateralOutside, NoUpwardRoom }
        internal readonly struct VerticalRoom
        {
            internal readonly Fit Status;
            // Admissible upward translation at fixed shin, shoe orientation and horizontal gap.
            // A negative Upper is deliberately retained. A missing lateral section has no endpoints.
            internal readonly float Need, Lower, Upper, Shortfall;
            internal VerticalRoom(float actual, Vector3 footMinusLower, bool inside)
            {
                Need=Lower=Upper=Shortfall=float.NaN; Status=Fit.Unavailable;
                if (!inside || !float.IsFinite(actual) || !HipPointPairMobility.V(footMinusLower)) return;
                Need=MathF.Max(0f,Low-actual);
                double section=(double)Radius*Radius-(double)footMinusLower.x*footMinusLower.x-(double)footMinusLower.z*footMinusLower.z;
                if (section<0f) { Status=Fit.LateralOutside; return; }
                float half=(float)Math.Sqrt(section);
                Lower=MathF.Max(0f,-footMinusLower.y-half);
                Upper=-footMinusLower.y+half;
                Shortfall=MathF.Max(0f,Need-Upper);
                Status=Upper<0f ? Fit.NoUpwardRoom : Need>Upper ? Fit.HeightShortfall : Fit.Fits;
            }
        }

        internal enum Forecast { Closed, Outside, ContactOrConstrained, Unqualified, AlreadyDeep, MissingPrediction, Hold, Warn }
        internal static Forecast Predict(in Tick t, bool sourceNear, float actual, bool verifiedFree)
        {
            if (!t.Inside || !float.IsFinite(actual)) return Forecast.Outside;
            if (!verifiedFree || t.Active || t.Precontact) return Forecast.ContactOrConstrained;
            if (t.Miss) return Forecast.Closed;
            if (OrdinaryFootEntry.TooDeep(actual)) return Forecast.AlreadyDeep;
            if (!sourceNear || !t.Full || !t.QualifiedIdentity || t.Gait.Swing!=FootGaitEvidence.Trigger.None ||
                !(t.Phase==Phase.Stance || (t.Phase==Phase.Approach && t.Gait.Stance)) ||
                !(t.Step.Dt>0f && t.Step.Dt<=StanceLoadAdmission.MaxAgeSeconds) ||
                !(t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds))
                return Forecast.Unqualified;
            if (!t.RightPredictionKnown || !float.IsFinite(t.RightPredicted)) return Forecast.MissingPrediction;
            return t.RightPredicted<Low && t.RightPredicted<actual ? Forecast.Warn : Forecast.Hold;
        }

        private readonly struct Point
        {
            internal readonly int Local, Shared, Source, Epoch, Root, FootBody, Floor, Held;
            internal readonly ShoeReading Shoe;
            internal readonly Vector3 Center, Half, Gap;
            internal readonly float Dt, SourceDt, Age, Plane, LowerY, Box, Actual, Goal, Pred;
            internal readonly bool Inside, Near, Full, Qualified, Strong, Fresh, Precontact, Formal;
            internal readonly Phase Gait;
            internal readonly FootGroundIdentityReading Identity;
            internal readonly Trace.Reference Reference;
            internal readonly Forecast Forecast;
            internal readonly VerticalRoom Room;
            internal Point(in Tick t,bool near)
            {
                Local=t.Local; Shared=t.Step.Sequence; Source=t.Source.Clock.Sequence; Epoch=t.Step.Epoch;
                Root=t.Source.Root; FootBody=t.Body; Floor=t.Floor; Shoe=t.DescentShoe;
                Dt=t.Step.Dt; SourceDt=t.Source.Clock.Dt; Age=t.Age; Fresh=t.Fresh; Held=t.Held;
                Center=t.RightPose.Center; Half=t.RightPose.Half; Gap=t.Foot-t.Lower;
                Plane=t.RightFloorCenter.y+t.RightFloorHalf.y; LowerY=t.Lower.y; Box=t.BoxMin;
                Reference=Trace.ReadRightMinima(t,out _,out Goal,out Actual);
                Pred=t.RightPredictionKnown && float.IsFinite(t.RightPredicted) ? t.RightPredicted : float.NaN;
                Inside=t.Inside; Near=near; Full=t.Full; Qualified=t.QualifiedIdentity; Gait=t.Phase;
                Identity=t.RightIdentity; Precontact=t.Precontact; Formal=t.Active;
                Strong=t.Gait.Stance && t.Phase is Phase.Stance or Phase.Approach;
                Forecast=Predict(t,near,Actual,Shoe.Known && Shoe.Free);
                Room=new VerticalRoom(Actual,Gap,Inside);
            }
            internal bool ShapeKnown => HipPointPairMobility.V(Center) && HipPointPairMobility.V(Half) &&
                Half.x>0f && Half.y>0f && Half.z>0f;
        }

        internal enum PairScore { None, Confirmed, BufferOnly, WarningNoCross, MissedCross, Held, UnknownCross, UnqualifiedCross, Unscored, StartedDeep }
        internal static PairScore Score(Forecast before,float end)
        {
            bool below=OrdinaryFootEntry.TooDeep(end);
            if (before==Forecast.Warn)
                return below ? PairScore.Confirmed : end<Low ? PairScore.BufferOnly : PairScore.WarningNoCross;
            if (before==Forecast.Hold) return below ? PairScore.MissedCross : PairScore.Held;
            if (before==Forecast.AlreadyDeep) return PairScore.StartedDeep;
            if (!below) return PairScore.Unscored;
            return before==Forecast.MissingPrediction ? PairScore.UnknownCross : PairScore.UnqualifiedCross;
        }

        [Flags] private enum Mark { None=0, Release=1, FirstWarn=2, BeforeCross=4, FirstCross=8, BeforeShortfall=16,
            FirstShortfall=32, FirstLateralOutside=64, FirstStrong=128, NativeDecision=256, FreeEnd=512, FirstIdentityLoss=1024, FirstNoUpwardRoom=2048, FirstSpread=4096 }
        private enum FreeEnd { Open, OutsideFootprint, MissingBodyPose, LowerBodyChanged, ShoeBoxChanged, Precontact, Formal, Constrained, NativeDecision, Clock }
        private struct Row
        {
            internal Point At;
            internal Mark Marks;
            internal PairScore Score;
            internal bool Paired, FreeNext;
            internal int From, FromSource;
            internal Forecast FromForecast;
            internal float FromDt, FromPred, DLower, DGap, DLever, DPlane, DBox, Closure, DCom;
        }

        private Row _last;
        private Mark _seen;
        private FreeEnd _freeEnd;
        private int _freeEndLocal, _warnings, _paired, _closureFaults, _poseFaults, _nativeBoxFaults;
        private readonly int[] _scores=new int[(int)PairScore.StartedDeep+1];

        private FreeEnd GeometryEnd(in Point p)
        {
            if (!p.Inside) return FreeEnd.OutsideFootprint;
            if (!p.Shoe.Known || !p.ShapeKnown || p.Shoe.LowerBody==p.FootBody) return FreeEnd.MissingBodyPose;
            if (_last.At.Local==0) return FreeEnd.Open;
            var old=_last.At;
            if (p.Shoe.LowerBody!=old.Shoe.LowerBody) return FreeEnd.LowerBodyChanged;
            return (p.Center-old.Center).sqrMagnitude>1e-12f || (p.Half-old.Half).sqrMagnitude>1e-12f ?
                FreeEnd.ShoeBoxChanged : FreeEnd.Open;
        }

        private static FreeEnd NextOwner(in Point p,bool decision)
        {
            if (p.Precontact) return FreeEnd.Precontact;
            if (p.Formal) return FreeEnd.Formal;
            if (decision) return FreeEnd.NativeDecision;
            if (!p.Shoe.Free) return FreeEnd.Constrained;
            return p.Dt>0f && p.Dt<=StanceLoadAdmission.MaxAgeSeconds ? FreeEnd.Open : FreeEnd.Clock;
        }

        private void MarkFirst(bool test, Mark mark, ref Row row)
        {
            if (!test || (_seen&mark)!=0) return;
            _seen|=mark; row.Marks|=mark;
        }

        internal void Observe(in Tick t,bool sourceNear)
        {
            var p=new Point(t,sourceNear);
            var row=new Row { At=p };
            bool decision=t.Active ? t.Ordinary || t.Recovery : t.Miss;
            if (_last.At.Local==0) row.Marks|=Mark.Release;
            MarkFirst(p.Strong,Mark.FirstStrong,ref row);
            if (decision) row.Marks|=Mark.NativeDecision;
            if (_freeEnd==FreeEnd.Open)
            {
                // The enclosing interval has already verified consecutive shared/local solves,
                // clock, foot body, root, selected support and horizontal plane at both ends.
                var stop=GeometryEnd(p);
                if (stop==FreeEnd.Open)
                {
                    if (MathF.Abs(p.Box-(p.LowerY+p.Gap.y+p.Shoe.LowestLeverY-p.Plane))>FootBoxGeometry.SupportPlaneToleranceMeters) _poseFaults++;
                    if (MathF.Abs(p.Actual-p.Box)>FootBoxGeometry.SupportPlaneToleranceMeters) _nativeBoxFaults++;
                    if (_last.At.Local!=0) Join(ref row);
                    MarkFirst(p.Room.Need>0f && p.Room.Status is Fit.HeightShortfall or Fit.NoUpwardRoom,Mark.FirstShortfall,ref row);
                    MarkFirst(p.Room.Status==Fit.NoUpwardRoom,Mark.FirstNoUpwardRoom,ref row);
                    MarkFirst(p.Room.Status==Fit.LateralOutside,Mark.FirstLateralOutside,ref row);
                    MarkFirst(_last.At.Local!=0 && _last.At.Qualified && !p.Qualified,Mark.FirstIdentityLoss,ref row);
                    MarkFirst(p.Identity.Observed && (p.Identity.Reasons&FootGroundIdentityReading.Reject.Spread)!=0,Mark.FirstSpread,ref row);
                    if ((row.Marks&Mark.FirstShortfall)!=0 && row.Paired) _last.Marks|=Mark.BeforeShortfall;
                    stop=NextOwner(p,decision);
                    row.FreeNext=stop==FreeEnd.Open;
                    if (row.FreeNext && p.Forecast==Forecast.Warn)
                    { _warnings++; MarkFirst(true,Mark.FirstWarn,ref row); }
                }
                if (stop!=FreeEnd.Open)
                { _freeEnd=stop; _freeEndLocal=p.Local; row.Marks|=Mark.FreeEnd; }
            }
            SavePrevious();
            _last=row;
        }

        private void Join(ref Row row)
        {
            var before=_last.At; var p=row.At;
            row.Paired=true; row.From=before.Local; row.FromSource=before.Source;
            row.FromForecast=before.Forecast; row.FromPred=before.Pred; row.FromDt=before.Dt;
            row.DLower=p.LowerY-before.LowerY;
            row.DGap=p.Gap.y-before.Gap.y;
            // Independent read of the world-Y support lever, from the measured box rotation
            // at each ankle. The lowest material corner may switch between the two PREs.
            row.DLever=p.Shoe.LowestLeverY-before.Shoe.LowestLeverY;
            row.DPlane=p.Plane-before.Plane; row.DCom=p.Shoe.LowerComY-before.Shoe.LowerComY;
            row.DBox=p.Box-before.Box;
            row.Closure=row.DBox-(row.DLower+row.DGap+row.DLever-row.DPlane);
            if (MathF.Abs(row.Closure)>FootBoxGeometry.SupportPlaneToleranceMeters) _closureFaults++;
            row.Score=Score(before.Forecast,p.Actual); _scores[(int)row.Score]++; _paired++;
            bool crossed=!OrdinaryFootEntry.TooDeep(before.Actual) && OrdinaryFootEntry.TooDeep(p.Actual);
            MarkFirst(crossed,Mark.FirstCross,ref row);
            if ((row.Marks&Mark.FirstCross)!=0) _last.Marks|=Mark.BeforeCross;
        }
    }
}
