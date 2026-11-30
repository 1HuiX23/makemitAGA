using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // All three lanes translate the selected right ankle target along the normal to the horizontal Main box.
    // Lower motion, shoe rotation and all other forces are conditioned on their observed trajectory.
    // A PRE only issues an offset for the interval that follows it. It cannot improve its own geometry.
    internal sealed partial class RightReleaseHeightReplay
    {
        internal enum Policy { Position, HalfVelocity, PositionAndVelocity }
        private const int DetailLimit = 32;

        internal struct State
        {
            internal float Height, Velocity;
        }

        internal static string Advance(in LandingFootTraction.Input command, int local, float dt, float target,
            float targetSpeed, ref State state, out float deltaA)
        {
            deltaA = float.NaN;
            var terms=RightCallbackAnkle.Read(command.Tether,local,command.Applied.y,1f);
            if (!terms.Known || terms.Other!=0f || !command.Valid || !float.IsFinite(command.Tether.Raw.sqrMagnitude))
                return "MissingCommand";
            if (command.Tether.Raw.magnitude>command.Cap || !RightThighTracking.Same(command.Tether.Raw,command.Applied)) return "NativeClamp";
            if (!(dt > 0f && dt <= StanceLoadAdmission.MaxAgeSeconds) || !float.IsFinite(target) ||
                !float.IsFinite(targetSpeed)) return "InvalidInput";
            var net = command.Tether.Raw;
            net.y += command.Tether.Kp * (target - state.Height) + command.Tether.Kd * (targetSpeed - state.Velocity);
            // Keep the issued X/Z exactly. The real law clamps a three-axis vector. A lane
            // that would reach that clamp cannot assume that the lateral motion stays native.
            if (!float.IsFinite(net.sqrMagnitude) || net.magnitude > command.Cap) return "ThreeAxisBudget";
            float response = MathF.Max(0f,1f-command.Drag*dt);
            float a = net.y-command.Applied.y;
            float v = (state.Velocity+a*dt)*response;
            float y = state.Height+dt*v;
            if (!float.IsFinite(y) || !float.IsFinite(v)) return "InvalidInput";
            deltaA=a; state.Height=y; state.Velocity=v;
            return null;
        }

        internal sealed class Lane
        {
            private readonly Policy _policy;
            internal State Body;
            internal string Cut;
            internal int FirstCommand, Commands, FirstBelow, NewGapOver5, FirstNewGap, CutLocal;
            internal float PeakAlteredGap=float.NaN, MinAfterCommand=float.NaN;
            internal int FirstMarginLoss, LastCommand, EndpointsAfterCommand;
            internal float Min = float.NaN, StrongMin = float.NaN, StrongGap = float.NaN;
            internal float EventMin = float.NaN, EventGap = float.NaN;

            internal Lane(Policy policy) { _policy=policy; }

            internal bool Endpoint(float native,Vector3 gap,int local,bool firstStrong,bool decision, out float h,out float distance)
            {
                h=distance=float.NaN;
                if (Cut!=null) return false;
                h=native+Body.Height;
                distance=(gap+Vector3.up*Body.Height).magnitude;
                if (!float.IsFinite(h) || !float.IsFinite(distance)) { Stop(local,"MissingGeometry"); return false; }
                if (distance>=FootContactGeometryLimits.AnchorValidityMeters)
                { Stop(local,"HardAnkleGap"); return false; }
                Min=float.IsNaN(Min) ? h : MathF.Min(Min,h);
                if (FirstBelow==0 && OrdinaryFootEntry.TooDeep(h)) FirstBelow=local;
                if (FirstCommand!=0)
                {
                    EndpointsAfterCommand++;
                    PeakAlteredGap=float.IsNaN(PeakAlteredGap) ? distance : MathF.Max(PeakAlteredGap,distance);
                    MinAfterCommand=float.IsNaN(MinAfterCommand) ? h : MathF.Min(MinAfterCommand,h);
                    if (FirstMarginLoss==0 && (h < -FootContactGeometryLimits.OrdinaryPenetrationMeters+LandingFootTraction.LandingMargin ||
                        distance > StanceLoadAdmission.MaxAnchorMeters-LandingFootTraction.LandingMargin)) FirstMarginLoss=local;
                }
                if (gap.magnitude<=StanceLoadAdmission.MaxAnchorMeters && distance>StanceLoadAdmission.MaxAnchorMeters)
                { if (NewGapOver5++==0) FirstNewGap=local; }
                if (firstStrong) { StrongMin=h; StrongGap=distance; }
                if (decision) { EventMin=h; EventGap=distance; }
                return true;
            }

            internal float Issue(in LandingFootTraction.Input command,int local,float dt,float shift,float speed)
            {
                if (Cut!=null) return float.NaN;
                if (FirstCommand==0 && shift==0f) return 0f;
                float selectedSpeed=_policy switch { Policy.Position => 0f, Policy.HalfVelocity => .5f*speed, _ => speed };
                var failure=Advance(command,local,dt,shift,selectedSpeed,ref Body,out var delta);
                if (failure!=null) { Stop(local,failure); return float.NaN; }
                if (FirstCommand==0) FirstCommand=local;
                LastCommand=local; Commands++;
                return delta;
            }

            internal void Stop(int local,string reason)
            { if (Cut==null) { CutLocal=local; Cut=reason; } }

            internal void Append(StringBuilder b,int origin,int strong,string end)
            {
                b.Append("\nRIGHT_RELEASE_HEIGHT_WINDOW_V042180/origin-policy=").Append(origin).Append('|').Append(_policy)
                    .Append("/end-cut-cutLocal=").Append(end).Append('|').Append(Cut??"None").Append('|').Append(CutLocal)
                    .Append("/firstCommand-solves-firstBelow-newGapOver5=").Append(FirstCommand).Append('|').Append(Commands)
                    .Append('|').Append(FirstBelow).Append('|').Append(NewGapOver5)
                    .Append("/min-firstStrong-strongMin-gapMm=").Append(Mm(Min)).Append('|').Append(strong).Append('|')
                    .Append(Mm(StrongMin)).Append('|').Append(Mm(StrongGap))
                    .Append("/decisionMin-gapMm=").Append(Mm(EventMin)).Append('|').Append(Mm(EventGap))
                    .Append("/firstNewGap-peakAfterCommandMm=").Append(FirstNewGap).Append('|').Append(Mm(PeakAlteredGap))
                    .Append("/minAfterCommandMm-firstMarginLoss=").Append(Mm(MinAfterCommand)).Append('|').Append(FirstMarginLoss);
            }
        }

        private struct Row
        {
            internal int Local, Shared, Source;
            internal float Dt, Goal, Actual, NativeGap, Shift, Speed, PosMin, PosGap, HalfMin, HalfGap, BothMin, BothGap;
            internal float PosDelta, HalfDelta, BothDelta;
            internal Vector3 GapVector;
            internal BilateralFootTransitionTrace.Reference Reference;
            internal bool Strong, HalfRead;
            internal LandingFootTraction.Input Command;
        }

        internal readonly Lane Position=new Lane(Policy.Position), Half=new Lane(Policy.HalfVelocity), Both=new Lane(Policy.PositionAndVelocity);
        private readonly List<Row> _rows=new List<Row>();
        private int _omitted, _last, _firstStrong, _firstPrecontact;
        private bool _aboveSeen, _returned, _closed;
        private float _previousShift, _previousDt;
        internal bool Active => !_closed && (Position.Cut==null || Half.Cut==null || Both.Cut==null);

        internal void Observe(in Tick t,bool sourceNear)
        {
            if (_closed) return;
            bool strong=t.Gait.Stance && t.Phase is Phase.Stance or Phase.Approach;
            bool first=strong && _firstStrong==0;
            bool decision=t.Active ? t.Ordinary || t.Recovery : t.Miss;
            var marks=Mark.None;
            if (first) { _firstStrong=t.Local; marks|=Mark.FirstStrong; }
            if (t.Precontact && _firstPrecontact==0) { _firstPrecontact=t.Local; marks|=Mark.Precontact; }
            if (decision) marks|=Mark.NativeDecision;
            if (!Active && marks==Mark.None) return;

            var reference=BilateralFootTransitionTrace.ReadRightMinima(t,out float raw,out float goal,out float actual);
            var gap=t.Foot-t.Lower;
            var row=new Row { Local=t.Local,Shared=t.Step.Sequence,Source=t.Source.Clock.Sequence,Dt=t.Step.Dt,
                Goal=goal,Actual=actual,NativeGap=gap.magnitude,GapVector=gap,Strong=strong,Reference=reference,
                PosMin=float.NaN,PosGap=float.NaN,HalfMin=float.NaN,HalfGap=float.NaN,BothMin=float.NaN,BothGap=float.NaN,
                PosDelta=float.NaN,HalfDelta=float.NaN,BothDelta=float.NaN,Command=t.QualificationOnlyCommand ? default : t.ReleasedShoeCommand };
            int previousHalf=Half.LastCommand;
            bool activeAtStart=Active;
            bool clock=(_last==0 || t.Local==_last+1) && t.Step.Valid && t.Source.Clock.Valid &&
                t.Step.Dt>0f && t.Step.Dt<=StanceLoadAdmission.MaxAgeSeconds && t.Age>=0f && t.Age<=StanceLoadAdmission.MaxAgeSeconds;
            if (activeAtStart)
            {
                // PRE_N sees the endpoint from N-1. The current weak-entry identity, target
                // and selected native policy are independent of that closed unloaded solve.
                if (!clock) Stop(t.Local,"Clock");
                else if (!t.Inside || !float.IsFinite(actual) || !float.IsFinite(row.NativeGap)) Stop(t.Local,"MissingFloorGeometry");
                else if (row.NativeGap>=FootContactGeometryLimits.AnchorValidityMeters) Stop(t.Local,"HardAnkleGap");
                else
                {
                    Position.Endpoint(actual,gap,t.Local,first,decision,out row.PosMin,out row.PosGap);
                    row.HalfRead=Half.Endpoint(actual,gap,t.Local,first,decision,out row.HalfMin,out row.HalfGap);
                    Both.Endpoint(actual,gap,t.Local,first,decision,out row.BothMin,out row.BothGap);
                    if (!decision)
                    {
                        if (t.Precontact || t.Active) Stop(t.Local,t.Precontact ? "Precontact" : "FormalWithoutDecision");
                        else if (Active) Continue(t,sourceNear,strong,ref row);
                    }
                }
                if (Position.CutLocal==t.Local || Half.CutLocal==t.Local || Both.CutLocal==t.Local) marks|=Mark.LaneCut;
                if (_rows.Count<DetailLimit) _rows.Add(row);
                else { _rows[DetailLimit-1]=row; _omitted++; }
                _last=t.Local; _previousShift=row.Shift; _previousDt=t.Step.Dt;
            }
            if (marks!=Mark.None)
                _boundaries.Add(new Boundary(marks,t,row,raw,sourceNear,activeAtStart,previousHalf,Half.Cut,Half.CutLocal));
            // A precontact owns the following solve. Its later native decision may still
            // be recorded even though every shadow path ended before that contact.
            if (decision || t.Active) _closed=true;
        }

        private void Continue(in Tick t,bool sourceNear,bool strong,ref Row row)
        {
            if (!sourceNear) { Stop(t.Local,"SourceCoverageOrExcursion"); return; }
            if (t.Phase!=Phase.Stance && !(strong && t.Phase==Phase.Approach)) { Stop(t.Local,"LeftStance"); return; }
            if (t.Gait.Swing!=FootGaitEvidence.Trigger.None) { Stop(t.Local,"SwingEvidence"); return; }
            if (_returned && !strong) { Stop(t.Local,"LeftStrongBeforeDecision"); return; }
            _returned|=strong;
            // Positive target offsets require the complete weak-stance receipt. After strong
            // stance, subtracting the native control law only requires its actual free command:
            // both target offsets are zero. Keep the same footprint and selected five probes.
            if (!t.Full || (!_returned && (!t.QualifiedIdentity || row.Reference==BilateralFootTransitionTrace.Reference.Unavailable ||
                !float.IsFinite(row.Goal)))) { Stop(t.Local,"MissingFloorGeometry"); return; }
            row.Shift=_returned ? 0f : MathF.Max(0f,-row.Goal);
            if (row.Goal>=0f) _aboveSeen=true;
            if (row.Shift>0f && !_aboveSeen) { Stop(t.Local,"BelowAtOrigin"); return; }
            if (row.Shift>0f && _previousShift==0f && Position.FirstCommand==0 && Half.FirstCommand==0 && Both.FirstCommand==0 &&
                (OrdinaryFootEntry.TooDeep(row.Actual) || row.Actual>FootContactGeometryLimits.RecoveryMaxGapMeters ||
                row.NativeGap>StanceLoadAdmission.MaxAnchorMeters)) { Stop(t.Local,"StartGeometry"); return; }
            if (!_returned && _last!=0) row.Speed=(row.Shift-_previousShift)/_previousDt;
            row.PosDelta=Position.Issue(row.Command,t.Local,t.Step.Dt,row.Shift,row.Speed);
            row.HalfDelta=Half.Issue(row.Command,t.Local,t.Step.Dt,row.Shift,row.Speed);
            row.BothDelta=Both.Issue(row.Command,t.Local,t.Step.Dt,row.Shift,row.Speed);
        }

        private void Stop(int local,string reason)
        { Position.Stop(local,reason); Half.Stop(local,reason); Both.Stop(local,reason); }
        private static string N(float x) => RightFormalLoadAudit.Number(x);
        private static string Mm(float x) => RightFormalLoadAudit.Number(1000d*x);

        private string HalfCoverage()
        {
            if (Half.FirstCommand==0)
            {
                if (float.IsFinite(Half.EventMin)) return "NativeUnchangedAtDecision";
                return Half.Cut=="Precontact" ? "UnchangedToPrecontact" : "NoCommandInPrefix";
            }
            if (float.IsFinite(Half.EventMin)) return "ConditionedToNativeDecision";
            return float.IsFinite(Half.StrongMin) ? "ConditionedToFirstStrong" : "ConditionedPrefixOnly";
        }

        internal void Append(StringBuilder b,int origin,string end,string priorLoad,string nextLoad="Unknown")
        {
            Position.Append(b,origin,_firstStrong,end); Half.Append(b,origin,_firstStrong,end); Both.Append(b,origin,_firstStrong,end);
            b.Append("\nRIGHT_RELEASE_HEIGHT_COVERAGE_V042180/origin-rows-omitted=").Append(origin).Append('|')
                .Append(_rows.Count).Append('|').Append(_omitted).Append("/priorFormal=").Append(priorLoad)
                .Append("/nextNativeFormal=").Append(nextLoad).Append("/halfCoverage=").Append(HalfCoverage())
                .Append("/halfEndpointsAfterCommand=").Append(Half.EndpointsAfterCommand)
                .Append("/authority=READ_ONLY_CONDITIONED_ON_NATIVE_SOLVES");
            foreach (var point in _boundaries) point.Append(b,origin);
            foreach (var r in _rows)
            {
                var c=r.Command; var k=c.Tether;
                b.Append("\nRIGHT_RELEASE_HEIGHT_STEP_V042180/origin-local-shared-source=").Append(origin).Append('|')
                    .Append(r.Local).Append('|').Append(r.Shared).Append('|').Append(r.Source)
                    .Append("/dtMs-goal-actual-gapMm=").Append(Mm(r.Dt)).Append('|').Append(Mm(r.Goal)).Append('|')
                    .Append(Mm(r.Actual)).Append('|').Append(Mm(r.NativeGap))
                    .Append("/ref-strong=").Append(r.Reference).Append('|').Append(r.Strong)
                    .Append("/nativeAnkleXYZmm=").Append(Mm(r.GapVector.x)).Append('|').Append(Mm(r.GapVector.y)).Append('|').Append(Mm(r.GapVector.z))
                    .Append("/targetShiftMm-speedMps=").Append(Mm(r.Shift)).Append('|').Append(N(r.Speed))
                    .Append("/positionMin-gapMm-deltaA=").Append(Mm(r.PosMin)).Append('|').Append(Mm(r.PosGap)).Append('|').Append(N(r.PosDelta))
                    .Append("/halfVelocityMin-gapMm-deltaA=").Append(Mm(r.HalfMin)).Append('|').Append(Mm(r.HalfGap)).Append('|').Append(N(r.HalfDelta))
                    .Append("/withVelocityMin-gapMm-deltaA=").Append(Mm(r.BothMin)).Append('|').Append(Mm(r.BothGap)).Append('|').Append(N(r.BothDelta))
                    .Append("/shoeCommand=");
                if (k.IssuedLocal!=r.Local) { b.Append("NA"); continue; }
                b.Append(k.IssuedLocal).Append("/rawXYZ=").Append(N(k.Raw.x)).Append('|').Append(N(k.Raw.y)).Append('|').Append(N(k.Raw.z))
                    .Append("/issuedXYZ=").Append(N(c.Applied.x)).Append('|').Append(N(c.Applied.y)).Append('|').Append(N(c.Applied.z))
                    .Append("/nativeSpring-damper-transportY=").Append(N(k.VerticalTerms.x)).Append('|').Append(N(k.VerticalTerms.y)).Append('|').Append(N(k.VerticalTerms.z))
                    .Append("/baseCap-selectedCap-Kp-Kd-drag=").Append(N(k.BaseCap)).Append('|').Append(N(k.SelectedCap))
                    .Append('|').Append(N(k.Kp)).Append('|').Append(N(k.Kd)).Append('|').Append(N(c.Drag));
            }
        }
    }
}
