using System;
using System.Text;
using UnityEngine;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingSpeedReplay
    {
        internal enum Brake { Native, Down, DownAndPlanar }
        internal struct Move
        {
            internal Vector3 DeltaPosition,DeltaVelocity,Command;
            internal float Fraction,ForecastGap,Cap;
        }

        // The native child-only ankle tether acts at the shoe COM. Its drop-in comparison keeps the
        // measured shin, native shoe rotation and angular drive. A pulse never reverses downward speed.
        internal static string Advance(in Row r,Brake brake,bool pulse,ref Move move)
        {
            string issue=LawGate(r);
            if (issue!=null) return issue;
            var law=r.Law; float dt=r.P.Step.Dt;
            float damping=MathF.Max(0f,1f-law.Drag*dt), response=damping*dt*dt;
            if (!(dt>0f && dt<=StanceLoadAdmission.MaxAgeSeconds && response>0f) || !r.Issued || !r.HasTrend)
                return "MissingForecast";
            var oldV=move.DeltaVelocity;
            var oldX=move.DeltaPosition;
            var adjusted=law.Tether.Raw-oldX*law.Tether.Kp-oldV*law.Tether.Kd;
            if (brake!=Brake.Native && (!(adjusted.magnitude<=law.Cap) || !(law.Tether.Raw.magnitude<=law.Cap)))
                return "StateDependentTetherCap";
            bool changed=oldX.sqrMagnitude!=0f || oldV.sqrMagnitude!=0f;
            var feedback=changed?adjusted:law.Applied;
            var deltaV=(oldV+(feedback-law.Applied)*dt)*damping;
            var position=oldX+deltaV*dt;
            var gap=r.ForecastGap+position;
            var extra=Vector3.zero;
            float fraction=0f;
            if (pulse && brake!=Brake.Native)
            {
                var v=(r.V+law.Applied*dt)*damping+deltaV;
                if (!HipPointPairMobility.V(v)) return "InvalidVelocity";
                var dv=Vector3.up*MathF.Max(0f,-v.y);
                if (brake==Brake.DownAndPlanar)
                {
                    var flat=new Vector3(v.x,0f,v.z);
                    float length=flat.magnitude;
                    if (length>FootContactGeometryLimits.RecoveryMaxPlanarSpeed)
                        dv-=flat*((length-FootContactGeometryLimits.RecoveryMaxPlanarSpeed)/length);
                }
                extra=dv/(dt*damping);
                // Same fraction must fit both 3-D balls. The predicted shin uses only the preceding
                // two PRE poses scaled by dt. Next PRE verifies the actual gap independently.
                float lo=0f,hi=1f;
                if (!HipBilateralForceSolver.BallInterval(feedback,feedback+extra,law.Cap,ref lo,ref hi))
                    return "CommandBudget";
                if (!HipBilateralForceSolver.BallInterval(gap,gap+extra*response,StanceLoadAdmission.MaxAnchorMeters,ref lo,ref hi))
                    return "ForecastAnkleGap";
                fraction=hi;
            }
            var command=feedback+extra*fraction;
            var velocity=deltaV+extra*(fraction*dt*damping);
            position=oldX+velocity*dt;
            float nextGap=(r.ForecastGap+position).magnitude;
            if (!HipPointPairMobility.V(command) || !HipPointPairMobility.V(velocity) || !HipPointPairMobility.V(position) ||
                !(nextGap>=0f) || command.magnitude>law.Cap+.00001f) return "InvalidCommand";
            if (brake!=Brake.Native && nextGap>StanceLoadAdmission.MaxAnchorMeters+1e-8f) return "ForecastAnkleGap";
            move=new Move { DeltaPosition=position, DeltaVelocity=velocity, Command=command, Fraction=fraction, ForecastGap=nextGap, Cap=law.Cap };
            return null;
        }

        private sealed class Lane
        {
            internal int Stop,Closed,Pulses,Entry,Load1,Load2,Depth;
            internal float PeakCommand,PeakRatio,PeakGap,PeakKnee,PeakHip,PeakShinError,FirstFraction=float.NaN;
            internal float Min1=float.NaN,Min2=float.NaN,Gap1=float.NaN,Gap2=float.NaN;
            internal float LoadMin1=float.NaN,LoadPred1=float.NaN,LoadGap1=float.NaN,LoadMin2=float.NaN,LoadPred2=float.NaN,LoadGap2=float.NaN;
            internal string Result,Gate1,Gate2;
        }

        private static Lane Evaluate(Window w,int seed,Brake mode,int pulses)
        {
            var result=new Lane();
            ref readonly var start=ref w.Rows[seed];
            var trail=start.Trail;
            var move=new Move();
            bool sawStrong=start.P.Strong;
            for (int i=seed;i<w.Count;i++)
            {
                ref readonly var row=ref w.Rows[i];
                ref readonly var p=ref row.P;
                result.Stop=p.Local;
                if (!row.Free) { result.Result=p.Formal||p.Precontact?p.Owner:"NotFree"; break; }
                if (!row.Pose || !p.PoseKnown) { result.Result="MissingPose"; break; }
                if (!p.Fresh || !p.NativeProbes()) { result.Result="NativeIdentityOrAge"; break; }
                string joint=JointGate(p);
                if (joint!=null) { result.Result=joint; break; }
                result.PeakGap=MathF.Max(result.PeakGap,(p.Box.FootAnkle+move.DeltaPosition-p.Box.LowerAnkle).magnitude);
                result.PeakKnee=MathF.Max(result.PeakKnee,p.Input.KneeDelta.magnitude);
                result.PeakHip=MathF.Max(result.PeakHip,p.Input.HipGap);
                if (i>seed)
                {
                    ref readonly var older=ref w.Rows[i-1];
                    var nativeV=(older.V+older.Law.Applied*older.P.Step.Dt)*MathF.Max(0f,1f-older.Law.Drag*older.P.Step.Dt);
                    float error=RightReleaseShoeRotation.NativeCornerError(older.Native,p.Box,row.Com);
                    if (!(error<=LandingFootTraction.LandingMargin) ||
                        !(MathF.Abs(older.Native.Box-p.Box.Box)<=LandingFootTraction.LandingMargin) ||
                        !((nativeV-row.V).magnitude*older.P.Step.Dt<=LandingFootTraction.LandingMargin))
                    { result.Result="NativeEndpointMismatch"; break; }
                    if (p.Phase is Phase.Lift or Phase.Unknown || (sawStrong && !p.Strong))
                    { result.Result="BoutEnded"; break; }
                    sawStrong|=p.Strong;
                    var ankle=p.Box.FootAnkle+move.DeltaPosition;
                    float bottom=p.Box.Box+move.DeltaPosition.y;
                    float gap=(ankle-p.Box.LowerAnkle).magnitude;
                    result.PeakShinError=MathF.Max(result.PeakShinError,(older.Native.Foot-older.ForecastGap-p.Box.LowerAnkle).magnitude);
                    result.Closed++;
                    if (i==seed+1) { result.Min1=bottom; result.Gap1=gap; }
                    if (i==seed+2) { result.Min2=bottom; result.Gap2=gap; }
                    result.PeakGap=MathF.Max(result.PeakGap,gap);
                    if (!(gap<FootContactGeometryLimits.AnchorValidityMeters)) { result.Result="HardAnkleGap"; break; }
                    if (mode!=Brake.Native && gap>StanceLoadAdmission.MaxAnchorMeters)
                    { result.Result="ClosedAnkleGap"; break; }
                    bool inside=FootBoxGeometry.Inside(ankle,p.Box.FootR,p.Box.Center,p.Box.Half,p.Box.FloorCenter,p.Box.FloorHalf);
                    var five=RightReleaseIssuedSequence.Five(p.Box,ankle,p.Box.FootR,p.Input.Up);
                    if (!inside || !five.WithinIdentity || (p.Strong && MathF.Abs(five.Center)+five.Spread*.5f>FootGaitEvidence.StanceHeight))
                    { result.Result="CandidateSurfaceOrStance"; break; }
                    if (result.Entry!=0)
                    {
                        if (!p.Strong || p.Phase!=Phase.Stance || !row.Quiet) { result.Result="LoadStanceLost"; break; }
                        float prediction=RightShoeLoadFollow.AdmissionPrediction(p.Box,ankle,p.Box.FootR,row.Com+move.DeltaPosition,
                            row.V+move.DeltaVelocity,row.W);
                        string gate=RightShoeLoadFollow.GeometryGate(p.Box,ankle,p.Box.FootR,p.Input.Up,bottom,prediction,gap,out _);
                        if (p.Local==result.Entry+1)
                        {
                            result.Gate1=gate; result.LoadMin1=bottom; result.LoadPred1=prediction; result.LoadGap1=gap;
                            if (gate=="Ready") result.Load1=p.Local;
                        }
                        else
                        {
                            result.Gate2=gate; result.LoadMin2=bottom; result.LoadPred2=prediction; result.LoadGap2=gap;
                            if (gate=="Ready") result.Load2=p.Local;
                            result.Result=result.Load1!=0 && result.Load2!=0 ? "TwoFreeLoadGeometrySteps" : "IncompleteLoadGeometry";
                            break;
                        }
                    }
                    else if (p.Strong)
                    {
                        if (!p.HasEntry) { result.Result="MissingEntryReceipt"; break; }
                        var decision=trail.Observe(row.Entry,inside,bottom);
                        result.Depth=trail.DepthLatch;
                        // Within one qualified strong bout the original depth latch is sticky.
                        if (trail.DepthLatch>0) { result.Result="DepthLatch"; break; }
                        if (decision==OrdinaryFootEntry.Decision.Ordinary) result.Entry=p.Local;
                    }
                    else trail=default;
                }
                if (i+1==w.Count) break;
                if (row.Prepared) { result.Result="ConcurrentAnklePreparation"; break; }
                bool pulse=i-seed<pulses && result.Entry==0;
                string issue=Advance(row,mode,pulse,ref move);
                if (issue!=null) { result.Result=issue; break; }
                result.PeakCommand=MathF.Max(result.PeakCommand,move.Command.magnitude);
                result.PeakRatio=MathF.Max(result.PeakRatio,move.Command.magnitude/move.Cap);
                if (pulse && mode!=Brake.Native)
                {
                    if (result.Pulses==0) result.FirstFraction=move.Fraction;
                    result.Pulses++;
                }
            }
            result.Result??=w.End??"Open";
            return result;
        }

        private static void AppendSeed(StringBuilder b,Window w,int i)
        {
            ref readonly var r=ref w.Rows[i];
            b.Append("\nRIGHT_LANDING_SPEED_SEED_V042380/kind-at-offset=").Append(w.Kind).Append('|').Append(w.At).Append('|').Append(i-Before)
                .Append("/local=").Append(r.P.Local).Append("/gate=").Append(r.P.Local==0?"NoAdjacentHistory":r.SeedGate??"Eligible")
                .Append("/owner-phase=").Append(r.P.Local==0?"Unknown":r.P.Owner).Append('|').Append(r.P.Phase)
                .Append("/nativeNext-freeStopUpperMm=").Append(Mm(r.Issued?r.Native.Box:float.NaN)).Append('|').Append(Mm(r.StopUpper))
                .Append("/nativeNextVyMps=").Append(N(r.Issued?r.NativeNextVy:float.NaN));
            if (r.P.Local==0 || r.SeedGate!=null) return;
            for (Brake mode=Brake.Native;mode<=Brake.DownAndPlanar;mode++)
            for (int pulses=mode==Brake.Native?0:1;pulses<=(mode==Brake.Native?0:2);pulses++)
            {
                var lane=Evaluate(w,i,mode,pulses);
                b.Append("\nRIGHT_LANDING_SPEED_LANE_V042380/kind-at-seed-mode-pulses=").Append(w.Kind).Append('|').Append(w.At).Append('|')
                    .Append(r.P.Local).Append('|').Append(mode).Append('|').Append(pulses).Append("/end-local=").Append(lane.Result).Append('|').Append(lane.Stop)
                    .Append("/modelPulses-firstFraction-closed=").Append(lane.Pulses).Append('|').Append(N(lane.FirstFraction)).Append('|').Append(lane.Closed)
                    .Append("/h1Min-gap-h2Min-gapMm=").Append(Mm(lane.Min1)).Append('|').Append(Mm(lane.Gap1)).Append('|').Append(Mm(lane.Min2)).Append('|').Append(Mm(lane.Gap2))
                    .Append("/depth-entry-load1-load2=").Append(lane.Depth).Append('|').Append(lane.Entry).Append('|').Append(lane.Load1).Append('|').Append(lane.Load2)
                    .Append("/loadH1-gate-min-pred-gapMm=").Append(lane.Gate1??"NA").Append('|').Append(Mm(lane.LoadMin1)).Append('|').Append(Mm(lane.LoadPred1)).Append('|').Append(Mm(lane.LoadGap1))
                    .Append("/loadH2-gate-min-pred-gapMm=").Append(lane.Gate2??"NA").Append('|').Append(Mm(lane.LoadMin2)).Append('|').Append(Mm(lane.LoadPred2)).Append('|').Append(Mm(lane.LoadGap2))
                    .Append("/peakCommandMps2-budgetFraction=").Append(N(lane.PeakCommand)).Append('|').Append(N(lane.PeakRatio))
                    .Append("/peakAnkle-knee-hip-shinForecastErrorMm=").Append(Mm(lane.PeakGap)).Append('|').Append(Mm(lane.PeakKnee))
                    .Append('|').Append(Mm(lane.PeakHip)).Append('|').Append(Mm(lane.PeakShinError)).Append("/authority=FREE_GEOMETRY_ONLY");
            }
        }
    }
}
