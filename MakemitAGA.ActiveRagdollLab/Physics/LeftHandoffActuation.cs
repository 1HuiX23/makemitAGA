using System;
using System.Globalization;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Amends the two issued child COM tethers once per solve, before native load admission.
    // Actual live forecasts already contain last solve's response, including collisions.
    internal sealed class LeftHandoffActuation
    {
        internal interface ITethers
        {
            void AddLower(Vector3 delta);
            void AddFoot(Vector3 delta);
        }

        internal enum Mode { ReadOnly, Height, HeightAndBrake, HeightBrakeAndRadial }
        internal enum RadialDecision { None, Available, KneeBudget, KneeHardGap, TargetUnreachable }
        private static bool UsesBrake(Mode mode) => mode==Mode.HeightAndBrake || mode==Mode.HeightBrakeAndRadial;
        internal static Mode ForArm(string arm) => PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm) ? Mode.HeightBrakeAndRadial : Mode.ReadOnly;
        internal static bool SafeResult(Result state) => state!=Result.WriteFault && state!=Result.RollbackFault && state!=Result.PublishFault;

        internal enum Result { None, Baseline, Applied, Unchanged, NoStart, Cut, Finished, Clock, Identity,
            NativeLoad, PeerActive, FormalEvidence, Receipt, NativeClamp, HardGap, NoBand, ShoeFootprint, WriteFault, RollbackFault, PublishFault }

        internal struct Receipt
        {
            internal Result State;
            internal Height.Status Input;
            internal Mode Policy;
            internal bool Known, Planned, Requested;
            internal bool BrakeEvaluated, PreviousOrdinaryZero, CarriedBrake;
            internal LeftHandoffBrake.Decision Decision;
            internal Vector3 UnbrakedGap, FinalGap;
            internal float UnbrakedY, CandidateY;
            internal RadialDecision Radial;
            internal Vector3 RadialAmendment, FootParentPlanar;
            internal bool CarriedRadial;
            private bool Wrote => State==Result.Applied || State==Result.PublishFault;
            internal bool CommittedBrake => BrakeEvaluated && UsesBrake(Policy) && CandidateY!=UnbrakedY && Wrote;
            internal bool UsedRadialCarry => CarriedRadial && Planned && (Wrote || State==Result.Unchanged);
            internal bool CommittedRadial => Policy==Mode.HeightBrakeAndRadial && Radial==RadialDecision.Available && Wrote;
            internal Vector3 KneeBase, FootBase, KneeNet, FootNet;
            internal float KneeTarget, FootTarget, KneeCap, FootCap, ParentComp, NextMin, NextPred;
            internal bool Safe => SafeResult(State);
            private static string N(float x) => x.ToString("G8", CultureInfo.InvariantCulture);
            private static string Vec(Vector3 v) => N(v.x) + "|" + N(v.y) + "|" + N(v.z);
            private static string Mm3(Vector3 v) => Vec(v*1000f);
            internal string DescribeBrake() =>
                "/mode-state="+Policy+"|"+State+"/decision="+(BrakeEvaluated ? Decision.ToString() : "NA")+
                "/previousOrdinaryZero-carried="+PreviousOrdinaryZero+"|"+CarriedBrake+
                "/preUnbrakedGapXYZmm="+(Planned ? Mm3(UnbrakedGap) : "NA")+
                "/finalForecastGapXYZmm="+(Planned ? Mm3(FinalGap) : "NA")+
                "/unbrakedY-candidateY-finalY="+(Planned ? N(UnbrakedY)+"|"+(BrakeEvaluated ? N(CandidateY) : "NA")+"|"+N(KneeTarget) : "NA")+
                "/directBrakeCommitted="+CommittedBrake+
                "/radial="+Radial+"/radialAmendmentXYZ="+(Radial!=RadialDecision.None ? Vec(RadialAmendment) : "NA")+
                "/radialDirect-carried="+CommittedRadial+"|"+UsedRadialCarry+"/radialCarryAuthorized="+CarriedRadial+
                "/footParentCompXZ="+N(FootParentPlanar.x)+"|"+N(FootParentPlanar.z);
            internal string Describe(string arm) =>
                "/heightArm-state-input=" + (arm ?? Policy.ToString()) + "|" + State + "|" + Input +
                "/kneeBaseXYZ-footBaseXYZ=" + (Known ? Vec(KneeBase) + "|" + Vec(FootBase) : "NA") +
                "/kneeCap-footCap=" + (Known ? N(KneeCap) + "|" + N(FootCap) : "NA") +
                "/targetKneeY-footY-parentCompA=" + (Planned ? N(KneeTarget) + "|" + N(FootTarget) + "|" + N(ParentComp) : "NA") +
                "/netKneeXYZ-footXYZ=" + (Known && (Safe || State==Result.PublishFault) ? Vec(KneeNet) + "|" + Vec(FootNet) : "NA") +
                "/freeNextMin-predMm=" + (Planned ? N(1000f * NextMin) + "|" + N(1000f * NextPred) : "NA");
        }

        private int _origin, _handoff;
        private bool _closed;
        private Mode _mode;
        private Audit.Row _ordinaryCallbacks;
        private Vector3 _ordinaryShift, _ordinaryVelocity;
        private bool _ordinaryRadial;

        // Capture H callbacks even if the bounded diagnostic table is full. Only
        // the completed ordinary solve can authorize the incremental H+1 action.
        internal void ObserveCallback(in LeftReleaseContact.Frame frame,int support,bool unloaded,string phase,float impulse)
        {
            if (_ordinaryCallbacks.Phase==Audit.Phase.Ordinary && _ordinaryCallbacks.Accepts(frame,support,unloaded))
                _ordinaryCallbacks.Callback(phase,impulse);
        }

        internal Receipt MarkPublishFault()
        {
            // The native writes already returned. Preserve the net receipts and
            // make a repeated visit to this solve observe the same terminal fault.
            _receipt.State=Result.PublishFault;
            _closed=true;
            _ordinaryCallbacks=default;
            return _receipt;
        }

        private LeftReleaseContact.Frame _last;
        private Height.Input _previous;
        private Height.Offset _lowerResponse;
        private float _lastDeltaV;
        private PhysicsStepContext _visited;
        private Receipt _receipt;

        internal bool AlreadyVisited(in PhysicsStepContext step, out Result result)
        {
            result=_receipt.State;
            return step.Valid && _visited.Matches(step);
        }

        internal bool NeedsCommands(in Audit.Row r) =>
            r.Phase == Audit.Phase.Retained || r.Phase == Audit.Phase.Ordinary ||
            (r.Phase == Audit.Phase.Formal && _handoff > 0 && r.Origin == _origin && r.Frame.Local == _handoff + 1);

        internal Receipt Visit(in Audit.Row r, Mode mode, ITethers port)
        {
            if (r.Frame.Step.Valid && _visited.Matches(r.Frame.Step)) return _receipt;
            var h = r.Height;
            var d = new Receipt { Policy=mode, Input=h.State, Known=h.State==Height.Status.Captured && h.Knee.Valid && h.Ankle.Valid,
                KneeBase=h.Knee.Issued, FootBase=h.Ankle.Issued, KneeNet=h.Knee.Issued, FootNet=h.Ankle.Issued,
                KneeCap=h.Knee.Cap, FootCap=h.Ankle.Cap };
            if (_visited.Valid && (r.Frame.Step.Epoch<_visited.Epoch ||
                (r.Frame.Step.Epoch==_visited.Epoch && r.Frame.Step.Sequence<=_visited.Sequence)))
            {
                _closed=true; d.State=Result.Clock; return d;
            }
            _visited=r.Frame.Step;
            bool start = r.Origin > 0 && r.Frame.Local == r.Origin && r.Phase == Audit.Phase.Retained;
            if (start && (_origin != r.Origin || _last.Step.Epoch != r.Frame.Step.Epoch))
            {
                _origin=r.Origin; _handoff=0; _closed=false; _mode=mode;
                _ordinaryCallbacks=default; _ordinaryShift=_ordinaryVelocity=Vector3.zero; _ordinaryRadial=false;
                _last=default; _previous=default; _lowerResponse=default; _lastDeltaV=0f;
            }
            var result=Evaluate(r, start, mode, port, ref d);
            _ordinaryCallbacks=default;
            if (r.Phase==Audit.Phase.Ordinary && r.HasLiveLoad && (result==Result.Applied || result==Result.Unchanged))
                _ordinaryCallbacks=new Audit.Row { Phase=Audit.Phase.Ordinary, Frame=r.Frame, Origin=r.Origin, Authorized=r.Authorized };
            d.State=result;
            _closed |= result != Result.Applied && result != Result.Unchanged && result != Result.Baseline;
            _last=r.Frame; _previous=h;
            return _receipt=d;
        }

        private Result Evaluate(in Audit.Row r, bool start, Mode mode, ITethers port, ref Receipt d)
        {
            if (_origin <= 0 || r.Origin != _origin) return Result.NoStart;
            if (_handoff>0 && r.Phase==Audit.Phase.Formal && r.Frame.Local>_handoff+1) return Result.Finished;
            if (_closed) return Result.Cut;
            if (mode!=_mode) return Result.Identity;
            if (!start && !r.Frame.Follows(_last)) return Result.Clock;
            if (r.Phase == Audit.Phase.Ordinary && _handoff == 0 && !start) _handoff=r.Frame.Local;
            bool retained=r.Phase==Audit.Phase.Retained && _handoff==0 && !r.Formal;
            bool formal=_handoff>0 && (r.Phase==Audit.Phase.Ordinary && r.Frame.Local==_handoff ||
                r.Phase==Audit.Phase.Formal && r.Frame.Local==_handoff+1);
            if (!retained && !formal) return Result.Finished;
            if (r.LiveLoaded || r.GateEligible || r.Loads!=Audit.Load.Collider) return Result.NativeLoad;
            if (formal && (!r.Formal || !r.Frame.CurrentGait || !r.Strong || r.Gait.Hits!=5 || !r.Gait.Same ||
                r.Gait.Surface!=r.Authorized || r.Gate==null ||
                (r.Phase==Audit.Phase.Ordinary && r.Base!="AWAIT_FRESH_FORMAL_CALLBACK") ||
                (r.Phase==Audit.Phase.Formal && (r.Base!="READY" || r.Geometry!="GATE"))))
                return Result.FormalEvidence;
            d.Input=Height.Check(r,true);
            if (d.Input!=Height.Status.Captured) return Result.Receipt;
            var h=r.Height;
            if (h.Right.Foot.Active || h.Right.Foot.Precontact || h.Right.Loaded || h.Right.Normal) return Result.PeerActive;
            if (!start && (h.Lower!=_previous.Lower || h.Hips.Left!=_previous.Hips.Left || h.Hips.Right!=_previous.Hips.Right ||
                h.Hips.Parent!=_previous.Hips.Parent || !h.Right.Foot.Follows(_previous.Right.Foot))) return Result.Identity;
            if (mode==Mode.ReadOnly) return Result.Baseline;

            var k=h.Knee; var a=h.Ankle;
            float dt=r.Frame.Step.Dt;
            float kd=Mathf.Max(0f,1f-k.Drag*dt), ad=Mathf.Max(0f,1f-a.Drag*dt);
            float kr=kd*dt*dt, ar=ad*dt*dt;
            if (!(kr>0f && ar>0f)) return Result.Receipt;
            if (h.KneeGap.magnitude>=k.Hard || r.Delta.magnitude>=a.Hard) return Result.HardGap;

            // Only the Lower command's modeled contribution is carried across solves
            // for parent P/D/FF compensation. All geometry and hard limits use measured PRE.
            bool brakeInputs=formal && r.HasLiveLoad && Within(k.Raw,k.Cap) && Within(a.Raw,a.Cap);
            var response=_lowerResponse;
            float previousDeltaV=_lastDeltaV;
            d.PreviousOrdinaryZero=r.Phase==Audit.Phase.Formal && _ordinaryCallbacks.Phase==Audit.Phase.Ordinary &&
                _ordinaryCallbacks.Origin==r.Origin && r.Frame.Follows(_ordinaryCallbacks.Frame) && _ordinaryCallbacks.Hit &&
                _ordinaryCallbacks.Nonzero==0 && _ordinaryCallbacks.Unread==0 && _ordinaryCallbacks.Exit==0;
            bool carry=brakeInputs && UsesBrake(mode) && d.PreviousOrdinaryZero && Nonzero(_ordinaryVelocity);
            d.CarriedBrake=carry && !_ordinaryRadial;
            d.CarriedRadial=carry && _ordinaryRadial;
            var footNet=a.Issued;
            if (carry)
            {
                // The new PRE already contains the previous displacement. Only the
                // parent P/D and measured feed-forward need command compensation.
                response.Y+=_ordinaryShift.y; response.V+=_ordinaryVelocity.y;
                previousDeltaV+=_ordinaryVelocity.y;
                if (d.CarriedRadial)
                {
                    d.FootParentPlanar=WithY(a.Kp*_ordinaryShift+a.Kd*_ordinaryVelocity+_ordinaryVelocity/dt,0f);
                    footNet-=d.FootParentPlanar;
                }
            }
            float nativeKneeY=k.Raw.y+k.Kp*response.Y+k.Kd*response.V;
            if (!Unclamped(k) || !Unclamped(a)) return Result.NativeClamp;
            if (d.CarriedRadial)
            {
                var nativeKnee=WithY(k.Raw+k.Kp*_ordinaryShift+k.Kd*_ordinaryVelocity,nativeKneeY);
                if (!Within(nativeKnee,k.Cap)) return Result.NativeClamp;
            }
            else if (MathF.Abs(nativeKneeY)>k.LimitY+.00001f) return Result.NativeClamp;
            d.ParentComp=a.Kp*response.Y+a.Kd*response.V+previousDeltaV/dt;
            float footY=a.Issued.y-d.ParentComp;
            if (!retained)
            {
                const float low=.0001f, high=StanceLoadAdmission.MaxGapMeters-.0001f;
                float lo=Mathf.Max((low-h.FreeSole)/ar,(low-h.FreeProjected)/(2f*ar));
                float hi=Mathf.Min((high-h.FreeSole)/ar,(high-h.FreeProjected)/(2f*ar));
                if (lo>hi) return Result.NoBand;
                footY=a.Issued.y+Mathf.Clamp(footY-a.Issued.y,lo,hi);
            }
            // An unachievable cancellation in the retained phase changes the shoe command.
            if (retained && MathF.Abs(footY)>a.LimitY+.00001f) return Result.NativeClamp;
            // H's planar compensation recovers the reference shoe's XZ. Allocate
            // its ordinary height command from the remaining room in that same sphere.
            if (d.CarriedRadial && Horizontal2(footNet)>a.Cap*a.Cap) return Result.NativeClamp;
            float footLimit=d.CarriedRadial ? VerticalRoom(a.Cap,footNet) : a.LimitY;
            footY=Mathf.Clamp(footY,-footLimit,footLimit);
            footNet.y=footY;
            if (!Within(footNet,a.Cap)) return Result.NativeClamp;
            var footShift=(footNet-a.Issued)*ar;
            if (d.CarriedRadial && !h.FreeFootprint.ContainsShift(footShift)) return Result.ShoeFootprint;
            float footDy=footShift.y;
            d.NextMin=h.FreeSole+footDy; d.NextPred=h.FreeProjected+2f*footDy;
            if (!retained && (d.NextMin<0f || d.NextPred<0f || d.NextMin>StanceLoadAdmission.MaxGapMeters ||
                d.NextPred>StanceLoadAdmission.MaxGapMeters)) return Result.NoBand;

            float target=h.FreeDelta.y+(retained ? -h.FreeSole : footDy);
            var freeGap=h.FreeDelta;
            freeGap.x+=footShift.x; freeGap.z+=footShift.z;
            float kneeY=k.Issued.y+Mathf.Max(0f,(target-VerticalRoom(Height.GuardGap,freeGap))/kr);
            float hard=k.Hard-.000001f;
            if (Horizontal2(h.FreeKnee)>=hard*hard) return Result.HardGap;
            float room=VerticalRoom(hard,h.FreeKnee);
            float lowerBound=Mathf.Max(-k.LimitY,k.Issued.y+(-room-h.FreeKnee.y)/kr);
            float upperBound=Mathf.Min(k.LimitY,k.Issued.y+(room-h.FreeKnee.y)/kr);
            if (lowerBound>upperBound) return Result.HardGap;
            kneeY=Mathf.Clamp(kneeY,lowerBound,upperBound);
            d.UnbrakedY=d.CandidateY=kneeY;
            d.UnbrakedGap=WithY(freeGap,target-(kneeY-k.Issued.y)*kr);
            if (!(d.UnbrakedGap.magnitude<a.Hard &&
                WithY(h.FreeKnee,h.FreeKnee.y+(kneeY-k.Issued.y)*kr).magnitude<k.Hard)) return Result.HardGap;
            if (brakeInputs && (r.Phase==Audit.Phase.Ordinary || d.PreviousOrdinaryZero))
            {
                d.BrakeEvaluated=true;
                d.Decision=LeftHandoffBrake.ChooseKneeY(d.UnbrakedGap,kneeY,kr,lowerBound,upperBound,
                    LeftHandoffBrake.PhysicalAim,out d.CandidateY);
                if (UsesBrake(mode)) kneeY=d.CandidateY;
            }
            float lowerDy=(kneeY-k.Issued.y)*kr;
            var predictedKnee=WithY(h.FreeKnee,h.FreeKnee.y+lowerDy);
            var predictedAnkle=WithY(freeGap,target-lowerDy);
            var netKnee=WithY(k.Issued,kneeY);
            // The ordinary vertical brake already covers all horizontally reachable
            // negative gaps. Only its two horizontal rejections can enter this branch.
            if (UsesBrake(mode) && d.BrakeEvaluated && (d.Decision==LeftHandoffBrake.Decision.HorizontalHard ||
                d.Decision==LeftHandoffBrake.Decision.HorizontalReserve))
            {
                d.Radial=ChooseRadial(predictedAnkle,predictedKnee,netKnee,k.Cap,hard,kr,out d.RadialAmendment);
                if (mode==Mode.HeightBrakeAndRadial && d.Radial==RadialDecision.Available)
                {
                    netKnee+=d.RadialAmendment;
                    var shift=(netKnee-WithY(k.Issued,kneeY))*kr;
                    predictedAnkle-=shift;
                    predictedKnee+=shift;
                }
            }
            d.FinalGap=predictedAnkle;
            var next=response.Advance(d.UnbrakedY-nativeKneeY,dt,kd);
            if (!float.IsFinite(next.Y) || !float.IsFinite(next.V) || !float.IsFinite(d.ParentComp) ||
                !Within(netKnee,k.Cap) || !Within(footNet,a.Cap)) return Result.Receipt;
            if (!(predictedKnee.magnitude<k.Hard) || !(predictedAnkle.magnitude<a.Hard)) return Result.HardGap;
            d.Planned=true; d.KneeTarget=netKnee.y; d.FootTarget=footY;
            var dk=netKnee-k.Issued;
            var da=footNet-a.Issued;
            d.Requested=Nonzero(dk) || Nonzero(da);
            bool lowerSent=false;
            try
            {
                if (Nonzero(dk)) { port.AddLower(dk); lowerSent=true; }
                if (Nonzero(da)) port.AddFoot(da);
            }
            catch
            {
                // Inverse only a native call that returned successfully. An exception
                // from the other call leaves that side unknown and stops the whole run.
                if (lowerSent)
                {
                    try { port.AddLower(-dk); }
                    catch { return Result.RollbackFault; }
                }
                return Result.WriteFault;
            }
            if (r.Phase==Audit.Phase.Ordinary)
            {
                _ordinaryVelocity=(netKnee-WithY(k.Issued,d.UnbrakedY))*dt*kd;
                _ordinaryShift=_ordinaryVelocity*dt;
                _ordinaryRadial=mode==Mode.HeightBrakeAndRadial && d.Radial==RadialDecision.Available;
            }
            _lastDeltaV=next.V-response.V; _lowerResponse=next;
            d.KneeNet=netKnee; d.FootNet=footNet;
            return d.Requested ? Result.Applied : Result.Unchanged;
        }

        private static RadialDecision ChooseRadial(Vector3 ankle,Vector3 knee,Vector3 issued,float cap,
            float kneeHard,float response,out Vector3 amendment)
        {
            // Nearest point in the 4.74 mm ball. The shin moves toward the foot.
            // Recompute the displacement from the rounded net command we would send.
            amendment=ankle*((1f-LeftHandoffBrake.PhysicalAim/ankle.magnitude)/response);
            var net=issued+amendment;
            if (!Within(net,cap)) return RadialDecision.KneeBudget;
            var shift=(net-issued)*response;
            if (!((knee+shift).magnitude<kneeHard)) return RadialDecision.KneeHardGap;
            return (ankle-shift).magnitude<=Height.GuardGap ? RadialDecision.Available : RadialDecision.TargetUnreachable;
        }

        private static bool Nonzero(Vector3 v) => v.x!=0f || v.y!=0f || v.z!=0f;
        private static bool Unclamped(in Height.Law law) => law.Raw.magnitude<=law.Selected &&
            RightThighTracking.Same(law.Raw,law.Issued);
        private static bool Within(Vector3 v,float cap) => HipPointPairMobility.V(v) && v.magnitude<=cap+.00001f;
        private static float Horizontal2(Vector3 v) => v.x*v.x+v.z*v.z;
        private static float VerticalRoom(float radius,Vector3 v) => Mathf.Sqrt(Mathf.Max(0f,radius*radius-Horizontal2(v)));
        private static Vector3 WithY(Vector3 v,float y) { v.y=y; return v; }
    }
}
