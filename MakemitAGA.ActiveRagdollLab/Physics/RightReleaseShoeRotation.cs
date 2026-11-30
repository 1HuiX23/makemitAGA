using System;
using UnityEngine;
using A = MakemitAGA.ActiveRagdollLab.Physics.RightFootTorqueForecast;
using F = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using Drive = MakemitAGA.ActiveRagdollLab.Physics.FootAnkleSourceDrivenRelativePdIsolation;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The shoe is free. The shin is constrained upstream: carry its measured motion
    // and change only the equal-and-opposite ankle reaction. No leg impulse is predicted.
    internal static class RightReleaseShoeRotation
    {
        internal const int PulseSteps=4;
        internal const int ShareDivisions=8;
        internal const float ExtraA=Drive.MaxRelativeAngularAcceleration*.25f;
        internal struct State
        {
            internal Quaternion FootR, LowerR;
            internal Vector3 FootW, LowerW;
            internal static State Native(Frame f) => new State { FootR=f.Pose.Box.FootR, LowerR=f.LowerR,
                FootW=f.Pose.W, LowerW=f.LowerW };
        }
        internal struct Solve
        {
            internal Quaternion NativeR, TrialR, NativeLowerStart, TrialLowerStart;
            internal Vector3 NativeW, NativeFoot, NativeCom, TrialW, LowerDeltaW, Torque, ExtraTorque, LowerDeltaImpulse;
            internal Vector3 RequestWorld;
            internal bool TorqueClamped;
            internal float Dt, LowerMax, FootMax, PredictedBox, RelativeA;
        }
        internal static Vector3 Ankle(Vector3 com,Vector3 nativeAnkle,Quaternion nativeR,Quaternion trialR) =>
            com+trialR*(Quaternion.Inverse(nativeR)*(nativeAnkle-com));

        internal static Vector3 ProjectedAnkle(Frame f, Quaternion rotation, Vector3 comOffset) =>
            f.Issued.Com + comOffset + rotation*(Quaternion.Inverse(f.Pose.Box.FootR)*(f.Pose.Box.FootAnkle-f.Pose.Com));

        private static Vector3 GyroA(Vector3 inertia,Quaternion q,Vector3 w)
        {
            var momentum=q*Vector3.Scale(inertia,Quaternion.Inverse(q)*w);
            return HipPointPairMobility.InverseTensor(inertia,q,Vector3.Cross(w,momentum));
        }
        private struct Control
        {
            internal A.BodyMotion Foot;
            internal F.Pair Pair;
            internal HipPointPairMobility Mobility;
            internal Vector3 Raw, Bias;
            internal Vector3 Acceleration(Vector3 torque) => Mobility.X*torque.x+Mobility.Y*torque.y+Mobility.Z*torque.z-Bias;
            internal bool Command(Vector3 extra,out Vector3 torque,out float realized) => Request(Raw+extra,out torque,out realized);
            internal bool Request(Vector3 desired,out Vector3 torque,out float realized) => Request(desired,out torque,out realized,out _);
            internal bool Request(Vector3 desired,out Vector3 torque,out float realized,out bool clamped)
            {
                var requested=Vector3.ClampMagnitude(desired,Drive.MaxRelativeAngularAcceleration);
                var rawTorque=Mobility.Solve(requested+Bias);
                clamped=rawTorque.sqrMagnitude>Drive.MaxInternalTorqueNm*Drive.MaxInternalTorqueNm+.000001f;
                torque=Vector3.ClampMagnitude(rawTorque,Drive.MaxInternalTorqueNm);
                realized=Acceleration(torque).magnitude;
                return HipPointPairMobility.V(torque) && float.IsFinite(realized) && realized<=Drive.MaxRelativeAngularAcceleration+.001f;
            }
        }

        private static bool Controller(Frame f,in State s,out Control c)
        {
            c=default;
            if (!f.PairReady || !A.ValidRotation(f.RelativeTarget) || !A.ValidRotation(s.FootR) || !A.ValidRotation(s.LowerR) ||
                !HipPointPairMobility.V(s.FootW) || !HipPointPairMobility.V(s.LowerW) ||
                !HipPointPairMobility.V(f.TargetW) || !HipPointPairMobility.V(f.TargetFF) ||
                !float.IsFinite(f.LowerDrag) || f.LowerDrag<0f || !(f.LowerMaxW>0f && float.IsFinite(f.LowerMaxW))) return false;
            c.Foot=f.Motion.Angular; c.Foot.W=s.FootW;
            c.Foot.WorldPrincipal=s.FootR*Quaternion.Inverse(f.Pose.Box.FootR)*c.Foot.WorldPrincipal;
            c.Pair=f.Pair; c.Pair.LowerPrincipal=s.LowerR*Quaternion.Inverse(f.LowerR)*c.Pair.LowerPrincipal;
            if (!F.TryPairMobility(c.Foot,c.Pair,out c.Mobility)) return false;
            var inv=Quaternion.Inverse(s.LowerR);
            var error=FootRelativeReference.Log(f.RelativeTarget*Quaternion.Inverse(inv*s.FootR));
            c.Raw=s.LowerR*(Drive.Kp*error+Drive.Kd*(f.TargetW-inv*(s.FootW-s.LowerW))+f.TargetFF);
            c.Bias=GyroA(c.Foot.Inertia,c.Foot.WorldPrincipal,s.FootW)-GyroA(c.Pair.LowerInertia,c.Pair.LowerPrincipal,s.LowerW);
            return HipPointPairMobility.V(c.Raw) && HipPointPairMobility.V(c.Bias);
        }

        private static bool Project(Frame f,in State s,A.BodyMotion foot,Vector3 tau,Vector3 nextComOffset,out Solve result,out Vector3 ankle)
        {
            result=default; ankle=default; foot.Drive=tau;
            float dt=f.Pose.Box.Dt;
            if (!A.TryIssuedVelocity(foot,dt,out _,out var w)) return false;
            result.TrialW=Vector3.ClampMagnitude(w,foot.MaxW);
            result.TrialR=FootRelativeReference.Advance(s.FootR,result.TrialW,dt);
            ankle=ProjectedAnkle(f,result.TrialR,nextComOffset);
            result.PredictedBox=A.Clearance(f.Pose.Box,ankle,result.TrialR);
            result.Torque=tau;
            return float.IsFinite(result.PredictedBox) && HipPointPairMobility.V(ankle);
        }

        internal static string Issue(Frame f,in State s,bool pulse,out Solve next)
        {
            next=default;
            var reason=VerifyNative(f);
            return reason??IssueVerified(f,s,pulse,-1,out next);
        }

        internal static string VerifyNative(Frame f)
        {
            if (f.ApproachPrepared) return "PhysicalApproachPreparation";
            if (!f.Predicted) return "NoIssuedShoeForecast";
            if (!f.PairReady) return f.PairIssue??"MissingAnklePair";
            if (!Controller(f,State.Native(f),out var native)) return "UnusableNativePair";
            if (!native.Command(Vector3.zero,out var reproduced,out _)) return "NoVerifiedNativeBudget";
            if ((reproduced-f.Motion.Angular.Drive).magnitude>.0001f) return "NativeTorqueReceiptMismatch";
            if (!HipPointPairMobility.V(f.Pair.RealizedRelativeA) ||
                (native.Acceleration(f.Motion.Angular.Drive)-f.Pair.RealizedRelativeA).magnitude>.01f) return "NativeAccelerationReceiptMismatch";
            return null;
        }

        // -1 preserves the 222 additive request. Nonnegative shares interpolate the
        // two bounded acceleration requests before the real inertia and torque limits.
        internal static string IssueVerified(Frame f,in State s,bool pulse,int share,out Solve next) =>
            IssueVerified(f,s,pulse,share,Vector3.zero,out next);

        internal static string IssueVerified(Frame f,in State s,bool pulse,int share,Vector3 nextComOffset,out Solve next)
        {
            next=default;
            if (share < -1 || share > ShareDivisions) return "InvalidShare";
            // Zero share follows exactly the issued native command, including near a band edge.
            if (share==0)
            {
                next=new Solve { NativeR=f.Issued.R,TrialR=f.Issued.R,NativeW=f.Issued.W,TrialW=f.Issued.W,
                    NativeCom=f.Issued.Com,NativeFoot=f.Issued.Foot,NativeLowerStart=f.LowerR,TrialLowerStart=f.LowerR,
                    PredictedBox=f.Issued.Box,Torque=f.Motion.Angular.Drive,RelativeA=f.Pair.RealizedRelativeA.magnitude,
                    Dt=f.Pose.Box.Dt,LowerMax=f.LowerMaxW,FootMax=f.Motion.Angular.MaxW };
                return null;
            }
            if (!Controller(f,s,out var control) || !control.Command(Vector3.zero,out var pd,out float plainA) ||
                !Project(f,s,control.Foot,pd,nextComOffset,out next,out var ankle)) return "NoVerifiedPairBudget";
            float dt=f.Pose.Box.Dt;
            next.RelativeA=plainA;
            if (pulse)
            {
                var up=next.TrialR*Vector3.up;
                var axis=Vector3.Cross(up,Vector3.up);
                float length=axis.magnitude;
                if (length>1e-6f)
                {
                    float angle=Mathf.Atan2(length,Vector3.Dot(up,Vector3.up));
                    var acceleration=angle/(dt*dt);
                    Vector3 desired;
                    if (share<0) desired=control.Raw+axis*(MathF.Min(ExtraA,acceleration)/length);
                    else
                    {
                        var plain=Vector3.ClampMagnitude(control.Raw,Drive.MaxRelativeAngularAcceleration);
                        var level=axis*(MathF.Min(Drive.MaxRelativeAngularAcceleration,acceleration)/length);
                        desired=plain+(level-plain)*(share/(float)ShareDivisions);
                    }
                    var before=RightReleaseIssuedSequence.Five(f.Pose.Box,ankle,next.TrialR,f.Up);
                    if (control.Request(desired,out var tau,out float trialA,out bool clamped) && Project(f,s,control.Foot,tau,nextComOffset,out var trial,out var trialAnkle))
                    {
                        var after=RightReleaseIssuedSequence.Five(f.Pose.Box,trialAnkle,trial.TrialR,f.Up);
                        if (trial.PredictedBox>next.PredictedBox && trial.PredictedBox<=FootContactGeometryLimits.RecoveryMaxGapMeters &&
                            before.OnPlane && after.OnPlane && after.Spread<=before.Spread &&
                            FootBoxGeometry.Inside(trialAnkle,trial.TrialR,f.Pose.Box.Center,f.Pose.Box.Half,f.Pose.Box.FloorCenter,f.Pose.Box.FloorHalf))
                        { next=trial; next.ExtraTorque=tau-pd; next.RelativeA=trialA; next.RequestWorld=desired; next.TorqueClamped=clamped; }
                    }
                }
            }
            var measured=f.Motion.Angular.Drive;
            var trialLowerA=HipPointPairMobility.InverseTensor(control.Pair.LowerInertia,control.Pair.LowerPrincipal,-next.Torque);
            var nativeLowerA=HipPointPairMobility.InverseTensor(f.Pair.LowerInertia,f.Pair.LowerPrincipal,-measured);
            next.LowerDeltaW=(s.LowerW-f.LowerW+(trialLowerA-nativeLowerA)*dt)*MathF.Max(0f,1f-f.LowerDrag*dt);
            next.LowerDeltaImpulse=(measured-next.Torque)*dt;
            next.NativeR=f.Issued.R; next.NativeW=f.Issued.W; next.NativeFoot=f.Issued.Foot; next.NativeCom=f.Issued.Com; next.NativeLowerStart=f.LowerR; next.TrialLowerStart=s.LowerR;
            next.Dt=dt; next.LowerMax=f.LowerMaxW; next.FootMax=f.Motion.Angular.MaxW;
            return HipPointPairMobility.V(next.LowerDeltaW) ? null : "InvalidLowerReaction";
        }

        // A correct minimum alone can hide errors in orientation or horizontal travel.
        internal static float NativeCornerError(in Solve issued,Frame measured) =>
            NativeCornerError(issued.NativeCom,issued.NativeFoot,issued.NativeR,measured);
        internal static float NativeCornerError(in F.Result issued,Frame measured) =>
            NativeCornerError(issued.Com,issued.Foot,issued.R,measured);
        internal static float NativeCornerError(in F.Result issued,in RightKneePivot.Frame box,Vector3 com) =>
            NativeCornerError(issued.Com,issued.Foot,issued.R,box,com);
        private static float NativeCornerError(Vector3 com,Vector3 foot,Quaternion rotation,Frame measured) =>
            NativeCornerError(com,foot,rotation,measured.Pose.Box,measured.Pose.Com);
        private static float NativeCornerError(Vector3 com,Vector3 foot,Quaternion rotation,in RightKneePivot.Frame p,Vector3 measuredCom)
        {
            float greatest=(com-measuredCom).sqrMagnitude;
            var shift=foot-p.FootAnkle;
            for (int i=0;i<8;i++)
            {
                var corner=p.Center+new Vector3((i&1)==0 ? -p.Half.x:p.Half.x,(i&2)==0 ? -p.Half.y:p.Half.y,(i&4)==0 ? -p.Half.z:p.Half.z);
                var diff=shift+(rotation*corner-p.FootR*corner);
                greatest=MathF.Max(greatest,diff.sqrMagnitude);
            }
            return MathF.Sqrt(greatest);
        }

        internal static string CloseSolve(in Solve p,Frame measured,out State s)
        {
            s=default;
            if (!measured.Geometry || !A.ValidRotation(measured.LowerR)) return "MissingNextPose";
            // At the speed cap the unclamped upstream angular impulse cannot be inferred.
            if (p.LowerDeltaW.sqrMagnitude>1e-14f && measured.LowerW.magnitude>=p.LowerMax-1e-5f) return "UnresolvedLowerSpeedCap";
            s.LowerW=Vector3.ClampMagnitude(measured.LowerW+p.LowerDeltaW,p.LowerMax);
            var nativeFree=FootRelativeReference.Advance(p.NativeLowerStart,measured.LowerW,p.Dt);
            var trialFree=FootRelativeReference.Advance(p.TrialLowerStart,s.LowerW,p.Dt);
            s.LowerR=measured.LowerR*Quaternion.Inverse(nativeFree)*trialFree;
            s.FootR=measured.Pose.Box.FootR*Quaternion.Inverse(p.NativeR)*p.TrialR;
            s.FootW=Vector3.ClampMagnitude(measured.Pose.W+(p.TrialW-p.NativeW),p.FootMax);
            return A.ValidRotation(s.LowerR) && A.ValidRotation(s.FootR) &&
                HipPointPairMobility.V(s.FootW) && HipPointPairMobility.V(s.LowerW) ? null : "InvalidTransport";
        }
    }
}
