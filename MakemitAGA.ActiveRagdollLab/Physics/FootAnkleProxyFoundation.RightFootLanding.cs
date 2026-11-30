using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Forecast = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation
    {
        private Forecast.Motion ReadIssuedFootMotion(in Forecast.Pose pose)
        {
            var motion=ReadIssuedFootMotion(pose,_report.AnkleConstraintCurrentAppliedAccelerationWorld);
            motion.Tether=_ankleConstraint.CurrentSequenceTether;
            return motion;
        }

        private Forecast.Motion ReadIssuedFootMotion(in Forecast.Pose pose,Vector3 acceleration)
        {
            var angular = new RightFootTorqueForecast.BodyMotion
            {
                W = pose.W, Mass = _body.mass, Drag = _body.angularDrag, MaxW = _body.maxAngularVelocity,
                Inertia = _body.inertiaTensor, WorldPrincipal = pose.Box.FootR * _body.inertiaTensorRotation,
                Transport = _ankleAngularTransport.CurrentTorqueWorld, Drive = _ankleDrive.CurrentTorqueWorld,
                Support = _stanceSupportAngular.CurrentTorqueWorld
            };
            return new Forecast.Motion { Angular=angular, LinearDrag=_body.drag, AppliedLinearA=acceleration };
        }

        private Forecast.Pair ReadIssuedAnklePair(in Forecast.Pose p)
        {
            var rotation=_lowerBody.rotation;
            return new Forecast.Pair { LowerMass=_lowerBody.mass, LowerInertia=_lowerBody.inertiaTensor,
                LowerPrincipal=rotation*_lowerBody.inertiaTensorRotation, LowerLever=(p.Box.LowerAnkle-_lowerBody.worldCenterOfMass).magnitude,
                RealizedRelativeA=rotation*_ankleDrive.CurrentAppliedRelativeAccelerationLocal };
        }

        private readonly RightReleaseIssuedSequence.Receipt[] _releasedReceipts = new RightReleaseIssuedSequence.Receipt[2];

        private void ReadReleaseMotion(ref BilateralFootTransitionTrace.Tick t,Quaternion rotation,Quaternion lowerRotation,
            bool legacyAngle,bool sequence,bool translationOnly=false)
        {
            BilateralFootTransitionTrace.ReadRightMinima(t,out _,out float goal,out float actual);
            bool legacy=legacyAngle && RightReleaseQualification.AngleRule(t,actual,goal);
            if (!sequence && !legacy) return;
            var f=_releasedReceipts[t.Local & 1]??=new RightReleaseIssuedSequence.Receipt();
            f.Start(t);
            f.ApproachPrepared = _ankleDrive.CurrentApproachPrepared;
            if (sequence) t.IssuedShoe=f;
            try
            {
                var s=t.RightPose;
                f.Pose=new Forecast.Pose { Com=_body.worldCenterOfMass,Velocity=_body.velocity,W=_body.angularVelocity,
                    Goal=s.Control,PresentGoal=goal+(t.Foot.y-t.Lower.y),Gap=(t.Foot-t.Lower).magnitude,
                    Box=new RightKneePivot.Frame { Dt=t.Step.Dt,Box=t.BoxMin,FootR=rotation,LowerAnkle=t.Lower,FootAnkle=t.Foot,
                        Center=s.Center,Half=s.Half,FloorCenter=t.RightFloorCenter,FloorHalf=t.RightFloorHalf } };
                bool free=!t.Active && !t.Precontact && t.DescentShoe.Free;
                bool issuedCommand=false;
                if (free)
                {
                    if (!_ankleDrive.DynamicActive || !_ankleConstraint.TryReadIssuedAcceleration(t.Local,out var applied)) f.Missing="MissingIssuedCommand";
                    else
                    {
                        issuedCommand=true; f.Motion=ReadIssuedFootMotion(f.Pose,applied);
                        f.Predicted=Forecast.ProjectIssued(f.Pose,f.Motion,out f.Issued);
                        if (!f.Predicted) f.Missing="InvalidIssuedMotion";
                    }
                }
                // Source pose, lower inertia, gait and five-probe evidence are needed by the
                // shadow pair only. An unavailable lower receipt cannot erase a free shoe prediction.
                f.Up=_targetRoot.up.normalized;
                f.LowerR=lowerRotation; f.LowerCom=_lowerBody.worldCenterOfMass; f.LowerW=_lowerBody.angularVelocity;
                f.Geometry=RightFootTorqueForecast.ValidGeometry(f.Pose.Box) && RightFootTorqueForecast.ValidRotation(lowerRotation) &&
                    HipPointPairMobility.V(f.Pose.Com) && HipPointPairMobility.V(f.Pose.W) &&
                    HipPointPairMobility.V(f.LowerCom) && HipPointPairMobility.V(f.LowerW);
                if (!issuedCommand || (translationOnly && RightFloorDwellAudit.Classify(t,f)==RightFloorDwellAudit.Signal.None)) return;
                bool dynamicLower=!_lowerBody.isKinematic && _lowerBody.GetInstanceID()==t.DescentShoe.LowerBody;
                bool currentPair=dynamicLower && !_ankleDrive.CurrentStaleTargetW;
                f.PairIssue=!dynamicLower ? "LowerBodyNotDynamic" : !currentPair ? "StaleAnkleSource" : !f.Geometry ? "MissingPairGeometry" : null;
                if (f.Predicted && f.Geometry && currentPair)
                {
                    f.Pair=ReadIssuedAnklePair(f.Pose);
                    f.LowerDrag=_lowerBody.angularDrag; f.LowerMaxW=_lowerBody.maxAngularVelocity;
                    f.RelativeTarget=FootRelativeReference.Advance(Quaternion.identity,_ankleDrive.CurrentPoseErrorLocal,1f)*
                        Quaternion.Inverse(lowerRotation)*rotation;
                    f.TargetW=_ankleDrive.CurrentTargetRelativeWLocal; f.TargetFF=_ankleDrive.CurrentTargetAccelerationFeedforwardLocal;
                    if (_lowerBody.constraints!=RigidbodyConstraints.None) f.PairIssue="ConstrainedShin";
                    else if (!HipPointPairMobility.ValidBody(f.Pair.LowerMass,f.Pair.LowerInertia,f.Pair.LowerPrincipal)) f.PairIssue="LowerInertia";
                    f.PairReady=f.PairIssue==null;
                }
                if (legacy && dynamicLower && t.ReleasedShoeCommand.Tether.IssuedLocal==t.Local && t.ReleasedShoeCommand.Valid)
                {
                    var legacyPose=f.Pose; legacyPose.Box.Box=actual;
                    var result=!Forecast.Valid(legacyPose) ? new Forecast.Result { State=Forecast.Status.Geometry } :
                        f.Predicted ? Forecast.ClassifyTarget(f.Pose,f.Issued,out _) : f.Issued;
                    float relative=float.NaN;
                    if (result.State==Forecast.Status.MissingDrive && currentPair)
                    { relative=f.Pair.RealizedRelativeA.magnitude; Forecast.Compare(f.Pose,f.Motion,f.Pair,ref result); }
                    t.ReleaseAngle=RightReleaseQualification.AngleReading.From(result,f.Motion.Angular.Drive.magnitude,relative);
                }
            }
            catch
            {
                f.Missing="CaptureFault"; f.PairIssue="PairCaptureFault"; f.PairReady=false;
                if (legacy) t.ReleaseAngle=RightReleaseQualification.AngleReading.From(new Forecast.Result { State=Forecast.Status.Fault },float.NaN,float.NaN);
            }
        }

    }
}
