using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootAnkleProxyFoundation : RightFirstReadyRescue.IFoot
    {
        internal LeftHandoffAudit HandoffAudit => _handoffAudit;

        internal void PublishHandoffFoot(in LeftHandoffActuation.Receipt d, int local)
        {
            _ankleConstraint.PublishHandoff(d.FootNet, _traceEnabled, _report);
            if (_traceEnabled) _rockingTetherCoupling.PublishHandoff(local,d.FootBase,d.FootNet,d.KneeNet);
        }

        bool RightFirstReadyRescue.IFoot.Owns(in LeftReleaseContact.Frame f,Vector3 issued,int expectedReady) =>
            RetentionRole==LeftReleaseContact.Role.Peer && _body!=null && !_body.isKinematic &&
            _body.GetInstanceID()==f.Body && _targetRoot!=null && _targetRoot.GetInstanceID()==f.Root &&
            _supportSurface!=null && _supportSurface.MainRoomBox && _supportSurface.SelectedId==f.Floor &&
            FormalStanceContactActive && _contactShadow.AuthorizedColliderId==f.Floor &&
            _loadAdmission.Matches(f.Step,f.Local) && _loadAdmission.CurrentReady==expectedReady && !_loadAdmission.Eligible &&
            (expectedReady==1 || expectedReady==0 && (_loadAdmission.CurrentReason is "WAIT_CLEARANCE" or "WAIT_PREDICTED_CLEARANCE")) &&
            _report.RuntimeContext.Matches(f.Step) && _report.RuntimeSourceContext.Matches(f.Source) &&
            LastCompletedControlFixedSequence==f.Local &&
            RightThighTracking.Same(_report.AnkleConstraintCurrentAppliedAccelerationWorld,issued);

        void RightFirstReadyRescue.IFoot.AddVertical(float delta) =>
            _body.AddForce(Vector3.up*delta,ForceMode.Acceleration);

        void RightFirstReadyRescue.IFoot.Publish(int local,Vector3 original,Vector3 net)
        {
            _ankleConstraint.PublishHandoff(net,_traceEnabled,_report);
            if (_traceEnabled) _rockingTetherCoupling.PublishHandoff(local,original,net);
        }

        internal RightAnkleLandingSequence.Tether IssuedAnkleTether => _ankleConstraint.CurrentSequenceTether;

        internal bool CaptureHeightFrame(in PhysicsStepContext step, int local, in LegTurnStepEvidence leg, bool readbackOnly,
            out LeftFootReleaseForecast.Frame frame, out RightFootLandingForecast.Motion motion, bool observeSwing = false)
        {
            frame=default; motion=default;
            if (!_report.RuntimeContext.Matches(step) || !_report.RuntimeSourceContext.Matches(leg.Source) ||
                LastCompletedControlFixedSequence!=local || _body==null || _lowerBody==null ||
                _body.constraints!=RigidbodyConstraints.None) return false;
            bool activePair = _collider.enabled && _contactShadow.Active && _stanceContactFrictionIsolation.ZeroFriction;
            bool offPair = observeSwing && RetentionRole == LeftReleaseContact.Role.Peer && !_collider.enabled &&
                !_contactShadow.Active && !_stanceContactLifecycle.UnloadedCollider && !FormalStanceContactActive;
            if (!activePair && !offPair) return false;
            if (observeSwing && (FormalStanceContactActive || activePair != _stanceContactLifecycle.Precontact.Physical))
                return false;
            var lower=_lowerBody.transform.TransformPoint(_lowerAnkleAnchorLocal);
            frame=CaptureReleaseFrame(step,local,lower,_pulseAnkle,_lowerBody.GetPointVelocity(lower),_pulseRotation,leg,default,false);
            if (!frame.Valid || !frame.Anchors.Valid) return false;
            if (!readbackOnly) motion=UnloadedReleaseMotion(step,local,frame);
            return true;
        }

        internal Height.Peer HeightPeer(in PhysicsStepContext step,int local)
        {
            var f=PulseFoot(step,local);
            var p=new Height.Peer { Foot=f };
            if (!f.Valid) return p;
            p.Loaded=ExactAuthorizedStanceSupportLoadEligible;
            if (!f.Active && !f.Precontact) return p;
            p.Normal=CurrentAuthorizedSupportNormalValid();
            p.Gap=(_pulseAnkle-_lowerBody.transform.TransformPoint(_lowerAnkleAnchorLocal)).magnitude;
            var g=ReadAdmissionGeometry(step,local,f.Floor,p.Gap,f.Age);
            p.Geometry=g.Valid && g.SupportId==f.Floor;
            p.Inside=g.FullFootprint; p.Min=g.MinClearance;
            return p;
        }
    }

    internal sealed partial class SingleLegShadowChain : LeftHandoffActuation.ITethers
    {
        void LeftHandoffActuation.ITethers.AddLower(Vector3 delta) =>
            _lowerBody.AddForce(delta, ForceMode.Acceleration);
        void LeftHandoffActuation.ITethers.AddFoot(Vector3 delta) =>
            _footFoundation.DynamicBody.AddForce(delta, ForceMode.Acceleration);

        internal bool CompleteHandoffHeight(in PhysicsStepContext step,SingleLegShadowChain right,bool pulseApplied,
            string arm, out LeftHandoffActuation.Result issue)
        {
            issue=LeftHandoffActuation.Result.None;
            var mode=LeftHandoffActuation.ForArm(arm);
            if (_footFoundation==null || mode==LeftHandoffActuation.Mode.ReadOnly ||
                !_footFoundation.TryGetHandoff(step,out var row)) return true;
            var control=_footFoundation.HeightControl;
            if (control.AlreadyVisited(step,out issue)) return LeftHandoffActuation.SafeResult(issue);
            bool readbackOnly=!control.NeedsCommands(row);
            var audit=_footFoundation.HandoffAudit;
            if (readbackOnly && !(audit?.CanRecordPhysical(step) ?? false)) return true;
            var i=new Height.Input { Step=_runtimeStep, Source=_runtimeSource, Local=_fixedUpdateSequence };
            try
            {
                i.Right=right._footFoundation.HeightPeer(step,right._fixedUpdateSequence);
                if (_hipAnchorPair.TryGetCommittedInput(step,out _) && right._hipAnchorPair.TryGetCommittedInput(step,out _))
                    i.Hips=Height.Hip.Pair(_hipAnchorPair.Report.Current,right._hipAnchorPair.Report.Current,step,
                        _fixedUpdateSequence,right._fixedUpdateSequence);
                i.State=pulseApplied && !readbackOnly ? Height.Status.Pulse : CaptureHeightCommands(step,readbackOnly,ref i,out _);
            }
            catch { i.State=Height.Status.CaptureFault; }
            row.Height=i;
            var receipt=control.Visit(row,mode,this);
            issue=receipt.State;
            if (receipt.State==LeftHandoffActuation.Result.Applied)
            {
                try
                {
                    _kneeCharacterJointResponseIsolation.PublishHandoff(receipt.KneeNet,_report);
                    _footFoundation.PublishHandoffFoot(receipt,_fixedUpdateSequence);
                }
                catch
                {
                    // Both force calls returned. Preserve that receipt even when an owner
                    // cannot publish its net command; the coordinator closes the run.
                    receipt=control.MarkPublishFault();
                    audit?.AttachPhysical(step,i,receipt);
                    issue=receipt.State;
                    return false;
                }
            }
            audit?.AttachPhysical(step,i,receipt);
            return receipt.Safe;
        }

        // The two leg controllers and both hip reactions have already issued this solve's commands.
        internal bool CompleteRightShoeCommand(in PhysicsStepContext step,SingleLegShadowChain left,bool pulseApplied,
            string liveArm,out RightFirstReadyRescue.Result issue)
        {
            var audit=LandingObservationTiming.Run.RightFormal;
            var rescue=audit?.FirstReady;
            issue=rescue?.LastResult ?? RightFirstReadyRescue.Result.None;
            if (!RightFirstReadyRescue.Safe(issue)) return false;
            if (audit==null) return true;
            if (audit.BeforeFirst!=null && !RightFirstReadyRescue.Safe(audit.BeforeFirst.FatalIssue))
            { issue=audit.BeforeFirst.FatalIssue; return false; }
            bool near=audit.WantsNearGround(step,_fixedUpdateSequence,out bool endpointOnly);
            bool single=rescue?.WantsCommands(step,_fixedUpdateSequence)==true;
            var beforeFirst=audit.BeforeFirst;
            bool earlyEndpoint=false;
            bool early=beforeFirst!=null && beforeFirst.Wants(step,_fixedUpdateSequence,out earlyEndpoint);
            bool forecast=beforeFirst?.WantsForecast(step,_fixedUpdateSequence)==true;
            var phase = audit.LandingPhase;
            if (phase?.WantsIssued(step,_fixedUpdateSequence) == true)
            {
                try { RememberRightApproachForces(phase,step); }
                catch { phase.Fault(); }
            }
            if (phase?.WantsCommands(step,_fixedUpdateSequence) == true)
                ObserveRightApproachCommands(phase,step,left,pulseApplied);
            bool continuationEndpoint=beforeFirst?.WantsContinuationEndpoint(step,_fixedUpdateSequence)==true;
            if (!near && !single && !early && !forecast && !continuationEndpoint) return true;
            endpointOnly=!forecast && !single && (!near || endpointOnly) && (!early || earlyEndpoint);
            using var cost=LandingObservationTiming.Run.MeasureRight(LandingObservationTiming.Stage.RightNearGround,step,_fixedUpdateSequence);
            var i=new Height.Input { Step=_runtimeStep, Source=_runtimeSource, Local=_fixedUpdateSequence };
            RightNearGroundCandidate.Parts parts=default;
            try
            {
                i.Right=left._footFoundation.HeightPeer(step,left._fixedUpdateSequence);
                if (left._hipAnchorPair.TryGetCommittedInput(step,out _) && _hipAnchorPair.TryGetCommittedInput(step,out _))
                    i.Hips=Height.Hip.Pair(left._hipAnchorPair.Report.Current,_hipAnchorPair.Report.Current,step,
                        left._fixedUpdateSequence,_fixedUpdateSequence);
                i.State=pulseApplied && !endpointOnly ? Height.Status.Pulse :
                    CaptureHeightCommands(step,endpointOnly,ref i,out parts,near || single);
            }
            catch { i.State=Height.Status.CaptureFault; }
            RightFirstReadyRescue.SeedReceipt? sameStateSeed=null;
            RightBeforeFirstAudit.FollowReceipt? sameStateFollow=null;
            if (near)
            {
                try { sameStateSeed=audit.AttachNearGround(step,_fixedUpdateSequence,i,parts,out sameStateFollow); }
                catch { audit.NearGroundFault(); }
            }
            // H2 closes the preceding solve. A missing command for the new solve need not
            // hide a measured endpoint. Other consumers still receive the original receipt.
            Height.Input? measuredEndpoint=null;
            if (continuationEndpoint && !endpointOnly && i.State!=Height.Status.Captured && i.State!=Height.Status.Endpoint)
            {
                var endpoint=i;
                try { endpoint.State=CaptureHeightCommands(step,true,ref endpoint,out _); }
                catch { endpoint.State=Height.Status.CaptureFault; }
                measuredEndpoint=endpoint;
            }
            issue=audit.CompleteShoe(step,_fixedUpdateSequence,i,liveArm,_footFoundation,sameStateSeed,sameStateFollow,measuredEndpoint);
            return RightFirstReadyRescue.Safe(issue);
        }

        private void RememberRightApproachForces(RightLandingPhaseAudit audit,in PhysicsStepContext step)
        {
            var foot = _footFoundation.Report;
            var knee = _kneeCharacterJointResponseIsolation;
            int local = _fixedUpdateSequence;
            if (!_runtimeStep.Matches(step) || !foot.RuntimeContext.Matches(step) || !foot.RuntimeSourceContext.Matches(_runtimeSource) ||
                !_legTurnCurrent.Matches(step,local) || !_legTurnCurrent.Source.Matches(_runtimeSource) ||
                _footFoundation.LastCompletedControlFixedSequence!=local || !foot.AnkleConstraintCurrentDynamic ||
                _report.HipAnchorLinearTransportCurrentFixed!=local || _hipAnchorPair.Report.Current.Fixed!=local ||
                !_hipAnchorPair.Report.Current.JointSolved || _kneeSupportReaction.Report.CurrentSourceFixed!=local ||
                !knee.Enabled || knee.DeferredForcePending || knee.CurrentSupportNormalConstraint) return;
            var issued = new Vector3(foot.AnkleConstraintCurrentAppliedAccelerationWorld.y,
                knee.CurrentAppliedAccelerationWorld.y,_report.HipAnchorLinearTransportCurrentAppliedAccelerationWorld.y);
            var components = new Vector3(knee.CurrentPositionErrorWorld.y*KneeCharacterJointResponseIsolation.TetherPositionSpring,
                knee.CurrentVelocityErrorWorld.y*KneeCharacterJointResponseIsolation.TetherVelocityDamper,knee.CurrentParentAnchorFeedforwardWorld.y);
            audit.RecordIssued(step,_runtimeSource,local,issued,components,_footFoundation.IssuedAnkleTether);
        }

        private void ObserveRightApproachCommands(RightLandingPhaseAudit audit, in PhysicsStepContext step,
            SingleLegShadowChain left, bool pulseApplied)
        {
            using var cost = LandingObservationTiming.Run.MeasureRight(LandingObservationTiming.Stage.RightNearGround,step,_fixedUpdateSequence);
            var input = new Height.Input { Step = _runtimeStep, Source = _runtimeSource, Local = _fixedUpdateSequence };
            RightNearGroundCandidate.Parts parts = default;
            try
            {
                input.Right = left._footFoundation.HeightPeer(step,left._fixedUpdateSequence);
                if (left._hipAnchorPair.TryGetCommittedInput(step,out _) && _hipAnchorPair.TryGetCommittedInput(step,out _))
                    input.Hips = Height.Hip.Pair(left._hipAnchorPair.Report.Current,_hipAnchorPair.Report.Current,
                        step,left._fixedUpdateSequence,_fixedUpdateSequence);
                input.State = pulseApplied ? Height.Status.Pulse :
                    CaptureHeightCommands(step,false,ref input,out parts,explain:true,observeSwing:true);
            }
            catch { input.State = Height.Status.CaptureFault; }
            try { audit.Commands(input,parts); }
            catch { audit.Fault(); }
        }

        private Height.Status CaptureHeightCommands(in PhysicsStepContext step,bool readbackOnly,ref Height.Input i,
            out RightNearGroundCandidate.Parts parts,bool explain=false,bool observeSwing=false)
        {
            parts=default;
            if (!_footFoundation.CaptureHeightFrame(step,_fixedUpdateSequence,_legTurnCurrent,readbackOnly,out var f,out var m,observeSwing))
                return Height.Status.LeftFrame;
            i.Lower=f.LowerId; i.Upper=f.UpperId; i.Foot=f.FootId;
            i.KneeGap=f.Anchors.LowerKnee-f.Anchors.UpperKnee;
            if (!f.FivePoint && !observeSwing) return Height.Status.FivePoints;
            if (readbackOnly) return Height.Status.Endpoint;
            var foot=RightFootLandingForecast.Predict(f.Pose,m,out i.FreeFootprint);
            i.FootState=foot.State;
            if (explain && foot.Predicted)
            {
                SetFootHeightReceipt(step,f,m,foot,ref i);
                float coast=step.Dt*Mathf.Max(0f,1f-m.LinearDrag*step.Dt);
                parts.FootKnown=true;
                parts.FootCoast=f.Pose.Velocity.y*coast;
                parts.FootTether=m.AppliedLinearA.y*step.Dt*coast;
                parts.AnkleY=RightCallbackAnkle.Read(m.Tether,i.Local,m.AppliedLinearA.y,step.Dt*coast);
                parts.SoleRotation=i.FreeSole-f.Pose.Box.Box-parts.FootCoast-parts.FootTether;
            }
            if (!m.MeasuredLowerTransport) return Height.Status.ParentTransport;
            if (!foot.Predicted || foot.State==RightFootLandingForecast.Status.OutsideFootprint)
                return Height.Status.FootMotion;
            var shin=ReadUnloadedShinCommand(step,_runtimeSource,f,m);
            i.Shin=shin.State;
            if (shin.State!=LeftShinForecast.Status.Predicted) return Height.Status.ShinMotion;
            var k=shin.Knee;
            i.Knee=new Height.Law { Raw=k.Raw, Issued=k.Applied, Cap=k.Cap, Selected=k.Cap, Drag=k.Drag, Kp=k.Kp, Kd=k.Kd, Hard=k.HardGap };
            if (!explain) SetFootHeightReceipt(step,f,m,foot,ref i);
            i.FreeDelta=foot.Foot-shin.LowerAnkle; i.FreeKnee=shin.LowerKnee-shin.UpperKnee;
            if (explain)
            {
                parts.LowerKnown=true;
                parts.LowerCoast=shin.CoastCom.y;
                parts.LowerCommon=shin.CommonCom.y;
                parts.LowerSpring=shin.SpringCom.y;
                parts.LowerDamper=shin.DamperCom.y;
                parts.LowerFeedforward=shin.FeedforwardCom.y;
                parts.LowerRotation=shin.Turn.y;
            }
            // An airborne model may use this receipt. Landing geometry still needs its own five-point PRE.
            return observeSwing && !f.FivePoint ? Height.Status.FivePoints : Height.Status.Captured;
        }

        private static void SetFootHeightReceipt(in PhysicsStepContext step,in LeftFootReleaseForecast.Frame f,
            in RightFootLandingForecast.Motion m,in RightFootLandingForecast.Result foot,ref Height.Input i)
        {
            var a=m.Tether;
            i.Ankle=new Height.Law { Raw=a.Raw, Issued=m.AppliedLinearA, Cap=a.BaseCap, Selected=a.SelectedCap,
                Drag=m.LinearDrag, Kp=a.Kp, Kd=a.Kd, Hard=a.HardGap };
            i.FreeSole=foot.Box;
            var v=(f.Pose.Velocity+m.AppliedLinearA*step.Dt)*Mathf.Max(0f,1f-m.LinearDrag*step.Dt);
            i.FreeProjected=Height.Projected(f.Pose.Box,foot,v);
        }
    }
}
