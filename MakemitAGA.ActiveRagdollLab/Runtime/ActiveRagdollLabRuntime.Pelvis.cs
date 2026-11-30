using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;

namespace MakemitAGA.ActiveRagdollLab.Runtime
{
    internal static partial class ActiveRagdollLabRuntime
    {
        // Only this adapter knows the old reports/physics objects. Session coordination
        // consumes typed readiness and explicit operations, never parses display strings.
        private sealed class PelvisRunPort : IPelvisRunPort
        {
            public string Scene => _sceneName + "#" + _sceneHandle;
            public static string ResolveRequestedArm(string requestedArm, PelvisRunScope scope)
            {
                if (PelvisRunScopes.HasHipCoupling(scope))
                {
                    if (string.Equals(requestedArm, "a", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicHipArmA)
                        return PelvisDynamicReceiverIsolation.DynamicHipArmA;
                    if (string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicHipArmB)
                        return PelvisDynamicReceiverIsolation.DynamicHipArmB;
                    return null;
                }
                if (PelvisRunScopes.HasUpperWeight(scope))
                    return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicUpperLoadArm
                        ? PelvisDynamicReceiverIsolation.DynamicUpperLoadArm : null;
                if (PelvisRunScopes.HasKneeCoupling(scope))
                    return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicKneeCouplingArm
                        ? PelvisDynamicReceiverIsolation.DynamicKneeCouplingArm : null;
                if (scope == PelvisRunScope.DynamicLegLowerSelfWeightContact)
                    return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicLowerLoadArm
                        ? PelvisDynamicReceiverIsolation.DynamicLowerLoadArm : null;
                if (scope == PelvisRunScope.DynamicLegFootSelfWeightContact)
                    return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicFootLoadArm
                        ? PelvisDynamicReceiverIsolation.DynamicFootLoadArm : null;
                if (scope == PelvisRunScope.DynamicLegUnloadedContact)
                    return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicContactArm
                        ? PelvisDynamicReceiverIsolation.DynamicContactArm : null;
                if (scope == PelvisRunScope.DynamicLegFreeSpace)
                {
                    if (string.Equals(requestedArm, "a", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicLegArmA)
                        return PelvisDynamicReceiverIsolation.DynamicLegArmA;
                    if (string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.DynamicLegArmB)
                        return PelvisDynamicReceiverIsolation.DynamicLegArmB;
                    return null;
                }
                return string.Equals(requestedArm, "b", StringComparison.OrdinalIgnoreCase) || requestedArm == PelvisDynamicReceiverIsolation.ArmB
                    ? PelvisDynamicReceiverIsolation.ArmB : null;
            }
            public string ResolveArm(string requestedArm) => ResolveRequestedArm(requestedArm, _pelvisScope);
            public string Scope => PelvisRunScopes.Name(_pelvisScope);
            public string StopInstruction => PelvisRunScopes.Command(_pelvisScope) + "(stop)";
            public bool CleanupPending => _cleanupPending;
            public string Preflight()
            {
                if (FoundationSetupPending) return "FOUNDATION_SETUP_PENDING | 等待[SETUP_READY]再继续。";
                if (_cleanupPending) return "CLEANUP_PENDING";
                if (_proxy == null || !_proxy.IsBuilt) return _pelvisWithLegs ? "BUILD_REQUIRED | 先执行arl_test_setup。" : "BUILD_REQUIRED | 先执行arl_pelvis_test_setup。";
                if (AnkleTestActive) return "ANKLE_TEST_ACTIVE";
                if (_pelvisWithLegs)
                {
                    if (PelvisRunScopes.HasHipCoupling(_pelvisScope) && !_foundationPoseQualified)
                        return "STABLE_FOUNDATION_REQUIRED | 先arl_test_cleanup，再arl_test_setup并等待[SETUP_READY]；重新PCA/hip_stack。";
                    if (_legChain == null || !_legChain.IsBuilt) return "BILATERAL_BUILD_REQUIRED | 先arl_test_setup及PCA、hip_stack。";
                    if (!PelvisTestActive && !_legChain.DynamicJoinReady) return "DYNAMIC_JOIN_NOT_READY | 需要双侧PCA/stack、驱动OFF、接触及负载OFF、预览关节已移除；查看arl_test_status。 | " + _legChain.FreeSpaceBoundarySummary();
                }
                else if (_legChain != null) return "TORSO_ONLY_BUILD_REQUIRED | 请先arl_test_cleanup。";
                if (TraceActive && !PelvisTestActive) return "OTHER_TRACE_ACTIVE";
                if (_proxy.Report.GravityEnabled || _proxy.Report.CollidersEnabled) return "TORSO_GRAVITY_AND_COLLIDERS_MUST_BE_OFF";
                return null;
            }
            public void Prepare(string arm)
            {
                _legChain?.ResetInitialGeometryPreflight();
                if (_pelvisWithLegs) _legChain.SelectFootRelativeReference(true);
                _proxy.SetDrive(false);
                string select = _proxy.SetPelvisReceiver(arm);
                if (!_proxy.PelvisReceiverControl.Selected || _proxy.PelvisReceiverControl.Arm != arm || !_proxy.PelvisReceiverControl.Finite)
                    throw new InvalidOperationException("RECEIVER_SELECT_FAILED:" + select);
                if (!_proxy.BindPelvisLegReference(_legTarget, _secondaryLegTarget))
                    throw new InvalidOperationException("LEG_PARENT_REFERENCE_BIND_FAILED:" + (_proxy.LegParentReferenceIssue ?? "SOURCE_TARGET_OR_NATIVE_POSE"));
                string drive = _proxy.SetDrive(true);
                if (!_proxy.DriveEnabled || !_proxy.PelvisReceiverControl.Active || !_proxy.PelvisReceiverControl.Finite)
                    throw new InvalidOperationException("RECEIVER_DRIVE_FAILED:" + drive);
            }
            public void AdvancePreparation(PhysicsStepContext step)
            {
                if (_pelvisWithLegs && _proxy.PelvisReceiverReady && !_legChain.DynamicParentsActive)
                {
                    if (PelvisRunScopes.HasHipCoupling(_pelvisScope))
                    {
                        bool first = !_legChain.HipJoinPreparationPending;
                        bool ready;
                        try { ready = _legChain.AdvanceHipJoinPreparation(step); }
                        catch (RunPreparationRejectedException) { _foundationPoseQualified = false; throw; }
                        if (first)
                        {
                            const string wait = "ARL [WAIT_INITIAL_GEOMETRY] 请保持站立；双侧预计初态在准备范围内连续稳定约1秒后接入无接触腿链，最长15秒；接入后仍需实际刚体检查，看到[STARTED]后才计时。";
                            _logger?.LogInfo("[ARL][HIP_JOIN_PREPARATION][WAIT] " + wait);
                            ActiveRagdollConsolePatch.TryPrintGame(wait);
                        }
                        if (!ready) return;
                        _logger?.LogInfo("[ARL][HIP_JOIN_PREPARATION][QUALIFIED] " + step.Status() + " | " + _legChain.HipJoinPreparationSummary());
                    }
                    _legChain.ActivateDynamicParents(step);
                    if (PelvisRunScopes.HasHipCoupling(_pelvisScope))
                    {
                        try { _legChain.BeginHipContactPreparation(step); }
                        catch (RunPreparationRejectedException) { _foundationPoseQualified = false; throw; }
                        const string wait = "ARL [WAIT_SETTLED_GEOMETRY] 腿链已接入，接触与载荷仍关闭；等待双侧实际刚体安静稳定至少0.15秒，最长15秒。请继续站立，看到[STARTED]后才计时。";
                        _logger?.LogInfo("[ARL][HIP_CONTACT_PREPARATION][WAIT] " + wait);
                        ActiveRagdollConsolePatch.TryPrintGame(wait);
                        return; // No same-step initializer pose may masquerade as a settled native sample.
                    }
                }
                if (_pelvisWithContact && _legChain.DynamicParentsActive && !_legChain.DynamicContactSelected)
                {
                    try
                    {
                        if (PelvisRunScopes.HasHipCoupling(_pelvisScope))
                        {
                            if (!_legChain.AdvanceHipContactPreparation(step)) return;
                            _logger?.LogInfo("[ARL][HIP_CONTACT_PREPARATION][QUALIFIED] " + step.Status() + " | " + _legChain.HipJoinPreparationSummary());
                        }
                        string contact = _legChain.PrepareDynamicContact(_pelvisScope, step);
                        _logger?.LogInfo("[ARL][DYNAMIC_CONTACT_PREPARED] " + contact);
                    }
                    catch (RunPreparationRejectedException)
                    {
                        // Post-join native geometry must agree with the qualified projection.
                        // A rejected commit is restored and rebuilt, never repeatedly re-seeded.
                        _foundationPoseQualified = false;
                        throw;
                    }
                }
            }
            private bool EnvironmentReady => _legChain != null && (_pelvisWithContact
                ? (_legChain.DynamicContactSelected ? _legChain.DynamicContactMatchesScope(_pelvisScope) : !_pelvisTest.Session.Started && _legChain.FreeSpaceReady)
                : !_legChain.DynamicContactSelected && _legChain.FreeSpaceReady);
            public bool Healthy => _proxy != null && _proxy.DriveEnabled && _proxy.ControlState.FiniteState && _proxy.PelvisReceiverControl.Finite &&
                (_pelvisWithLegs ? (_proxy.ControlPolicy.UseDynamicTorsoRecovery &&
                    _proxy.ControlPolicy.HipGoalGateOnlyHip &&
                    _proxy.ControlPolicy.UseCoherentHipNormalReference &&
                    _proxy.ControlPolicy.HipNormalSampleAgePrediction == (_proxy.PelvisReceiverControl.Arm == PelvisDynamicReceiverIsolation.DynamicLegArmA) &&
                    _legChain != null && EnvironmentReady && !_legChain.AnyDriveAborted &&
                    _legChain.FootRelativeReferenceMatches(true) &&
                    (!_legChain.DynamicParentsActive || _legChain.HipNormalReferenceMatches(_proxy.ControlPolicy.UseCoherentHipNormalReference, _proxy.ControlPolicy.HipNormalSampleAgePrediction)) &&
                    (!_pelvisTest.Session.Started || _legChain.DynamicParentsActive)) : _legChain == null);
            public string Issue
            {
                get
                {
                    if (_proxy == null) return "RECEIVER_MISSING";
                    if (_pelvisWithLegs && _legChain != null)
                    {
                        if (!_proxy.ControlPolicy.UseDynamicTorsoRecovery || !_proxy.ControlPolicy.HipGoalGateOnlyHip ||
                            !_proxy.ControlPolicy.UseCoherentHipNormalReference ||
                            _proxy.ControlPolicy.HipNormalSampleAgePrediction != (_proxy.PelvisReceiverControl.Arm == PelvisDynamicReceiverIsolation.DynamicLegArmA) ||
                            (_legChain.DynamicParentsActive && !_legChain.HipNormalReferenceMatches(_proxy.ControlPolicy.UseCoherentHipNormalReference, _proxy.ControlPolicy.HipNormalSampleAgePrediction)))
                            return "HIP_NORMAL_REFERENCE_V04800_POLICY_CONTRACT_LOST";
                        if (_legChain.AnyDriveAborted)
                        {
                            string primary = _legChain.PrimaryReport?.DriveAbortReason;
                            string secondary = _legChain.SecondaryReport?.DriveAbortReason;
                            if (!string.IsNullOrEmpty(primary)) return primary;
                            if (!string.IsNullOrEmpty(secondary)) return secondary;
                            return "LEG_DRIVE_ABORT";
                        }
                        if (!EnvironmentReady) return _pelvisWithContact ? "DYNAMIC_CONTACT_CONTRACT_LOST | " + _legChain.DynamicContactBoundarySummary() : "DYNAMIC_LEG_FREE_SPACE_CONTRACT_LOST | " + _legChain.FreeSpaceBoundarySummary();
                        if (!_legChain.FootRelativeReferenceMatches(true))
                            return "FOOT_REFERENCE_V04730_BILATERAL_CONTRACT_LOST";
                        if (_pelvisTest.Session.Started && !_legChain.DynamicParentsActive) return "DYNAMIC_LEG_DRIVE_LOST";
                    }
                    return _proxy?.PelvisReceiver?.Issue;
                }
            }
            public string PreparationDependency => PelvisRunScopes.HasHipCoupling(_pelvisScope) && _legChain != null
                ? _legChain.HipPreparationDependency : null;
            public bool Ready => _proxy != null && _proxy.PelvisReceiverReady && (!_pelvisWithLegs ||
                (_legChain != null && _legChain.DynamicParentsActive && (!_pelvisWithContact || _legChain.DynamicContactMatchesScope(_pelvisScope))));
            public bool Tracing => _proxy != null && _proxy.TraceEnabled && _proxy.PelvisReceiver.TraceRunning &&
                (!_pelvisWithLegs || (_legChain != null && _legChain.TraceFullyEnabled));
            public string ReadinessSummary() => "passiveResolved=" + (_proxy?.PelvisReceiver?.PassiveResolved ?? 0) +
                " | " + (_legChain?.HipJoinPreparationSummary() ?? "hipJoinPreparation=NOT_BUILT") +
                " | legReferenceBound=" + (_proxy != null && _proxy.LegParentReferenceBound) +
                " | legsJoined=" + (_pelvisWithLegs && _legChain != null && _legChain.DynamicParentsActive) +
                " | footStepAttribution=READ_ONLY_V04710" +
                " | kneeLandingPreparationArm=" + PelvisDynamicReceiverIsolation.UsesKneeLandingPreparation(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | hipLandingPreparationArm=" + PelvisDynamicReceiverIsolation.UsesHipLandingPreparation(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | footRelativeReference=" + (_pelvisWithLegs ? FootRelativeReference.ArmB : "NOT_BUILT") +
                " | footReferenceBilateralMatched=" + (_legChain != null && _legChain.FootRelativeReferenceMatches(true)) +
                " | torsoRecoveryPolicy=" + (_proxy != null && _proxy.ControlPolicy.UseDynamicTorsoRecovery ? DynamicTorsoRecoveryGate.DynamicPolicy : DynamicTorsoRecoveryGate.LegacyPolicy) +
                " | hipGoalGate=" + (_pelvisWithLegs ? (_proxy != null && _proxy.ControlPolicy.HipGoalGateOnlyHip ? "HIP_ONLY_KEEP_KNEE" : "HIP_AND_KNEE") : "LEGACY_SCOPE") +
                " | hipNormalReference=" + HipNormalReference.ArmFor(_pelvisWithLegs && _proxy != null && _proxy.ControlPolicy.UseCoherentHipNormalReference,
                    _pelvisWithLegs && _proxy != null && _proxy.ControlPolicy.HipNormalSampleAgePrediction) +
                " | hipNormalRecoveryHandoff=" + (_pelvisWithLegs ? HipCompositeReferenceShockAbsorberIsolation.NormalRecoveryHandoffMode : "NOT_BUILT") +
                " | hipAngularControllerReaction=" + PelvisDynamicReceiverIsolation.HipReactionName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | hipNormalParentPolicy=" + PelvisDynamicReceiverIsolation.HipNormalParentName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | parentNormalReference=" + (_proxy != null && PelvisDynamicReceiverIsolation.IsDynamicHipArm(_proxy.PelvisReceiverControl.Arm) ? "BOUNDED_V041220" : "OFF_OTHER_SCOPE") +
                " | referencePreparation=" + PelvisDynamicReceiverIsolation.ReferencePreparationName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | normalBudget=" + PelvisDynamicReceiverIsolation.NormalBudgetName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | normalFeedback=" + PelvisDynamicReceiverIsolation.NormalFeedbackName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) +
                " | comDeficitFeedbackEnabled=" + (_proxy != null && PelvisDynamicReceiverIsolation.IsDynamicHipArm(_proxy.PelvisReceiverControl.Arm)) +
                " | referenceBudget=" + (_proxy?.PelvisReceiver?.ReferenceBudgetMode ?? "<none>") +
                " | referencePlanner=" + (_proxy?.PelvisReceiver?.ReferencePlannerMode ?? "<none>") + " | sameInputComparison=" + _pelvisWithLegs + "/scope=PELVIS_PLANNER_REFERENCE_ONLY" +
                (_pelvisWithLegs && _legChain != null ? " | " + (_pelvisWithContact ? _legChain.DynamicContactBoundarySummary() : _legChain.FreeSpaceBoundarySummary()) : "");
            public void BeginTrace()
            {
                _proxy.SetTrace(true);
                if (_pelvisWithLegs) _legChain.SetTrace(true);
            }
            public string QuiesceAndCapture(bool started, string header, StringBuilder cleanup, PelvisStopTiming timing)
            {
                StopTraceOwners(_proxy != null && _proxy.TraceEnabled,
                    _pelvisWithLegs && _legChain != null && _legChain.TraceEnabled, "PELVIS_TRACE_FINALIZE_FAILED");
                string recovery, legs;
                long stamp = timing.Stamp();
                try
                {
                    recovery = _proxy?.TorsoRecoverySummary ?? "TORSO_RECOVERY=UNAVAILABLE";
                    legs = _pelvisWithLegs ? CaptureDynamicLegResult(started) : "legsFeet=NOT_BUILT";
                }
                finally { timing.AddCaptureText(stamp); }
                if (_legChain != null) cleanup.AppendLine(_legChain.SetDrive(false));
                if (_proxy != null) cleanup.AppendLine(_proxy.QuiescePelvisReceiverPreserveTrace());
                string native = "<no-native>";
                bool nativeReadback = _proxy != null && _proxy.TryGetPelvisReceiverNativeState(out native);
                bool ready = started && _proxy != null && _proxy.PelvisReceiver.ExposureReady && nativeReadback;
                stamp = timing.Stamp();
                try
                {
                    return (started ? "resultScope=COMPLETED_RUN" : "resultScope=REJECTED_SETUP") + " | " + header +
                        " | RECEIVER_EXPOSURE_DATASET_READY=" + ready + " | RECEIVER_TRACKING_DATASET_READY=" +
                        (ready && _proxy.PelvisReceiver.TrackingComplete) + " | scope=" + Scope + " | HipReaction=" + (PelvisRunScopes.HasHipCoupling(_pelvisScope) ? "TRANSLATION_AT_HIP_ANCHORS" : "NOT_ROUTED") + " | hipAngularControllerReaction=" + PelvisDynamicReceiverIsolation.HipReactionName(_proxy == null ? null : _proxy.PelvisReceiverControl.Arm) + " | torsoGravity=OFF\n" +
                        "PELVIS_LEG_REFERENCE_DATASET_READY=" + (ready && _proxy.PelvisReceiver.ParentReferenceReady) + " | scope=VIRTUAL_BILATERAL_HIP_REFERENCE_ONLY\n" +
                        (_proxy?.PelvisReceiver?.GetDetails() ?? "<no-receiver>") + "\n" + native +
                        "\n" + recovery + "\n[TORSO_AT_FINALIZE]\n" + (_proxy?.Report?.GetConsoleSummary() ?? "<not-built>") + "\n" + legs;
                }
                finally { timing.AddCaptureText(stamp); }
            }
            private static string CaptureDynamicLegResult(bool started)
            {
                if (_legChain == null) return PelvisRunScopes.Dataset(_pelvisScope) + "=False | legs=<missing>";
                bool ready = started && _proxy != null && _proxy.PelvisReceiver.ExposureReady && _legChain.SharedTraceContextReady && _legChain.DynamicParentsActive && (_pelvisWithContact ? _legChain.DynamicContactMatchesScope(_pelvisScope) : _legChain.FreeSpaceReady) && !_legChain.AnyDriveAborted &&
                    _legChain.BilateralReport.ClockParityPass && FootRunSafety(_legChain.PrimaryFootReport) && FootRunSafety(_legChain.SecondaryFootReport);
                return _legChain.HipJoinPreparationSummary() + "\n" + (_pelvisWithContact ? _legChain.DynamicContactEvidence(ready, _pelvisScope) : "DYNAMIC_LEG_FREE_SPACE_DATASET_READY=" + ready + " | scope=NO_CONTACT_NO_GRAVITY_NO_HIP_REACTION | loadedSupportCertified=False\n" +
                    _legChain.FreeSpaceBoundarySummary()) + "\n" + _legChain.DynamicParentSummary() + (PelvisRunScopes.HasHipCoupling(_pelvisScope) ? "\n[HIP_ANCHOR_PAIR_AT_FINALIZE]\n" + _legChain.HipAnchorPairDetails() :
                    PelvisRunScopes.HasUpperWeight(_pelvisScope) ? "\n[HIP_WRENCH_INPUT_AUDIT_AT_FINALIZE]\n" + _legChain.HipPelvisLoadPath.GetDetails() : "") +
                    "\n[PRIMARY_LEG_AT_FINALIZE]\n" + _legChain.PrimaryReport.GetFullText() +
                    "\n[SECONDARY_LEG_AT_FINALIZE]\n" + _legChain.SecondaryReport.GetFullText() +
                    "\n[PRIMARY_FOOT_AT_FINALIZE]\n" + _legChain.PrimaryFootReport.GetFullText(_pelvisWithContact) +
                    "\n[SECONDARY_FOOT_AT_FINALIZE]\n" + _legChain.SecondaryFootReport.GetFullText(_pelvisWithContact);
            }
            public bool Restore(StringBuilder cleanup)
            {
                try { return RestorePelvisTestSafeState(cleanup); }
                catch (Exception e)
                {
                    _cleanupPending = true;
                    cleanup.AppendLine("RESTORE_EXCEPTION=" + e.GetType().Name);
                    cleanup.AppendLine(RollbackInternal("RECEIVER_RESTORE_EXCEPTION"));
                    return false;
                }
            }
            public string LiveDetails() => (_proxy?.PelvisReceiver?.GetDetails() ?? "<no-receiver>") + "\n" + (_proxy?.TorsoRecoverySummary ?? "<no-recovery>") + "\n" + (_proxy?.GetPelvisReceiverNativeState() ?? "<no-native>") +
                (_pelvisWithLegs ? "\n" + (_legChain?.DynamicParentSummary() ?? "<no-legs>") + (_pelvisWithContact && _legChain != null ? "\n" + _legChain.DynamicContactBoundarySummary() : "") : "");
            public string Notice() => _automaticStop.Status();
            public void BeginNoticeSession(string stopCommand) { _automaticStop.BeginDriveSession(stopCommand); }
            public void AutomaticStop(string reason) { RecordAutomaticStop("PELVIS_BUNDLE", reason); }
            public void Emit(string text, bool warning, bool deferred, PelvisStopTiming timing=null)
            {
                if (deferred) _completedOutput.Enqueue(text, timing);
                else if (timing!=null) DeferredStopOutput.Write(text, timing, _logger==null ? null : _logger.LogInfo);
                else if (warning) _logger?.LogWarning(text);
                else _logger?.LogInfo(text);
            }
            public void ShowStatus(string text) { try { ActiveRagdollConsolePatch.TryPrintGame(text); } catch { } }
            public bool WriteReports(PelvisStopTiming timing,string expectedSnapshot) => WriteAllReports(timing,expectedSnapshot);
        }

    }
}
