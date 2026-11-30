using System;
using MakemitAGA.ActiveRagdollLab.Model;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    /// <summary>
    /// ARL v0.4.7 per-foot stance-only authorized contact lifecycle.
    ///
    /// v0.4.5 proved that the source animation provides repeatable STANCE/SWING phase evidence while
    /// v0.4.4 proved that keeping both Foot colliders planted through native walking is invalid.  This
    /// layer therefore reuses the frozen v0.4.5 classifier as a phase witness and the closed v0.4.1-v0.4.4
    /// exact-support contact stack as the mechanical primitive, to grant formal stance contact on an exact currently-qualified static support Collider.
    /// v154 gives the right Foot a separate, unloaded approach window on the pinned Main Box.
    ///
    /// Important timing rule: the first strong swing sample changes the gait state to TRANSITION_TO_SWING;
    /// this lifecycle sees that state in the same FixedUpdate and disables the Foot Collider before the
    /// remaining Foot controller / Unity physics step. Both current Hip arms qualify Box geometry
    /// concurrently with the stance debounce. v111 A retains v110 B strict missed-entry locking;
    /// B may requalify the same confirmed candidate after a quiet shallow hold. Unrecovered misses
    /// continue to invalidate entry evidence. Legacy scopes retain serial qualification.
    ///
    /// This class does not apply force/torque, does not raycast, does not alter gait thresholds and does not
    /// relax any existing Foot/Knee hard gate.  It only orchestrates the already-qualified contact shadow.
    /// </summary>
    internal sealed partial class FootStanceOnlyAuthorizedContactLifecycle
    {
        internal const string Mode = "STANCE_ONLY_AUTHORIZED_FOOT_CONTACT_LIFECYCLE_V0470_HOTFIX_V04161_ACTIVATION_READINESS";
        internal const float MinQualifiedStanceHoldSeconds = 0.08f;
        internal const int MinContactActivations = 2;
        internal const int MinContactReleases = 1;
        internal const int MinActiveSamples = 10;
        // v0.4.16.1: an exact support identity may remain historically qualified while the physical
        // sole is still catching up to the source pose.  Require two consecutive current-geometry-ready
        // FixedUpdates before enabling the collider so the first collision callback cannot inherit a
        // known-invalid support-normal witness from the activation boundary.
        internal const int MinActivationGeometryReadySamples = OrdinaryFootEntry.RequiredGeometrySamples;

        private const string StateDisabled = "DISABLED";
        private const string StateWaiting = "WAIT_STANCE";
        private const string StateQualifying = "QUALIFY_STANCE_IDENTITY";
        private const string StatePrepared = "PREPARED_CONTACT_OFF";
        private const string StateActive = "STANCE_CONTACT_ACTIVE";
        private const string StateInvalid = "INVALID";

        private bool _enabled;
        private bool _finite = true;
        private string _invalidReason;
        private string _state = StateDisabled;
        private string _lastReason = "<none>";
        internal bool ReleasedToSwing => _lastReason == "RELEASE_ON_TRANSITION_TO_SWING";
        private float _qualifiedStanceSeconds;
        private int _qualifiedStanceColliderId;
        private int _preparedColliderId;

        private int _fixedSamples;
        private int _activeSamples;
        private int _contactActivations;
        private int _prepareCount;
        private int _preparedReuseCount;
        private int _surfaceReprepareCount;
        private int _releaseCount;
        private int _transitionReleaseCount;
        private int _swingReleaseCount;
        private int _identityLossReleaseCount;
        private int _surfaceChangeReleaseCount;
        private int _identityRejectSamples;
        private int _activationGeometryRejectSamples;
        private int _activationGeometryReadySamples;
        private int _nonStanceActiveSamples;
        private int _enableFailures;
        private int _disableFailures;
        private int _firstContactFixed;
        private int _lastContactFixed;
        private int _lastReleaseFixed;

        internal bool Enabled => _enabled;
        internal bool Finite => _finite;

        internal void SetEnabled(bool enabled, FootQualifiedContactShadow shadow, BoxCollider footCollider, FootAnkleFoundationReport report)
        {
            _enabled = enabled;
            AwaitingFormalCallback = false;
            if (!enabled)
            {
                ContactDisabled(report);
                Retention.DisableSelection();
                Precontact.Select(RightFootPrecontact.Mode.Off);
                _continuousEntry = _entryRecovery = false;
            }
            ResetStanceHold();
            _finite = true;
            _invalidReason = null;
            _state = enabled ? StateWaiting : StateDisabled;
            _lastReason = enabled ? "WAITING_FOR_CONFIRMED_STANCE" : "DISABLED";
            _preparedColliderId = 0;

            if (!enabled && shadow != null)
                shadow.SetArmA(footCollider, report);
            CopyToReport(report);
        }

        internal void ResetTrace(FootAnkleFoundationReport report)
        {
            Precontact.ResetTrace();
            Retention.ResetTrace();
            PrecontactProof=default;
            PrecontactEventOrigin = 0;
            ResetEntryTrace();
            _fixedSamples = 0;
            _activeSamples = 0;
            _contactActivations = 0;
            _prepareCount = 0;
            _preparedReuseCount = 0;
            _surfaceReprepareCount = 0;
            _releaseCount = 0;
            _transitionReleaseCount = 0;
            _swingReleaseCount = 0;
            _identityLossReleaseCount = 0;
            _surfaceChangeReleaseCount = 0;
            _identityRejectSamples = 0;
            _activationGeometryRejectSamples = 0;
            _nonStanceActiveSamples = 0;
            _enableFailures = 0;
            _disableFailures = 0;
            _firstContactFixed = 0;
            _lastContactFixed = 0;
            _lastReleaseFixed = 0;
            // The next formal decision uses the live hold, identity and geometry across trace boundaries.
            CopyToReport(report);
        }

        internal bool Step(
            bool traceEnabled,
            int fixedSequence,
            float fixedDeltaTime,
            string gaitState,
            bool strongStanceSample,
            bool identityCurrentQualified,
            int identityColliderId,
            string identityColliderPath,
            Collider currentGroundCollider,
            FootQualifiedContactShadow shadow,
            BoxCollider footCollider,
            Transform sourceRoot,
            FootAnkleFoundationReport report,
            FootSupportSurfaceIsolation supportSurface = null,
            EntryContext entryContext = default, FootStanceContactFrictionIsolation friction = null)
        {
            Precontact.BeginEntryAudit(fixedSequence, traceEnabled, _entryMissCounted);
            bool pending = false;
            bool ok = StepCore(traceEnabled, fixedSequence, fixedDeltaTime, gaitState, strongStanceSample, identityCurrentQualified,
                identityColliderId, identityColliderPath, currentGroundCollider, shadow, footCollider, sourceRoot, report,
                supportSurface, entryContext, friction, ref pending);
            if (ok && _enabled && _continuousEntry && Precontact.Selected != RightFootPrecontact.Mode.Off)
                ok = FinishPrecontact(pending, fixedSequence, currentGroundCollider, shadow, footCollider, sourceRoot, report, friction);
            if (ok && Retention.Physical && !Retention.Pending &&
                (OrdinaryEnabledThisStep || RecoveryEnabledThisStep))
            {
                Retention.EndWindow(LeftReleaseContact.End.Handoff, RetentionFrame);
                AwaitingFormalCallback = true;
            }
            if (Retention.FollowingFormal && (shadow == null || !shadow.Active || UnloadedCollider))
                Retention.EndFormal(RetentionFrame);
            if (UnloadedCollider) AwaitingFormalCallback = true;
            else if (shadow == null || !shadow.Active) AwaitingFormalCallback = false;
            if (ok && Retention.Physical && !Retention.Pending && (FirstMissThisStep || _entryWindowMissed))
                ok = CloseRetention(LeftReleaseContact.End.Miss, shadow, report);
            if (!ok && Retention.Physical) CloseRetention(LeftReleaseContact.End.Fault, shadow, report);
            if (!ok && Precontact.Tracking)
                ClosePrecontact(RightFootPrecontact.End.Fault, fixedSequence, shadow, report);
            Precontact.CrossingDecision(fixedSequence, ok, OrdinaryEnabledThisStep, RecoveryEnabledThisStep, FirstMissThisStep);
            Precontact.CompleteEntryAudit(ok, OrdinaryEnabledThisStep, RecoveryEnabledThisStep, FirstMissThisStep,
                FirstMissDepthFixed, _entryWindowMissed, PrecontactEventOrigin,
                shadow != null && shadow.Active && !UnloadedCollider);
            if (report != null)
            {
                report.PrecontactColliderActive = Precontact.Physical;
                report.LeftReleaseColliderActive = Retention.Physical;
            }
            return ok;
        }

        private bool StepCore(
            bool traceEnabled,
            int fixedSequence,
            float fixedDeltaTime,
            string gaitState,
            bool strongStanceSample,
            bool identityCurrentQualified,
            int identityColliderId,
            string identityColliderPath,
            Collider currentGroundCollider,
            FootQualifiedContactShadow shadow,
            BoxCollider footCollider,
            Transform sourceRoot,
            FootAnkleFoundationReport report,
            FootSupportSurfaceIsolation supportSurface,
            EntryContext entryContext, FootStanceContactFrictionIsolation friction, ref bool pending)
        {
            EntrySample = new OrdinaryFootEntry.Sample { Local = fixedSequence };
            DiagnosticEntryGeometry = default;
            FirstMissThisStep = OrdinaryEnabledThisStep = RecoveryEnabledThisStep = false;
            if (!_enabled)
            {
                CopyToReport(report);
                return true;
            }
            if (!_finite || shadow == null || footCollider == null)
            {
                Invalidate(_invalidReason ?? "STANCE_CONTACT_DEPENDENCY_MISSING", report);
                return false;
            }

            if (traceEnabled) _fixedSamples++;
            if (!IsFinite(fixedDeltaTime) || fixedDeltaTime <= 0f)
            {
                Invalidate("STANCE_CONTACT_INVALID_FIXED_DT", report);
                return false;
            }
            float dt = fixedDeltaTime;
            bool entryInactive = !shadow.Active || UnloadedCollider;
            bool measureRelease = Retention.Left && shadow.Active && gaitState == FootGameNativeLocomotionPhaseObserver.StateToSwing;
            if (_continuousEntry && (entryInactive || measureRelease))
            {
                // Observe the approach before the strong-STANCE filter, using the already-selected Box only.
                // Invalid pre-candidate evidence is diagnostic; actual admission still fails closed below.
                if (entryContext.FixedSequence != fixedSequence) entryContext = default;
                bool captureHistory = traceEnabled && EntryHistoryAvailable;
                entryContext.DecompositionValid &= captureHistory;
                _entryGeometry = CaptureEntryGeometry(footCollider, supportSurface,
                    currentGroundCollider != null ? currentGroundCollider.GetInstanceID() : 0, entryContext, dt);
                _entryGeometryFixed = fixedSequence;
                _entryGeometryAtEnable = false;
                if (traceEnabled)
                {
                    DiagnosticEntryGeometry = _entryGeometry;
                    // A missing current ray identity must not hide height relative
                    // to the owner's already-validated controlled Box. This second
                    // query runs only when the original path read NO corners;
                    // never copy it back into _entryGeometry or grant contact.
                    if (!_entryGeometry.Valid && _entryGeometry.Issue == "CONTROLLED_BOX_REQUIRED" && supportSurface != null)
                    {
                        var diagnostic = CaptureEntryGeometry(footCollider, supportSurface, supportSurface.SelectedId, entryContext, dt);
                        diagnostic.DiagnosticSelectedBox = true;
                        DiagnosticEntryGeometry = diagnostic;
                    }
                }
                if (captureHistory && entryInactive) RecordEntryHistory(fixedSequence, dt, gaitState, strongStanceSample, identityCurrentQualified, _entryGeometry);
            }
            if (Retention.Left && (measureRelease || Retention.Physical))
            {
                var g = _entryGeometry;
                RetentionFrame.Footprint = g.Valid && g.MotionValid && g.LowestMotionValid && g.FullFootprint &&
                    !g.DiagnosticSelectedBox && g.SupportId == RetentionFrame.Floor && _entryGeometryFixed == fixedSequence;
                RetentionFrame.Min = g.MinClearance;
                RetentionFrame.CornerV = g.LowestCornerNormalVelocity;
                if (Retention.Physical)
                {
                    var reason = Retention.Advance(RetentionFrame);
                    if (reason != LeftReleaseContact.End.None && !CloseRetention(reason, shadow, report)) return false;
                    if (reason == LeftReleaseContact.End.Fault)
                    { Invalidate("LEFT_RELEASE_UNVERIFIED_PREVIOUS_SOLVE", report); return false; }
                    if (Retention.Physical && !ValidatePrecontactFriction(friction, currentGroundCollider, footCollider, report)) return false;
                }
            }
            if (_continuousEntry && !UpdatePrecontact(fixedSequence, gaitState, currentGroundCollider, shadow,
                footCollider, supportSurface, report, entryContext, ref pending)) return false;
            bool confirmedStance = string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateStance, StringComparison.Ordinal);
            bool transitionToSwing = string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateToSwing, StringComparison.Ordinal);
            bool swing = string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateSwing, StringComparison.Ordinal);
            bool anyTransition = string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateToSwing, StringComparison.Ordinal) ||
                                 string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateToStance, StringComparison.Ordinal);

            if (shadow.Active && !UnloadedCollider)
            {
                // Contact authority is stricter than the hysteretic phase label: the current source/sole sample
                // must still satisfy the frozen strong-STANCE predicate. The first sample that leaves that
                // predicate releases contact even if the classifier remains STANCE_CANDIDATE inside hysteresis.
                if (!confirmedStance || !strongStanceSample)
                {
                    bool retained = transitionToSwing && Retention.Propose(RetentionFrame);
                    if (retained && !ValidatePrecontactFriction(friction, currentGroundCollider, footCollider, report)) return false;
                    if (!retained && !ReleasePreparedContact(shadow, report, out string releaseError))
                    {
                        _disableFailures++;
                        Invalidate("STANCE_CONTACT_RELEASE_FAILED:" + Clean(releaseError), report);
                        return false;
                    }
                    _releaseCount++;
                    _lastReleaseFixed = fixedSequence;
                    if (transitionToSwing || anyTransition) _transitionReleaseCount++;
                    if (swing) _swingReleaseCount++;
                    _state = StatePrepared;
                    _lastReason = transitionToSwing ? "RELEASE_ON_TRANSITION_TO_SWING" : (swing ? "RELEASE_ON_SWING" : (!strongStanceSample ? "RELEASE_ON_STRONG_STANCE_EXIT" : "RELEASE_ON_NON_STANCE"));
                    LogEvent("[ARL][STANCE_CONTACT_V0470] side=" + Clean(report != null ? report.Side : null) +
                                           " | action=RELEASE | fixed=" + fixedSequence + " | gait=" + Clean(gaitState) +
                                           " | reason=" + _lastReason + " | authId=" + _preparedColliderId);
                    ResetStanceHold();
                    CopyToReport(report);
                    return true;
                }

                if (!IdentityMatchesPrepared(identityCurrentQualified, identityColliderId, currentGroundCollider, shadow))
                {
                    bool surfaceChanged = identityColliderId != 0 && _preparedColliderId != 0 && identityColliderId != _preparedColliderId;
                    if (!ReleasePreparedContact(shadow, report, out string releaseError))
                    {
                        _disableFailures++;
                        Invalidate("STANCE_CONTACT_IDENTITY_RELEASE_FAILED:" + Clean(releaseError), report);
                        return false;
                    }
                    _releaseCount++;
                    _lastReleaseFixed = fixedSequence;
                    if (surfaceChanged) _surfaceChangeReleaseCount++;
                    else _identityLossReleaseCount++;
                    _lastReason = surfaceChanged ? "RELEASE_ON_SUPPORT_ID_CHANGE" : "RELEASE_ON_IDENTITY_LOSS";
                    _state = StatePrepared;
                    LogIdentityRelease(fixedSequence, gaitState, identityCurrentQualified, identityColliderId, currentGroundCollider, shadow, report);
                    ResetStanceHold();
                    CopyToReport(report);
                    return true;
                }

                if (traceEnabled)
                {
                    _activeSamples++;
                    _lastContactFixed = fixedSequence;
                    if (!confirmedStance || !strongStanceSample) _nonStanceActiveSamples++;
                }
                _state = StateActive;
                _lastReason = "STANCE_CONTACT_HELD";
                CopyToReport(report);
                return true;
            }

            // Both current Hip arms accumulate identity/geometry during strong landing evidence;
            // only confirmed STANCE can enable contact. Other scopes retain the serial historical hold.
            bool landingCandidate = confirmedStance || (_continuousEntry &&
                string.Equals(gaitState, FootGameNativeLocomotionPhaseObserver.StateToStance, StringComparison.Ordinal));
            if (!landingCandidate || !strongStanceSample)
            {
                ResetStanceHold();
                _state = shadow.Prepared ? StatePrepared : StateWaiting;
                _lastReason = swing ? "SWING_CONTACT_OFF" : (anyTransition ? "TRANSITION_CONTACT_OFF" : (!strongStanceSample ? "STRONG_STANCE_SAMPLE_REQUIRED" : "WAITING_FOR_CONFIRMED_STANCE"));
                CopyToReport(report);
                return true;
            }

            // Confirmed stance still needs an exact v0.4.0 current identity witness before contact is eligible.
            if (!identityCurrentQualified || identityColliderId == 0 || currentGroundCollider == null || currentGroundCollider.GetInstanceID() != identityColliderId)
            {
                if (traceEnabled) _identityRejectSamples++;
                ResetStanceHold();
                _state = StateQualifying;
                _lastReason = "STANCE_IDENTITY_NOT_CURRENTLY_QUALIFIED";
                CopyToReport(report);
                return true;
            }

            if (_qualifiedStanceColliderId != identityColliderId)
            {
                _qualifiedStanceColliderId = identityColliderId;
                _qualifiedStanceSeconds = 0f;
                _activationGeometryReadySamples = 0;
                _entryWindowMissed = _entryMissCounted = false;
                ResetEntryRecoveryHold();
            }
            else
            {
                _qualifiedStanceSeconds += dt;
            }

            _state = StateQualifying;
            if (!_continuousEntry)
            {
                _entryGeometry = CaptureEntryGeometry(footCollider, supportSurface, identityColliderId);
                _entryGeometryFixed = fixedSequence;
                _entryGeometryAtEnable = false;
            }
            if (_continuousEntry)
            {
                if (!ContinuousEntryReady(confirmedStance, ActivationGeometryReady(report, identityColliderId, currentGroundCollider),
                    fixedSequence, dt, gaitState, report))
                {
                    CopyToReport(report);
                    return _finite;
                }
            }
            else
            {
                _lastReason = "STANCE_IDENTITY_HOLD";
                if (_qualifiedStanceSeconds < MinQualifiedStanceHoldSeconds)
                {
                    _activationGeometryReadySamples = 0;
                    CopyToReport(report);
                    return true;
                }

                // v0.4.16.1 activation-readiness hotfix.  Contact identity is intentionally not sufficient here:
                // v0.4.16 exposed a landing where the same floor identity was valid but the physical Foot sole was
                // still ~0.11 m away from its target and the five-point support geometry stayed invalid for three
                // collision callbacks.  Gate only the OFF->ON transition on the current physical sole witness.
                // Once contact is active, the existing lifecycle/reaction observers retain their original semantics.
                bool activationGeometryReady = ActivationGeometryReady(report, identityColliderId, currentGroundCollider);
                if (!activationGeometryReady)
                {
                    if (traceEnabled) _activationGeometryRejectSamples++;
                    _activationGeometryReadySamples = 0;
                    _state = StateQualifying;
                    _lastReason = "STANCE_ACTIVATION_GEOMETRY_NOT_READY";
                    CopyToReport(report);
                    return true;
                }

                _activationGeometryReadySamples++;
                if (_activationGeometryReadySamples < MinActivationGeometryReadySamples)
                {
                    _state = StateQualifying;
                    _lastReason = "STANCE_ACTIVATION_GEOMETRY_READY_HOLD";
                    CopyToReport(report);
                    return true;
                }

            } // legacy serial qualification

            if (!EnableSupport(identityColliderId, currentGroundCollider, sourceRoot, shadow, footCollider, report)) return false;

            _contactActivations++;
            _entryGeometryAtEnable = true;
            CommitEntryActivation();
            if (_entryGeometry.Valid)
            {
                _entryEvaluatedActivations++;
                _entryEnabledPenetrationPeak = Mathf.Max(_entryEnabledPenetrationPeak, -_entryGeometry.MinClearance);
            }
            if (_firstContactFixed == 0) _firstContactFixed = fixedSequence;
            _lastContactFixed = fixedSequence;
            _state = StateActive;
            _lastReason = "STANCE_CONTACT_ENABLED";
            LogEvent("[ARL][STANCE_CONTACT_V0470] side=" + Clean(report != null ? report.Side : null) +
                                   " | action=ENABLE | fixed=" + fixedSequence + " | gait=" + Clean(gaitState) +
                                   " | authId=" + identityColliderId + " | holdSec=" + F(_qualifiedStanceSeconds) +
                                   " | geometryReadyHold=" + _activationGeometryReadySamples + "/" + MinActivationGeometryReadySamples +
                                   " | surface=" + Clean(identityColliderPath) + " | entryPolicy=" + EntryPolicy +
                                   " | boxMinMm=" + (_entryGeometry.Valid ? F(_entryGeometry.MinClearance * 1000f) : "NA") +
                                   " | recovered=" + _entryRecoveryPending +
                                   " | entryGeometry=" + EntryGeometryText(_entryGeometry));
            CopyToReport(report);
            return true;
        }

        private bool EnableSupport(int identityColliderId, Collider currentGroundCollider, Transform sourceRoot,
            FootQualifiedContactShadow shadow, BoxCollider footCollider, FootAnkleFoundationReport report)
        {
            // Reuse a prepared exact support whenever the foot returns to the same floor. Reprepare only when the
            // authorized support identity changes. This avoids a full scene-isolation rebuild every stride.
            if (!shadow.Prepared || shadow.AuthorizedColliderId != identityColliderId)
            {
                if (shadow.Prepared && shadow.AuthorizedColliderId != identityColliderId)
                    _surfaceReprepareCount++;

                if (!shadow.PrepareArmB(footCollider, currentGroundCollider, sourceRoot, report, out string prepareError))
                {
                    Invalidate("STANCE_CONTACT_PREPARE_FAILED:" + Clean(prepareError), report);
                    return false;
                }
                _prepareCount++;
                _preparedColliderId = identityColliderId;
            }
            else
            {
                _preparedReuseCount++;
                _preparedColliderId = identityColliderId;
            }

            // Handoff reuses the live pair. Enabling again would clear its current callback receipt.
            if (shadow.Active)
            {
                if (UnloadedCollider && shadow.AuthorizedCollider == currentGroundCollider && shadow.RuntimeContractValid(footCollider)) return true;
                Invalidate("STANCE_CONTACT_LIVE_PAIR_MISMATCH", report);
                return false;
            }
            if (!shadow.EnablePreparedArmB(report, out string enableError))
            {
                _enableFailures++;
                Invalidate("STANCE_CONTACT_ENABLE_FAILED:" + Clean(enableError), report);
                return false;
            }

            return true;
        }

        internal void EndTrace(FootAnkleFoundationReport report)
        {
            CopyToReport(report);
        }

        internal bool QuiescePreserveTrace(FootQualifiedContactShadow shadow, FootAnkleFoundationReport report, out string error)
        {
            error = null;
            if (shadow != null && shadow.Active)
            {
                if (!shadow.DisableColliderPreservePreparation(report, out error))
                    return false;
            }
            ContactDisabled(report);
            Retention.DisableSelection();
            _enabled = false;
            _continuousEntry = _entryRecovery = false;
            ResetEntryRecoveryHold();
            _state = shadow != null && shadow.Prepared ? StatePrepared : StateDisabled;
            _lastReason = "STOP_QUIESCE_CONTACT_OFF_TRACE_PRESERVED";
            CopyToReport(report);
            return true;
        }

        internal void DisableAndReset(FootQualifiedContactShadow shadow, BoxCollider footCollider, FootAnkleFoundationReport report)
        {
            if (shadow != null)
                shadow.SetArmA(footCollider, report);
            ContactDisabled(report);
            Retention.DisableSelection();
            _enabled = false;
            _continuousEntry = _entryRecovery = false;
            _state = StateDisabled;
            _lastReason = "DISABLED";
            ResetStanceHold();
            // Preserve the last authorized support identity in the trace summary after stop. A subsequent
            // SetEnabled() starts a fresh run and clears it.
            CopyToReport(report);
        }

        private bool CloseRetention(LeftReleaseContact.End reason, FootQualifiedContactShadow shadow, FootAnkleFoundationReport report)
        {
            if (Retention.Physical && !ReleasePreparedContact(shadow, report, out string error))
            {
                Invalidate("LEFT_RELEASE_CONTACT_DISABLE_FAILED:" + Clean(error), report);
                return false;
            }
            Retention.EndWindow(reason, RetentionFrame);
            return true;
        }

        internal bool ResolveRetention(bool paired, FootQualifiedContactShadow shadow, FootAnkleFoundationReport report)
        {
            if (!Retention.NeedsPeer) return true;
            if (!paired && Retention.Physical && !ReleasePreparedContact(shadow, report, out string error))
            {
                Invalidate("LEFT_RELEASE_PEER_REJECT_DISABLE_FAILED:" + Clean(error), report);
                return false;
            }
            bool ok = Retention.Resolve(paired);
            if (!ok) Invalidate("LEFT_RELEASE_SOLVE_RECEIPT_MISSING", report);
            if (!Retention.Physical && !shadow.Active) AwaitingFormalCallback = false;
            CopyToReport(report);
            return ok;
        }

        private bool ReleasePreparedContact(FootQualifiedContactShadow shadow, FootAnkleFoundationReport report, out string error)
        {
            return shadow.DisableColliderPreservePreparation(report, out error);
        }

        private bool IdentityMatchesPrepared(bool identityQualified, int identityColliderId, Collider currentGroundCollider, FootQualifiedContactShadow shadow)
        {
            return identityQualified && identityColliderId != 0 && _preparedColliderId != 0 &&
                   identityColliderId == _preparedColliderId && currentGroundCollider != null &&
                   currentGroundCollider.GetInstanceID() == _preparedColliderId &&
                   shadow.AuthorizedColliderId == _preparedColliderId;
        }

        // Event-only diagnostics after the existing release. Geometry qualification loss is distinct from
        // an entity change; these fields expose the frozen predicate without influencing contact authority.
        private void LogIdentityRelease(int fixedSequence, string gaitState, bool identityCurrentQualified,
            int identityColliderId, Collider currentGroundCollider, FootQualifiedContactShadow shadow, FootAnkleFoundationReport report)
        {
            try
            {
                string evidence = report == null ? " | supportEvidence=NA" :
                    " | probeId=" + report.GroundColliderInstanceId + "/hits=" + report.GroundProbeHitCount +
                    "/sameSurface=" + report.GroundFootprintSameSurface + "/static=" + !report.GroundColliderHasAttachedRigidbody +
                    "/minNormalDot=" + F(report.GroundFootprintMinNormalDotReferenceUp) +
                    "/centerClearanceMm=" + F(report.GroundCenterClearanceMeters * 1000f) +
                    "/spreadMm=" + F(report.GroundClearanceSpreadMeters * 1000f) + "/geometryReady=" + report.GroundGeometryReady +
                    " | identityThresholds(hits-minNormalDot-maxAbsCenterMm-maxSpreadMm)=5-" +
                    F(FootGroundContactIdentityQualificationObserver.MinNormalDot) + "-" +
                    F(FootGroundContactIdentityQualificationObserver.MaxAbsClearanceMeters * 1000f) + "-" +
                    F(FootGroundContactIdentityQualificationObserver.MaxSpreadMeters * 1000f);
                LogEvent("[ARL][STANCE_CONTACT_V0470] side=" + Clean(report != null ? report.Side : null) +
                    " | action=RELEASE | fixed=" + fixedSequence + " | gait=" + Clean(gaitState) + " | reason=" + _lastReason +
                    " | authId=" + _preparedColliderId + "/identityId=" + identityColliderId +
                    "/currentGroundId=" + (currentGroundCollider != null ? currentGroundCollider.GetInstanceID() : 0) +
                    "/shadowAuthId=" + (shadow != null ? shadow.AuthorizedColliderId : 0) +
                    "/identityCurrentQualified=" + identityCurrentQualified + evidence);
            }
            catch (Exception) { } // a diagnostic getter/logger failure must not change the completed release
        }

        private void ResetStanceHold()
        {
            ResetEntryRecoveryHold();
            _entryWindowMissed = _entryMissCounted = false;
            _entryGeometry = new EntryGeometry();
            _entryGeometryFixed = 0;
            _entryGeometryAtEnable = false;
            _qualifiedStanceSeconds = 0f;
            _qualifiedStanceColliderId = 0;
            _activationGeometryReadySamples = 0;
        }

        private static bool ActivationGeometryReady(FootAnkleFoundationReport report, int identityColliderId, Collider currentGroundCollider)
        {
            if (report == null || identityColliderId == 0 || currentGroundCollider == null) return false;
            Vector3 normal = report.GroundAverageNormalWorld;
            return report.GroundGeometryReady &&
                   report.GroundFootprintSameSurface &&
                   report.GroundColliderInstanceId == identityColliderId &&
                   currentGroundCollider.GetInstanceID() == identityColliderId &&
                   IsFinite(normal.x) && IsFinite(normal.y) && IsFinite(normal.z) &&
                   normal.sqrMagnitude > 0.00000001f;
        }

        private void Invalidate(string reason, FootAnkleFoundationReport report)
        {
            _finite = false;
            if (string.IsNullOrEmpty(_invalidReason)) _invalidReason = reason;
            _state = StateInvalid;
            _lastReason = reason;
            CopyToReport(report);
        }

        internal void CopyToReport(FootAnkleFoundationReport report)
        {
            if (report == null) return;
            report.PrecontactColliderActive = Precontact.Physical;
            report.LeftReleaseColliderActive = Retention.Physical;
            CopyEntryToReport(report);
            bool traceQualified = _finite && report.ContactEntryEvidenceReady &&
                                  _contactActivations >= MinContactActivations &&
                                  _releaseCount >= MinContactReleases &&
                                  _activeSamples >= MinActiveSamples &&
                                  _nonStanceActiveSamples == 0 &&
                                  _enableFailures == 0 && _disableFailures == 0;

            report.StanceContactLifecycleMode = Mode;
            report.StanceContactLifecycleEnabled = _enabled;
            report.StanceContactLifecycleFinite = _finite;
            report.StanceContactLifecycleInvalidReason = _invalidReason;
            report.StanceContactLifecycleState = _state;
            report.StanceContactLifecycleLastReason = _lastReason;
            report.StanceContactLifecycleQualifiedStanceSeconds = _qualifiedStanceSeconds;
            report.StanceContactLifecycleQualifiedColliderInstanceId = _qualifiedStanceColliderId;
            report.StanceContactLifecycleAuthorizedColliderInstanceId = _preparedColliderId;
            report.StanceContactLifecycleFixedSamples = _fixedSamples;
            report.StanceContactLifecycleActiveSamples = _activeSamples;
            report.StanceContactLifecycleContactActivations = _contactActivations;
            report.StanceContactLifecyclePrepareCount = _prepareCount;
            report.StanceContactLifecyclePreparedReuseCount = _preparedReuseCount;
            report.StanceContactLifecycleSurfaceReprepareCount = _surfaceReprepareCount;
            report.StanceContactLifecycleReleaseCount = _releaseCount;
            report.StanceContactLifecycleTransitionReleaseCount = _transitionReleaseCount;
            report.StanceContactLifecycleSwingReleaseCount = _swingReleaseCount;
            report.StanceContactLifecycleIdentityLossReleaseCount = _identityLossReleaseCount;
            report.StanceContactLifecycleSurfaceChangeReleaseCount = _surfaceChangeReleaseCount;
            report.StanceContactLifecycleIdentityRejectSamples = _identityRejectSamples;
            report.StanceContactLifecycleActivationGeometryRejectSamples = _activationGeometryRejectSamples;
            report.StanceContactLifecycleActivationGeometryReadySamples = _activationGeometryReadySamples;
            report.StanceContactLifecycleNonStanceActiveSamples = _nonStanceActiveSamples;
            report.StanceContactLifecycleEnableFailures = _enableFailures;
            report.StanceContactLifecycleDisableFailures = _disableFailures;
            report.StanceContactLifecycleFirstContactFixed = _firstContactFixed;
            report.StanceContactLifecycleLastContactFixed = _lastContactFixed;
            report.StanceContactLifecycleLastReleaseFixed = _lastReleaseFixed;
            report.StanceContactLifecycleTraceQualified = traceQualified;
            report.StanceContactLifecycleTraceIdentityHoldSeconds = _entryTraceContinuous ? ContinuousIdentityHoldSeconds : MinQualifiedStanceHoldSeconds;
            report.StanceContactLifecycleMinGeometryReadySamples = MinActivationGeometryReadySamples;
            report.StanceContactLifecycleMinActivations = MinContactActivations;
            report.StanceContactLifecycleMinReleases = MinContactReleases;
            report.StanceContactLifecycleMinActiveSamples = MinActiveSamples;
            report.StanceContactLifecycleSummaryGait = report.GameNativeGaitPhaseState;
            report.StanceContactLifecycleSummaryShadowPrepared = report.ContactShadowPrepared;
            report.StanceContactLifecycleSummaryShadowActive = report.ContactShadowActive;
        }

        private static bool IsFinite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
        private static string F(float value) => value.ToString("0.######", System.Globalization.CultureInfo.InvariantCulture);
        private static string Clean(string value)
        {
            if (string.IsNullOrEmpty(value)) return "<none>";
            return value.Replace('\r', ' ').Replace('\n', ' ');
        }
    }
}
