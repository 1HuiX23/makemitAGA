using System;
using System.IO;
using ARL.Contracts;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Gate = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Model just the native collider readback and controller completion. The pair commit,
    // retention policy, deferred left publication and bilateral trace join are production code.
    internal sealed partial class FootAnkleProxyFoundation
    {
        private LeftHandoffAudit _testHandoff;
        private void ConfirmHandoffProposal(in PhysicsStepContext step, bool retained) => _testHandoff?.Confirm(step, retained);
        internal bool TestHandoffTracking => _testHandoff?.Tracking == true;
        private sealed class ReleaseColliderPort { internal bool Active; internal int AuthorizedColliderId; }
        private sealed class ReleaseLifecyclePort
        {
            internal readonly Gate Retention = new Gate();
            internal Gate.Frame RetentionFrame;
            internal bool ReleasedToSwing;
            internal bool UnloadedCollider => Retention.Physical;
            internal bool ResolveRetention(bool paired, ReleaseColliderPort shadow, ReportPort report)
            {
                if (!paired && Retention.Physical) shadow.Active = false;
                return Retention.Resolve(paired);
            }
        }
        private readonly ReleaseLifecyclePort _stanceContactLifecycle = new ReleaseLifecyclePort();
        private readonly ReleaseColliderPort _contactShadow = new ReleaseColliderPort();
        private int LastCompletedControlFixedSequence;
        internal Gate TestRetention => _stanceContactLifecycle.Retention;
        internal bool TestColliderActive => _contactShadow.Active;
        private void UpdateStaticState() { }

        internal static FootAnkleProxyFoundation CreateReleasePort(Gate.Role role, Gate.Frame prior, Trace trace, int side)
        {
            var foot = new FootAnkleProxyFoundation();
            foot.TestRetention.Select(role);
            foot.TestRetention.FormalSolve(prior, true);
            foot.TestRetention.FormalHit(prior.Step, prior.Local, prior.Floor);
            if (role == Gate.Role.Retain) foot._testHandoff = new LeftHandoffAudit();
            foot._contactShadow.Active = true;
            foot._contactShadow.AuthorizedColliderId = prior.Floor;
            foot.CaptureReleasePort(prior, trace, side, true);
            return foot;
        }

        internal void CompleteReleasePort(Gate.Frame at, Trace trace, int side, bool release, bool verify)
        {
            bool wasFormal = _contactShadow.Active && !TestRetention.Physical;
            _stanceContactLifecycle.ReleasedToSwing = release;
            if (release) _contactShadow.Active = TestRetention.Propose(at);
            else if (TestRetention.Physical)
                Check.That(TestRetention.Advance(at) == Gate.End.None, "continuing test window");
            CaptureReleasePort(at, trace, side, wasFormal);
            if (TestRetention.Physical && TestRetention.Pending)
                _testHandoff?.Pre(new LeftHandoffAudit.Row { Frame=at, Phase=LeftHandoffAudit.Phase.Proposal, Origin=at.Local, Authorized=at.Floor });
            if (verify && TestRetention.Physical)
                Check.That(TestRetention.VerifyUnloaded(at.Step, at.Local, true), "unloaded controller receipt for this solve");
        }

        private void CaptureReleasePort(Gate.Frame f, Trace trace, int side, bool wasFormal)
        {
            LastCompletedControlFixedSequence = f.Local;
            _stanceContactLifecycle.RetentionFrame = f;
            bool formal = _contactShadow.Active && !TestRetention.Physical;
            var t = new Trace.Tick {
                Step = f.Step, Local = f.Local, Body = f.Body, Floor = f.Floor, PriorFloor = f.Floor,
                Source = new FootTransitionSource.Sample { Valid = true, Root = f.Root, Continuity = f.Continuity, Clock = f.Source },
                Was = wasFormal, Active = formal, Precontact = TestRetention.Physical, EventFloor = _contactShadow.Active ? f.Floor : 0,
                Phase = formal ? Phase.Stance : Phase.Lift, Fresh = true, Inside = true, Age = f.Age,
                Gait = new FootGaitEvidence(5, true, f.Floor, f.Min, Vector3.up, f.SourceNormal, 1f),
                Motion = "IDLE", ReleaseReason = _stanceContactLifecycle.ReleasedToSwing ? "RELEASE_ON_TRANSITION_TO_SWING" : null
            };
            SubmitTransitionStep(trace, side, t);
        }

        internal void CloseTestFoot()
        {
            _releaseTrace = null;
            _contactShadow.Active = false;
            TestRetention.ClearLive();
        }
    }

    internal sealed partial class SingleLegShadowChain
    {
        internal FootAnkleProxyFoundation ReleaseFoot;
        internal Action<PhysicsStepContext> BrakeEndpoint;
        internal void ObserveCompletedBrakePeer(in PhysicsStepContext step) => BrakeEndpoint?.Invoke(step);
        internal Func<PhysicsStepContext, bool> ReleaseController;
        internal bool CompleteHipControllerStep(PhysicsStepContext step) => ReleaseController(step);
        internal bool NeedsReleasePeer => ReleaseFoot.NeedsReleasePeer;
        internal bool ResolveReleaseContact(PhysicsStepContext step, SingleLegShadowChain peer) =>
            ReleaseFoot.ResolveReleaseContact(step, peer.ReleaseFoot);
        internal bool ReleaseReadyForSolve(in PhysicsStepContext step) => ReleaseFoot.ReleaseReadyForSolve(step);
    }

    internal sealed partial class BilateralLegCoordinator
    {
        private bool DriveEnabled { get; set; } = true;
        private bool AnyDriveAborted { get; set; }
        private string _releaseFailure;
        private void FailCloseStanceContactIsolation(string reason)
        {
            _releaseFailure = reason;
            _primary.ReleaseFoot.CloseTestFoot();
            _secondary.ReleaseFoot.CloseTestFoot();
            DriveEnabled = false;
        }

        private sealed class ReleaseRun
        {
            internal readonly BilateralLegCoordinator Pair = new BilateralLegCoordinator();
            internal readonly SingleLegShadowChain Left = new SingleLegShadowChain();
            internal readonly SingleLegShadowChain Right = new SingleLegShadowChain();
            internal readonly Trace Transition = new Trace();
            internal Gate.Frame LeftAt, RightAt;
            internal bool LeftReleases = true, RightReleases = true, Verify = true;
            internal string Order = "";
            internal ReleaseRun(bool b = true, bool primaryLeft = true)
            {
                Pair._primary = primaryLeft ? Left : Right;
                Pair._secondary = primaryLeft ? Right : Left;
                var prior = LeftReleaseContactContracts.Sample();
                var arm = b ? PelvisDynamicReceiverIsolation.DynamicHipArmB : PelvisDynamicReceiverIsolation.DynamicHipArmA;
                Left.ReleaseFoot = FootAnkleProxyFoundation.CreateReleasePort(Gate.SelectRole(arm, "LEFT"), prior, Transition, 0);
                LeftAt = LeftReleaseContactContracts.Next(prior);
                prior.Body--; prior.Local += 7; // The two local counters need not agree.
                Right.ReleaseFoot = FootAnkleProxyFoundation.CreateReleasePort(Gate.Role.Peer, prior, Transition, 1);
                RightAt = LeftReleaseContactContracts.Next(prior);
                Left.ReleaseController = step => {
                    Order += "L";
                    Left.ReleaseFoot.CompleteReleasePort(LeftAt, Transition, 0, LeftReleases, Verify);
                    return true;
                };
                Right.ReleaseController = step => {
                    Order += "R";
                    Right.ReleaseFoot.CompleteReleasePort(RightAt, Transition, 1, RightReleases, true);
                    return true;
                };
            }
            internal bool Complete(PhysicsStepContext step) => Pair.CompleteHipControllersAndRelease(step, Left, Right);
            internal void Next()
            {
                LeftAt = LeftReleaseContactContracts.Next(LeftAt);
                RightAt = LeftReleaseContactContracts.Next(RightAt);
                LeftReleases = RightReleases = false;
            }
            internal void CheckClosed(string reason)
            {
                Check.That(Pair._releaseFailure == reason && !Pair.DriveEnabled && !Left.ReleaseFoot.TestColliderActive &&
                    !Right.ReleaseFoot.TestColliderActive && !Left.NeedsReleasePeer, "both owners closed before solve: " + reason);
            }
        }

        internal static void RunHipReleaseOrderContracts()
        {
            Check.Run("production DynamicHip dispatch completes both feet and commits before the pelvis pulse", ReleaseCaller);
            Check.Run("A and B pair in the release solve, preserve the 5 mm gate and publish the final left state", ReleasePairs);
            Check.Run("a one-sided release rolls back before solve and still joins both trace receipts", ReleaseWithoutPeer);
            Check.Run("stale or missing unloaded receipts fail closed, including a continuing window", ReleaseReceipts);
            Check.Run("partial controller failure or exception closes the provisional collider on the same solve", ReleaseInterruptions);
        }

        private static void ReleaseCaller()
        {
            string root = LoadTraceContracts.FindRoot(Directory.GetCurrentDirectory()) ?? LoadTraceContracts.FindRoot(AppContext.BaseDirectory);
            Check.That(root != null, "production source tree present");
            string source = File.ReadAllText(Path.Combine(root, "Physics", "BilateralLegCoordinator.cs"));
            int start = source.IndexOf("public void FixedUpdate(PhysicsStepContext", StringComparison.Ordinal);
            int end = source.IndexOf("public string SetDrive(", start, StringComparison.Ordinal);
            string method = source.Substring(start, end - start);
            int cursor = 0;
            foreach (string call in new[] { "_primary.FixedUpdate(", "_secondary?.FixedUpdate(", "_primary.CommitBilateralHipPairs(",
                "_torso.CompleteHipTranslationReaction(", "CompleteHipControllersAndRelease(", "CompleteLandingPulse(", "left.CompleteHandoffHeight(" })
            {
                int at = method.IndexOf(call, StringComparison.Ordinal);
                Check.That(at >= cursor && at == method.LastIndexOf(call, StringComparison.Ordinal), call + " occurs once, in solve order");
                cursor = at + call.Length;
            }
            Check.That(!method.Contains(".ResolveReleaseContact("), "no pre-continuation commit in LegPrepare");
        }

        private static void ReleasePairs()
        {
            foreach (bool b in new[] { false, true })
            foreach (bool primaryLeft in new[] { false, true })
            foreach (float gapMm in new[] { .166719f, 5f, 10.211893f })
            {
                var r = new ReleaseRun(b, primaryLeft);
                r.LeftAt.Gap = gapMm / 1000f;
                bool retained = gapMm <= 5f;
                Check.That(r.Complete(r.LeftAt.Step) && r.Order == (primaryLeft ? "LR" : "RL"), "native continuation order preserved");
                var foot = r.Left.ReleaseFoot;
                Check.That(foot.TestHandoffTracking == retained, "audit sees only the final bilateral commit");
                Check.That(!foot.NeedsReleasePeer && foot.TestColliderActive == retained && !r.Right.ReleaseFoot.TestColliderActive &&
                    foot.TestRetention.Summary().Contains("/paired-eligible-retained=1|" + (retained ? 1 : 0) + "|" + (retained ? 1 : 0)),
                    "same-solve pair, geometry eligibility and physical retention");
                r.Transition.NoteContact(0, r.LeftAt.Step, r.LeftAt.Local, r.LeftAt.Floor, true);
                r.Transition.Seal();
                string report = r.Transition.Summary();
                Check.That(report.Contains("pairs-cuts-rejected-missing-faults-sealedPartial=2|0|0|0|0|0") &&
                    report.Contains("/kind=PairRelease/") && report.Contains("/unmatchedCallbacks=" + (retained ? 0 : 1) + "/"),
                    "pair and unloaded callback agree with the final physical state");
            }
        }

        private static void ReleaseWithoutPeer()
        {
            foreach (bool primaryLeft in new[] { false, true })
            {
                var r = new ReleaseRun(true, primaryLeft) { RightReleases = false };
                Check.That(r.Complete(r.LeftAt.Step) && !r.Left.ReleaseFoot.TestColliderActive && r.Right.ReleaseFoot.TestColliderActive &&
                    r.Left.ReleaseFoot.TestRetention.Summary().Contains("proposed-rejectedByPeer=1|1"), "ordinary unilateral release");
                r.Transition.NoteContact(0, r.LeftAt.Step, r.LeftAt.Local, r.LeftAt.Floor, true);
                r.Transition.Seal();
                string report = r.Transition.Summary();
                Check.That(report.Contains("/kind=SingleRelease/") && report.Contains("/unmatchedCallbacks=1/") &&
                    report.Contains("pairs-cuts-rejected-missing-faults-sealedPartial=2|0|0|0|0|0"), "rolled-back PRE tick delivered exactly once");
            }
            var mismatch = new ReleaseRun();
            mismatch.RightAt.Source.Time += .001f;
            Check.That(mismatch.Complete(mismatch.LeftAt.Step) && !mismatch.Left.ReleaseFoot.TestColliderActive &&
                mismatch.Left.ReleaseFoot.TestRetention.Summary().Contains("proposed-rejectedByPeer=1|1"), "different source cannot authorize a pair");
        }

        private static void ReleaseReceipts()
        {
            var stale = new ReleaseRun();
            var next = LeftReleaseContactContracts.Next(stale.LeftAt);
            Check.That(!stale.Complete(next.Step), "left proposal belongs to the previous solve");
            stale.CheckClosed("LEFT_RELEASE_PAIR_COMMIT_FAILED");

            var missing = new ReleaseRun { Verify = false };
            Check.That(!missing.Complete(missing.LeftAt.Step), "missing first unloaded receipt");
            missing.CheckClosed("LEFT_RELEASE_PAIR_COMMIT_FAILED");

            var r = new ReleaseRun();
            Check.That(r.Complete(r.LeftAt.Step), "window starts");
            r.Next();
            Check.That(r.Complete(r.LeftAt.Step) && r.Left.ReleaseFoot.TestRetention.ReadyForSolve(r.LeftAt.Step),
                "the next solve may continue with its own receipt");
            r.Next(); r.Verify = false;
            Check.That(!r.Complete(r.LeftAt.Step), "an earlier unloaded receipt cannot authorize another solve");
            r.CheckClosed("LEFT_RELEASE_UNVERIFIED_BEFORE_SOLVE");
        }

        private static void ReleaseInterruptions()
        {
            foreach (bool throws in new[] { false, true })
            foreach (bool primaryLeft in new[] { false, true })
            {
                var r = new ReleaseRun(true, primaryLeft);
                var second = r.Pair._secondary;
                var finish = second.ReleaseController;
                bool sawReservation = false;
                second.ReleaseController = step => {
                    finish(step);
                    sawReservation = r.Left.NeedsReleasePeer && r.Left.ReleaseFoot.TestColliderActive;
                    if (throws) throw new InvalidDataException("injected foot failure");
                    return false;
                };
                if (throws) Check.Throws<InvalidDataException>(() => r.Complete(r.LeftAt.Step), "controller exception propagated");
                else Check.That(!r.Complete(r.LeftAt.Step), "incomplete continuation rejected");
                Check.That(sawReservation, "interrupted with an actual reservation");
                r.CheckClosed("HIP_CONTROLLER_CONTINUATION_FAILED");
            }
            var firstFailed = new ReleaseRun();
            int peerReads=0;
            firstFailed.Right.BrakeEndpoint=step => { Check.That(firstFailed.Order=="" && step.Matches(firstFailed.LeftAt.Step),"settled peer read before either continuation"); peerReads++; };
            firstFailed.Left.ReleaseController = step => {
                Check.That(peerReads==1,"the previous solve is observable before a first-leg gate");
                firstFailed.Left.ReleaseFoot.CompleteReleasePort(firstFailed.LeftAt, firstFailed.Transition, 0, true, true);
                return false;
            };
            Check.That(!firstFailed.Complete(firstFailed.LeftAt.Step) && firstFailed.Order == "", "first-leg failure never runs the other leg");
            firstFailed.CheckClosed("HIP_CONTROLLER_CONTINUATION_FAILED");

            var stopped = new ReleaseRun();
            stopped.Pair.AnyDriveAborted = true;
            Check.That(!stopped.Complete(stopped.LeftAt.Step), "aborted drive cannot authorize the pending pair");
            stopped.CheckClosed("HIP_CONTROLLER_CONTINUATION_FAILED");
        }
    }
}
