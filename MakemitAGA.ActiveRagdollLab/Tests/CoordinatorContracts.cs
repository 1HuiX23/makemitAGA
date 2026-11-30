using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;

namespace ARL.Contracts
{
    internal static partial class CoordinatorContracts
    {
        internal static void Run()
        {
            Check.Run("208 real coordinator keeps first external notice, deferred output and manual restart receipts distinct", StopCostBoundary);
            StopTimingContracts.Run();
            RightCallbackContracts.Run();
            RightReturnContracts.Run();
            StopOutputContracts();
            Check.Run("output faults cannot stop healthy runs or strand completed sessions", OutputFaults);
            Check.Run("pelvis readiness, capture order and idempotence", PelvisLifecycle);
            Check.Run("formal landing timing begins only at STARTED and seals on automatic stop", LandingTimingLifecycle);
            Check.Run("pelvis fault finalization and timeout", PelvisFaults);
            Check.Run("pelvis initial geometry rejection is not a running safety abort", PelvisPreparationRejection);
            Check.Run("pelvis stable join has a separate waiting dependency", PelvisStableJoin);
            Check.Run("pelvis final result preserves physical cause through cleanup", PelvisFirstCause);
            Check.Run("ankle completed/rejected evidence and idempotence", AnkleLifecycle);
            Check.Run("ankle fault finalization and clock", AnkleFaults);
        }

        private static void StopCostBoundary()
        {
            var port=new PelvisPort {ReadyValue=true, Deferred=new DeferredStopOutput()};
            var run=new PelvisTestCoordinator(port);
            run.Start("b");run.Session.RecordAutomaticStop("LEFT","ANKLE_TRANSLATION_TETHER_OVER_30MM");
            long? stamp=run.Session.FirstNoticeStamp;
            run.Session.RecordFirstNoticeLogger(stamp,100,true);
            run.Session.RecordFirstNoticeLogger(stamp,200,false);
            run.Stop("AUTO_SCOPE_LOST");
            Check.That(run.Session.Phase==RunPhase.Completed && run.Session.CompletedSnapshot.Contains("ANKLE_TRANSLATION_TETHER_OVER_30MM")
                && port.CostLine==null && port.Deferred.Pending,"native first cause, completed rollback, deferred logger outstanding");
            run.Start("b");run.Stop("USER_STOP");
            Check.That(port.CostLine.Contains("/run=2/automatic=False/firstNoticeToStopMs=NA") && !run.Session.FirstNoticeStamp.HasValue,
                "manual receipt distinct, prior first cause cleared");
            run.Session.RecordFirstNoticeLogger(stamp,300,false);
            Check.That(!run.Session.FirstNoticeLoggerTicks.HasValue,"delayed old warning cannot join a new run");
            port.Deferred.Flush(port.Log);
            Check.That(port.CostLine.Contains("/run=1/automatic=True/firstNoticeToStopMs=") &&
                !port.CostLine.Contains("firstNoticeToStopMs=NA") && port.CostLine.Contains("/logger=Returned/") && port.CostLine.Contains("/firstWarning=Returned/"),
                "postponed receipt reports the original run once");
        }

        private static void OutputFaults()
        {
            foreach (bool reportsFail in new[] { false, true })
            foreach (int fault in new[] { 0, 1, 2 }) // Logger, notice, then both, independently of report IO.
            {
                var p = new PelvisPort { ReadyValue = true, EmitFails = fault != 1, NoticeFails = fault != 0, WriteFails = reportsFail };
                var c = new PelvisTestCoordinator(p); c.Start("b");
                Check.That(c.Session.Started && c.Session.Active && p.Restores == 0, "logger failure cannot stop a healthy pelvis start");
                c.OnFixed(RuntimeContracts.Step(1)); c.Stop("USER_STOP");
                Check.That(c.Session.Phase == RunPhase.Completed && p.Restores == 1 &&
                    (c.Session.CompletedSnapshot.Contains("NOTICE_SNAPSHOT_EXCEPTION") == (fault != 0)), "pelvis stop finalizes despite notice/logger/report failure");
                c.Stop("USER_STOP"); Check.That(p.Restores == 1, "output failure never repeats native restoration");
                c.Start("b"); Check.That(c.Session.Started && c.Session.RunId == 2, "failed output cannot strand pelvis in stopping");
                c.OnFixed(RuntimeContracts.Step(1)); c.OnFixed(RuntimeContracts.Step(3));
                Check.That(c.Session.Phase == RunPhase.Completed && c.Session.StopReason == "AUTO_SESSION_CLOCK_DISCONTINUITY" && p.Restores == 2,
                    "real clock safety still stops with a failed logger");

                var a = new AnklePort { EmitFails = fault != 1, NoticeFails = fault != 0, WriteFails = reportsFail };
                var b = new AnkleTestCoordinator(a); b.Start("b");
                Check.That(b.Session.Started && b.Session.Active && a.Restores == 0, "logger failure cannot stop a healthy ankle start");
                b.Stop("USER_STOP");
                Check.That(b.Session.Phase == RunPhase.Completed && a.Restores == 1 &&
                    (b.Session.CompletedSnapshot.Contains("NOTICE_SNAPSHOT_EXCEPTION") == (fault != 0)), "ankle stop finalizes despite notice/logger/report failure");
                b.Stop("USER_STOP"); Check.That(a.Restores == 1, "ankle no-op remains harmless with failed output");
                b.Start("b"); Check.That(b.Session.Started && b.Session.RunId == 2, "failed output cannot strand ankle in stopping");
                b.OnFixed(RuntimeContracts.Step(1)); b.OnFixed(RuntimeContracts.Step(3));
                Check.That(b.Session.Phase == RunPhase.Completed && b.Session.StopReason == "AUTO_SESSION_CLOCK_DISCONTINUITY" && a.Restores == 2,
                    "ankle physical safety survives optional output failures");
            }
        }

        private static void LandingTimingLifecycle()
        {
            var timing = LandingObservationTiming.Run;
            var port = new PelvisPort { FormalHip = true };
            var session = new PelvisTestCoordinator(port);
            session.Start("b");
            Check.That(!timing.Running && session.Session.Pending, "pending geometry excluded");
            port.ReadyValue = true;
            session.OnFixed(RuntimeContracts.Step(1));
            Check.That(timing.Running && timing.Compact && timing.History && port.LastStatus.Contains("landingObservation=COMPACT | eventHistory=True"), "actual resolved arm readback");
            Check.That(port.LastStatus.Contains("rightZeroCrossing=Apply") && port.LastStatus.Contains("rightDwellShares=EARLY6_DIRECT5 | rightFloorDwell=READ_ONLY | rightFreeCrossing=READ_ONLY | rightShinLanding=READ_ONLY") && port.LastStatus.Contains("rightLandingSpeed=READ_ONLY") && port.LastStatus.Contains("rightApproachAnkle=APPLY_ONE_SOLVE | leftTurnWeight=HALF_UP_TO_SIX") && port.LastStatus.Contains("leftCarryReturn=READ_ONLY") && port.LastStatus.Contains("leftLeadSequence=READ_ONLY") && port.LastStatus.Contains("rightApproachDivergence=READ_ONLY") && port.LastStatus.Contains("rightProjectedReturn=READ_ONLY") && port.LastStatus.Contains("rightReturnRecheck=READ_ONLY") && port.LastStatus.Contains("rightReturnHandoff=READ_ONLY") && port.LastStatus.Contains("rightReturnBudget=READ_ONLY") && port.LastStatus.Contains("rightCallback=READ_ONLY") && port.LastStatus.Contains("leftLeadCohort=READ_ONLY") && port.LastStatus.Contains("rightSwingDescent=READ_ONLY") && port.LastStatus.Contains("rightLandingPhase=READ_ONLY") && port.LastStatus.Contains("rightShallowExit=Observe") && port.LastStatus.Contains("rightFirstReady=Apply | rightPostFirstBand=Apply") && port.LastStatus.Contains("rightShoeH2Continuation=Apply") && port.LastStatus.Contains("rightPreLatch=READ_ONLY") && port.LastStatus.Contains("rightLandingCoordination=READ_ONLY") && port.LastStatus.Contains("leftTurnLoadPrefix=READ_ONLY") && port.LastStatus.Contains("rightBeforeFirst=Apply | rightBeforeFirstMaxDropMm=0.90 | rightBeforeFirstRecheck=Apply") && port.LastStatus.Contains("rightPrecontactNativeFirstMm=25") && port.LastStatus.Contains("leftReleaseContact=Retain") && port.LastStatus.Contains("leftHandoffAudit=PER_SOLVE") && port.LastStatus.Contains("leftHandoffHeight=PHYSICAL_Y") && port.LastStatus.Contains("leftHandoffBrake=PHYSICAL_Y") && port.LastStatus.Contains("leftHandoffRadial=PHYSICAL_XYZ") && port.LastStatus.Contains("rightFormalLoad=PER_SOLVE") && port.LastStatus.Contains("rightNearGround=SAME_STATE") && port.LastStatus.Contains("rightHighClearance=FIRST_AFTER_THREE") && port.LastStatus.Contains("leftSupportRise=PER_SOLVE") && port.LastStatus.Contains("leftLoadedBrake=Apply | leftKneeUpwardLimit=Apply | leftKneeReserve=Apply") && port.LastStatus.Contains("pelvisRisePulse=ONE_UNLOADED_SOLVE"), "B retains the eligible left pair with the 25 mm right baseline");
            using (timing.Measure(LandingObservationTiming.Stage.FixedLoop)) { }
            session.OnFixed(RuntimeContracts.Step(3));
            Check.That(!timing.Running && !timing.Compact && port.Restores == 1 &&
                session.Session.CompletedSnapshot.Contains("LANDING_COST_V041430/mode=COMPACT") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_FORMAL_LOAD_SUMMARY_V041920/windows-dropped-invalidSteps-readFaults=0|0|0|0") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_NEAR_GROUND_SUMMARY_V041930") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_FIRST_READY_SUMMARY_V041950/arm=Apply") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_HIGH_CLEARANCE_SUMMARY_V041940") &&
                session.Session.CompletedSnapshot.Contains("LEFT_SUPPORT_RISE_SUMMARY_V041940") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_SHOE_BEFORE_FIRST_SUMMARY_V041980/arm=Apply/capMm=0.90") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_BEFORE_FIRST_SUMMARY_V041970/steady-selected-twoPRE=0|0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_REFERENCE_SUMMARY_V042020/pairs=0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_BRAKE_SUMMARY_V042030/mode=Apply/firstWarnings=0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_KNEE_UPWARD_LIMIT_SUMMARY_V042040/mode=Apply/observed-applied=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LEAD_COHORT_V042080/movingPositiveRuns-fiveSolved=0|0") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_SWING_DESCENT_SUMMARY_V042070/windows-dropped=0|0") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_LANDING_PHASE_SUMMARY_V042060/windows-dropped=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_KNEE_RESERVE_SUMMARY_V042050/mode=Apply/observed-applied-rejected-ownerUnavailable=0|0|0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_ROLL_SUMMARY_V042010/pairs-origins=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_SUMMARY_V041960/scheduled-resolved-missing=0|0|0") &&
                session.Session.CompletedSnapshot.Contains("stage=FixedLoop/calls-totalMs-meanMs-maxMs=1|"), "automatic stop freezes the right trace");
            session.Start("a");
            Check.That(timing.Running && timing.Compact && timing.History, "A and B restart the same event history without retired comparison work");
            Check.That(port.LastStatus.Contains("rightZeroCrossing=Observe") && port.LastStatus.Contains("rightDwellShares=EARLY6_DIRECT5 | rightFloorDwell=READ_ONLY | rightFreeCrossing=READ_ONLY | rightShinLanding=READ_ONLY") && port.LastStatus.Contains("rightLandingSpeed=READ_ONLY") && port.LastStatus.Contains("rightApproachAnkle=APPLY_ONE_SOLVE | leftTurnWeight=HALF_UP_TO_SIX") && port.LastStatus.Contains("leftCarryReturn=READ_ONLY") && port.LastStatus.Contains("leftLeadSequence=READ_ONLY") && port.LastStatus.Contains("rightApproachDivergence=READ_ONLY") && port.LastStatus.Contains("rightProjectedReturn=READ_ONLY") && port.LastStatus.Contains("rightReturnRecheck=READ_ONLY") && port.LastStatus.Contains("rightReturnHandoff=READ_ONLY") && port.LastStatus.Contains("rightReturnBudget=READ_ONLY") && port.LastStatus.Contains("rightCallback=READ_ONLY") && port.LastStatus.Contains("leftLeadCohort=READ_ONLY") && port.LastStatus.Contains("rightSwingDescent=READ_ONLY") && port.LastStatus.Contains("rightLandingPhase=READ_ONLY") && port.LastStatus.Contains("rightShallowExit=Observe") && port.LastStatus.Contains("rightFirstReady=Apply | rightPostFirstBand=Apply") && port.LastStatus.Contains("rightShoeH2Continuation=Apply") && port.LastStatus.Contains("rightPreLatch=READ_ONLY") && port.LastStatus.Contains("rightLandingCoordination=READ_ONLY") && port.LastStatus.Contains("leftTurnLoadPrefix=READ_ONLY") && port.LastStatus.Contains("rightBeforeFirst=Apply | rightBeforeFirstMaxDropMm=0.90 | rightBeforeFirstRecheck=Apply") && port.LastStatus.Contains("rightPrecontactNativeFirstMm=25") && port.LastStatus.Contains("leftReleaseContact=Retain") && port.LastStatus.Contains("leftHandoffAudit=PER_SOLVE") && port.LastStatus.Contains("leftHandoffHeight=PHYSICAL_Y") && port.LastStatus.Contains("leftHandoffBrake=PHYSICAL_Y") && port.LastStatus.Contains("leftHandoffRadial=PHYSICAL_XYZ") && port.LastStatus.Contains("rightFormalLoad=PER_SOLVE") && port.LastStatus.Contains("rightNearGround=SAME_STATE") && port.LastStatus.Contains("rightHighClearance=FIRST_AFTER_THREE") && port.LastStatus.Contains("leftSupportRise=PER_SOLVE") && port.LastStatus.Contains("leftLoadedBrake=Apply | leftKneeUpwardLimit=Apply | leftKneeReserve=Apply") && port.LastStatus.Contains("pelvisRisePulse=ONE_UNLOADED_SOLVE"), "A retains left releases on the same 25 mm right baseline");
            session.Stop("USER_STOP");
            Check.That(session.Session.CompletedSnapshot.Contains("LANDING_COST_V041430/mode=COMPACT/eventHistory=True/leftReleaseProbe=True") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_FORMAL_LOAD_SUMMARY_V041920") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_NEAR_GROUND_SUMMARY_V041930") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_FIRST_READY_SUMMARY_V041950/arm=Apply") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_HIGH_CLEARANCE_SUMMARY_V041940") &&
                session.Session.CompletedSnapshot.Contains("LEFT_SUPPORT_RISE_SUMMARY_V041940") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_SHOE_BEFORE_FIRST_SUMMARY_V041980/arm=Apply/capMm=0.90") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_BEFORE_FIRST_SUMMARY_V041970/steady-selected-twoPRE=0|0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_REFERENCE_SUMMARY_V042020/pairs=0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_BRAKE_SUMMARY_V042030/mode=Apply/firstWarnings=0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_KNEE_UPWARD_LIMIT_SUMMARY_V042040/mode=Apply/observed-applied=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LEAD_COHORT_V042080/movingPositiveRuns-fiveSolved=0|0") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_SWING_DESCENT_SUMMARY_V042070/windows-dropped=0|0") &&
                session.Session.CompletedSnapshot.Contains("RIGHT_LANDING_PHASE_SUMMARY_V042060/windows-dropped=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_KNEE_RESERVE_SUMMARY_V042050/mode=Apply/observed-applied-rejected-ownerUnavailable=0|0|0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_ROLL_SUMMARY_V042010/pairs-origins=0|0") &&
                session.Session.CompletedSnapshot.Contains("LEFT_LOADED_SUMMARY_V041960/scheduled-resolved-missing=0|0|0") &&
                session.Session.CompletedSnapshot.Contains("stage=FixedLoop/calls-totalMs-meanMs-maxMs=0|") && port.Restores == 2,
                "user stop publishes an independent run");
        }
        private static bool Ordered(List<string> calls, string first, string second)
        {
            int firstIndex = calls.IndexOf(first), secondIndex = calls.IndexOf(second);
            return firstIndex >= 0 && secondIndex >= 0 && firstIndex < secondIndex;
        }

        private static void PelvisLifecycle()
        {
            var p = new PelvisPort(); var c = new PelvisTestCoordinator(p);
            c.Start("b");
            Check.That(c.Session.Pending && !c.Session.Started && p.TraceStarts == 0, "warmup cannot fabricate a started trace");
            c.OnFixed(RuntimeContracts.Step(1)); p.ReadyValue = true; c.OnFixed(RuntimeContracts.Step(2));
            Check.That(c.Session.Started && p.TraceStarts == 1, "native readiness commits one trace");
            c.Stop("USER_STOP"); string saved = c.Session.CompletedSnapshot;
            Check.That(Ordered(p.Calls, "capture", "restore"), "evidence capture occurs before baseline restoration");
            Check.That(saved.Contains("stopReason=USER_STOP") && c.Session.Phase == RunPhase.Completed, "formal completion retains stop identity");
            int restores = p.Restores; c.Stop("USER_STOP");
            Check.That(p.Restores == restores && c.Session.CompletedSnapshot == saved, "duplicate stop cannot repeat native cleanup or rewrite snapshot");
            p.PrepareFails = true; c.Start("b");
            Check.That(c.Session.RejectedSnapshot != null && c.Session.CompletedSnapshot == saved, "failed restart retains the completed result");
            Check.That(c.Status(false).Contains("COMPLETED_RESULT") && c.Status(false).Contains("REJECTED_RESULT"), "compact status exposes both result identities");
            var blocked = new PelvisPort { CleanupPendingValue = true };
            var rejected = new PelvisTestCoordinator(blocked); rejected.Start("b");
            Check.That(rejected.Session.RunId == 0 && !blocked.Calls.Contains("prepare"), "cleanup debt rejects before allocating new scope");
        }

        private static void PelvisFaults()
        {
            var p = new PelvisPort { ReadyValue = true, CaptureFails = true };
            var c = new PelvisTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(p.Restores == 1 && c.Session.CompletedSnapshot.Contains("FINALIZATION_EXCEPTION"), "capture exception still restores and invalidates evidence explicitly");
            p = new PelvisPort { ReadyValue = true, RestoreFails = true }; c = new PelvisTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(c.Session.CleanupPending && c.Session.Phase == RunPhase.CleanupFailed, "restore exception retains cleanup debt");
            int run = c.Session.RunId; c.Start("b");
            Check.That(c.Session.RunId == run, "failed restoration blocks the next run");
            p = new PelvisPort(); c = new PelvisTestCoordinator(p); c.Start("b");
            for (int i = 1; i <= 9; i++) c.OnFixed(RuntimeContracts.Step(i));
            Check.That(c.Session.StopReason == "AUTO_PASSIVE_SOLVE_TIMEOUT" && p.AutomaticNotices == 1, "warmup timeout finalizes exactly once");
            Check.That(c.Session.RejectedSnapshot != null && c.Session.CompletedSnapshot == null, "timeout before start is rejected setup, not completed physics");
            Check.That(Ordered(p.Calls, "notice", "capture"), "automatic first cause is recorded before capture");
            p = new PelvisPort { ReadyValue = true }; c = new PelvisTestCoordinator(p); c.Start("b");
            c.OnFixed(RuntimeContracts.Step(1)); c.OnFixed(RuntimeContracts.Step(3));
            Check.That(c.Session.StopReason == "AUTO_SESSION_CLOCK_DISCONTINUITY", "skipped shared Fixed identity stops the session");
            p = new PelvisPort { ReadyValue = true, WriteFails = true }; c = new PelvisTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(c.Session.Phase == RunPhase.Completed && c.Session.CompletedSnapshot != null, "report write failure cannot erase completed in-memory evidence");
        }

        private static void PelvisFirstCause()
        {
            foreach (bool started in new[] { false, true }) foreach (bool restoreFails in new[] { false, true })
            {
                var p = new PelvisPort { ReadyValue = started, RestoreFails = restoreFails };
                var c = new PelvisTestCoordinator(p); c.Start("b");
                c.Session.RecordAutomaticStop("BILATERAL_CONTACT", "HIP_PAIR_RECEIVER_ATTITUDE_COMPLETION_FAILED");
                p.HealthFailure = "DYNAMIC_CONTACT_CONTRACT_LOST:FootSelfPair";
                c.OnFixed(RuntimeContracts.Step(1));
                string snapshot = started ? c.Session.CompletedSnapshot : c.Session.RejectedSnapshot;
                Check.That(snapshot.Contains("stopReason=AUTO_FIRST_CAUSE:BILATERAL_CONTACT:HIP_PAIR_RECEIVER_ATTITUDE_COMPLETION_FAILED") &&
                    snapshot.Contains("stopTrigger=AUTO_RECEIVER_OR_SCOPE_ABORT:DYNAMIC_CONTACT_CONTRACT_LOST:FootSelfPair"),
                    "immutable result distinguishes fault from shutdown readback");
                Check.That(c.Session.CleanupPending == restoreFails && p.Restores == 1, "first-cause capture does not change restoration");
            }
        }

        private static void PelvisStableJoin()
        {
            var p = new PelvisPort { PreparationDependency = "STABLE_HIP_JOIN_GEOMETRY" }; var c = new PelvisTestCoordinator(p);
            c.Start("b");
            for (int n=1;n<=65;n++) c.OnFixed(RuntimeContracts.Step(n));
            Check.That(c.Session.Pending && p.TraceStarts==0 && c.Session.WaitingFor=="STABLE_HIP_JOIN_GEOMETRY",
                "stable join waiting cannot be cut short by the passive-solve timeout");
            p.PreparationDependency="SETTLED_HIP_CONTACT_PREPARATION";
            for (int n=66;n<=90;n++) c.OnFixed(RuntimeContracts.Step(n));
            Check.That(c.Session.Pending && p.TraceStarts==0 && c.Session.WaitingFor=="SETTLED_HIP_CONTACT_PREPARATION",
                "settled preparation is pending, never a formal run or passive timeout");
            p.PreparationDependency=null; p.ReadyValue=true; c.OnFixed(RuntimeContracts.Step(91));
            Check.That(c.Session.Started && p.TraceStarts==1,"qualified join starts once");
            c.Stop("USER_STOP"); string saved=c.Session.CompletedSnapshot;
            p.ReadyValue=false; p.PreparationDependency="STABLE_HIP_JOIN_GEOMETRY"; c.Start("b"); c.OnFixed(RuntimeContracts.Step(1)); c.Stop("USER_STOP");
            Check.That(!c.Session.Started && c.Session.CompletedSnapshot==saved,"cancelled waiting preserves completed evidence");
            p.PreparationDependency="SETTLED_HIP_CONTACT_PREPARATION"; c.Start("b");
            c.OnFixed(RuntimeContracts.Step(1)); c.Stop("USER_STOP");
            Check.That(!c.Session.Started && c.Session.CompletedSnapshot==saved && !c.Session.Active,
                "cancelled native settling preserves completed evidence and releases session ownership");
            p.GeometryRejects=true; c.Start("b"); c.OnFixed(RuntimeContracts.Step(1));
            Check.That(c.Session.Phase==RunPhase.Rejected && p.AutomaticNotices==0,"qualification rejection remains NOT_STARTED");
        }

        private static void AnkleLifecycle()
        {
            var p = new AnklePort(); var c = new AnkleTestCoordinator(p); c.Start("b");
            Check.That(c.Session.Started && !c.Session.Pending, "legacy ankle port preserves immediate readiness");
            c.Stop("USER_STOP"); string saved = c.Session.CompletedSnapshot;
            Check.That(Ordered(p.Calls, "capture", "restore") && c.CompletedAudit == "audit", "ankle audit captured before restoration");
            int restores = p.Restores; c.Stop("USER_STOP");
            Check.That(restores == p.Restores && c.Session.CompletedSnapshot == saved, "duplicate ankle stop is a no-op");
            p.PrepareFails = true; c.Start("b");
            Check.That(c.Session.CompletedSnapshot == saved && c.Session.RejectedSnapshot != null && c.CompletedAudit == "audit", "rejected ankle setup preserves the completed audit");
            var blocked = new AnklePort { CleanupPendingValue = true }; c = new AnkleTestCoordinator(blocked); c.Start("b");
            Check.That(c.Session.RunId == 0 && !blocked.Calls.Contains("prepare"), "ankle cleanup debt blocks preparation");
        }

        private static void PelvisPreparationRejection()
        {
            var p = new PelvisPort { ReadyValue = true }; var c = new PelvisTestCoordinator(p);
            c.Start("b"); c.Stop("USER_STOP"); string saved = c.Session.CompletedSnapshot;
            p.ReadyValue = false; p.GeometryRejects = true; int traces = p.TraceStarts, restores = p.Restores;
            c.Start("b"); c.OnFixed(RuntimeContracts.Step(1));
            Check.That(c.Session.Phase == RunPhase.Rejected && !c.Session.Started, "invalid geometry never enters a formal run");
            Check.That(p.TraceStarts == traces && p.Restores == restores + 1, "rejection restores once without starting trace");
            Check.That(p.AutomaticNotices == 0 && p.LastStatus.Contains("NOT_STARTED"), "initial rejection has a distinct console notice");
            Check.That(c.Session.CompletedSnapshot == saved && c.Session.RejectedSnapshot.Contains("INITIAL_GEOMETRY"), "rejection preserves previous completed evidence and its own cause");
            c.Stop("USER_STOP"); Check.That(p.Restores == restores + 1, "user cleanup cannot duplicate rejection finalization");
        }

        private static void AnkleFaults()
        {
            var p = new AnklePort { CaptureFails = true }; var c = new AnkleTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(p.Restores == 1 && c.Session.CompletedSnapshot.Contains("FINALIZATION_EXCEPTION"), "ankle capture exception still restores");
            p = new AnklePort { RestoreFails = true }; c = new AnkleTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(c.Session.CleanupPending && c.Session.Phase == RunPhase.CleanupFailed, "ankle restoration exception retains debt");
            p = new AnklePort(); c = new AnkleTestCoordinator(p); c.Start("b"); p.Health = "AUTO_LEG_DRIVE_ABORT"; c.OnFixed(RuntimeContracts.Step(1));
            Check.That(c.Session.StopReason == p.Health && c.Session.Phase == RunPhase.Completed && p.AutomaticNotices == 1, "health abort finalizes the formal run with its cause");
            p = new AnklePort(); c = new AnkleTestCoordinator(p); c.Start("b");
            var step = RuntimeContracts.Step(1); c.OnFixed(step); c.OnFixed(step);
            Check.That(c.Session.StopReason == "AUTO_SESSION_CLOCK_DISCONTINUITY", "reused Fixed packet cannot be credited twice");
            p = new AnklePort { WriteFails = true }; c = new AnkleTestCoordinator(p); c.Start("b"); c.Stop("USER_STOP");
            Check.That(c.Session.Phase == RunPhase.Completed && c.CompletedAudit == "audit", "ankle report IO failure preserves completion");
        }

        // Ports model only coordinator contracts. No native body, collision or solver is simulated.
        private sealed class PelvisPort : IPelvisRunPort
        {
            internal bool ReadyValue { get; set; }
            public string PreparationDependency { get; set; }
            internal bool PrepareFails { get; set; }
            internal bool CaptureFails { get; set; }
            internal bool RestoreFails { get; set; }
            internal bool WriteFails { get; set; }
            internal bool EmitFails { get; set; }
            internal bool NoticeFails { get; set; }
            internal bool GeometryRejects { get; set; }
            internal string HealthFailure { get; set; }
            internal string LastStatus;
            internal bool CleanupPendingValue { get; set; }
            internal int TraceStarts, Restores, AutomaticNotices;
            internal readonly List<string> Calls = new List<string>();
            public string Scene => "contract-room";
            public string Scope => "CONTRACT";
            public string StopInstruction => "stop";
            public bool CleanupPending => CleanupPendingValue;
            internal bool FormalHip { get; set; }
            public string ResolveArm(string arm) => FormalHip && arm == "a"
                ? MakemitAGA.ActiveRagdollLab.Physics.PelvisDynamicReceiverIsolation.DynamicHipArmA
                : FormalHip && arm == "b" ? MakemitAGA.ActiveRagdollLab.Physics.PelvisDynamicReceiverIsolation.DynamicHipArmB
                : arm == "b" ? "B" : null;
            public string Preflight() => null;
            public void Prepare(string arm) { Calls.Add("prepare"); if (PrepareFails) throw new InvalidOperationException("prepare"); }
            public void AdvancePreparation(PhysicsStepContext step)
            { if (GeometryRejects) throw new RunPreparationRejectedException("INITIAL_GEOMETRY"); }
            public bool Healthy => HealthFailure == null;
            public string Issue => HealthFailure;
            public bool Ready => ReadyValue;
            public bool Tracing { get; private set; }
            public string ReadinessSummary() => "ready=" + Ready;
            public void BeginTrace() { Tracing = true; TraceStarts++; }
            public string QuiesceAndCapture(bool started, string header, StringBuilder cleanup, PelvisStopTiming timing)
            { Calls.Add("capture"); Tracing = false; if (CaptureFails) throw new InvalidOperationException("capture"); return CaptureBody==null ? header : "resultScope=COMPLETED_RUN | "+header+"\n"+CaptureBody; }
            public bool Restore(StringBuilder cleanup)
            { Calls.Add("restore"); Restores++; if (RestoreFails) throw new InvalidOperationException("restore"); return true; }
            public string LiveDetails() => "live";
            public string Notice() { if (NoticeFails) throw new IOException("notice"); return "notice"; }
            public void BeginNoticeSession(string stopCommand) { }
            public void AutomaticStop(string reason) { Calls.Add("notice"); AutomaticNotices++; }
            public void Emit(string text, bool warning, bool deferred, PelvisStopTiming timing=null)
            {
                if (deferred && Deferred!=null) { Deferred.Enqueue(text,timing); return; }
                if (timing!=null) { DeferredStopOutput.Write(text,timing,Log); return; }
                Log(text);
            }
            internal string CaptureBody, Bundle;
            internal int Bundles, Writes;
            internal string CostLine;
            internal DeferredStopOutput Deferred;
            internal void Log(string text)
            {
                if (EmitFails) throw new IOException("logger");
                if (text.StartsWith(PelvisStopOutput.Prefix,StringComparison.Ordinal)) { Bundle=text; Bundles++; }
                if (text.StartsWith("[ARL][STOP_COST_V042080]")) CostLine=text;
            }
            public void ShowStatus(string text) { LastStatus = text; }
            public bool WriteReports(PelvisStopTiming timing,string expectedSnapshot)
            { Writes++; if (WriteFails) throw new IOException("report"); ArchivedSnapshot=expectedSnapshot; return ArchiveOK && expectedSnapshot!=null; }
            internal string ArchivedSnapshot;
            internal bool ArchiveOK=true;
        }

        private sealed class AnklePort : IAnkleRunPort
        {
            internal bool PrepareFails { get; set; }
            internal bool CaptureFails { get; set; }
            internal bool RestoreFails { get; set; }
            internal bool WriteFails { get; set; }
            internal bool EmitFails { get; set; }
            internal bool NoticeFails { get; set; }
            internal bool CleanupPendingValue { get; set; }
            internal string Health { get; set; }
            internal int Restores, AutomaticNotices;
            internal readonly List<string> Calls = new List<string>();
            public string Scene => "contract-room";
            public bool CleanupPending => CleanupPendingValue;
            public string ResolveArm(string arm) => arm == "b" ? "B" : null;
            public string Preflight() => null;
            public string Prepare(string arm)
            { Calls.Add("prepare"); if (PrepareFails) throw new InvalidOperationException("prepare"); return "prepared"; }
            public bool Ready => true;
            public string HealthIssue => Health;
            public string ReadinessSummary() => "ready";
            public AnkleRunEvidence QuiesceAndCapture(bool started, string header, StringBuilder cleanup)
            { Calls.Add("capture"); if (CaptureFails) throw new InvalidOperationException("capture"); return new AnkleRunEvidence { Audit = "audit", Snapshot = header }; }
            public bool Restore(bool started, StringBuilder cleanup)
            { Calls.Add("restore"); Restores++; if (RestoreFails) throw new InvalidOperationException("restore"); return true; }
            public string LiveDetails() => "live";
            public string Notice() { if (NoticeFails) throw new IOException("notice"); return "notice"; }
            public void BeginNoticeSession() { }
            public void AutomaticStop(string reason) { AutomaticNotices++; }
            public void Emit(string text, bool warning, bool deferred) { if (EmitFails) throw new IOException("logger"); }
            public void WriteReports() { if (WriteFails) throw new IOException("report"); }
        }
    }
}
