using System;
using MakemitAGA.ActiveRagdollLab.Model;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Window = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact;
using Mode = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.CrossingMode;

namespace ARL.Contracts
{
    internal static partial class RightFootPrecontactContracts
    {
        private static Window.Sample CrossingSample(int local,float mm)
        {
            var s = S(local,mm/1000f,1f/60f);
            s.Root = 54660; s.Body = -9758; s.Continuity = 1;
            s.Steady = s.QualifiedIdentity = true;
            return s;
        }

        private static Window CrossingWindow(Mode mode, in Window.Sample s)
        {
            var w = new Window();
            w.Select(Window.Mode.PreviousStepExpiryReview, mode);
            var before = CrossingSample(s.Local-1,26f);
            w.Evaluate(before,false,out _);
            w.Evaluate(s,false,out _);
            return w;
        }

        private static void RunCrossingContracts()
        {
            Check.Run("244 production commit preserves original priority, validates native readback and rolls back a failed enable", () => {
                foreach (string condition in new[]{"A","B","native","preview","ordinary","recovery","miss","latched","held","floor","friction","enable","readback","releaseFailure"})
                {
                    var s=CrossingSample(3528,1.08434586f);
                    var w=CrossingWindow(condition=="A" ? Mode.Observe : Mode.Apply,s);
                    var life=new FootStanceOnlyAuthorizedContactLifecycle(w) {
                        OtherPreview=condition=="preview", OrdinaryEnabledThisStep=condition=="ordinary",
                        RecoveryEnabledThisStep=condition=="recovery", FirstMissThisStep=condition=="miss",
                        CurrentDepthLatch=condition=="latched" ? 3526 : 0, MissInProgress=condition=="held" };
                    var shadow=new FootQualifiedContactShadow { Active=condition=="native", EnableReturns=condition!="enable",
                        Readback=condition!="readback" && condition!="releaseFailure", DisableReturns=condition!="releaseFailure" };
                    var ground=new Collider { InstanceId=condition=="floor" ? -12 : 42 }; var shoe=new BoxCollider();
                    var report=new FootAnkleFoundationReport(); var friction=new FootStanceContactFrictionIsolation { Compatible=condition!="friction" };
                    bool ok=life.FinishIssuedCrossing(s.Step,s.Local,-.00188989192f,true,ground,shadow,shoe,new Transform(),report,friction);
                    bool failed=condition is "friction" or "enable" or "readback" or "releaseFailure";
                    Check.That(ok!=failed,condition+" status");
                    Check.That(w.Physical==(condition=="B") && report.PrecontactColliderActive==w.Physical &&
                        life.AwaitingFormalCallback==w.Physical && life.PrecontactEventOrigin==(w.Physical ? 3528 : 0),condition+" ownership");
                    Check.That(shadow.Enables==(condition is "B" or "enable" or "readback" or "releaseFailure" ? 1 : 0),condition+" actual enable count");
                    Check.That(shadow.Disables==(condition is "readback" or "releaseFailure" ? 1 : 0),condition+" rollback count");
                    if (condition=="readback") Check.That(!shoe.enabled && !shadow.Active,"reverted native pair");
                    if (condition=="releaseFailure") Check.That(life.InvalidReason.StartsWith("RIGHT_ZERO_CROSSING_RELEASE_FAILED"),"failed rollback remains visible to outer cleanup");
                }
            });
            Check.Run("244 two recorded 243 B right sole crossings distinguish selection, native enable and first outcome", () => {
                foreach (var sample in new[] { (3528,1.08434586f,-1.88989192f,-1.8898854f,3532),
                                               (4781,.528718345f,-2.84703728f,-2.84703448f,4784) })
                foreach (Mode mode in new[] {Mode.Observe,Mode.Apply})
                {
                    var s = CrossingSample(sample.Item1,sample.Item2);
                    var w = CrossingWindow(mode,s);
                    Check.That(w.SelectCrossing(s.Step,s.Local,sample.Item3/1000f,true) == mode, "issued wrench crosses at the logged seed");
                    Check.That(w.SelectCrossing(s.Step,s.Local,-.002f,true)==Mode.Off && !w.Physical, "selector is one-shot and issues no native writes");
                    if (mode == Mode.Apply)
                    {
                        w.Open(crossing:true); w.CountSolve();
                        Check.That(w.CheckUnloaded(s.Local,false) && w.CheckUnloaded(s.Local,false), "confirmed native pair with one unloaded receipt");
                        w.Callback(s.Local,s.Support,.02f,.1f);
                    }
                    var next = CrossingSample(s.Local+1,sample.Item4);
                    w.Evaluate(next,false,out _);
                    Check.That(w.SelectCrossing(next.Step,next.Local,-.004f,true)==Mode.Off, "measured penetration cannot retrospectively open");
                    if (mode == Mode.Apply) w.Close(Window.End.Depth,s.Local+1);
                    w.CrossingDecision(sample.Item5,true,false,false,true);
                    w.CrossingDecision(sample.Item5+42,true,true,false,false);
                    string report = w.Summary();
                    Check.That(report.Contains("firstOutcome-local=FirstMiss|"+sample.Item5) &&
                        report.Contains(mode == Mode.Apply ? "opened-solves-verified-violations-callbacks=True|1|1|0|1" :
                        "opened-solves-verified-violations-callbacks=False|0|0|0|0"), "separate physical receipts and no credit for later entry");
                }
            });
            Check.Run("244 same timed floor, foot, step, phase and bounded signed clearance are mandatory", () => {
                foreach (string fault in new[]{"floor","foot","root","continuity","clock","stale","negativeGap","wideGap","phase","lift","identity","motion","inside","future","above","below","nan","off"})
                {
                    var s = CrossingSample(301,1f);
                    switch (fault)
                    {
                        case "floor": s.Support++; break;
                        case "foot": s.Body--; break;
                        case "root": s.Root++; break;
                        case "continuity": s.Continuity++; break;
                        case "clock": s.Step.Epoch++; break;
                        case "stale": s.Age = .101f; break;
                        case "negativeGap": s.Gap = -.001f; break;
                        case "wideGap": s.Gap = .0051f; break;
                        case "phase": s.PhaseKnown = false; break;
                        case "lift": s.Lift = true; break;
                        case "identity": s.QualifiedIdentity = false; break;
                        case "motion": s.Steady = false; break;
                        case "above": s.Min = .0251f; break;
                        case "below": s.Min = 0f; break;
                    }
                    var w = CrossingWindow(fault=="off" ? Mode.Off : Mode.Apply,s);
                    Check.That(w.SelectCrossing(s.Step,s.Local,fault=="future" ? .00001f : fault=="nan" ? float.NaN : -.002f,
                        fault!="inside")==Mode.Off && !w.Physical, fault);
                }
            });
            Check.Run("244 native priority, trace restart and the 150ms boundary preserve single-descent ownership", () => {
                var s = CrossingSample(300,.8f);
                var old = CrossingWindow(Mode.Apply,s);
                old.Open();
                Check.That(old.SelectCrossing(s.Step,s.Local,-.002f,true)==Mode.Off, "old physical owner has priority");
                var w = CrossingWindow(Mode.Apply,s);
                Check.That(w.SelectCrossing(s.Step,s.Local,-.002f,true)==Mode.Apply,"eligible");
                w.Open(crossing:true); w.CountSolve(); w.CheckUnloaded(s.Local,false);
                w.ResetTrace();
                Check.That(w.CrossingPhysical && w.Summary().Contains("openAtSnapshot-carried-omitted=1|1|0"),"new trace carries native ownership");
                for (int d=1; d<=9; d++)
                {
                    var t=CrossingSample(s.Local+d,.2f);
                    var end=w.Evaluate(t,false,out _);
                    Check.That(d==9 ? end==Window.End.Timeout : end==Window.End.None,"early pair never borrows the old expiry extension");
                    if (end!=Window.End.None) w.Close(end,t.Local);
                    else { w.CountSolve(); w.CheckUnloaded(t.Local,false); }
                }
                var last=CrossingSample(310,.1f); w.Evaluate(last,false,out _);
                Check.That(!w.Physical && w.SelectCrossing(last.Step,last.Local,-.001f,true)==Mode.Off,"one descent remains consumed");
                w.CrossingDecision(310,true,false,false,false);
            });
            Check.Run("244 first native miss blocks a late preview across an intermittent ray or clock, with no detail-capacity effect", () => {
                var s=CrossingSample(310,1f);
                var w=CrossingWindow(Mode.Apply,s);
                w.CrossingDecision(310,true,false,false,true);
                var t=CrossingSample(311,.7f); t.ExactFloor=false; t.Support=0;
                w.Evaluate(t,false,out _);
                t=CrossingSample(312,1.1f); w.Evaluate(t,false,out _);
                t=CrossingSample(313,1f); w.Evaluate(t,false,out _);
                Check.That(w.SelectCrossing(t.Step,t.Local,-.002f,true)==Mode.Off && !w.Physical,
                    "a failed native opportunity stays consumed after ray loss");
                for (int i=0;i<60;i++)
                {
                    var high=CrossingSample(314+i*2,27f); w.Evaluate(high,false,out _);
                    var low=CrossingSample(high.Local+1,.7f); w.Evaluate(low,false,out _);
                    Check.That(w.SelectCrossing(low.Step,low.Local,-.001f,true)==Mode.Apply,"real new descent selects regardless of report capacity");
                    w.CrossingDecision(low.Local,true,false,false,true);
                }
                string summary=w.Summary();
                Check.That(summary.Contains("seeds-opened-ordinary-recovery-firstMiss=60|0|0|0|60") &&
                    summary.Contains("openAtSnapshot-carried-omitted=0|0|12"),"omissions counted separately");
            });
            Check.Run("244 drop current shoe provenance immediately on a replacement and preserve physical close in the report", () => {
                var s=CrossingSample(600,.8f); var w=CrossingWindow(Mode.Apply,s);
                w.SelectCrossing(s.Step,s.Local,-.002f,true); w.Open(crossing:true); w.CountSolve();
                Check.That(!w.CheckUnloaded(s.Local,true),"an actual scheduled load fails closed");
                var t=CrossingSample(601,.2f); t.Body--;
                var end=w.Evaluate(t,false,out _); w.Close(end,t.Local); w.CrossingDecision(t.Local,true,true,false,false);
                Check.That(end==Window.End.Floor && w.LinkedOrigin==0 && w.Summary().Contains("physicalClose-local=Floor|601/firstOutcome-local=NewSegment|601"),
                    "replaced foot cannot receive credit for the predecessor");
            });
        }
    }
}
