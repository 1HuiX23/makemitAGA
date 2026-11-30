using System;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using LoadAudit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string Interval="RIGHT_SUPPORT_INTERVAL_WINDOW_V042170";
        private const string IntervalStep="RIGHT_SUPPORT_INTERVAL_STEP_V042170";
        internal static void RunSupportIntervals()
        {
            Check.Run("217 archived 213 B normal reentry and first miss align to the actual pre-crossing solve", ArchivedSupportIntervals);
            Check.Run("217 the 216 A/B base timeouts cross on their observed physics steps", TimeoutDepth);
            Check.Run("217 an independent render-only lift and settle includes unheld packets and excludes repeated packets", RenderSupport);
            Check.Run("217 absent render evidence, over-age frames, footprint exits and late departures remain distinct", RenderCoverage);
            Check.Run("217 overlapping origins, exact depth, native latch and different floors preserve provenance", IntervalBoundaries);
            Check.Run("217 sealed exact native load receipts belong to both ends and preserve their sign", IntervalLoads);
            Check.Run("217 interval horizon, stop and per-origin capacity leave explicit coverage", IntervalCoverage);
        }

        private static Trace.Tick OnPlane(Trace.Tick t)
        {
            t.RightFloorCenter=new Vector3(0,-.1f,0); t.RightFloorHalf=new Vector3(2,.1f,2);
            return t;
        }
        private static string OneWindow(Trace trace)
        { trace.Seal(); return Records(trace.Summary(),Interval).Single(); }

        private static void ArchivedSupportIntervals()
        {
            using var reader=new StreamReader(typeof(FootTransitionContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightSupportInterval213"));
            var data=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Skip(2).Select(l=>l.Split('\t'));
            foreach (var group in data.GroupBy(row=>int.Parse(row[0])))
            {
                var trace=new Trace(); bool prior=true;
                foreach (var r in group)
                {
                    int n=int.Parse(r[1]);
                    var t=OnPlane(Receipt(n,int.Parse(r[2]),int.Parse(r[3])));
                    t.Fresh=r[5]=="1"; t.Inside=r[6]=="1"; t.Was=prior; t.Active=r[7]=="1"; prior=t.Active; t.Precontact=r[8]=="1";
                    t.SourceMin=Num(r[9])*.001f; t.ControlMin=Num(r[10])*.001f; t.RightEntryMin=t.BoxMin=Num(r[11])*.001f;
                    t.Lower=Vector3.up*Num(r[12])*.001f;
                    t.Gait=new FootGaitEvidence(5,true,t.Floor,Num(r[15])*.001f,Vector3.up,Num(r[14]),Num(r[13]));
                    Check.That(t.Gait.Stance==(r[4]=="1"),"archived native strong gate");
                    t.Ordinary=r[16]=="Ordinary"; t.Miss=r[16]=="FirstMiss";
                    if (t.Miss) t.NativeDepthLatch=n;
                    if (n==group.Key) t.ReleaseReason=StrongExit;
                    SendPair(trace,t,false);
                }
                trace.Seal(); string report=trace.Summary(), w=Records(report,Interval).Single();
                bool miss=group.Key==4306;
                Check.That(Val(w,"end-eventLocal-lastObserved")==(miss ? "FirstMiss|4318|4318" : "Ordinary|3529|3529") &&
                    Val(w,"steps-msToEvent").Split('|')[0]==(miss ? "12" : "16"),"preserves both native outcomes");
                Check.That(Val(w,"crossing-before-below")==(miss ? "Crossed|4314|4315" : "NotObserved|0|0") &&
                    Val(w,"nativeDepthLatch")==(miss ? "4318" : "0"),"physical crossing and native latch retain separate clocks");
                Check.That(Val(w,"sourceEvidence")=="Unknown" && Val(w,"sourceGap")=="MissingRender",
                    "fixed-only archive cannot establish independent render motion");
                if (miss)
                {
                    var points=Records(report,IntervalStep);
                    var before=points.Single(p=>Val(p,"origin-at-local-shared-source").Contains("|BeforeBelow|"));
                    var after=points.Single(p=>Val(p,"origin-at-local-shared-source").Contains("|Below|"));
                    Check.That(Num(Val(before,"raw-goal-actual-pred-gapMm").Split('|')[2])>=-2f &&
                        Num(Val(after,"raw-goal-actual-pred-gapMm").Split('|')[2])< -2f,"adjacent measured minima");
                }
            }
        }

        private static void TimeoutDepth()
        {
            // First four-step readback records in 216. No missing physical step is filled to the eventual event.
            foreach (var (origin,pre,heights) in new[]{
                (2746,2737,new[]{3.672950f,-.9171814f}), (2971,2962,new[]{4.035838f,-2.934463f}),
                (4494,4485,new[]{5.863749f,-2.745353f})})
            {
                var trace=new Trace(); var previous=OnPlane(Inactive(origin-1)); previous.Precontact=true; SendPair(trace,previous);
                for (int i=0;i<heights.Length;i++)
                {
                    var t=OnPlane(Inactive(origin+i)); t.BoxMin=t.RightEntryMin=heights[i]*.001f;
                    if (i==0) t.RightTimeoutOrigin=pre;
                    SendPair(trace,t);
                }
                var w=OneWindow(trace);
                Check.That(Val(w,"origin")=="PrecontactTimeout" && Val(w,"precontactOrigin")==pre.ToString(),"physical timeout key");
                Check.That(Val(w,"crossing-before-below")==(origin==2746 ? "NotObserved|0|0" : $"Crossed|{origin}|{origin+1}"),
                    "actual next sample after expiry");
                Check.That(Val(w,"end-eventLocal-lastObserved")=="RunEnd|0|"+(origin+1) && Val(w,"sourceEvidence")=="Unknown","open suffix remains censored");
            }
        }

        private static readonly RightSupportInterval.SourceBox TestShoe=new RightSupportInterval.SourceBox(
            Quaternion.identity,Vector3.zero,new Vector3(.04f,.01f,.095f));
        private static void RenderAt(Trace trace,int seq,float time,float height,bool withBox=true,float x=0f)
        {
            var clock=new SourceStepContext { Epoch=3,Sequence=seq,Time=time,Dt=.01f };
            trace.Source(1).Observe(clock,7,Vector3.zero,Quaternion.identity,new Vector3(x,height+.01f,0),default,
                withBox ? TestShoe : default);
        }
        private static void FromRender(Trace trace,int local,bool decision=false,bool conflictingClock=false)
        {
            var end=trace.Source(1).Current;
            if (conflictingClock) end.Clock.Dt+=.001f;
            var t=OnPlane(local==1 ? Receipt(1,1,end.Clock.Sequence) : local==2 ? Released(2) : Inactive(local));
            t.Source=end; t.Step.SourceSequence=end.Clock.Sequence; t.BoxMin=t.RightEntryMin=.002f;
            if (decision) { t.Ordinary=true; t.Active=true; }
            SendPair(trace,t);
        }
        private static Trace StartRender()
        {
            var trace=new Trace();
            for (int n=1;n<=4;n++) RenderAt(trace,n,n*.01f,.002f);
            FromRender(trace,1); RenderAt(trace,5,.05f,.002f); FromRender(trace,2);
            return trace;
        }
        private static void RenderSupport()
        {
            var t=StartRender();
            for (int i=6;i<=16;i++) RenderAt(t,i,i*.01f,.06f);
            for (int i=17;i<=26;i++) RenderAt(t,i,i*.01f,.002f);
            FromRender(t,3,true);
            var w=OneWindow(t);
            Check.That(Val(w,"sourceEvidence")=="LiftAndSettle" && Val(w,"completedSourceCycles")=="1" &&
                Val(w,"renders-first-last-heldFixed").StartsWith("22|5|26|") && Val(w,"sourceGap")=="None","fast renders were consumed, no proxy visual required");
            var saved=Val(w,"rawMin-maxMm-maxVt-absVnMps").Split('|'); Check.Near(Num(saved[1]),60f,.001f,"animated box lifts");

            t=StartRender();RenderAt(t,6,.06f,.06f);
            for (int i=3;i<11;i++) FromRender(t,i);
            RenderAt(t,7,.07f,.002f);FromRender(t,11,true);w=OneWindow(t);
            Check.That(Val(w,"sourceEvidence")=="ExcursionUnresolved" && Val(w,"completedSourceCycles")=="0" &&
                Val(w,"renders-first-last-heldFixed").StartsWith("3|5|7|"),"held sources did not confirm a lift");
        }

        private static void RenderCoverage()
        {
            foreach (string kind in new[]{"near","outside","missing","old","overwritten","lateLift","clockMismatch"})
            {
                var t=StartRender();
                if (kind=="lateLift")
                {
                    for (int i=6;i<=15;i++) RenderAt(t,i,i*.01f,.07f);
                    for (int i=16;i<=25;i++) RenderAt(t,i,i*.01f,.002f);
                    RenderAt(t,26,.26f,.04f);
                }
                else if (kind=="overwritten")
                {
                    for (int i=6;i<=50;i++) RenderAt(t,i,i*.002f+.05f,.01f);
                }
                else RenderAt(t,6,kind=="old" ? .18f : .06f,.002f,kind!="missing",kind=="outside" ? 4f : 0f);
                FromRender(t,3,true,kind=="clockMismatch"); var w=OneWindow(t);
                string want=kind=="near" ? "NearPlaneThroughout" : kind=="lateLift" ? "CycleBeforeDecision" : "Unknown";
                Check.That(Val(w,"sourceEvidence")==want,"source evidence "+kind);
                if (want=="Unknown") Check.That(Val(w,"sourceGap")!="None","specific gap "+kind);
                if (kind=="clockMismatch") Check.That(Val(w,"sourceGap")=="RenderClockMismatch","time and render sequence must both match");
            }
            var rotated=new RightSupportInterval.SourceBox(Quaternion.AngleAxis(90f,Vector3.right),Vector3.zero,new Vector3(.03f,.01f,.10f));
            Check.That(rotated.TryClearance(new Vector3(0,.09f,0),new Vector3(0,-.1f,0),new Vector3(1,.1f,1),out float min),"tilted animation box on floor");
            Check.Near(min,-.01f,.00001f,"lowest corner, including the length of the tilted box");
        }

        private static void IntervalBoundaries()
        {
            var t=new Trace(); var a=OnPlane(Receipt(1,1,1)); SendPair(t,a);
            var r=OnPlane(Released(2)); r.BoxMin=r.RightEntryMin=-FootContactGeometryLimits.OrdinaryPenetrationMeters; SendPair(t,r);
            var pre=OnPlane(Inactive(3)); pre.Precontact=true; pre.BoxMin=pre.RightEntryMin=-.001f; SendPair(t,pre);
            var close=OnPlane(Inactive(4)); close.RightTimeoutOrigin=3; close.BoxMin=close.RightEntryMin=-.0021f;SendPair(t,close);
            var miss=OnPlane(Inactive(5)); miss.Miss=true; miss.NativeDepthLatch=4;SendPair(t,miss);SendPair(t,miss);
            t.Seal();var windows=Records(t.Summary(),Interval);
            Check.That(windows.Length==2 && windows.All(w=>Val(w,"end-eventLocal-lastObserved")=="FirstMiss|5|5"),"overlapping cohorts share a single native opportunity");
            Check.That(Val(windows[0],"crossing-before-below")=="Crossed|3|4" &&
                Val(windows[1],"crossing-before-below")=="AlreadyBelowAtStart|0|4","at threshold, and censor at timeout origin");
            var partial=close;
            partial.RightEntryMin=-.003f; partial.BoxMin=.002f; partial.ControlMin=float.NaN;
            var reference=Trace.ReadRightMinima(partial,out _,out _,out float actual);
            Check.That(reference==Trace.Reference.Unavailable && actual==partial.BoxMin &&
                Trace.MeasuredRightMinimum(partial)==actual,"depth and the logged point use the same valid physical measurement");
            foreach (var variant in new[]{"floor","plane","source","body","clock","missingSide"})
            {
                t=new Trace();SendPair(t,a);SendPair(t,r);
                var changed=OnPlane(Inactive(3));
                if (variant=="floor") {changed.Floor=changed.EventFloor=changed.PriorFloor=43;}
                if (variant=="plane") changed.RightFloorCenter.y+=.01f;
                if (variant=="source") changed.Source.Continuity++;
                if (variant=="body") changed.Body++;
                if (variant=="clock") changed.Step.Sequence+=2;
                if (variant=="missingSide") t.Submit(1,changed);else SendPair(t,changed);
                var end=OneWindow(t);
                Check.That(Val(end,"sourceEvidence")=="Unknown" && Val(end,"steps-msToEvent")=="NA|NA","cut refuses a later outcome "+variant);
            }
        }

        private static LoadAudit.Step Ledger(in Trace.Tick t)
        {
            var f=new LeftReleaseContact.Frame { Step=t.Step,Source=t.Source.Clock,Local=t.Local,Root=t.Source.Root,Body=t.Body,Floor=t.Floor,Continuity=2 };
            return new LoadAudit.Step { Frame=f, Formal=t.Active, Authorized=t.Active?t.Floor:0, Life=t.ReleaseReason,
                Ready=2, LoadsKnown=true, Loads=LeftHandoffAudit.Load.Full, Eligible=true, Base="READY", Gate="ADMITTED" };
        }
        private static void IntervalLoads()
        {
            var t=new Trace(); var audit=new LoadAudit();
            var start=OnPlane(Receipt(1,1,1));var release=OnPlane(Released(2));var entry=OnPlane(Inactive(3));entry.Active=entry.Ordinary=true;
            foreach(var tick in new[]{start,release,entry,OnPlane(Released(4))})
            {
                var s=Ledger(tick); audit.Pre(s,tick.Active ? LoadAudit.Start.Ordinary : LoadAudit.Start.None);
                if(tick.Active) audit.Callback(s.Frame,tick.Floor,false,"STAY",tick.Local==1 ? 6f : -2.5f);
                SendPair(t,tick);
            }
            t.Seal();Check.That(Val(Records(t.Summary(audit),Interval)[0],"priorFormal-outcome-steps-Ns")=="Unknown|NA|NA","only sealed physical ledger");
            audit.Seal();var row=Records(t.Summary(audit),Interval)[0];
            Check.That(Val(row,"priorFormal-outcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|1|6" &&
                Val(row,"nextFormal-outcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|1|-2.5","signed closures before and after");
            var b=new StringBuilder();
            foreach(var miss in new[]{"kind","root","body","floor","local","source","step"})
            {
                var copy=entry;if(miss=="source") copy.Source.Clock.Time+=.01f;if(miss=="step")copy.Step.UnscaledTime+=.01f;
                Check.That(audit.AppendIntervalLoad(b,copy.Step,copy.Source.Clock,copy.Local+(miss=="local"?1:0),
                    copy.Source.Root+(miss=="root"?1:0),copy.Body+(miss=="body"?1:0),copy.Floor+(miss=="floor"?1:0),
                    miss=="kind" ? LoadAudit.Start.Recovery : LoadAudit.Start.Ordinary)==null,"no cross-ledger alias "+miss);
            }
        }

        private static void IntervalCoverage()
        {
            var t=new Trace();SendPair(t,OnPlane(Receipt(1,1,1)));SendPair(t,OnPlane(Released(2)));
            for(int i=3;i<=34;i++) SendPair(t,OnPlane(Inactive(i)));
            Check.That(Val(OneWindow(t),"end-eventLocal-lastObserved")=="Horizon|0|32","half second inclusive, no late event");
            var bounded=new RightSupportInterval(); var history=new FootTransitionSource();
            for(int i=1;i<=Trace.MaxPerSideKind+3;i++)
            {
                var prev=new Trace.View { Foot=OnPlane(Receipt(i,i,i)) };
                var now=new Trace.View { Foot=OnPlane(Released(i+1)) };
                bounded.Observe(prev,now,history);
            }
            bounded.Cut("RunEnd"); var b=new StringBuilder(); bounded.Append(b,null);string result=b.ToString();
            Check.That(Records(result,Interval).Length==Trace.MaxPerSideKind &&
                Val(Records(result,"RIGHT_SUPPORT_INTERVAL_SUMMARY_V042170").Single(),"formal-found-omitted-unpaired")=="51|3|0",
                "bounded allocation, omitted exposures counted");
        }
    }
}
