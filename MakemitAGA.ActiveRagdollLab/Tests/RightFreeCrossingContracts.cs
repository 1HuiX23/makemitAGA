using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFreeCrossingAudit;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightShinLandingBudget;
using Formal = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunFreeCrossing()
        {
            Check.Run("240 four archived first issued crossings before weak-stance misses and a real loaded comparison",ArchivedCrossings);
            Check.Run("240 archived window, preview, clock and signed load provenance for both outcomes",ArchivedCrossingJoins);
            Check.Run("240 bilateral post-controller slot, concurrent legacy reader, weak hold and stable STOP",CrossingLate);
            Check.Run("240 independent first miss and subsequent actual loaded/recovery joins across a long preview",CrossingOutcomes);
            Check.Run("240 timeout followed by an independently matched idle handoff, with the original moving miss retained",CrossingTimeout);
            Check.Run("240 interrupted clocks, preview identity, outside floor, budgets, cap and truncated endpoints",CrossingBoundaries);
        }
        private static string CrossReport(Audit audit,Formal ledger=null)
        { var b=new StringBuilder(); audit.Append(b,ledger); return b.ToString(); }
        private static string[] CrossRows(string r,string k) => Records(r,"RIGHT_FREE_CROSSING_"+k+"_V042400");

        private static void ArchivedCrossings()
        {
            var data=Data("RightFreeCrossing239");
            Check.That(Val(data.Single(r=>r[0]=="ShinSummary")[3],"eligible-saved-omitted")=="0|0|0","actual independent 239 census");
            foreach (var c in new[]{(4052,4068,4074),(4190,4195,0),(4910,4913,4917),(5033,5041,5045)})
            {
                var audit=new Audit();var old=new RightLandingSpeedReplay();Trace.Tick prev=default;
                foreach(var t in SpeedTicks(data,c.Item1).Values.OrderBy(t=>t.Local))
                {
                    audit.Observe(prev,t);old.Observe(prev,t);
                    if (t.Local==c.Item2)
                        Check.That(audit.WantsShin(t.Step,t.Local) && !old.WantsShin(t.Step,t.Local) && !t.Gait.Stance,"actual earlier causal PRE "+t.Local);
                    prev=t;
                }
                audit.Cut("ExcerptEnd");
                var report=CrossReport(audit);var s=CrossRows(report,"STEP").First();
                Check.That(Val(s,"seed-local-next")==c.Item2+"|"+c.Item2+"|"+(c.Item2+1) && Val(s,"nextOwner")=="Free",
                    "same solve native command and immediately adjacent free measurement");
                var y=Values(Val(s,"current-predicted-nextMinMm"));
                Check.That(y[0]>=-2f && y[1]<-2f && MathF.Abs(y[1]-y[2])<.002f,"issued crossing closes on actual shoe");
                var w=CrossRows(report,"WINDOW").Single();
                Check.That(Parts225(w,"missBeforeSeed-firstMiss-firstStrong")[1]==c.Item3.ToString(),"independent first miss "+c.Item3);
                Check.That(Val(s,"kneeReceipt")=="NotReceived" && !s.Contains("/kneeRaw-net-cap="),"archived knee is unknown");
                if (c.Item2==5041 || c.Item2==4195)
                {
                    var measured=Values(Val(s,"measuredCom-rotationMm"));var predicted=Values(Val(s,"predCom-rotationMm"));
                    Check.Near(measured[0],c.Item2==5041?.942975f:.55252f,.001f,"rising COM");
                    Check.Near(measured[1],c.Item2==5041?-1.882638f:-1.52752f,.001f,"rotating lowest corner");
                    Check.Near(predicted[1],measured[1],.002f,"predicted rotation closes independently");
                }
            }
        }

        // The 239 archive has the native free segment and a sealed formal ledger. The
        // interval between them has no per-solve joint receipt. Verify only retained fields.
        private static void ArchivedCrossingJoins()
        {
            var data=Data("RightFreeCrossing239");
            foreach (var c in new[]{(4190,4195,0,4222,4245,17,99.5699615f),(4910,4913,4917,4938,4959,4,23.7661238f)})
            {
                string Pick(string type)=>data.Single(r=>r[0]==type && r[1]==c.Item1.ToString())[3];
                var win=Pick("Window");var formal=Pick("Formal");var ctrl=Pick("Control");
                var geom=Parts225(win,"epoch-root-foot-lower-floor");var body=Parts225(formal,"root-body-floor-continuity");
                var clock=Parts225(formal,"epoch-shared-origin-source");
                Check.That(Parts225(win,"firstDeep-strong-miss")[0]==(c.Item2+1).ToString() &&
                    Parts225(win,"firstDeep-strong-miss")[2]==c.Item3.ToString() && Val(win,"end")=="Precontact" &&
                    Parts225(win,"last-freeSteps-missingMotion")[0]==c.Item4.ToString(),"actual free coverage including intervening miss");
                Check.That(Val(ctrl,"ordinary-preview")==c.Item5+"|"+c.Item4 && Parts225(formal,"kind-motion-priorPrecontact")[2]==c.Item4.ToString() &&
                    geom[0]==clock[0] && geom[1]==body[0] && geom[2]==body[1] && geom[4]==body[2] && clock[2]==c.Item5.ToString(),
                    "archived exact preview-to-ordinary owner and bodies");
                var load=Parts225(ctrl,"actualOutcome-joined-Ns");
                Check.That(load[0]==Val(formal,"outcome") && load[0]=="CLOSED_LOADED_IMPULSE" &&
                    load[1]==c.Item6.ToString() && load[2]==Val(formal,"joinedSignedNs"),"same sealed impulse result");
                Check.Near(Num(load[2]),c.Item7,.00001f,"signed impulse");
            }
        }

        private static Trace.Tick CrossTick(int n,bool risk=true)
        {
            var t=FlatCoord(n);t.RightHoldKnown=true;t.RightEntryHoldSeconds=0f;
            t.BoxMin=-.0015f;t.Lower=t.Foot=Vector3.up*(.03f+t.BoxMin);t.Step.Dt=.02f;
            t.DescentShoe=new RightReleaseDescent.ShoeReading(91,-.03f,.3f,true);
            var f=new RightReleaseIssuedSequence.Receipt();f.Start(t);
            f.Geometry=true;f.Pose=new RightFootLandingForecast.Pose { Box=new RightLandingCoordination.Point(t).Box,
                Com=t.Foot, Velocity=risk ? -Vector3.up*.08f : Vector3.zero, Goal=Quaternion.identity };
            f.Motion=new RightFootLandingForecast.Motion { Angular=new RightFootTorqueForecast.BodyMotion { Mass=1f,
                Inertia=new Vector3(1f,1f,1f),WorldPrincipal=Quaternion.identity,MaxW=18f },
                Tether=new RightAnkleLandingSequence.Tether { IssuedLocal=n,BaseCap=60f,SelectedCap=60f } };
            f.Predicted=RightFootLandingForecast.ProjectIssued(f.Pose,f.Motion,out f.Issued);
            Check.That(f.Predicted,"same native forecast kernel");
            t.IssuedShoe=f;return t;
        }

        private static void CrossingLate()
        {
            var data=ShinTicks239(Data("RightShinLanding238"),3429);var trace=new Trace();
            for (int n=3443;n<=3445;n++)
            {
                var t=data[n];t.Source.Valid=true;t.Source.Continuity=1;t.RightHoldKnown=true;
                var left=Receipt(n,t.Step.Sequence,t.Source.Clock.Sequence,false);left.Step=t.Step;left.Source=t.Source;
                left.Body=t.Body-1;left.Floor=left.PriorFloor=left.EventFloor=t.Floor;
                trace.Submit(1,t);trace.Submit(0,left);
                if(n==3443)continue;
                Check.That(trace.HasRightShinRequest,"selected by both independent observers");
                var slot=trace.PendingRightShin(t.Step,n,out var current);
                var bad=t;bad.Coordination.Upper++;
                Check.That(slot!=null && !slot.AttachShin(bad,default) && slot.AttachShin(current,IdealPacket(t,data[n+1])) &&
                    !slot.AttachShin(current,default),"same-source and same upper, single controller read");
            }
            trace.Seal();var report=trace.Summary();
            Check.That(CrossRows(report,"STEP").Any(s=>s.Contains("kneeReceipt=Predicted") && s.Contains("/kneeRaw-net-cap=")) &&
                ShinRows239(report,"INPUT").Any(s=>s.Contains("/receipt=Predicted")),"both receive the same numeric packet");
            Check.That(CrossRows(report,"MARK").Any(s=>Parts225(s,"observedFiveMs-nativeEntryHoldMs")[1]=="0") &&
                trace.Summary()==report && !trace.HasRightShinRequest,"measured zero and stable STOP");
        }

        private static void CrossingOutcomes()
        {
            foreach (bool missed in new[]{false,true})
            {
                var audit=new Audit();var ledger=new Formal();Trace.Tick prev=default;
                for (int n=1;n<=60;n++)
                {
                    var t=CrossTick(n,n==3);t.Was=prev.Active;
                    t.Precontact=n>=29 && n<54;t.Active=n>=54 && n<59;
                    t.Ordinary=n==54 && !missed;t.Recovery=n==54 && missed;t.Miss=n==8 && missed;
                    t.EventFloor=t.PriorFloor=t.Floor;
                    t.RightPrecontactOrigin=t.Precontact?29:0;
                    if(n==54){t.RightCloseOrigin=29;t.RightCloseReason=RightFootPrecontact.End.Handoff;}
                    if(n==59)t.ReleaseReason=StrongExit;
                    var step=Ledger(t);ledger.Pre(step,t.Ordinary?Formal.Start.Ordinary:t.Recovery?Formal.Start.Recovery:Formal.Start.None);
                    if(n==55)ledger.Callback(step.Frame,t.Floor,false,"STAY",6.25f);
                    audit.Observe(prev,t);prev=t;
                }
                var key="actualOutcome-joined-Ns";
                Check.That(Val(CrossRows(CrossReport(audit,ledger),"WINDOW").Single(),key)=="Unknown|NA|NA","unsealed ledger has no proven impulse");
                ledger.Seal();var report=CrossReport(audit,ledger);var w=CrossRows(report,"WINDOW").Single();
                Check.That(Val(w,"preview-close-reason")=="29|54|Handoff" && Val(w,"formal-last-end")=="54|54|"+(missed?"Recovery":"Ordinary") &&
                    Parts225(w,"missBeforeSeed-firstMiss-firstStrong")[1]==(missed?"8":"0") &&
                    Val(w,key)=="CLOSED_LOADED_IMPULSE|1|6.25","late real endpoint cannot erase a prior miss");
                Check.That(CrossRows(report,"STEP").Length==Audit.DetailSteps,"expensive receipts stop while event linking continues");
            }
        }
        private static void CrossingTimeout()
        {
            var data=Data("RightFreeCrossing239");
            var timeout=data.Single(r=>r[0]=="Timeout")[3];var link=data.Single(r=>r[0]=="Link")[3];
            var native=data.Single(r=>r[0]=="Formal" && r[1]=="5033")[3];
            Check.That(Val(timeout,"origin-kind-preview-control").StartsWith("5074|Timeout|5065|") &&
                Val(link,"nativeStarts-first-last")=="2|5065|5078" && Val(link,"lastCloseOrigin-local-end")=="5078|5082|Handoff" &&
                Val(native,"kind-motion-priorPrecontact")=="Ordinary|IDLE|5078" &&
                Parts225(native,"seen-closed-incomplete-nonzero-fullScheduled-joined")[5]=="390","real later load is from the second idle handoff");
            var audit=new Audit(); Trace.Tick prev=default;
            for (int n=1;n<=14;n++)
            {
                var t=CrossTick(n,n==2);t.Was=prev.Active;t.EventFloor=t.PriorFloor=t.Floor;t.Miss=n==4;
                t.Precontact=n is 5 or 6 or 10 or 11;t.RightPrecontactOrigin=n is 5 or 6 ? 5 : t.Precontact?10:0;
                if(n==7) { t.RightCloseOrigin=5; t.RightCloseReason=RightFootPrecontact.End.Timeout; }
                if(n>=8)t.Motion="IDLE";
                if(n==12){t.Active=t.Ordinary=true;t.RightCloseReason=RightFootPrecontact.End.Handoff;t.RightCloseOrigin=10;}
                audit.Observe(prev,t);prev=t;
            }
            var r=CrossReport(audit);var w=CrossRows(r,"WINDOW").Single();
            Check.That(Val(w,"preview-close-reason")=="5|7|Timeout" && Val(w,"previewCount-lastOrigin-lastClose-reason")=="2|10|12|Handoff" &&
                Val(w,"formal-last-end")=="12|12|Ordinary" && Parts225(w,"missBeforeSeed-firstMiss-firstStrong")[1]=="4" &&
                CrossRows(r,"MARK").Any(m=>Val(m,"seed-kind-local")=="2|Formal|12" && Val(m,"motion-phase-strong-owner").StartsWith("IDLE|")) &&
                !CrossRows(r,"STEP").Any(s=>int.Parse(Parts225(s,"seed-local-next")[1])>=5),"separate preview owners and moving miss, no new detailed free commands");
        }

        private static void CrossingBoundaries()
        {
            foreach (string issue in new[]{"clock","shape","wrongPreview","outside","stale","idle","cap","horizon"})
            {
                var a=new Audit();var t=CrossTick(1);
                if(issue=="outside")t.IssuedShoe.Issued.Foot+=Vector3.right*5f;
                if(issue=="stale")t.IssuedShoe.Local++;
                if(issue=="idle")t.Motion="IDLE";
                if(issue=="cap")for(int i=0;i<Audit.Limit+3;i++){a.Observe(default,t);a.Cut("Reset");}
                else a.Observe(default,t);
                var u=CrossTick(2,false);
                if(issue=="clock")u.Step.Sequence++;
                if(issue=="shape")u.RightPose.Half.x+=.012f;
                if(issue=="wrongPreview"){u.Precontact=true;u.RightPrecontactOrigin=1;}
                a.Observe(t,u);
                if(issue=="horizon"){for(int n=3;n<=110;n++){var next=CrossTick(n,false);a.Observe(u,next);u=next;}}
                if(issue=="cap"){Check.That(Val(CrossRows(CrossReport(a),"SUMMARY").Single(),"seen-saved-omitted")==
                    (Audit.Limit+3)+"|"+Audit.Limit+"|3","bounded retained windows");continue;}
                var rows=CrossRows(CrossReport(a),"WINDOW");
                if(issue is "outside" or "stale" or "idle")Check.That(rows.Length==0,"no signal "+issue);
                else Check.That(rows.Length==1 && Parts225(rows[0],"formal-last-end")[2]==(issue switch{
                    "clock"=>"Discontinuity","shape"=>"ShapeChanged","wrongPreview"=>"UnmatchedPreview",_=>"Horizon"}) &&
                    Val(rows[0],"actualOutcome-joined-Ns")=="NoJoinedFormal|NA|NA","no detached later load "+issue);
            }
        }
    }
}
