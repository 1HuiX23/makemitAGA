using System;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private static Audit PulseAudit(string arm) => new Audit(firstReady:Rescue.ForArm(arm),beforeFirst:true,
            earlyPolicy:RightBeforeFirstAudit.ForArm(arm),postBand:Rescue.ForArm(arm),
            shoeContinuation:RightBeforeFirstAudit.ContinuationForArm(arm),shoeArm:arm);

        // Only the first-sample XYZ inputs and the A endpoint come from 231 B. The preceding
        // precontact and command-owner fixtures drive the normal production arbitration.
        private static (string window,string totals,Shoe foot) PulseCase(string arm,string scenario,
            string[] w,string[] measured)
        {
            int origin=I(w[2]),first=I(w[4]);
            float dt=Numbers(measured[12])[0]*.001f;
            bool archived=scenario=="archive";
            var a=archived ? new Audit(firstReady:Rescue.ForArm(arm),beforeFirst:true,earlyPolicy:RightBeforeFirstAudit.ForArm(arm),
                postBand:Rescue.ForArm(arm),shoeContinuation:Rescue.Mode.Observe) : PulseAudit(arm);
            Rescue.Result Complete(in Row row,in H.Input data,Shoe owner,in H.Input? end=null) => archived
                ? a.CompleteShoe(row.Frame.Step,row.Frame.Local,data,RightBeforeFirstAudit.ForArm(arm),Rescue.ForArm(arm),owner,null,null,Rescue.ForArm(arm),end,Rescue.Mode.Observe)
                : a.CompleteShoe(row.Frame.Step,row.Frame.Local,data,arm,owner,null,null,end);
            var foot=new Shoe();
            for (int n=origin;n<first;n++)
            {
                var row=ContinuationRow(n,dt);
                row.LinkedPrecontact=origin-8;
                var proof=n==origin ? Proof(row.Frame,row.LinkedPrecontact) : default;
                a.Pre(row,n==origin ? Audit.Start.Ordinary : Audit.Start.None,proof);
                var data=Input(row,n==first-1 && scenario!="noWrite" ? .00235f : .001f);
                Complete(row,data,foot);
                if (n!=first-1 || scenario!="unclosedPrior") Hit(a,row);
            }
            var one=RightNearGroundContracts.Ready(ContinuationRow(first,dt));
            var h1=Numbers(measured[2]);
            one.Min=h1[0]*.001f; one.Pred=h1[1]*.001f; one.Frame.Gap=one.GapY=h1[2]*.001f;
            a.Pre(one);
            var forecast=Numbers(w[9]);
            var input=Input(one,forecast[0]*.001f,forecast[1]*.001f);
            var shoe=Numbers(measured[4]); var knee=Numbers(measured[5]);
            input.Ankle.Raw=input.Ankle.Issued=XYZ(shoe); input.Ankle.Cap=shoe[3]; input.Ankle.Selected=shoe[4];
            input.Ankle.Drag=Numbers(measured[12])[1];
            input.Knee.Raw=input.Knee.Issued=XYZ(knee); input.Knee.Cap=knee[3]; input.Knee.Selected=knee[4];
            input.FreeDelta=XYZ(Numbers(measured[6]))*.001f; input.FreeKnee=XYZ(Numbers(measured[7]))*.001f;
            if (scenario=="natural") input.FreeSole=input.FreeProjected=.0015f;
            if (scenario=="cap") input.FreeSole=.003f;
            foot.Ready=1;foot.WrongOwner=scenario=="owner";
            foot.WriteFault=scenario=="writeFault";foot.PublishFault=scenario=="publishFault";
            if (scenario=="wrongArm")
            {
                var refused=a.CompleteShoe(one.Frame.Step,first,input,arm==ArmA ? ArmB : ArmA,foot,null,null);
                Check.That(refused==Rescue.Result.None && foot.Checks==1,"foreign live policy cannot touch H1");
            }
            var action=Complete(one,input,foot);
            var repeat=Complete(one,input,foot);
            Check.That(repeat==(Rescue.Safe(action) ? Rescue.Result.None : action),"retry never repeats the force or publication");
            if (!Rescue.Safe(action))
                Check.That(a.CompleteShoe(one.Frame.Step,first,input,arm==ArmA ? ArmB : ArmA,foot,null,null)==action,
                    "a foreign arm cannot hide an existing force or publication fault");
            if (action==Rescue.Result.Applied)
            {
                Check.Near(foot.Net.y,Numbers(measured[10])[0],.00002f,"H1 actual net Ay");
                Check.That(foot.Net.x==shoe[0] && foot.Net.z==shoe[2] && foot.Original.y==shoe[1],"published XYZ keeps native lateral command");
                Check.Near(foot.Delta,foot.Net.y-shoe[1],1e-6f,"owner receives an amendment to the issued force");
            }
            if (scenario!="noH1Callback") Hit(a,one,scenario=="H1Impulse" ? 1f : 0f);
            if (scenario=="release") Release(a,first+1);
            else if (scenario!="stop")
            {
                // The B endpoints below are controlled test receipts, never recorded 232 gameplay.
                bool full=scenario is "joined" or "zero" or "noH1Callback" or "H1Impulse" or "cancel" or "unreadH2" or "natural";
                var two=ContinuationRow(first+1,dt);
                if (full) two=RightNearGroundContracts.Full(two);
                var heights=Numbers(measured[3]); var measuredAnkle=Numbers(measured[9]);
                float shift=action==Rescue.Result.Applied && scenario!="outside" ? foot.Delta*dt*dt*(1f-input.Ankle.Drag*dt) : 0f;
                two.Min=heights[0]*.001f+shift; two.Pred=heights[1]*.001f+2f*shift;
                two.GapY=measuredAnkle[0]*.001f+shift; two.GapXZ=measuredAnkle[1]*.001f;
                two.Frame.Gap=MathF.Sqrt(two.GapY*two.GapY+two.GapXZ*two.GapXZ);
                if (scenario=="natural") { two.Min=input.FreeSole;two.Pred=input.FreeProjected; }
                a.Pre(two);
                var endpoint=Input(two);endpoint.State=H.Status.Endpoint;endpoint.KneeGap=XYZ(Numbers(measured[8]))*.001f;
                Complete(two,endpoint,foot);
                if (scenario=="cancel") { Hit(a,two,4f); Hit(a,two,-4f); }
                else if (scenario!="unreadH2") Hit(a,two,full && scenario!="zero" ? -3.25f : 0f);
                if (scenario=="later")
                {
                    var next=RightNearGroundContracts.Full(ContinuationRow(first+2,dt));
                    a.Pre(next);Hit(a,next,2.25f);Release(a,first+3);
                }
                else Release(a,first+2);
            }
            string result=Report(a);
            return (Event(result,ContinuationPrefix),Event(result,"RIGHT_SHOE_H2_CONTINUATION_SUMMARY_"),foot);
        }

        private static void Pulse231Replays()
        {
            var rows=RowsFrom("RightShoeH2_231").ToArray();
            var windows=rows.Where(r=>r[0]=="W").ToArray();
            var selected=windows.Where(r=>bool.Parse(r[6])).ToArray();
            Check.That(windows.Length==38 && windows.Count(r=>I(r[8].Split('|')[1])>0)==18 &&
                selected.Select(r=>r[2]).SequenceEqual(new[]{"2851","5786"}) &&
                selected.All(r=>r[8]=="0|0|NA|0"),"observed selection and signed control outcomes across 229–231");
            foreach (var w in selected)
            {
                var m=rows.Single(r=>r[0]=="H" && r[1]==w[2]);
                var control=PulseCase(ArmA,"archive",w,m);
                var applied=PulseCase(ArmB,"joined",w,m);
                Check.That(Get(control.window,"mode-action")=="Observe|Observed" && Get(control.window,"state")=="ConditionalPair" &&
                    Get(control.window,"actualH2JoinedSignedNs")=="NA" && control.foot.PostWrites==0,"A compares geometry on the native zero-return trajectory");
                Check.That(Get(applied.window,"mode-action")=="Apply|Applied" && Get(applied.window,"state")=="ActualPair" &&
                    Get(applied.window,"actualH2-local-ready")== (I(w[4])+1)+"|2" && applied.foot.PostWrites==1 && applied.foot.Published==2,
                    "one 232 pulse after one common pulse with a real owner gate");
                var a=Numbers(Get(control.window,"readH2-min-projected-gapMm"));
                var b=Numbers(Get(applied.window,"readH2-min-projected-gapMm"));
                var actual=Numbers(Get(applied.window,"actualH2-min-projected-gapMm"));
                var expected=Numbers(m[11]);
                for (int j=0;j<3;j++)
                {
                    Check.Near(a[j],expected[j],.00004f,"archived conditional H2");
                    Check.Near(b[j],actual[j],.00002f,"physical endpoint used exactly once");
                    Check.Near(actual[j],expected[j],.00004f,"known amended mock endpoint");
                }
                Check.Near(Numbers(Get(applied.window,"candidateAy-offsetMm"))[1],Numbers(m[10])[1],.00001f,"recorded shift");
                Check.That(Get(applied.window,"actualH2JoinedSignedNs")=="-3.25" &&
                    Get(applied.totals,"selected-actualWindowJoined-actualH2Joined")=="1|1|1","signed receipt from closed full solve");
            }
        }

        internal static void SharedContinuation233()
        {
            var rows=RowsFrom("RightShoeH2_231").ToArray();
            var w=rows.First(r=>r[0]=="W" && bool.Parse(r[6]));
            var m=rows.Single(r=>r[0]=="H" && r[1]==w[2]);
            foreach (var arm in new[]{ArmA,ArmB})
            {
                var run=PulseCase(arm,"joined",w,m);
                Check.That(run.foot.PostWrites==1 && run.foot.Published==2 && Get(run.window,"mode-action")=="Apply|Applied",
                    "current A and B both issue the same bounded H2 correction");
            }
        }

        private static void Pulse232Guards()
        {
            var rows=RowsFrom("RightShoeH2_231").ToArray();
            var w=rows.Single(r=>r[0]=="W" && r[2]=="2851");var m=rows.Single(r=>r[0]=="H" && r[1]==w[2]);
            foreach (var c in new[] {
                ("release","Released"),("stop","Censored"),("outside","ActualNotAdmitted"),
                ("noH1Callback","ReadCut"),("zero","ActualPair"),("cancel","ActualPair"),("unreadH2","ActualPair"),
                ("H1Impulse","ActualPair"),("later","ReadCut"),("wrongArm","ReadCut"),
                ("owner","OwnerUnavailable"),("writeFault","WriteFault"),("publishFault","PublishFault"),
                ("natural","NativeHeightInBand"),("noWrite","NoAdjacentWrite"),("cap","OutsideCap"),("unclosedPrior","PriorSolveUnknown") })
            {
                var run=PulseCase(ArmB,c.Item1,w,m);
                Check.That(Get(run.window,"state")==c.Item2,c.Item1+" "+run.window);
                bool noPulse=c.Item1 is "owner" or "natural" or "cap" or "unclosedPrior";
                Check.That(run.foot.PostWrites==(noPulse ? 0 : 1),"one attempt at most "+c.Item1);
                if (c.Item1=="noWrite") Check.That(Get(run.window,"mode-action")=="Apply|None" && run.foot.PreWrites==0 &&
                    run.foot.Published==1,"without the adjacent early write the shared 231 B post-first owner keeps its slot");
                if (c.Item1 is "zero" or "cancel" or "unreadH2")
                    Check.That(Get(run.window,"actualH2JoinedSignedNs")=="NA","missing, cancelled or zero is never credited");
                if (c.Item1 is "zero" or "cancel" or "unreadH2")
                {
                    string closed="255|"+(I(w[4])+2)+"|";
                    string callbacks=c.Item1=="unreadH2" ? "NA|NA" : c.Item1=="cancel" ? "2|0" : "0|0";
                    Check.That(Get(run.window,"actualH2-loadMask-closedAt-nonzeroHits-netNs")==closed+callbacks,
                        "full scheduled load, zero, cancellation and unread callbacks are distinguishable");
                }
                if (c.Item1=="noH1Callback") Check.That(Get(run.window,"actualH2JoinedSignedNs")=="-3.25",
                    "missing H1 evidence censors the readback, while the separate H2 ledger keeps its own closed load");
                if (c.Item1=="H1Impulse") Check.That(!run.window.Contains("issuedForecastMaxResidualMm=") &&
                    Get(run.window,"actualH2JoinedSignedNs")=="-3.25","physical H1 contact keeps actual H2; free forecast is censored");
                if (c.Item1=="later") Check.That(Get(run.window,"actualH2JoinedSignedNs")=="NA" &&
                    Get(run.window,"actualWindow-firstJoined-count-signedNs-unknown")== (I(w[4])+2)+"|1|2.25|0","later closed load remains in its own solve");
                if (c.Item1 is "writeFault" or "publishFault")
                    Check.That(Get(run.totals,"observed-applied-ownerMiss-writeFault-publishFault")==
                        (c.Item1=="writeFault" ? "0|0|0|1|0" : "0|0|0|0|1") && run.foot.Published==1,"ambiguous issue stops without republishing");
            }
            foreach (var arm in new[]{ArmA,ArmB})
            {
                var audit=PulseAudit(arm);var foot=new Shoe();BeforePostSample(audit,foot,arm,40,"valid",current:true);
                var first=RightNearGroundContracts.Ready(RowAt(43));audit.Pre(first);foot.Ready=1;
                var result=audit.CompleteShoe(first.Frame.Step,43,Input(first,.00265f,.00335f),arm,foot,null,null);
                Check.That(result==Rescue.Result.Applied && foot.PostWrites==1 && audit.FirstReady.AdditionalScope==Rescue.BandScope.Qualified,
                    "both live arms inherit the prior (0.50,0.90] mm command on its native window");
            }
        }

        private static void Pulse232Controls()
        {
            var rows=RowsFrom("RightShoeH2_231").ToArray();
            foreach (var arm in new[]{ArmA,ArmB})
            foreach (var c in rows.Where(r=>r[0]=="C"))
            {
                var w=rows.Single(r=>r[0]=="W" && r[1].StartsWith("231-") && r[2]==c[1]);
                var a=PulseAudit(arm);var foot=new Shoe();int origin=I(w[2]),first=I(w[4]);
                for (int n=origin;n<first;n++)
                {
                    var row=ContinuationRow(n,1f/60f);row.LinkedPrecontact=origin-8;
                    a.Pre(row,n==origin ? Audit.Start.Ordinary : Audit.Start.None,n==origin ? Proof(row.Frame,row.LinkedPrecontact) : default);
                    var input=Input(row,n==I(w[3]) ? .00235f : .001f);
                    a.CompleteShoe(row.Frame.Step,n,input,arm,foot,null,null);Hit(a,row);
                }
                var h1=RightNearGroundContracts.Ready(ContinuationRow(first,1f/60f));var g=Numbers(c[2]);
                h1.Min=g[0]*.001f;h1.Pred=g[1]*.001f;h1.Frame.Gap=h1.GapY=g[2]*.001f;a.Pre(h1);
                foot.Ready=1;var predicted=Numbers(w[9]);
                var next=Input(h1,predicted[0]*.001f,predicted[1]*.001f);
                next.FreeDelta=Vector3.up*predicted[2]*.001f;
                a.CompleteShoe(h1.Frame.Step,first,next,arm,foot,null,null);Hit(a,h1);
                var h2=RightNearGroundContracts.Full(ContinuationRow(first+1,1f/60f));g=Numbers(c[3]);
                h2.Min=g[0]*.001f;h2.Pred=g[1]*.001f;h2.Frame.Gap=h2.GapY=g[2]*.001f;
                a.Pre(h2);Hit(a,h2,F(c[4]));Release(a,first+2);
                var result=Event(Report(a),ContinuationPrefix);
                Check.That(Get(result,"state")==w[5] && Get(result,"mode-action")==RightBeforeFirstAudit.ContinuationForArm(arm)+"|None" &&
                    foot.PreWrites==(I(w[3])>0 ? 1 : 0) && foot.PostWrites==0,"protected native positive "+origin+"/"+arm);
                Check.Near(F(Get(result,"actualH2JoinedSignedNs")),F(c[4]),.000001f,"signed H2 from the recorded control");
            }
        }

        private static void Pulse232Capacity()
        {
            for (int pass=0;pass<2;pass++)
            {
                var audit=PulseAudit(ArmB);var foot=new Shoe();
                long initial=GC.GetAllocatedBytesForCurrentThread();
                for (int j=0;j<80;j++) FeedContinuation(audit,foot,40+j*8,ArmB);
                long bytes=GC.GetAllocatedBytesForCurrentThread()-initial;
                if (pass==0) continue;
                Check.That(bytes==0 && foot.PreWrites==80 && foot.PostWrites==80 && foot.Published==160,
                    "one shared and one continuation write per window without per-solve allocations, bytes="+bytes);
                var totals=Event(Report(audit),"RIGHT_SHOE_H2_CONTINUATION_SUMMARY_");
                Check.That(Get(totals,"entries-saved-omitted")=="80|64|16" &&
                    Get(totals,"observed-applied-ownerMiss-writeFault-publishFault")=="0|80|0|0|0",
                    "physical decisions survive the witness cap");
            }
        }
    }
}
