using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Q = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseQualification;
using D = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseDescent;
using F = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string Qualification="RIGHT_RELEASE_QUALIFICATION_WINDOW_V042210", QStep="RIGHT_RELEASE_QUALIFICATION_STEP_V042210";
        private const string QControl="RIGHT_RELEASE_QUALIFICATION_CONTROL_V042210", QAngle="RIGHT_RELEASE_QUALIFICATION_TORQUE_STEP_V042210";
        internal static void RunReleaseQualification()
        {
            Check.Run("221 all six archived 220 B warnings and the two distinct same-ankle opportunities", ArchivedQualificationRules);
            Check.Run("221 original four commands reproduce each changed endpoint up to the native unheld first miss", ArchivedQualificationEndpoints);
            Check.Run("221 the next real identity hold and consecutive geometry determine conditional ordinary", QualificationHold);
            Check.Run("221 same-step hardware, missing receipts, owner changes and margins cut the position trail", QualificationFailures);
            Check.Run("221 zero target after the fourth slot and after early strong respects ordinary PD and changed dt", QualificationReturn);
            Check.Run("221 actual pair and ledger continue past native miss or horizon and do not inherit shadow load", QualificationControl);
            Check.Run("221 one-solve rotation preserves both bodies' budget, model error and adjacent native endpoint", QualificationTorque);
        }

        private static string QReport(Q q)
        { var b=new StringBuilder();q.Append(b,1);return b.ToString(); }
        private static Trace.Tick ArchiveQualification(string[] r)
        {
            int n=int.Parse(r[1]);
            float pred=r[15]=="NA" ? float.NaN : Num(r[15]);
            var t=DescentTick(n,Num(r[13]),pred);
            t.Step.Sequence=int.Parse(r[2]); t.Source.Clock.Sequence=t.Step.SourceSequence=int.Parse(r[3]);
            t.Step.Dt=Num(r[4])*.001f; t.Age=Num(r[5])*.001f; t.Phase=Enum.Parse<Phase>(r[6]);
            t.Gait=GaitReceipt(bool.Parse(r[7])); t.QualifiedIdentity=bool.Parse(r[10]);
            // The probe shape and in-plane origin are fixture constants. The measured heights,
            // vertical lever, relative ankle vector, selected controller inputs and clocks are from the log.
            // There is no archived release quaternion to synthesize a SelectedPlane projection.
            t.RightReference=r[11]=="Entry" ? Trace.Reference.Entry : Trace.Reference.Unavailable;
            t.ControlMin=Num(r[12])*.001f; t.BoxMin=Num(r[14])*.001f;
            t.Lower=Vector3.up*(Num(r[17])*.001f); t.Foot=t.Lower+Triple(Values(r[16]))*.001f;
            t.DescentShoe=new D.ShoeReading(20,Num(r[18])*.001f,0f,true);
            t.ReleasedShoeCommand=default;
            if(r[20]!="NA")
            {
                var c=Values(r[24]);var issued=Triple(Values(r[22]));
                t.ReleasedShoeCommand=new LandingFootTraction.Input { Applied=issued,Drag=c[4],Tether=new RightAnkleLandingSequence.Tether {
                    IssuedLocal=int.Parse(r[20]),Raw=Triple(Values(r[21])),VerticalTerms=Triple(Values(r[23])),BaselineAppliedY=issued.y,
                    BaseCap=c[0],SelectedCap=c[1],Kp=c[2],Kd=c[3],HardGap=FootContactGeometryLimits.AnchorValidityMeters } };
            }
            if(r[25].StartsWith("True") || r[25].StartsWith("False"))
            {
                var e=r[25].Split('|');
                t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=t.Floor,NativeInside=t.Inside,NativeSole=t.RightEntryMin,
                    Confirmed=bool.Parse(e[0]),IdentityHeld=bool.Parse(e[1]),LegacyReady=bool.Parse(e[2]) };
            }
            t.Miss=r[26]=="FirstMiss";
            return t;
        }
        private static void ArchivedQualificationRules()
        {
            var rows=Data("RightReleaseQualification220");
            var yes=rows.Where(r=>r[19]=="Warn").ToArray();
            Check.That(yes.Length==6,"all native warnings, three distinct releases");
            foreach(var r in yes)
            {
                var t=ArchiveQualification(r);var f=D.Predict(t,bool.Parse(r[8]),t.RightEntryMin,true);
                Check.That(f==D.Forecast.Warn && Q.PositionRule(t,f,t.RightEntryMin,t.ControlMin)==(t.Local==2854 || t.Local==2855),"current PRE rule "+r[1]);
            }
            foreach(var (n,expected,matched) in new[]{(2730,true,.702f),(2788,true,-.096f),(2858,false,-3.473f)})
            {
                var t=ArchiveQualification(rows.Single(r=>r[1]==n.ToString()));
                Check.Near((t.ControlMin+t.Foot.y-t.Lower.y)*1000f,matched,.002f,"target rotation on the real ankle");
                Check.That(Q.AngleRule(t,t.RightEntryMin,t.ControlMin)==expected,"independent of Spread and of the actual miss flag");
                Check.That(!t.ReleaseAngle.Captured,"a historical quaternion or torque receipt cannot be inferred");
            }
        }
        private static void ArchivedQualificationEndpoints()
        {
            var q=new Q();
            foreach(var r in Data("RightReleaseQualification220").Where(r=>r[0]=="2846"))
                q.Observe(ArchiveQualification(r),true,true);
            Check.That(q.Warnings==2 && q.RuleMatches==2 && q.FirstIssue==2854 && q.OffsetSolves==4 && q.ReturnSolves==1,
                "one trigger, one four-slot block, real zero-offset command at miss");
            var rows=Records(QReport(q),QStep);
            foreach(var (n,sole,gap) in new[]{(2855,-.992651f,3.405490f),(2856,-1.166872f,2.377092f),
                (2857,-.938325f,1.377781f),(2858,-.672374f,1.606419f)})
            {
                var row=rows.Single(s=>Val(s,"origin-local-shared-source").Split('|')[1]==n.ToString());
                var v=Values(Val(row,"nativeSole-gap-candidateSole-gapMm"));
                Check.Near(v[2],sole,.0001f,"conditional sole "+n);Check.Near(v[3],gap,.0001f,"conditional ankle norm "+n);
            }
            Check.That(q.Running && q.FirstMiss==2858 && q.FirstHeld==0 && q.Eligible==0 && q.FirstMarginLoss==0,"history stops at first strong, identity not held");
            q.EndNative(2858,"FirstMiss"); Check.That(q.WantsTail && q.Running,"native decision does not terminate a free trial");
            q.Close(2858,"EndOfArchive"); Check.That(q.End=="EndOfArchive" && q.Eligible==0,"no post-miss claim from the archived endpoint");
        }

        private static Trace.Tick QualificationTick(int n,bool strong=false,bool held=false)
        {
            var t=DescentTick(n,.2f,-3.1f);
            t.ControlMin=-.003f;t.Gait=GaitReceipt(strong);
            if(strong)t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=t.Floor,Confirmed=true,IdentityHeld=held,LegacyReady=true,
                NativeInside=true,NativeSole=t.BoxMin };
            return t;
        }
        private static void QualificationHold()
        {
            var q=new Q(); q.Observe(QualificationTick(1),true,true);
            for(int n=2;n<=7;n++)
            {
                var t=QualificationTick(n,true,n>=5);
                t.Entry.LegacyReady=n!=4 && n!=5;
                t.Miss=n==2;
                q.Observe(t,true,n==2);
                if(n==2)q.EndNative(n,"FirstMiss");
                if(n<7)Check.That(q.Eligible==0 && q.Running,"wait for both native identity and consecutive geometry "+n);
            }
            Check.That(q.OffsetSolves==1 && q.ReturnSolves==5 && q.FirstMiss==2 && q.FirstHeld==5 && q.Eligible==7 && q.End=="ConditionalOrdinary",
                "native miss retained, no later invented contact or fifth shift");
            var q2=new Q();q2.Observe(QualificationTick(1),true,true);
            var first=QualificationTick(2,true,true);first.Entry.Confirmed=false;q2.Observe(first,true,true);
            var next=QualificationTick(3,true,true);next.Entry.Confirmed=false;q2.Observe(next,true,true);
            Check.That(q2.Eligible==0,"two geometry samples cannot replace native confirmed stance");
            q2.Observe(QualificationTick(4,true,true),true,true);
            Check.That(q2.Eligible==4,"eligibility at the first confirmed PRE");
        }
        private static void QualificationFailures()
        {
            foreach(string reason in new[]{"Precontact","Formal","FloorIdentityLost","MissingEntryReceipt","GaitExit","SourceCoverageOrExcursion",
                "Discontinuity","Clock","ShoeChanged","HardAnkleGap","MissingOrInconsistentGeometry","MissingCommand","ThreeAxisBudget","CandidateDepthMiss"})
            {
                var q=new Q();q.Observe(QualificationTick(1),true,true);
                var t=QualificationTick(2,true); bool near=true;
                switch(reason)
                {
                    case "Precontact":t.Precontact=true;break;
                    case "Formal":t.Active=true;t.Entry=default;break;
                    case "FloorIdentityLost":t.QualifiedIdentity=false;break;
                    case "MissingEntryReceipt":t.Entry.Floor++;break;
                    case "GaitExit":t.Phase=Phase.Swing;break;
                    case "SourceCoverageOrExcursion":near=false;break;
                    case "Discontinuity":t.Step.Epoch++;break;
                    case "Clock":t.Step.Dt=.101f;break;
                    case "ShoeChanged":t.DescentShoe=new D.ShoeReading(303,t.DescentShoe.LowestLeverY,0f,true);break;
                    case "HardAnkleGap":t.Lower.x+=.031f;break;
                    case "MissingOrInconsistentGeometry":t.BoxMin-=.001f;break;
                    case "MissingCommand":t.ReleasedShoeCommand=default;break;
                    case "ThreeAxisBudget":t.ReleasedShoeCommand.Applied=t.ReleasedShoeCommand.Tether.Raw=new Vector3(60f,0,0);break;
                    case "CandidateDepthMiss":t.BoxMin=t.RightEntryMin=-.01f;t.Foot.y=t.BoxMin-t.DescentShoe.LowestLeverY;t.Lower=t.Foot;t.Entry.NativeSole=t.BoxMin;break;
                }
                q.Observe(t,near,true);
                Check.That(q.End==reason && q.Eligible==0 && q.OffsetSolves==1,reason+" ended "+q.End);
            }
            var lost=new Q();lost.Observe(QualificationTick(1),true,true);
            var wide=QualificationTick(2);wide.Lower.x+=.0048f;lost.Observe(wide,true,true);
            for(int n=3;n<=4;n++)lost.Observe(QualificationTick(n,true,true),true,true);
            Check.That(lost.End=="OrdinaryWithMarginLoss" && lost.FirstMarginLoss==2 && lost.Eligible==0,"earlier failed radial margin cannot be washed out");
            var unavailable=new Q();var broken=QualificationTick(1);broken.ReleasedShoeCommand=default;unavailable.Observe(broken,true,true);
            Check.That(unavailable.Attempt==1 && unavailable.FirstIssue==0 && unavailable.End=="MissingCommand","tried without an actual issued solve");
        }
        private static void QualificationReturn()
        {
            var q=new Q(); var reference=default(RightReleaseHeightReplay.State);
            for(int n=1;n<=10;n++)
            {
                var t=QualificationTick(n);t.Step.Dt=n%2==0?.012f:.019f;
                if(n==2)t.ControlMin=.001f;
                q.Observe(t,true,true);
                var row=Records(QReport(q),QStep).Last();
                Check.Near(Values(Val(row,"nativeSole-gap-candidateSole-gapMm"))[2],(t.BoxMin+reference.Height)*1000,.00003f,"current PRE cannot see current command");
                float target=n<=4 ? Math.Max(0f,-t.ControlMin) : 0f;
                var err=RightReleaseHeightReplay.Advance(t.ReleasedShoeCommand,n,t.Step.Dt,target,0f,ref reference,out float delta);
                Check.That(err==null,"fixture actuator within budget");
                var v=Values(Val(row,"requestedOffsetMm-deltaA"));Check.Near(v[0],1000*target,.00001f,"four consecutive slots, not four positive slots");
                Check.Near(v[1],delta,.00002f,"zero-target ordinary feedback, varying dt");
            }
            Check.That(q.OffsetSolves==3 && q.ReturnSolves==7 && q.Running,"future matching warnings never restart offset block");
        }
        private static void QualificationControl()
        {
            foreach(string mode in new[]{"trial","precontact","horizon","stop","cut","lowerChange"})
            {
                var trace=new Trace();var ledger=new RightFormalLoadAudit();
                for(int i=1;i<=3;i++)RenderAt(trace,i,.01f*i,.002f);
                bool shift=mode=="trial" || mode=="cut" || mode=="stop";
                int entry=mode=="horizon"?38:9;
                int last=mode=="stop"?5:mode=="cut"?7:mode=="lowerChange"?10:entry+2;
                for(int n=1;n<=last;n++)
                {
                    RenderAt(trace,n+3,.01f*(n+3),.002f);
                    var t=QualificationTick(n,shift && n>=5,shift && n>=7);
                    t.Source=trace.Source(1).Current;t.Step.SourceSequence=t.Source.Clock.Sequence;
                    t.Was=n==1 || n==2 || n>entry;t.Active=n==1 || n==entry || n==entry+1;
                    t.Ordinary=n==1 || (n==entry && mode!="trial");t.Recovery=n==entry && mode=="trial";
                    if(n==2)t.ReleaseReason=StrongExit;
                    t.RightPredictionKnown=shift && n>=3;t.Miss=shift && n==5;
                    t.Precontact=(mode=="precontact" || mode=="lowerChange") && n>=4 && n<entry;
                    if(mode=="lowerChange" && n==6)t.DescentShoe=new D.ShoeReading(21,t.DescentShoe.LowestLeverY,0f,true);
                    if(mode=="cut" && n==6)t.Body+=5;
                    var s=Ledger(t);ledger.Pre(s,t.Recovery ? RightFormalLoadAudit.Start.Recovery :
                        t.Ordinary ? RightFormalLoadAudit.Start.Ordinary : RightFormalLoadAudit.Start.None);
                    if(t.Active)ledger.Callback(s.Frame,t.Floor,false,"STAY",n==1?3f:-2.5f);
                    SendPair(trace,t);
                    if(shift && n==5)Check.That(trace.WantsReleaseQualification && !trace.WantsReleasedShoeCommand,
                        "221 continues on the existing paired trace while the native first-miss window is sealed");
                }
                trace.Seal();string unjoined=trace.Summary(ledger);ledger.Seal();string report=trace.Summary(ledger);
                var control=Records(report,QControl).Single();var q=Records(report,Qualification).Single();
                var original=Records(report,Interval).Single();
                if(mode=="lowerChange")
                {
                    Check.That(Val(control,"end")=="ControlBodyChanged" && Val(control,"nextActualOutcome-steps-Ns")=="NA|NA|NA",
                        "a closed position trail cannot join a different physical shin");
                }
                else if(mode=="cut" || mode=="stop")
                {
                    Check.That(Val(control,"nextActualOutcome-steps-Ns")=="NA|NA|NA" &&
                        Val(q,"end-local").StartsWith(mode=="cut"?"Discontinuity|":"RunEnd|"),"interrupted trial has no later native entry");
                }
                else
                {
                    Check.That(Val(Records(unjoined,QControl).Single(),"nextActualOutcome-steps-Ns")=="Unknown|NA|NA","unsealed ledger remains unknown");
                    Check.That(Val(control,"nextActualOutcome-steps-Ns")=="CLOSED_LOADED_IMPULSE|2|-5" &&
                        Val(control,"origin-nativeFirstMiss-nextFormal")=="2|"+(shift?5:0)+"|"+entry &&
                        Val(control,"motion-origin-next")=="STEADY|STEADY","join genuine next moving window, exact signed impulse "+mode+" "+control);
                    if(shift)Check.That(Val(original,"end-eventLocal-lastObserved")=="FirstMiss|5|5" &&
                        Val(q,"end-local")=="ConditionalOrdinary|7" && Val(control,"kind")=="Recovery" &&
                        Val(control,"candidateExposure")=="ConditionallyShifted","native miss, conditional ordinary and actual recovery keep distinct clocks");
                    else Check.That(Val(q,"end-local").StartsWith(mode=="horizon"?"Horizon|":"Precontact|") &&
                        Val(control,"candidateExposure")=="NoOffsetObserved","later unmodified moving control");
                }
                if(mode=="precontact")Check.That(Val(control,"firstNativePrecontact")=="4" &&
                    Val(control,"ruleCoverage")=="MissingForecastOrReference","native zero exposure distinguished from missing evidence");
                Check.That(report==trace.Summary(ledger),"repeatable sealed trace");
            }
        }

        private static void QualificationTorque()
        {
            var p=RightFootLandingContracts.Pose();var m=RightFootLandingContracts.Motion();var pair=RightFootLandingContracts.Pair();
            var f=F.Predict(p,m);F.Compare(p,m,pair,ref f);
            Check.That(f.State==F.Status.Favorable && f.ExtraGapBound>0 && f.DeltaTorque.magnitude>0,"real paired-body forecast with test bodies");
            foreach(string mode in new[]{"free","owner","cut","missing","overBudget","limit"})
            {
                var q=new Q();var result=f;
                if(mode=="overBudget")
                {
                    var occupied=pair;occupied.RealizedRelativeA=Vector3.right*(-200f);
                    result=F.Predict(p,m);F.Compare(p,m,occupied,ref result);
                    Check.That(result.State==F.Status.NoBudget && result.Rejected.HasFlag(F.Reject.Budget),"actual relative budget unavailable");
                }
                var t=DescentTick(1,-3f,-4f);t.ControlMin=.001f; t.QualifiedIdentity=false;
                if(mode!="missing")t.ReleaseAngle=Q.AngleReading.From(result,.02f,0f);
                q.Observe(t,true,true);
                if(mode=="cut")q.Close(1,"RunEnd");
                else
                {
                    var next=DescentTick(2,-1.8f,0);next.Precontact=mode=="owner";next.RightPredictionKnown=false;
                    if(mode=="limit")next.Lower.x+=.008f;
                    next.ControlMin=-.004f;q.Observe(next,true,true);q.Close(2,"RunEnd");
                }
                var row=Records(QReport(q),QAngle).Single();
                Check.That(Val(row,"qualified")=="False" && q.FirstIssue==0,"rotation diagnostic cannot authorize a position shift or contact");
                if(mode=="missing" || mode=="cut")
                {
                    Check.That(Val(row,"closure")==(mode=="cut"?"RunEnd":"NoIssuedMotion") && Val(row,"nextNative-modelError-conditional-gapBoundMm")=="NA|NA|NA|NA",
                        "no replacement for a missing adjacent endpoint or receipt");continue;
                }
                Check.That(Val(row,"closure")==(mode=="owner"?"NextPreAtPrecontact":"AdjacentPre"),"only the completed free step");
                var v=Val(row,"nextNative-modelError-conditional-gapBoundMm").Split('|');
                Check.Near(Num(v[0]),-1.8f,.00001f,"next measured");
                Check.Near(Num(v[1]),-1.8f-1000f*result.Box,.00002f,"issued model error retained");
                if(mode=="overBudget")Check.That(v[2]=="NA" && v[3]=="NA","no conditional result from a rejected torque");
                else
                {
                    Check.Near(Num(v[2]),-1.8f+1000f*(f.TrialBox-f.Box),.00001f,"conditional difference at the following native endpoint");
                    Check.Near(Num(v[3]),1000f*f.ExtraGapBound+(mode=="limit"?8:0),.00001f,"opposite reaction retained in next ankle bound");
                    string counts=Val(Records(QReport(q),"RIGHT_RELEASE_QUALIFICATION_TORQUE_V042210").Single(),"opportunities-captured-missing-nextPre-favorable-buffered");
                    Check.That(counts==(mode=="limit"?"1|1|0|1|1|0":"1|1|0|1|1|1"),"next-step radial bound");
                }
            }
        }
    }
}
