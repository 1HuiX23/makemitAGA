using System;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseDescent;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private const string DescentWindow="RIGHT_RELEASE_DESCENT_WINDOW_V042200", DescentStep="RIGHT_RELEASE_DESCENT_STEP_V042200";
        internal static void RunReleaseDescent()
        {
            Check.Run("220 archived 219 B one-solve warning and two native hold controls", ArchivedDescent);
            Check.Run("220 all archived ankle vectors, earliest infeasible depths and two Spread boundaries", ArchivedRoom);
            Check.Run("220 signed vertical section and native prediction boundary cases", DescentEdges);
            Check.Run("220 eight-corner endpoint closure separates lower COM, ankle travel and switching lowest corners", DescentMovement);
            Check.Run("220 correctly scores warnings, unknowns, buffer-only and held source solves", DescentScoring);
            Check.Run("220 free prefix follows a native reference replay cut and stops before the first owned solve", DescentIntegration);
            Check.Run("220 lower body, shape, plane, missing side, held clock, footprint and restart boundaries", DescentCuts);
            Check.Run("220 bounded detail preserves both sides of late landmarks and the pending run-end warning", DescentLimit);
        }

        private static void ArchivedDescent()
        {
            var rows=Data("RightReleaseDescent219").ToDictionary(r=>int.Parse(r[1]));
            foreach (var (n,expected,outcome) in new[] {
                (3731,Audit.Forecast.Warn,Audit.PairScore.Confirmed), (2829,Audit.Forecast.Hold,Audit.PairScore.Held),
                (4425,Audit.Forecast.Hold,Audit.PairScore.Held) })
            {
                var r=rows[n]; var next=rows[n+1];
                // Qualified near-plane free-shoe PREs with a real command. Only the predicate
                // inputs common to these three receipts are exercised; 219 did not log lower COM.
                var t=HeightTick(n,Num(r[5]),Num(r[6]),0f,bool.Parse(r[9]));
                t.RightPredictionKnown=r[11]!="NA"; t.RightPredicted=Num(r[11])*.001f;
                t.QualifiedIdentity=bool.Parse(r[12]); t.Step.Dt=Num(r[4])*.001f;
                var f=Audit.Predict(t,true,t.RightEntryMin,r[10]==r[1]);
                Check.That(f==expected && int.Parse(next[2])==int.Parse(r[2])+1 && r[0]==next[0],"exact solved neighbor and archived issue");
                Check.That(Audit.Score(f,Num(next[6])*.001f)==outcome,"next native shoe clearance");
                Check.That((n==3731)==(Num(r[5])>0f),"one warning with a positive target, two holds with below-plane targets");
            }
            Check.That(rows[3731][3]==rows[3732][3] && rows[3732][3]!=rows[3733][3] &&
                rows[3733][13]=="FirstMiss" && rows[3733][10]=="NA","held render, native crossing precedes native decision");
            Check.Near(Num(rows[3731][11]),-6.05300535f,.00001f,"native eight-corner extrapolation");
            Check.Near(Num(rows[3732][6]),-3.23320925f,.00001f,"actual PhysX endpoint");
            Check.That(rows[3730][11]=="NA" && rows[2830][11]=="NA","archive gaps remain unknown");
        }

        private static void ArchivedRoom()
        {
            var rows=Data("RightReleaseDescent219");
            Check.That(rows.Length==61,"distinct native PREs");
            foreach (var r in rows)
                Check.Near(Triple(Values(r[8])).magnitude,Num(r[7]),.00002f,"retained native XYZ and norm");
            foreach (var (origin,first,last,need,room,missing) in new[] {
                (4992,4997,5000,12.16158f,4.6268f,7.535f), (5056,5060,5063,15.23238f,4.3720f,10.860f) })
            {
                var segment=rows.Where(r=>int.Parse(r[0])==origin).OrderBy(r=>int.Parse(r[1])).ToArray();
                Audit.VerticalRoom Budget(string[] s) => new Audit.VerticalRoom(Num(s[6])*.001f,Triple(Values(s[8]))*.001f,true);
                Check.That(int.Parse(segment.First(r=>Budget(r).Status==Audit.Fit.HeightShortfall)[1])==first,"first deficient height");
                var r=segment.Last(); var b=Budget(r);
                Check.That(int.Parse(r[1])==last && r[12]=="False" && Num(r[14])>25f && first<last,"late five-point rejection");
                Check.Near(b.Need*1000,need,.001f,"vertical height demand");
                Check.Near(b.Upper*1000,room,.001f,"largest permitted rise with this signed 3D ankle");
                Check.Near(b.Shortfall*1000,missing,.001f,"missing vertical travel");
                if (origin==4992)
                    Check.That(Budget(segment.Single(s=>s[1]=="4994")).Status==Audit.Fit.NoUpwardRoom &&
                        Budget(segment.Single(s=>s[1]=="4994")).Need==0f,"positive-height radial exclusion remains distinct");
            }
            var lastMiss=rows.Single(s=>s[1]=="3733");
            var actual=new Audit.VerticalRoom(Num(lastMiss[6])*.001f,Triple(Values(lastMiss[8]))*.001f,true);
            Check.Near(actual.Shortfall*1000,.2969f,.0008f,"decision-time gap cannot be spent at 3731");
        }

        private static Trace.Tick DescentTick(int local,float clearanceMm,float predictedMm)
        {
            var t=HeightTick(local,1f,clearanceMm,0f);
            t.RightPose=new Trace.SelectedPose { Source=Quaternion.identity,Control=Quaternion.identity,
                Center=new Vector3(.005f,.002f,.004f),Half=new Vector3(.04f,.012f,.095f) };
            float arm=FootTransitionSource.LowestLever(Quaternion.identity,t.RightPose.Center,t.RightPose.Half).y;
            t.Lower=t.Foot=Vector3.up*(clearanceMm*.001f-arm);
            t.DescentShoe=new Audit.ShoeReading(20,arm,t.Lower.y+.09f,true);
            t.RightPredictionKnown=float.IsFinite(predictedMm); t.RightPredicted=predictedMm*.001f;
            return t;
        }

        private static string DescentReport(Audit a,int origin=1)
        {
            var b=new StringBuilder();a.Append(b,origin,"RunEnd","Unknown","NoFormalInWindow");return b.ToString();
        }

        private static void DescentEdges()
        {
            var r=new Audit.VerticalRoom(Audit.Low,Vector3.right*Audit.Radius,true);
            Check.That(r.Status==Audit.Fit.Fits && r.Upper==0f && r.Need==0f,"equality at radius and low edge");
            Check.That(new Audit.VerticalRoom(-.001f,new Vector3(.004f,0,.004f),true).Status==Audit.Fit.LateralOutside,"two planar axes");
            var below=new Audit.VerticalRoom(.001f,Vector3.up*(-.007f),true);
            Check.That(below.Status==Audit.Fit.Fits && below.Lower>.002f && below.Need==0f,"a strictly positive rise may be needed just to enter the sphere");
            var high=new Audit.VerticalRoom(.001f,Vector3.up*.007f,true);
            Check.That(high.Status==Audit.Fit.NoUpwardRoom && high.Upper<0f,"signed upper edge retained");
            Check.That(new Audit.VerticalRoom(0f,Vector3.zero,false).Status==Audit.Fit.Unavailable &&
                new Audit.VerticalRoom(float.NaN,Vector3.zero,true).Status==Audit.Fit.Unavailable,"outside or unknown");
            var t=DescentTick(1,0,-4f);
            Audit.Forecast F(float h)=>Audit.Predict(t,true,h,true);
            t.RightPredicted=Audit.Low; Check.That(F(0)==Audit.Forecast.Hold,"exact buffer edge");
            t.RightPredicted=-.0018f; Check.That(F(-.0019f)==Audit.Forecast.Hold,"already in buffer but rising");
            t.RightPredicted=-.004f; Check.That(F(-.002f)==Audit.Forecast.Warn && F(-.002001f)==Audit.Forecast.AlreadyDeep,"native strict crossing");
            t.RightPredictionKnown=false;Check.That(F(0)==Audit.Forecast.MissingPrediction,"no native forecast");
            t.RightPredictionKnown=true;Check.That(!t.Gait.Stance && F(0)==Audit.Forecast.Warn,"weak stance can warn");
            Check.That(Audit.Predict(t,false,0f,true)==Audit.Forecast.Unqualified,"source excursion or missing history");
            t.Gait=new FootGaitEvidence(5,true,99,0,Vector3.up,0,.40f);
            Check.That(F(0)==Audit.Forecast.Unqualified,"same five probes on another floor");
            t.Gait=GaitReceipt(false); t.QualifiedIdentity=false;Check.That(F(0)==Audit.Forecast.Unqualified,"identity separate from full footprint");
            t.QualifiedIdentity=true;t.Phase=Phase.Swing;Check.That(F(0)==Audit.Forecast.Unqualified,"real swinging shoe");
            t.Phase=Phase.Stance;t.Age=.11f;Check.That(F(0)==Audit.Forecast.Unqualified,"unusable source age");
        }

        private static void DescentMovement()
        {
            var a=new Audit();
            Trace.Tick Pose(int n,float angle,float lower,float footY,float comY)
            {
                var t=DescentTick(n,0,1); var q=Quaternion.AngleAxis(angle,Vector3.right);
                var c=t.RightPose.Center; var h=t.RightPose.Half; var arm=FootTransitionSource.LowestLever(q,c,h);
                t.Lower=Vector3.up*lower;t.Foot=Vector3.up*footY;
                // Independent enumeration includes both ends of the shoe even when pitch reverses.
                float min=float.PositiveInfinity;
                foreach(int x in new[]{-1,1}) foreach(int y in new[]{-1,1}) foreach(int z in new[]{-1,1})
                    min=MathF.Min(min,(t.Foot+q*(c+new Vector3(x*h.x,y*h.y,z*h.z))).y);
                if(n>=2)t.RightFloorCenter.y+=.0000004f;
                t.RightPose.PlaneTop=t.RightFloorCenter.y+t.RightFloorHalf.y;
                t.RightEntryMin=t.BoxMin=min-t.RightPose.PlaneTop;t.DescentShoe=new Audit.ShoeReading(20,arm.y,comY,true);return t;
            }
            var t0=Pose(1,-8,.03f,.031f,.12f);var t1=Pose(2,16,.027f,.029f,.119f);
            a.Observe(t0,true);a.Observe(t1,true);
            var report=DescentReport(a);var row=Records(report,DescentStep).Last();
            var d=Values(Val(row,"deltaBox-lower-gapY-lever-plane-closureMm"));
            Check.Near(d[1],-3,.00002f,"shin ankle translation");
            Check.Near(d[2],1,.00002f,"shoe-relative ankle motion");
            float trueLever=(t1.BoxMin+t1.RightPose.PlaneTop-t1.Foot.y)-(t0.BoxMin+t0.RightPose.PlaneTop-t0.Foot.y);
            Check.Near(d[3],trueLever*1000,.00005f,"box tilt with a different lowest corner");
            Check.Near(d[4],(t1.RightPose.PlaneTop-t0.RightPose.PlaneTop)*1000f,.000001f,"signed plane contribution");
            Check.Near(d[0],d[1]+d[2]+d[3]-d[4],.00003f,"independent eight-corner closure");
            var shin=Values(Val(row,"deltaLowerCom-comToAnchorMm"));
            Check.Near(shin[0],-1,.00002f,"measured shank center");
            Check.Near(shin[1],-2,.00002f,"shank center to ankle");
            Check.That(Val(Records(report,DescentWindow).Single(),"pose-nativeBox-deltaClosureFaults")=="0|0|0","all separate geometry checks agree");
            var bad=Pose(3,16,.027f,.029f,.119f);bad.RightEntryMin+=.001f;
            bad.DescentShoe=new Audit.ShoeReading(20,bad.DescentShoe.LowestLeverY+.002f,.119f,true);a.Observe(bad,true);
            Check.That(Val(Records(DescentReport(a),DescentWindow).Single(),"pose-nativeBox-deltaClosureFaults")=="1|1|1","independent native and orientation discrepancies stay visible");
        }

        private static void DescentScoring()
        {
            foreach (var (pred,endpoint,qualified,score) in new[] {
                (-5f,-2.001f,true,"Confirmed"),(-5f,-2f,true,"BufferOnly"),(-5f,-1.7f,true,"WarningNoCross"),
                (0f,-3f,true,"MissedCross"),(0f,1f,true,"Held"),(float.NaN,-3f,true,"UnknownCross"),
                (-5f,-3f,false,"UnqualifiedCross") })
            {
                var a=new Audit();var pre=DescentTick(1,-1.4f,pred); pre.QualifiedIdentity=qualified;pre.Step.Dt=.02f;
                var end=DescentTick(2,endpoint,0f);end.Source.Clock=pre.Source.Clock;end.Step.SourceSequence=pre.Source.Clock.Sequence;
                end.Fresh=false;end.Step.Dt=.012f;
                a.Observe(pre,true);a.Observe(end,true);
                var row=Records(DescentReport(a),DescentStep).Last();
                Check.That(Val(row,"pair")==score,"audit scores "+score);
                Check.That(Val(row,"fromLocal-source-dtMs-forecast-predMm").StartsWith("1|1|") &&
                    Math.Abs(Num(Val(row,"fromLocal-source-dtMs-forecast-predMm").Split('|')[2])-20)<.0001,"issuer dt and source retained");
                Check.That(Val(row,"origin-local-shared-source")=="1|2|2|1","new solve can close on held source");
            }
        }

        private static void DescentIntegration()
        {
            var trace=new Trace();var ledger=new RightFormalLoadAudit();
            for(int n=1;n<=3;n++)RenderAt(trace,n,.01f*n,.002f);
            for(int n=1;n<=7;n++)
            {
                RenderAt(trace,n+3,(n+3)*.01f,.002f);
                var t=DescentTick(n,n==4?-1.4f:n==5?-3.23f:0f,n==4?-6.05f:2f);
                t.Step.SourceSequence=n+3;t.Source=trace.Source(1).Current;
                t.Was=n is 1 or 2 or 7;t.Active=n is 1 or 6 or 7;t.Ordinary=n is 1 or 6;
                t.Precontact=n==5;t.QualifiedIdentity=n!=3;t.Gait=GaitReceipt(n>=6);
                if(n==2)t.ReleaseReason=StrongExit;
                var s=Ledger(t);ledger.Pre(s,t.Ordinary?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if(t.Active)ledger.Callback(s.Frame,42,false,"STAY",n==1?3f:4f);
                SendPair(trace,t);
                if(n==3)Check.That(trace.WantsReleasedShoeGeometry && !trace.WantsReleasedShoeCommand,"old command lane has cut before warning");
            }
            ledger.Seal();trace.Seal();string log=trace.Summary(ledger);
            var w=Records(log,DescentWindow).Single();var rows=Records(log,DescentStep);
            Check.That(Val(w,"freeEnd-local")=="Precontact|5" && Val(w,"formalEnd")=="Ordinary" &&
                Val(w,"warn-confirmed-bufferOnly-noCross-censored")=="1|1|0|0|0","warning survives 219 cut, closes when precontact opens");
            Check.That(Val(rows.Single(r=>Val(r,"origin-local-shared-source").StartsWith("2|5|")),"pair")=="Confirmed" &&
                Val(rows.Last(),"pair")=="None" && Val(rows.Last(),"forecast")=="Closed","incoming free solve only, no outgoing contact prediction");
            Check.That(Val(rows.Last(),"marks").Contains("NativeDecision") && Val(w,"nextNativeFormal").Contains("LOADED_IMPULSE") &&
                Val(w,"nextNativeFormal")==Val(Records(log,Interval).Single(),"nextFormal-outcome-steps-Ns").Split('|')[0],
                "independent native landing and exact physical load ledger");
            Check.That(log==trace.Summary(ledger),"repeated sealed read is idempotent");
        }

        private static void DescentCuts()
        {
            foreach(var reason in new[]{"LowerBodyChanged","ShoeBoxChanged","MissingBodyPose","OutsideFootprint","Constrained","Clock"})
            {
                var a=new Audit();a.Observe(DescentTick(1,0f,-3f),true);var t=DescentTick(2,-3f,-4f);
                switch(reason)
                {
                    case "LowerBodyChanged":t.DescentShoe=new Audit.ShoeReading(90,t.DescentShoe.LowestLeverY,.08f,true);break;
                    case "ShoeBoxChanged":t.RightPose.Half.x+=.001f;break;
                    case "MissingBodyPose":t.DescentShoe=default;break;
                    case "OutsideFootprint":t.Inside=false;break;
                    case "Constrained":t.DescentShoe=new Audit.ShoeReading(20,t.DescentShoe.LowestLeverY,.08f,false);break;
                    case "Clock":t.Step.Dt=.11f;break;
                }
                a.Observe(t,true);a.Observe(DescentTick(3,0f,-4f),true);
                string log=DescentReport(a);var w=Records(log,DescentWindow).Single();
                bool incoming=reason=="Constrained" || reason=="Clock";
                Check.That(Val(w,"freeEnd-local")==reason+"|2" &&
                    Val(w,"warn-confirmed-bufferOnly-noCross-censored")==(incoming?"1|1|0|0|0":"1|0|0|0|1"),reason+" records or censors only its incoming solve");
                Check.That(Val(Records(log,DescentStep).Last(),"pair")=="None","cannot resume after first cut");
            }
            foreach (var cause in new[]{"FloorChanged","Discontinuity","MissingSide","RunEnd"})
            {
                var trace=new Trace();var p=DescentTick(1,0f,1f);p.Was=p.Active=true;SendPair(trace,p);
                var start=DescentTick(2,0f,-4f);start.Was=true;start.ReleaseReason=StrongExit;SendPair(trace,start);
                var next=DescentTick(cause=="Discontinuity"?4:3,-3f,0f);
                if(cause=="FloorChanged") next.RightFloorCenter.y+=.01f;
                if(cause=="MissingSide"){trace.Submit(1,next);SendPair(trace,DescentTick(4,-3f,0f));}
                else if(cause!="RunEnd")SendPair(trace,next);
                trace.Seal();var w=Records(trace.Summary(),DescentWindow).Single();
                Check.That(Val(w,"formalEnd")==cause && Val(w,"observed-paired-omitted")=="1|0|0","parent interval censors "+cause);
            }
        }

        private static void DescentLimit()
        {
            var a=new Audit();
            for(int n=1;n<=47;n++)
            {
                var t=DescentTick(n,n==39?-10f:0f,n is 38 or 47?-4f:2f);
                t.Step.Dt=.008f;t.Gait=GaitReceipt(n==43);
                if(n==42){t.QualifiedIdentity=false;t.RightIdentity=FootGroundIdentityReading.Read(5,true,42,false,1f,0f,.027f);}
                a.Observe(t,true);
            }
            var log=DescentReport(a);var rows=Records(log,DescentStep);var w=Records(log,DescentWindow).Single();
            Check.That(rows.Length<40 && rows.Length>32 && rows.Select(r=>Val(r,"origin-local-shared-source")).Distinct().Count()==rows.Length,
                "bounded unique prefix, landmark pairs and tail");
            string At(int n)=>rows.Single(r=>Val(r,"origin-local-shared-source").StartsWith("1|"+n+"|"));
            Check.That(Val(At(38),"marks").Contains("BeforeShortfall") && Val(At(38),"marks").Contains("BeforeCross") &&
                Val(At(39),"marks").Contains("FirstShortfall") && Val(At(43),"marks").Contains("FirstStrong"),"late events survive omission");
            Check.That(Val(At(42),"marks").Contains("FirstSpread") && Val(At(42),"identityReasons")=="Spread","five matching probes can fail the spread check after the first deficit");
            Check.That(Val(w,"observed-paired-omitted")=="47|46|"+(47-rows.Length) &&
                Val(w,"warn-confirmed-bufferOnly-noCross-censored")=="2|1|0|0|1","unclosed final forecast has no invented outcome");
        }
    }
}
