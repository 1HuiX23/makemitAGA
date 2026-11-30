using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Coord=MakemitAGA.ActiveRagdollLab.Physics.RightLandingCoordination;
using Trace=MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Rot=MakemitAGA.ActiveRagdollLab.Physics.RightReleaseShoeRotation;
using Phase=MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        internal static void RunLandingCoordination()
        {
            Check.Run("236 same-PRE shin, shoe and 5 mm section at both archived steady misses",Coordinate235);
            Check.Run("236 existing bounded torque and coupled tether across two free solves at both latches",Coordinate235Motor);
            Check.Run("236 archived 4134 precontact through 4136 ordinary and 4142 native load",Coordinate235Control);
            Check.Run("236 admission, fixed identity, two-solve lineage and real signed load",CoordBoundary);
            Check.Run("236 shoe sphere extrema, capacity, repeated reads and zero allocations outside landmarks",CoordLimits);
        }

        private static Dictionary<int,Trace.Tick> CoordTicks(string[][] rows,int origin)
        {
            var ticks=ReadApproach224(rows,origin);
            foreach (var n in ticks.Keys.ToArray())
            {
                var t=ticks[n]; var f=t.IssuedShoe;
                t.Source.Valid=true;
                if (t.Miss) t.EventFloor=t.Floor;
                var box=f.Pose.Box;
                t.RightPose.Center=box.Center; t.RightPose.Half=box.Half;
                t.RightFloorCenter=box.FloorCenter; t.RightFloorHalf=box.FloorHalf;
                t.Velocity=f.Pose.Velocity+Vector3.Cross(f.Pose.W,box.FootAnkle-f.Pose.Com);
                var receipt=rows.SingleOrDefault(r=>r[0]=="Motion" && r[1]==origin.ToString() && r[2]==n.ToString());
                float shinVy=float.NaN;
                if (receipt!=null)
                {
                    var motion=receipt[3].Split('/');
                    Check.That(motion[0]==t.Step.Sequence+"|"+t.Source.Clock.Sequence,"shin velocity belongs to exact shared PRE");
                    var speeds=Values(motion[1]);shinVy=speeds[1];
                    Check.Near(t.Velocity.y,speeds[2],.00001f,"ankle rather than COM velocity");
                }
                t.Coordination=new Coord.Input { Lower=f.Lower, Rotation=box.FootR, Up=f.Up, Angular=f.Pose.W, ShinVy=shinVy };
                var h=rows.SingleOrDefault(r=>r[0]=="Height" && r[1]==origin.ToString() && r[2]==n.ToString());
                if (h!=null)
                {
                    var ids=Parts225(h[3],"epoch-shared-source-root-foot-lower-floor").Select(int.Parse).ToArray();
                    Check.That(ids.SequenceEqual(new[]{t.Step.Epoch,t.Step.Sequence,t.Source.Clock.Sequence,t.Source.Root,t.Body,f.Lower,t.Floor}),"height receipt join");
                    var minima=Values(Val(h[3],"raw-goal-actualMm")); t.RightReference=Trace.Reference.Entry;
                    t.EntryReferenceValid=true;t.SourceMin=minima[0]*.001f;t.ControlMin=minima[1]*.001f;t.RightEntryMin=minima[2]*.001f;
                }
                ticks[n]=t;
            }
            return ticks;
        }
        private const string CoordTag="RIGHT_LANDING_COORD_";
        private static string CoordReport(Coord audit,RightFormalLoadAudit ledger=null)
        { var b=new StringBuilder(); audit.Append(b,ledger); return b.ToString(); }
        private static string CoordRow(string report,string kind,string key,string value) =>
            Records(report,CoordTag+kind+"_V042360").Single(row=>Val(row,key)==value);
        private static string CoordLane(string report,string key,Coord.Hold hold) =>
            Records(report,CoordTag+"PAIR_V042360").Single(row=>Val(row,"kind-at-seed")==key && Val(row,"hold")==hold.ToString());

        private static void Coordinate235()
        {
            var data=Data("RightLandingCoord235");
            string Play(int origin)
            {
                var ticks=CoordTicks(data,origin); var audit=new Coord(); Trace.Tick prior=default;
                foreach (var n in ticks.Keys.OrderBy(n=>n)) { var t=ticks[n];audit.Observe(prior,t);prior=t; }
                audit.Cut("EndOfExcerpt");
                return CoordReport(audit);
            }
            string a=Play(3262), b=Play(4695);
            float[] Range(string log,int at,int n) => Values(Val(CoordRow(log,"STEP","kind-at-local","FirstMiss|"+at+"|"+n),"lowest-highestMm"));
            Check.Near(Range(a,3313,3314)[0],5.9956f,.003f,"unchanged shin and pose cannot lower the following step to +2 mm");
            Check.Near(Range(a,3313,3315)[0],8.374f,.003f,"second step remains out of reach");
            Check.Near(Range(b,4711,4711)[1],-5.1137f,.003f,"cannot lift the other miss to either entry or load band");
            Check.That(Val(CoordRow(b,"STEP","kind-at-local","FirstMiss|4711|4713"),"shoeRange")=="LateralOutside" &&
                Val(CoordRow(b,"STEP","kind-at-local","FirstMiss|4711|4711"),"qualified-five-entry-held-legacy-confirmed")=="True|True|True|False|True|True",
                "lateral impossibility and unheld identity remain separate from geometric qualification");
            var both=CoordLane(a,"FirstMiss|3313|3312",Coord.Hold.Both);
            var h1=Parts225(both,"h1"); var h2=Parts225(both,"h2");
            Check.Near(Num(h1[2]),-2.5437f,.003f,"one solve on PRE3312 shin and shoe");
            Check.Near(Num(h2[2]),-2.2034f,.003f,"two solves from the same PRE3312");
            Console.WriteLine("  235 B PRE3312 " + both);
            foreach (var (hold,y) in new[]{(Coord.Hold.Native,9.7685f),(Coord.Hold.ShinHeight,-.9577f),(Coord.Hold.ShoePose,8.5228f)})
                Check.Near(Num(Parts225(CoordLane(a,"FirstMiss|3313|3312",hold),"h2")[2]),y,.003f,"individual attribution "+hold);
            var deep=Parts225(CoordLane(b,"FirstMiss|4711|4710",Coord.Hold.Both),"h1");
            Check.Near(Num(deep[2]),-7.8727f,.003f,"holding the earlier pose deepens the 4711 miss");
            Check.That(deep[6]=="False" && Val(both,"twoCheckedGeometry")=="False" &&
                Val(CoordRow(a,"WINDOW","kind-at","FirstMiss|3313"),"actualOutcome-joined-Ns")=="NoNativeEntryAtLandmark|NA|NA",
                "one-frame heights do not erase depth, missing 3D joint evidence or native miss");
        }

        // Replay the already-implemented bounded ankle pair from each of two issue sites.
        // Raw target, torque, native prediction and coupled point tether come from the same PRE.
        private static void Coordinate235Motor()
        {
            var data=Data("RightLandingCoord235");
            foreach (var group in new[]{(3262,3310),(4695,4710)})
            {
                var ticks=CoordTicks(data,group.Item1);
                int seed=group.Item2;
                foreach (int share in new[]{4,5})
                {
                    var state=Rot.State.Native(ticks[seed].IssuedShoe);
                    var move=new RightPostPrecontactReplay.Translation();
                    for (int n=seed;n<(seed==3310?3315:4714);n++)
                    {
                        var f=ticks[n].IssuedShoe;var end=ticks[n+1].IssuedShoe;
                        Check.That(Rot.VerifyNative(f)==null && move.Advance(f,state,out _)==null,"native motion and ordinary tether in-budget");
                        Check.That(Rot.IssueVerified(f,state,n<seed+2,share,move.Position,out var solve)==null &&
                            Rot.NativeCornerError(solve,end)<=LandingFootTraction.LandingMargin,"native endpoints must close before scoring the bounded request");
                        Check.That(Rot.CloseSolve(solve,end,out state)==null,"same two intervals include opposite shin reaction");
                        var box=end.Pose.Box;
                        var ankle=move.Position+Rot.Ankle(end.Pose.Com,box.FootAnkle,box.FootR,state.FootR);
                        var lower=Rot.Ankle(end.LowerCom,box.LowerAnkle,end.LowerR,state.LowerR);
                        float bottom=RightFootTorqueForecast.Clearance(box,ankle,state.FootR);
                        float pred=RightShoeLoadFollow.AdmissionPrediction(box,ankle,state.FootR,end.Pose.Com+move.Position,
                            end.Pose.Velocity+move.Velocity,state.FootW);
                        float gap=(ankle-lower).magnitude;
                        Console.WriteLine("  235 B bounded share="+share+" seed="+seed+" PRE="+(n+1)+" bottom/pred/gap mm="+(bottom*1000f)+"/"+(pred*1000f)+"/"+(gap*1000f));
                        Check.That(solve.Torque.magnitude<=FootAnkleSourceDrivenRelativePdIsolation.MaxInternalTorqueNm+.00001f &&
                            solve.RelativeA<=FootAnkleSourceDrivenRelativePdIsolation.MaxRelativeAngularAcceleration+.001f,
                            "both original budgets");
                        if (seed==3310)
                        {
                            if (n<3312) Check.That(!OrdinaryFootEntry.TooDeep(bottom) && gap<=StanceLoadAdmission.MaxAnchorMeters,
                                "both allotted pulses avert the early native penetration at 3311 and 3312");
                            else Check.That(bottom>StanceLoadAdmission.MaxGapMeters && pred>StanceLoadAdmission.MaxGapMeters,
                                "ordinary feedback subsequently rises outside both admission height tests");
                            if (n==3313) Check.Near(bottom*1000f,share==4?11.945f:12.566f,.003f,"same-state 3314 delayed rise");
                        }
                        if (seed==4710 && n==seed)
                        {
                            Check.Near(bottom*1000f,share==4?-5.0032f:-4.9978f,.003f,"same-state 4711 depth");
                            Check.That(OrdinaryFootEntry.TooDeep(bottom) && gap>StanceLoadAdmission.MaxAnchorMeters &&
                                !ticks[n+1].Entry.IdentityHeld,"4711 geometry and native identity independently fail");
                        }
                    }
                }
            }
        }

        private static void Coordinate235Control()
        {
            var data=Data("RightLandingCoord235");
            var controls=data.Where(r=>r[0]=="ControlGeometry").OrderBy(r=>int.Parse(r[2])).ToArray();
            Check.That(controls.Length==3 && controls.Select(r=>Val(r[3],"formal-pre")).SequenceEqual(new[]{"False|True","False|True","True|False"}),
                "4134 and 4135 precontact transfer directly to 4136 formal");
            foreach (var row in controls)
            {
                var y=Values(Val(row[3],"goal-native-box-predMm")); var gap=Values(Val(row[3],"gapX-Y-Zmm"));
                var split=Values(Val(row[3],"lowerAbovePlane-leverMm"));
                Check.Near(split[0]+gap[1]+split[1],y[2],.0001f,"positive control ankle, gap and eight-corner lever close at PRE "+row[2]);
                Check.That(Coord.ShoeRange(y[2]*.001f,new Vector3(gap[0],gap[1],gap[2])*.001f,out _,out _) &&
                    y[2]>2f,"entry available before the geometry for full load");
            }
            var actual=data.Single(r=>r[0]=="ControlLoad")[3];
            var first=data.Single(r=>r[0]=="ControlReady")[3];
            Check.That(Val(actual,"kind-motion-priorPrecontact")=="Ordinary|STEADY|4134" &&
                Val(first,"earlyPick-physicalAt")=="0|0" && Val(actual,"seen-closed-incomplete-nonzero-fullScheduled-joined")=="18|18|0|12|12|12",
                "archived native positive control with no first-ready write and twelve matched solves");
            var gate=new StanceLoadAdmission();gate.Select(true);
            foreach (var label in new[]{"H1","H2"})
            {
                var fields=Parts225(first,label); var s=Inactive(int.Parse(fields[0])).Step;
                s.Epoch=7;s.Sequence=int.Parse(fields[7]);s.SourceSequence=int.Parse(fields[8]);s.Dt=Num(fields[9])*.001f;
                var g=new FootStanceOnlyAuthorizedContactLifecycle.EntryGeometry { Valid=true, FullFootprint=true, MotionValid=true,
                    MinClearance=Num(fields[4])*.001f,PredictedMinClearance=Num(fields[5])*.001f,AnchorGap=Num(fields[6])*.001f };
                // Age is independently required by the gate. The archived gate admits both readings;
                // this check reproduces only its measured clearance/prediction/gap inputs.
                Check.That(gate.Step(true,s,int.Parse(fields[0]),-14572,true,g) && gate.CurrentReason==fields[1] &&
                    gate.CurrentReady==int.Parse(fields[2]),"4141/4142 actual native geometry admission");
            }
            Check.Near(Num(Val(first,"H2JoinedSignedNs")),5.669154f,.00001f,"first signed native loaded solve");
            Check.Near(Num(Val(actual,"joinedSignedNs")),69.458524f,.00004f,"sealed whole control, distinct from first solve");
        }

        private static Trace.Tick FlatCoord(int n)
        {
            var t=OnPlane(Inactive(n));
            t.Motion="STEADY"; t.Phase=Phase.Stance;t.Gait=new FootGaitEvidence(5,true,t.Floor,0f,Vector3.up,0f,0f);
            t.RightFloorCenter=-Vector3.up;t.RightFloorHalf=new Vector3(1f,1f,1f);
            t.RightPose.Center=Vector3.zero; t.RightPose.Half=new Vector3(.04f,.03f,.1f);
            t.Coordination=new Coord.Input { Rotation=Quaternion.identity, Up=Vector3.up, Lower=91, Upper=92, Parent=93, Joints=true };
            t.Lower=t.Foot=Vector3.up*.03f;t.BoxMin=0f;t.Inside=t.QualifiedIdentity=true;
            t.Velocity=Vector3.zero; t.Age=.015f;
            t.RightIdentity=FootGroundIdentityReading.Read(5,true,t.Floor,false,1f,0f,0f);
            return t;
        }

        private static void CoordBoundary()
        {
            var g=FlatCoord(11);var p=new Coord.Point(g);var c=p;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="Ready","both holds reproduce a settled flat pair");
            c.Input.KneeDelta=Vector3.up*.031f;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="HardJointGap","reject real three-dimensional knee excursion");
            c=p;c.Input.HipGap=.031f;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="HardJointGap","reject hip excursion");
            c=p;c.Input.Joints=false;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="GeometryOnlyJointsUnknown","missing leg is not a zero-sized error");
            c=p;c.Age=.101f;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="SourceAge","stale source");
            c=p;c.Identity.Collider++;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="NativeIdentityOrProbes","unmatched selected floor");
            c=p;c.Identity.Center=.01f;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.Both).Gate=="NativeIdentityOrProbes","five measured probes must reproduce");
            c=p;c.Input.ShinVy=float.NaN;
            Check.That(Coord.Evaluate(p,c,Coord.Hold.ShinHeight).Gate=="MissingMotion","unknown shin velocity cannot give a corner prediction");
            var audit=new Coord();var trace=new Trace();var ledger=new RightFormalLoadAudit(); Trace.Tick last=default;
            for (int n=10;n<=18;n++)
            {
                var t=FlatCoord(n); t.Precontact=n==10 || n==11;
                t.Active=n>=12 && n<18;t.Was=n>12;t.Ordinary=n==12;t.EventFloor=t.Precontact || t.Active?t.Floor:0;
                t.Coordination.Gate=t.Active;t.Coordination.Ready=n==14 || n==16 ? 1 : 0;
                if (n==18) t.ReleaseReason=StrongExit;
                var row=Ledger(t);
                ledger.Pre(row,n==12?RightFormalLoadAudit.Start.Ordinary:RightFormalLoadAudit.Start.None);
                if (n==14) ledger.Callback(row.Frame,t.Floor,false,"STAY",2.5f);
                audit.Observe(last,t);SendPair(trace,t);last=t;
            }
            audit.Cut("Stop");
            Check.That(Val(CoordRow(CoordReport(audit,ledger),"WINDOW","kind-at","FirstReady|14"),"actualOutcome-joined-Ns")=="Unknown|NA|NA","open ledgers cannot prove load");
            ledger.Seal();
            var report=CoordReport(audit,ledger);
            trace.Seal();
            var normal=trace.Summary(ledger);
            var inputs=Records(normal,CoordTag+"INPUT_V042360");
            Check.That(inputs.Length==7 && inputs.Select(row=>Val(row,"epoch-shared-local-source")).Distinct().Count()==inputs.Length &&
                inputs.All(row=>Val(row,"upper-parent-kneeDeltaM-hipGapM")=="92|93|0,0,0|0") &&
                inputs.Any(row=>Val(row,"epoch-shared-local-source")=="3|14|14|14"),"shared native PRE archived once, including a real formal-owner first-ready row");
            Check.That(Records(normal,CoordTag+"WINDOW_V042360").SequenceEqual(Records(report,CoordTag+"WINDOW_V042360")) &&
                Records(normal,CoordTag+"PAIR_V042360").SequenceEqual(Records(report,CoordTag+"PAIR_V042360")),
                "normal paired submissions in alternate foot order reach the exact native control ledger");
            Check.That(CoordReport(audit,ledger)==report && Val(CoordRow(report,"SUMMARY","limitPerKind","32"),"seenDepth-miss-ordinary-firstReady")=="0|0|1|1",
                "readback is immutable, first ready once per ordinary");
            foreach (string key in new[]{"Ordinary|12","FirstReady|14"})
                Check.That(Val(CoordRow(report,"WINDOW","kind-at",key),"actualOutcome-joined-Ns")=="CLOSED_LOADED_IMPULSE|1|2.5","exact signed result at "+key);
            Check.That(Val(CoordLane(report,"Ordinary|12|11",Coord.Hold.Both),"sameOwnerPair")=="False" &&
                Val(CoordLane(report,"FirstReady|14|14",Coord.Hold.Both),"twoCheckedGeometry")=="True","native ownership boundaries and two closed endpoints");

            foreach (string variant in new[]{"skip","epoch","root","floor","shape","shin","upper","motion","stop"})
            {
                audit=new Coord(); var a=FlatCoord(1);var mid=FlatCoord(2);mid.RightOpenDepth=2;
                var next=FlatCoord(variant=="skip"?4:3);
                switch (variant)
                {
                    case "epoch": next.Step.Epoch++;break;
                    case "root": next.Source.Root++;break;
                    case "floor": next.Floor++;break;
                    case "shape": next.RightPose.Half.x+=.01f;break;
                    case "shin": next.Coordination.Lower++;break;
                    case "upper": next.Coordination.Upper++;break;
                    case "motion": next.Motion="TURN";break;
                }
                audit.Observe(default,a);audit.Observe(a,mid);
                if (variant!="stop") audit.Observe(mid,next);
                audit.Cut("Stop");report=CoordReport(audit);
                Check.That(Val(CoordLane(report,"DepthLatch|2|2",Coord.Hold.Both),"h1")=="NA","no stitching across "+variant);
            }
        }

        private static void CoordLimits()
        {
            Check.That(Coord.ShoeRange(0f,Vector3.right*StanceLoadAdmission.MaxAnchorMeters,out float lo,out float hi) && lo==0f && hi==0f,"tangent sphere section");
            Check.That(!Coord.ShoeRange(0f,Vector3.forward*.005001f,out lo,out hi) && float.IsNaN(lo) && float.IsNaN(hi),"no section outside lateral radius");
            Check.That(!Coord.ShoeRange(float.NaN,Vector3.zero,out _,out _),"nonfinite is unknown");
            var audit=new Coord();Trace.Tick prev=default;
            for (int i=1;i<=34;i++)
            {
                var t=FlatCoord(i);t.RightOpenDepth=i;audit.Observe(prev,t);prev=t;
            }
            audit.Cut("Stop");
            var s=CoordReport(audit);
            Check.That(Val(CoordRow(s,"SUMMARY","limitPerKind","32"),"seenDepth-miss-ordinary-firstReady")=="34|0|0|0" &&
                Records(s,CoordTag+"WINDOW_V042360").Length==32,"bounded retention preserves observed denominator");
            var points=Enumerable.Range(1,100).Select(FlatCoord).ToArray();
            void Repeat()
            {
                audit.Cut("Restart"); Trace.Tick prior=default;
                foreach (var t in points) { audit.Observe(prior,t); prior=t; }
            }
            Repeat();
            Check.That(Check.HotPathBytes(Repeat)==0,"normal right PRE capture has zero managed allocations");
        }
    }
}
