using System;
using System.Linq;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Physics;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Post = MakemitAGA.ActiveRagdollLab.Physics.RightPostPrecontactAudit;
using End = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact.End;

namespace ARL.Contracts
{
    internal static partial class FootTransitionContracts
    {
        private static string[] DepthRows(string text,string kind) =>
            Records(text,"RIGHT_POST_PRECONTACT_DEPTH_"+kind+"_V042330");

        private static string Replay232(string[][] rows,int origin,Func<Trace.Tick,Trace.Tick> change=null,
            RightFormalLoadAudit ledger=null)
        {
            var ticks=PoseFixture(rows,origin);
            foreach (var r in rows.Where(r=>r[0]=="Knee" && int.Parse(r[1])==origin))
            {
                var ids=r[3].Split('|').Select(int.Parse).ToArray();
                var parents=r[4].Split('|').Select(int.Parse).ToArray();
                int n=int.Parse(r[2]);var tick=ticks[n];float knee=Num(r[5])*.001f;
                tick.ChainHeight=new RightLandingChainHeight { Epoch=ids[0],Shared=ids[1],Source=ids[2],Root=ids[3],
                    Body=ids[4],Lower=ids[5],Floor=ids[6],Upper=parents[0],Parent=parents[1],MeasuredKneeDistanceSquared=knee*knee };
                ticks[n]=tick;
            }
            var window=Parts225(rows.Single(r=>r[0]=="Window" && int.Parse(r[1])==origin)[3],"origin-kind-preview-control");
            int start=int.Parse(window[2]);
            var previous=ticks[origin];previous.Local--;previous.Step.Sequence--;Preview(ref previous,start);
            var audit=new Post();
            foreach (var n in ticks.Keys.OrderBy(n=>n))
            {
                var t=ticks[n];
                if (n==origin) ClosePreview(ref t,start,Enum.Parse<End>(window[1]));
                if (origin==4995 && n==5010) { t.Active=t.Ordinary=true; t.EventFloor=t.Floor; }
                if (change!=null) t=change(t);
                audit.Observe(previous,t);previous=t;
            }
            audit.Cut("EndOfExcerpt");
            string report=PostText(audit,ledger);
            Check.That(PostText(audit,ledger)==report,"repeat STOP-time replay never advances a lane");
            return report;
        }

        private static string[] DepthLoadRows(string report,string kind) =>
            Records(report,"RIGHT_POST_PRECONTACT_DEPTH_LOAD_"+kind+"_V042350");

        private static void PreLatch234Following()
        {
            var rows=Data("RightPreLatch234");
            var report=Replay232(rows,4554);
            var windows=DepthLoadRows(report,"WINDOW");
            Check.That(windows.Length==2 && windows.All(w=>Val(w,"result")=="OutsideBand" &&
                Val(w,"measured-ready-knownKnees")=="2|0|0" && Val(w,"entryKneeKnown")=="True" &&
                Val(w,"actualOutcome-steps-Ns")=="NoNativeEntry|NA|NA"),"234 B conditional entry and two following native free endpoints "+string.Join(" ",windows));
            var steps=DepthLoadRows(report,"STEP");
            foreach (var lane in new[]{1,2})
            {
                var entry=DepthRows(report,"STEP").Single(s=>Val(s,"origin-seed-pulses-local")=="4554|4600|"+lane+"|4604");
                var native=Parts225(entry,"native-trial-shift-ankle-kneeMm");
                Check.Near(Num(native[1]),-.43218f,.002f,"234 conditional ordinary entry");
                Check.Near(Num(native[3]),1.30846f,.002f,"234 three-dimensional trial ankle at entry");
                Check.Near(Num(native[4]),6.198f,.002f,"234 measured three-dimensional knee at entry");
                foreach (var (n,minimum,predicted,ankle) in new[]{(4605,4.59398f,9.62261f,4.98994f),(4606,3.97217f,3.35160f,3.20258f)})
                {
                    var step=steps.Single(s=>Val(s,"origin-seed-pulses-entry-local")=="4554|4600|"+lane+"|4604|"+n);
                    var data=Parts225(step,"bottom-cornerPrediction-ankle-kneeMm");
                    Check.Near(Num(data[0]),minimum,.002f,"minimum at the following PRE");
                    Check.Near(Num(data[1]),predicted,.002f,"PRE velocity of all eight candidate corners");
                    Check.Near(Num(data[2]),ankle,.002f,"measured shin and displaced shoe");
                    var baseline=Parts225(step,"nativeBottom-cornerPredictionMm");
                    Check.Near(Num(baseline[0]),n==4605?3.24216f:2.85509f,.002f,"native free shoe already rose above the load band");
                    Check.Near(Num(baseline[1]),n==4605?8.5273f:2.4693f,.002f,"native constant-velocity corner forecast");
                    Check.That(data[3]=="NA","signed knee height cannot supply a spatial norm");
                }
            }
            Check.That(steps.Length==4 && steps.All(s=>Val(s,"gate")=="CurrentHeight"),"both following samples lie above the upper limit");
        }

        private static void DepthLoadBoundaries()
        {
            // A controlled steady shoe lets the ordinary entry fall on the last searchable
            // endpoint. The two borrowed storage slots must be post-entry only.
            const int seed=10, entry=seed+RightPreLatchReplay.MaxEndpoints;
            foreach (string fault in new[]{"none","noKnee","highKnee","hardAnkle","prediction","recovery","age","clock","floor","noMotor","manual","lateEntry"})
            {
                var replay=new RightPreLatchReplay(seed);
                var previous=PostTick(seed-1);
                for (int n=seed;n<=entry+2;n++)
                {
                    if (fault=="manual" && n==entry+2) break;
                    var t=PostTick(n);t.Motion="STEADY";t.Phase=FootLandingOpportunityAudit.Phase.Stance;
                    t.Entry=new OrdinaryFootEntry.Sample { Local=n,Floor=t.Floor,NativeSole=t.BoxMin,NativeInside=true,
                        IdentityHeld=true,LegacyReady=true,Confirmed=n>=entry+(fault=="lateEntry"?1:0) };
                    t.ChainHeight=new RightLandingChainHeight { Epoch=t.Step.Epoch,Shared=t.Step.Sequence,Source=t.Source.Clock.Sequence,
                        Root=t.Source.Root,Body=t.Body,Lower=t.DescentShoe.LowerBody,Floor=t.Floor,Upper=12,Parent=13,
                        MeasuredKneeDistanceSquared=.006f*.006f };
                    if (n==entry && fault=="noMotor") t.IssuedShoe.Motion.Tether.IssuedLocal--;
                    if (n==entry+1)
                    {
                        if (fault=="noKnee") t.ChainHeight.Source--;
                        if (fault=="hardAnkle") t.Lower+=Vector3.right*.031f;
                        if (fault=="highKnee") t.ChainHeight.MeasuredKneeDistanceSquared=.031f*.031f;
                        if (fault=="prediction") t.IssuedShoe.Pose.Velocity=Vector3.up*.2f;
                        if (fault=="recovery") {t.Active=t.Recovery=true;t.EventFloor=t.Floor;}
                        if (fault=="age") t.Age=.101f;
                        if (fault=="clock") t.Step.Sequence++;
                        if (fault=="floor") t.Floor++;
                    }
                    replay.Read(previous,t,t.IssuedShoe,!t.Active);previous=t;
                }
                replay.Finish(previous.Local,"ManualStop");
                var b=new StringBuilder();replay.Append(b,5,null);
                var windows=DepthLoadRows(b.ToString(),"WINDOW");
                if (fault=="lateEntry") {Check.That(windows.Length==0,"two lookahead slots never introduce a later entry");continue;}
                var w=windows.First();
                var expected=fault switch { "none"=>("TwoGeometrySteps","2|2|2"),"noKnee"=>("TwoGeometryStepsKneeUnknown","2|2|1"),
                    "highKnee"=>("KneeLimit","1|1|1"),"hardAnkle"=>("HardAnkleGap","1|0|1"),"prediction"=>("OutsideBand","2|1|2"),"manual"=>("Incomplete","1|1|1"),
                    _=>("Incomplete","0|0|0") };
                Check.That(windows.Length==2 && Val(w,"result")==expected.Item1 && Val(w,"measured-ready-knownKnees")==expected.Item2 &&
                    Val(w,"actualOutcome-steps-Ns")=="NoNativeEntry|NA|NA",fault+" "+w);
                if (fault=="prediction") Check.That(DepthLoadRows(b.ToString(),"STEP").First().Contains("/gate=PredictedHeight"),
                    "a ready current minimum cannot hide an out-of-band PRE prediction");
            }
        }

        private static void DepthLoadLedger()
        {
            var rows=Data("RightPreLatch234");
            var t=PoseFixture(rows,4554)[4604];t.Active=t.Ordinary=true;t.EventFloor=t.Floor;
            var ledger=new RightFormalLoadAudit();var start=Ledger(t);
            ledger.Pre(start,RightFormalLoadAudit.Start.Ordinary);
            ledger.Callback(start.Frame,t.Floor,false,"STAY",-1.25f);
            var next=t;next.Local++;next.Step.Sequence++;next.Was=true;next.Active=next.Ordinary=false;next.ReleaseReason=StrongExit;
            ledger.Pre(Ledger(next),RightFormalLoadAudit.Start.None);
            Trace.Tick Actual(Trace.Tick sample,int local,bool wrongClock=false)
            {
                if (wrongClock) {sample.Step.FixedTime+=.02f;if(sample.IssuedShoe!=null) sample.IssuedShoe.Step=sample.Step;}
                if (sample.Local==local) {sample.Active=sample.Ordinary=true;sample.EventFloor=sample.Floor;}
                return sample;
            }
            string At(int local,bool wrongClock=false)
            {
                var windows=DepthLoadRows(Replay232(rows,4554,r=>Actual(r,local,wrongClock),ledger),"WINDOW");
                return Val(windows.First(),"actualOutcome-steps-Ns");
            }
            Check.That(At(4604)=="Unknown|NA|NA","a ledger still open cannot issue a matched result");
            ledger.Seal();
            Check.That(At(4604)=="CLOSED_LOADED_IMPULSE|1|-1.25","exact native entry receives its own signed callback only");
            Check.That(At(4604,true)=="Unknown|NA|NA","same local on another clock cannot borrow a closed impulse");
            Check.That(At(4605)=="NoNativeEntry|NA|NA","a real entry one solve later never certifies the candidate");
        }

        private static void PreLatch232Archive()
        {
            var rows=Data("RightPreLatch232");
            foreach (var c in new[]{
                (4245,4254,4258,"CandidateDepthLatch|4256","GeometryOnlyKneeUnknown|4258"),
                (3399,3410,3414,"AnkleGap|3411","AnkleGap|3411"),
                (4269,4280,4284,"AnkleGap|4282","AnkleGap|4282")})
            {
                string report=Replay232(rows,c.Item1);
                var selected=DepthRows(report,"WINDOW").Single();
                Check.That(Val(selected,"origin-seed")==c.Item1+"|"+c.Item2 &&
                    Val(selected,"nativeStrong-latch-miss")==string.Join("|",c.Item2+1,c.Item2+1,c.Item3),"prospective seed precedes native latch "+selected);
                var trials=DepthRows(report,"LANE");
                Check.That(trials.Length==2 && Val(trials[0],"end-local")==c.Item4 && Val(trials[1],"end-local")==c.Item5,
                    "measured consecutive endpoints "+string.Join(" ",trials));
                float[] EndGeometry(int lane,int at)
                {
                    string tag=string.Join("|",c.Item1,c.Item2,lane,at);
                    var step=DepthRows(report,"STEP").Single(s=>Val(s,"origin-seed-pulses-local")==tag);
                    return Parts225(step,"native-trial-shift-ankle-kneeMm").Take(4).Select(Num).ToArray();
                }
                var seedStep=DepthRows(report,"STEP").Single(s=>Val(s,"origin-seed-pulses-local")==string.Join("|",c.Item1,c.Item2,2,c.Item2));
                Check.Near(Num(Val(seedStep,"nextTrendAnkleMm")),c.Item1 switch { 4245=>4.13f,3399=>6.47f,_=>5.21f },.02f,
                    "first forecast uses only the prior and present physical shin anchors");
                if (c.Item1==4245)
                {
                    Check.Near(EndGeometry(1,4256)[1],-2.036f,.002f,"one-solve preparation relatches");
                    Check.Near(EndGeometry(2,4258)[1],.470f,.002f,"two-solve candidate on the actual confirmed step");
                    Check.Near(EndGeometry(2,4257)[3],4.100f,.002f,"ankle after returning to the original feedback");
                    Check.That(Val(trials[1],"geometryEntry")=="4258" && Val(trials[1],"kneeCheckedEntry")=="0" && Val(trials[1],"kneeKnown-checked-peakMm")=="0|5|NA",
                        "archived knee height is insufficient for a spatial safety witness");
                }
                else Check.Near(EndGeometry(2,c.Item1==3399?3411:4282)[3],c.Item1==3399?6.007f:5.226f,.002f,
                    "even with sufficient actuator budget the endpoint fails the ankle bound");
            }
            string natural=Replay232(rows,4995);
            var control=DepthRows(natural,"CONTROL").Single();
            Check.That(DepthRows(natural,"WINDOW").Length==0 && Val(control,"origin-signals-saved-omitted")=="4995|0|0|0" &&
                Val(control,"directSteadyOrdinary")=="5010" && Val(control,"actualOutcome-steps-Ns")=="Unknown|NA|NA",
                "adjacent real entry preserved, absent test ledger cannot grant load");
            Check.That(Val(rows.Single(r=>r[0]=="Control")[3],"nextActualOutcome-steps-Ns").StartsWith("CLOSED_LOADED_IMPULSE|9|54."),
                "original measured control actually bore load for nine solves");
        }

        private static void PreLatch233ControlLedger()
        {
            var rows=Data("RightPreLatch232");
            var tick=PoseFixture(rows,4995)[5010];
            tick.Active=tick.Ordinary=true; tick.EventFloor=tick.Floor;
            var ledger=new RightFormalLoadAudit();
            var frame=Ledger(tick);
            ledger.Pre(frame,RightFormalLoadAudit.Start.Ordinary);
            // A synthetic signed receipt exercises ledger ownership separately from the real 232 total.
            ledger.Callback(frame.Frame,tick.Floor,false,"STAY",-.75f);
            var following=tick; following.Local++; following.Step.Sequence++; following.Was=true;
            following.Active=following.Ordinary=false; following.ReleaseReason=StrongExit;
            ledger.Pre(Ledger(following),RightFormalLoadAudit.Start.None); ledger.Seal();
            string Actual(Func<Trace.Tick,Trace.Tick> alter=null) => Val(DepthRows(Replay232(rows,4995,alter,ledger),"CONTROL").Single(),"actualOutcome-steps-Ns");
            Check.That(Actual()=="CLOSED_LOADED_IMPULSE|1|-0.75","only exact adjacent normal entry receives its sealed signed result");
            Check.That(Actual(r=>{r.Step.FixedTime+=.01f;if(r.IssuedShoe!=null)r.IssuedShoe.Step=r.Step;return r;})=="Unknown|NA|NA",
                "same local number and bodies with a different physics clock never borrow the receipt");

            var (native,leg,shin,shoe,_,_)=ChainCase();
            var a=leg.MeasuredAnchors;
            leg.MeasuredAnchors=LegMeasuredAnchors.Capture(true,native.Step,native.Local,native.Step,native.Local,
                a.UpperHip,a.UpperKnee,a.UpperKnee+new Vector3(.012f,.003f,.004f));
            var h=RightLandingChainHeight.Capture(native,shoe,shin,leg);
            Check.Near(MathF.Sqrt(h.MeasuredKneeDistanceSquared.Value)*1000,13f,.002f,"three-dimensional knee from the actual two segment anchors");
            native.RightPose.Control=default;
            var independent=RightLandingChainHeight.Capture(native,shoe,shin,leg);
            Check.That(independent.Sole!=RightLandingChainHeight.SoleState.Closed && independent.MeasuredKneeDistanceSquared==h.MeasuredKneeDistanceSquared,
                "missing shoe reference does not discard independently measured knee anchors");
            leg.Fixed--;
            Check.That(!RightLandingChainHeight.Capture(native,shoe,shin,leg).MeasuredKneeDistanceSquared.HasValue,
                "stale leg measurement cannot be read as zero knee error");
        }

        private static void PreLatch233Guards()
        {
            var rows=Data("RightPreLatch232");
            string OnChange(Func<Trace.Tick,Trace.Tick> change) => Replay232(rows,4245,change);
            var t=PoseFixture(rows,4245); var seed=t[4254];var prev=t[4253];
            Check.That(RightPreLatchReplay.Signal(prev,seed,seed.IssuedShoe,true),"native selected swing edge");
            foreach (string guard in new[]{"clock","owner","stale","latch","pending","active","floor","phase","noGeometry","budgetAfter"})
            {
                string result=OnChange(row=>{
                    if (row.Local==4254)
                    {
                        if (guard=="clock") row.Step.Sequence++;
                        if (guard=="owner") row.IssuedShoe.Root++;
                        if (guard=="stale") row.Age=1;
                        if (guard=="latch") row.RightOpenDepth=row.Local-1;
                        if (guard=="pending") row.PendingMiss=true;
                        if (guard=="active") { row.Precontact=true; row.EventFloor=row.Floor; }
                        if (guard=="floor") row.RightIdentity.Collider++;
                        if (guard=="phase") row.Phase=FootLandingOpportunityAudit.Phase.Approach;
                        if (guard=="noGeometry") row.IssuedShoe.Geometry=false;
                    }
                    if (guard=="budgetAfter" && row.Local==4255) row.IssuedShoe.Motion.Tether.SelectedCap=.001f;
                    return row;
                });
                if (guard=="budgetAfter") Check.That(DepthRows(result,"LANE").All(x=>Val(x,"end-local")=="MissingCommand|4255"),
                    "no altered-state forecast after losing native command");
                else Check.That(DepthRows(result,"WINDOW").Length==0,"no trigger on "+guard);
            }
            foreach (string variant in new[]{"complete","missing","over","residual","identity","body","dt","unheld"})
            {
                string report=OnChange(row=>{
                    // Controlled knee and fault inputs are separate from the archived case above.
                    row.ChainHeight=new RightLandingChainHeight { Epoch=row.Step.Epoch,Shared=row.Step.Sequence,
                        Source=row.Source.Clock.Sequence,Root=row.Source.Root,Body=row.Body,Lower=row.DescentShoe.LowerBody,
                        Floor=row.Floor,Upper=12,Parent=13,MeasuredKneeDistanceSquared=.005f*.005f };
                    if (row.Local==4256)
                    {
                        if (variant=="missing") row.ChainHeight.Shared--;
                        if (variant=="over") row.ChainHeight.MeasuredKneeDistanceSquared=.031f*.031f;
                        if (variant=="residual") row.IssuedShoe.Pose.Com.z+=.001f;
                        if (variant=="body") row.ChainHeight.Upper++;
                        if (variant=="identity") row.QualifiedIdentity=false;
                    }
                    if (variant=="dt" && row.Local==4254) row.Step.Dt=row.IssuedShoe.Step.Dt=0;
                    if (variant=="unheld" && row.Local>=4258) row.Entry.IdentityHeld=false;
                    return row;
                });
                var lane=DepthRows(report,"LANE").LastOrDefault();
                if (variant=="dt") { Check.That(lane==null || Val(lane,"geometryEntry")=="0","invalid solve duration cannot reach a conditional entry");continue; }
                string expected=variant switch { "complete"=>"ConditionalOrdinary|4258","missing"=>"GeometryOnlyKneeUnknown|4258",
                    "over"=>"KneeGap|4256","residual"=>"NativeEndpointMismatch|4256","identity"=>"MissingGeometry|4256",
                    "body"=>"LegChanged|4255",_=>"EndOfExcerpt|4260" };
                Check.That(lane!=null && Val(lane,"end-local")==expected &&
                    Val(lane,"kneeCheckedEntry")==(variant=="complete"?"4258":"0"),variant+" "+lane);
            }
        }
    }
}
