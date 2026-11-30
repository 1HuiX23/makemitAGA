using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Choice = MakemitAGA.ActiveRagdollLab.Physics.RightHighClearanceChoice;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Right = ARL.Contracts.RightNearGroundContracts;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Context = ARL.Contracts.LeftReleaseContactContracts;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static class SupportObservation194Contracts
    {
        internal static void Run()
        {
            Check.Run("194 chronological replay of all 12 native moving windows and their recorded 193 feasibility",RightReplay);
            Check.Run("194 streak requires consecutive valid native high waits, proper direction, source, floor and schedule",RightStreak);
            Check.Run("194 one live decision survives a censored read and carries its continuation across an in-band PRE",RightLive);
            Check.Run("194 separates true zero, incomplete windows, prefix limits and missing decision receipts",RightCoverage);
            Check.Run("194 replays B1 ankle guard endpoint and six native short releases from both runs",LeftReplay);
            Check.Run("194 measures signed anchor separation, distinct point travel and consecutive support duration",LeftDuration);
            Check.Run("194 keeps gate, lifecycle release, run stop, missing callbacks and identity breaks distinct",LeftBoundaries);
            Check.Run("194 counts long windows outside the reported prefix and allocates no per-step managed memory",CapacityAndAllocation);
        }

        private static IEnumerable<string[]> Fixture(string name)
        {
            using var stream=typeof(SupportObservation194Contracts).Assembly.GetManifestResourceStream("ARL.Contracts."+name);
            using var reader=new StreamReader(stream);
            for (string line; (line=reader.ReadLine())!=null;)
                if (line.Length>0 && line[0]!='#') yield return line.Split('\t');
        }
        private static float F(string s) => s=="NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture);
        private static int I(string s) => int.Parse(s,CultureInfo.InvariantCulture);
        private static Near.Status State(string s) => Enum.Parse<Near.Status>(s);
        private static string Field(string line,string name) => line.Split('/').Single(x=>x.StartsWith(name+"=",StringComparison.Ordinal)).Substring(name.Length+1);
        private static string Only(string text,string tag) => text.Split('\n').Single(l=>l.StartsWith(tag,StringComparison.Ordinal));

        private static void RightReplay()
        {
            var expected=new Dictionary<int,int> { {2612,2616}, {2740,2743}, {5713,5716}, {5777,5780} };
            int origin=0,body=0,root=0,floor=0,continuity=0,joined=0,windows=0,rows=0,failures=0,positives=0,pairs=0;
            Choice c=default;
            void Close()
            {
                if (origin==0) return;
                Check.That(c.Pick==expected.GetValueOrDefault(origin),"chronological first choice "+origin);
                if (joined>0) { positives++; Check.That(c.Pick==0 && c.Complete,"audited native positive "+origin); }
                else failures++;
                if (origin==3427) Check.That(c.Peak>=3 && c.Pick==0 && c.Complete,"unreachable high shoe preserved");
            }
            foreach (var p in Fixture("RightHighClearance193"))
            {
                if (p[0]=="W")
                {
                    Close(); windows++; c=default; origin=I(p[2]); root=I(p[4]); body=I(p[5]); floor=I(p[6]);
                    continuity=I(p[7]); joined=I(p[9]); continue;
                }
                rows++;
                var f=Context.Sample(I(p[1]),I(p[2]),I(p[3]),body,F(p[4])*.001f);
                f.Root=root; f.Floor=floor; f.Continuity=continuity; f.Age=F(p[5])*.001f;
                var s=Right.Row(f); s.Strong=bool.Parse(p[6]); s.Identity=bool.Parse(p[7]); s.FivePoints=bool.Parse(p[8]);
                s.Inside=bool.Parse(p[9]); s.Geometry=p[10]; s.Min=F(p[11])*.001f; s.Pred=F(p[12])*.001f;
                s.Base=p[13]; s.Gate=p[14]; s.Ready=I(p[15]); s.Eligible=bool.Parse(p[16]);
                s.LoadsKnown=p[17]!="NA"; if (s.LoadsKnown) s.Loads=(Load)I(p[17]);
                c.Pre(s); c.Consider(f.Local,State(p[18])); // Future readbacks enter assertions only after the choice.
                if (c.Pick==f.Local)
                {
                    Check.That(joined==0 && p[19]=="VerifiedGeometry" && p[21]=="VerifiedGeometry" &&
                        p[22]=="CONDITIONAL" && c.PickStreak>=3,"selected independent two-PRE record "+origin);
                    pairs++;
                }
            }
            Close();
            Check.That(windows==12 && rows==85 && failures==5 && pairs==4 && positives==7,"two distinct 193 runs");
            c=default;
            foreach (var p in Fixture("RightNearGround192").Where(p=>p[0]=="S" && p[1]=="3958"))
            {
                var f=Context.Sample(I(p[2]),I(p[3]),I(p[4])); f.Age=F(p[12])*.001f;
                var s=Right.Row(f); s.Geometry=p[5]; s.Inside=p[6]=="1"; s.Min=F(p[7])*.001f; s.Pred=F(p[8])*.001f;
                s.Base=p[13]; s.Gate=p[14]; s.Ready=I(p[15]); s.Eligible=p[16]=="1"; s.Strong=s.Identity=s.FivePoints=p[17]=="1"; s.Loads=(Load)I(p[18]);
                if (s.Full) break;
                c.Pre(s); // The old data did not record actuator receipts.
            }
            Check.That(c.FirstArmed==3961 && c.Pick==0 && !c.Complete,"192 native success can arm before natural admission; command feasibility unknown");
        }

        private static void RightStreak()
        {
            foreach (string cut in new[] {"low","predLow","equal","nan","fault","notGate","ready","eligible","mask","schedule","inside","strong","identity","five","owner","stale","fresh","step","floor","epoch","source","lowerGapGate"})
            {
                var c=new Choice(); var f=Context.Sample();
                for (int k=0;k<3;k++)
                {
                    var s=Right.Row(f);
                    if (k==2)
                    {
                        switch (cut) {
                            case "low": s.Min=-.004f; break; case "predLow": s.Gate="WAIT_PREDICTED_CLEARANCE";s.Pred=-.004f; break;
                            case "equal": s.Min=StanceLoadAdmission.MaxGapMeters; break; case "nan": s.Pred=float.NaN; break;
                            case "fault": s.GeometryReadFault=true; break; case "notGate": s.Geometry="ENTRY"; break;
                            case "ready": s.Ready=1; break; case "eligible": s.Eligible=true; break; case "mask": s.Loads=Load.Full; break;
                            case "schedule": s.LoadsKnown=false; break; case "inside": s.Inside=false; break; case "strong": s.Strong=false; break;
                            case "identity": s.Identity=false; break; case "five": s.FivePoints=false; break; case "owner": s.Authorized++; break;
                            case "stale": s.Frame.Age=1; break; case "fresh": s.Frame.FreshSequence=false; break; case "step": s.Frame.Step.Sequence++; break;
                            case "floor": s.Frame.Floor++;s.Authorized=s.Frame.Floor; break; case "epoch": s.Frame.Step.Epoch++;s.Frame.Source.Epoch++;break;
                            case "source": s.Frame.Continuity++;break; case "lowerGapGate": s.Gate="WAIT_ANCHOR";break;
                        }
                    }
                    c.Pre(s); c.Pre(s); c.Consider(s.Frame.Local,Near.Status.Shift); f=Context.Next(f);
                }
                Check.That(c.Pick==0 && c.Peak==2,"must not arm on "+cut);
            }
            var choice=new Choice(); var row=Right.Row(Context.Sample());
            for (int k=0;k<5;k++)
            {
                row.Gate="WAIT_PREDICTED_CLEARANCE"; row.Min=.001f; choice.Pre(row);
                choice.Consider(row.Frame.Local,k==2 ? Near.Status.Range : Near.Status.Shift);
                choice.Consider(row.Frame.Local,Near.Status.Shift);
                row=Right.Row(Context.Next(row.Frame));
            }
            Check.That(choice.Pick==43 && choice.PickStreak==4 && choice.Armed==2 && choice.Examined==2,"range followed by first feasible seed, no duplicate vote");
        }

        private static void RightLive()
        {
            foreach (bool contact in new[] {false,true})
            {
                var a=new Audit(withHighClearance:true); var f=Context.Sample();
                for (int k=0;k<8;k++)
                {
                    var s=Right.Row(f);
                    if (k==3) s=Right.Ready(s);
                    if (k==4) { s.Min=.0048f; s.Pred=.0062f; }
                    var input=k==3 ? Right.Input(s,.0048f,.0062f) : Right.Input(s);
                    Right.Capture(a,s,input,k==0 ? Audit.Start.Ordinary : Audit.Start.None,true,(contact && k==2) ? 5f : 0f);
                    f=Context.Next(f);
                }
                var end=Right.Row(f);end.Formal=false;end.Life="RELEASE_ON_STRONG_STANCE_EXIT";a.Pre(end);
                var t=Right.Finish(a); var pick=Only(t,"RIGHT_HIGH_CLEARANCE_PICK_V041940");
                Check.That(Field(pick,"origin-local-streak")=="40|42|3","exact first prospective start");
                Check.That(contact ? Field(pick,"read1")=="ContactUnknown" && Field(pick,"twoPRE")=="UNPROVEN" :
                    Field(pick,"verifiedLocals")=="43|44" && Field(pick,"twoPRE")=="CONDITIONAL","same picked trajectory "+pick);
                Check.That(t.Contains(contact ? "moving-chosen-conditional-confirmedNoJoinGain=1|1|0|0" :
                    "moving-chosen-conditional-confirmedNoJoinGain=1|1|1|1"),"per-window gain "+contact);
            }
        }

        private static void RightCoverage()
        {
            // A physically good window can still contain three high waits. Keep the touched
            // positive and an actual lost ready sample visible if new data defeat the rule.
            var challenge=new Audit(withHighClearance:true); var frame=Context.Sample();
            for (int k=0;k<6;k++)
            {
                var s=Right.Row(frame);
                if (k==3) { s=Right.Ready(s); s.Min=s.Pred=-.0029f; }
                if (k>=4) s=Right.Full(s);
                Right.Capture(challenge,s,Right.Input(s),k==0 ? Audit.Start.Ordinary : Audit.Start.None,true,k>=4 ? 4f : 0f);
                frame=Context.Next(frame);
            }
            var boundary=Right.Row(frame); boundary.Formal=false; boundary.Life="RELEASE"; challenge.Pre(boundary);
            var outcome=Right.Finish(challenge);
            Check.That(Only(outcome,"RIGHT_HIGH_CLEARANCE_PICK_V041940").Contains("nativeReadyLosses=1") &&
                outcome.Contains("nativePositive-touched-reviewedUnchanged-incomplete=1|1|0|0"),"falsifiable success control");

            foreach (string kind in new[] {"missing","open","tail","release","natural","recovery","idle"})
            {
                var a=new Audit(withHighClearance:true); var f=Context.Sample();
                int count=kind=="tail" ? 36 : 4;
                for (int k=0;k<count;k++)
                {
                    var s=Right.Row(f); if (kind=="idle") s.Motion="IDLE";
                    var start=k==0 ? kind=="recovery" ? Audit.Start.Recovery : Audit.Start.Ordinary : Audit.Start.None;
                    if (kind=="natural" && k>0 || kind=="missing" && k==3) s=Right.Full(s);
                    if (kind=="missing" && k==2) { a.Pre(s,start);a.Callback(s.Frame,s.Authorized,false,"STAY",0); }
                    else Right.Capture(a,s,Right.Input(s,.05f,.05f),start,true,s.Full ? 4f : 0f);
                    f=Context.Next(f);
                }
                if (kind!="open") { var e=Right.Row(f);e.Formal=false;e.Life="RELEASE";a.Pre(e); }
                var t=Right.Finish(a);
                if (kind=="idle" || kind=="recovery") { Check.That(!t.Contains("RIGHT_HIGH_CLEARANCE_WINDOW_V041940"),kind);continue; }
                var w=Only(t,"RIGHT_HIGH_CLEARANCE_WINDOW_V041940");
                if (kind=="missing") Check.That(Field(w,"positiveControl")=="INCOMPLETE","missing armed receipt does not protect");
                if (kind=="open") Check.That(Field(w,"nativeOutcome")=="INCOMPLETE","open zero samples are not confirmed no-join");
                if (kind=="tail") Check.That(Field(w,"missingNative-prefixOmitted").EndsWith("|True"),"missing tail visible");
                if (kind=="release") Check.That(Field(w,"nativeOutcome")=="CLOSED_NO_JOIN","closed readable zeros");
                if (kind=="natural") Check.That(Field(w,"positiveControl")=="REVIEWED_UNCHANGED","known early native load");
            }
        }

        private const string AnkleStop="ANKLE_TRANSLATION_TETHER_OVER_30MM";
        private static Rise.PreRow Pre(Frame f,bool entry=false,bool full=true) =>
            new Rise.PreRow { Frame=f, Ordinary=entry, Formal=true, Known=true, Full=full, Lower=-20,
                Authorized=f.Floor, Motion="STEADY", Gait="STANCE_CANDIDATE", Strong=true, Life="STANCE_CONTACT_HELD" };
        private static Rise.Solve Solved(Frame f,float before,float after,float impulse=0f) =>
            new Rise.Solve { From=f.Local, To=f.Local+1, Before=Vector3.up*before, After=Vector3.up*after,
                ComY=(after-before)*.4f, LeverY=(after-before)*.6f, LowerY=after-before+.0001f, FootY=.0001f,
                GroundY=impulse, ReadImpulse=true };
        private static string Finish(Rise a)
        { a.Seal(); var b=new StringBuilder(); a.Append(b); return b.ToString(); }

        private static void LeftReplay()
        {
            var a=new Rise(); int origin=0,entry=0,archiveFull=0,full=0,windows=0;
            bool completeB=false; int bWindows=0,bFull=0;
            Rise.PreRow prior=default; Rise.Solve solve=default; bool has=false;
            void Close()
            {
                if (origin==0) return;
                Check.That(full==archiveFull,"real full schedules "+origin);
                string log=Finish(a), w=Only(log,"LEFT_SUPPORT_RISE_WINDOW_V041940");
                Check.That((Field(w,"sourceHits-same-surface-clearanceMm-tangentMps-normalMps-swingTrigger")=="NA") == (origin==3434),"recorded gait at the real boundary "+origin);
                Check.That(Field(w,"entry-targetOrigin")==entry+"|"+origin,"formal entry distinguished from prior release");
                if (origin==3434)
                {
                    Check.That(Field(w,"actualGate-local")==AnkleStop+"|3460" && Field(w,"firstWeak-end-local").Contains("|ANKLE_GATE|3460"),"B1 guard and endpoint survived");
                    Check.That(Field(w,"scheduled-resolved-missing-unreadSchedule")=="13|11|2|0","only archived 11 decompositions; other two remain unknown");
                    var sums=Field(w,"sumLower-foot-relativeCom-relativeLeverMm").Split('|');
                    Check.That(sums[0]=="NA" && sums[1]=="NA","old trace did not store each point's world travel");
                    Check.Near(F(sums[2]),14.248386f,.002f,"eleven actual COM differences in mm");
                    Check.Near(F(sums[3]),6.686546f,.002f,"eleven actual rotation lever differences");
                    var peak=Field(w,"peakSettled-gapMm").Split('|'); Check.That(peak[0]=="3460","peak fixed");
                    var boundary=Field(w,"endAnkleGapMm-sourceAgeMs").Split('|');
                    Check.Near(F(boundary[0]),30.9219513f,.0001f,"independent abort gap");
                    Check.Near(F(boundary[1]),7.0953f,.001f,"age at actual abort");
                    Check.That(Field(w,"firstJoined-longestJoined-longestJoinedMs").StartsWith("3449|11|"),"11 proven contiguous archived solves");
                    Check.Near(F(peak[1]),30.9219513f,.0001f,"real three-dimensional gap");
                    var last=log.Split('\n').Single(x=>x.Contains("pre-settled=3459|3460/"));
                    Check.Near(F(Field(last,"groundWorldY_Ns")),5.71063185f,.00001f,"actual final impulse");
                    var dims=Field(last,"preY-postY-postPlanarMm").Split('|');
                    Check.Near(F(dims[1]),30.8569965f,.0001f,"signed Y");Check.Near(F(dims[2]),2.00319624f,.0001f,"planar");
                }
                else
                {
                    Check.That(Field(w,"actualGate-local")=="NONE_OBSERVED|0" && Field(w,"firstWeak-end-local").Contains("|RELEASE|"),"short actual release "+origin);
                    Check.That(full is 2 or 3,"short native support count");
                    if (completeB) { bWindows++; bFull+=full; }
                }
            }
            foreach (var p in Fixture("LeftSupportRise193"))
            {
                if (p[0]=="W")
                {
                    Close();a=new Rise(); prior=default; has=false; origin=I(p[2]); entry=I(p[3]); completeB=p[1]=="B";
                    archiveFull=I(p[5]);full=0;windows++; continue;
                }
                if (p[0]=="E")
                {
                    Check.That(prior.Frame.Local==I(p[1]) && prior.Full,"archived decomposition joins the exact full PRE");
                    solve=new Rise.Solve { From=I(p[1]),To=I(p[2]),Before=new Vector3(F(p[4]),F(p[5]),F(p[6])),
                        After=new Vector3(F(p[7]),F(p[8]),F(p[9])),ComY=F(p[10]),LeverY=F(p[11]),
                        LowerY=float.NaN,FootY=float.NaN,GroundY=F(p[12]),ReadImpulse=true };
                    has=true;continue;
                }
                if (p[0]=="G")
                {
                    var f=Context.Next(prior.Frame,prior.Frame.Step.Dt);
                    Check.That(f.Local==I(p[1]) && p[2]=="LEFT" && has,"actual abort and last settled solve");
                    Check.That(f.Source.Sequence==I(p[4]),"actual 3460 render sample");
                    f.Age=F(p[5]); f.Gap=F(p[6])*.001f; f.CurrentGait=false;
                    var stop=Pre(f); stop.Gait=null; stop.Motion=null; stop.Life=null; // This old gate line has no new gait receipt.
                    a.Settle(f,prior.Lower,prior.Authorized,true,solve); a.Gate(stop,p[3]); continue;
                }
                var frame=Context.Sample(I(p[1]),I(p[2]),I(p[3]),dt:F(p[4])*.001f);frame.Age=F(p[5])*.001f;
                var row=Pre(frame,frame.Local==entry,p[10]=="255");row.Target=origin;row.Motion=p[6];row.Gait=p[7];row.Strong=bool.Parse(p[8]);
                row.Formal=bool.Parse(p[9]);row.Known=p[10]!="NA";row.Life=p[13];row.Frame.Gap=F(p[14])*.001f;
                row.RawGaitKnown=true;row.RawGait=new FootGaitEvidence(I(p[15]),bool.Parse(p[16]),I(p[17]),F(p[18])*.001f,Vector3.up,F(p[20]),F(p[19]));
                if (a.WantsSettled) a.Settle(frame,prior.Lower,prior.Authorized,has,solve);
                if (!row.Formal) a.Lifecycle(row);
                a.Pre(row);prior=row;has=false;if (row.Full) full++;
            }
            Close();Check.That(windows==7 && bWindows==5 && bFull==13,"all paired controls from both sessions");
        }

        private static void LeftDuration()
        {
            var a=new Rise();var f=Context.Sample(dt:.01f);float[] dts={.01f,.02f,.03f,.05f};
            for (int k=0;k<4;k++)
            {
                var p=Pre(f,k==0,k!=2);a.Pre(p);a.Pre(p);
                if (k>0) a.Settle(f,p.Lower,p.Authorized,false,default); // Late duplicate after scheduling the next PRE.
                var next=Context.Next(f,k<3 ? dts[k+1] : .02f);
                var s=Solved(f,0,.003f,k==0 ? -1f : 0f);s.ReadImpulse=k!=3;
                a.Settle(next,p.Lower,p.Authorized,true,s);a.Settle(next,p.Lower,p.Authorized,true,s);f=next;
            }
            var end=Pre(f);end.Formal=false;end.Strong=false;end.Life="RELEASE_ON_STRONG_STANCE_EXIT";a.Lifecycle(end);
            var w=Only(Finish(a),"LEFT_SUPPORT_RISE_WINDOW_V041940");
            Check.That(Field(w,"scheduled-resolved-missing-unreadSchedule")=="3|3|0|0","duplicate PRE and endpoint only once");
            var d=Field(w,"longestConsecutive-totalMs-longestMs").Split('|');
            var j=Field(w,"firstJoined-longestJoined-longestJoinedMs").Split('|');
            Check.That(j[0]=="40" && j[1]=="1","only nonzero signed Y qualifies the supported streak");Check.Near(F(j[2]),10,.001f,"true impulse streak milliseconds");
            Check.That(d[0]=="2","longest count independent of elapsed time"); Check.Near(F(d[1]),80,.001f,"true elapsed full milliseconds");Check.Near(F(d[2]),50,.001f,"longest time");
            Check.That(Field(w,"readable-nonzero-unread-groundWorldY_Ns")=="2|1|1|-1","signed negative/known zero/missing separate");
            var y=Field(w,"sumLower-foot-relativeCom-relativeLeverMm").Split('|');
            Check.Near(F(y[0]),9.3f,.0001f,"shin anchor world travel");Check.Near(F(y[1]),.3f,.0001f,"shoe anchor world travel");
            Check.Near(F(y[2])+F(y[3]),F(y[0])-F(y[1]),.0001f,"relative COM and rotation close the height change");
        }

        private static void LeftBoundaries()
        {
            foreach (string kind in new[]{"gate","other","open","releaseAndGate","gap","floor","body","lower","authorization","continuity","clock","unread","zero","notFull","missingSchedule","idle","pairedIdle"})
            {
                var a=new Rise();var f=Context.Sample();var p=Pre(f,true);
                if (kind=="idle" || kind=="pairedIdle") { p.Motion="IDLE"; if (kind=="pairedIdle") p.Target=3; }
                if (kind=="notFull") p.Full=false; if (kind=="missingSchedule") p.Known=false;
                a.Pre(p);var next=Context.Next(f);int lower=p.Lower,authority=p.Authorized;var s=Solved(f,0,.032f);
                switch (kind) {
                    case "floor":next.Floor++;break;case "body":next.Body++;break;case "lower":lower++;break;
                    case "authorization":authority++;break;case "continuity":next.Continuity++;break;case "clock":next.Step.Sequence++;break;
                    case "gap":s.After.x=float.NaN;break;case "unread":s.ReadImpulse=false;break;
                }
                if (kind!="open") a.Settle(next,lower,authority,true,s);
                var end=Pre(next);
                if (kind=="releaseAndGate") { end.Formal=false;end.Strong=false;end.Life="RELEASE_ON_SWING";a.Lifecycle(end); }
                if (kind is "releaseAndGate" or "gate" or "other") a.Gate(end,kind=="other" ? "ANGULAR_GATE" : AnkleStop);
                string log=Finish(a);
                if (kind=="idle") {Check.That(!log.Contains("LEFT_SUPPORT_RISE_WINDOW_V041940"),"standing control excluded");continue;}
                string w=Only(log,"LEFT_SUPPORT_RISE_WINDOW_V041940");
                Check.That(Field(w,"actualGate-local")==((kind=="gate" || kind=="releaseAndGate") ? AnkleStop+"|41" : "NONE_OBSERVED|0"),"genuine native reason "+kind);
                if (kind=="gate" || kind=="releaseAndGate") Check.That(Field(w,"firstWeak-end-local").Contains(kind=="gate" ? "ANKLE_GATE" : "RELEASE"),"both outcomes kept");
                if (kind is "floor" or "body" or "lower" or "authorization" or "continuity" or "clock" or "gap" or "open")
                    Check.That(Field(w,"scheduled-resolved-missing-unreadSchedule")=="1|0|1|0","unmatched endpoint unknown "+kind);
                if (kind=="zero" || kind=="unread") Check.That(Field(w,"readable-nonzero-unread-groundWorldY_Ns")==
                    (kind=="zero" ? "1|0|0|0" : "0|0|1|NA"),"callback type "+kind);
                if (kind=="notFull" || kind=="missingSchedule") Check.That(Field(w,"scheduled-resolved-missing-unreadSchedule")==
                    (kind=="notFull" ? "0|0|0|0" : "0|0|0|1"),"schedule type "+kind);
            }
        }

        private static void CapacityAndAllocation()
        {
            var a=new Rise(); var c=new Choice();var f=Context.Sample();
            long before=GC.GetAllocatedBytesForCurrentThread();
            for (int k=0;k<1000;k++)
            {
                var p=Pre(f,k==0);a.Pre(p);
                var right=Right.Row(f);c.Pre(right);c.Consider(f.Local,Near.Status.Range);
                var next=Context.Next(f);var s=Solved(f,0,k==900 ? .028f : .003f);
                a.Settle(next,p.Lower,p.Authorized,true,s);f=next;
            }
            long allocated=GC.GetAllocatedBytesForCurrentThread()-before;
            Check.That(allocated==0,"live observer managed bytes "+allocated);
            var end=Pre(f);end.Formal=false;a.Lifecycle(end);
            for (int k=1;k<=Rise.Capacity+2;k++)
            {
                f=Context.Next(f);var p=Pre(f,true,false);a.Pre(p);f=Context.Next(f);end=Pre(f);end.Formal=false;a.Lifecycle(end);
            }
            var log=Finish(a);
            Check.That(log.Contains("dropped-invalidEntry-readFaults=3|0|0") &&
                log.Contains("scheduled-resolved-missing-unreadSchedule=1000|1000|0|0"),"continued long window and capacity");
            Check.That(log.Contains("entry-kind=40|PEAK/pre-settled=940|941") &&
                log.Contains("entry-kind=40|LAST/pre-settled=1039|1040") &&
                log.Split('\n').Count(x=>x.Contains("entry-kind=40|TAIL"))==Rise.Tail-1,"peak and final tail outside first 16 distinct");
        }
    }
}
