using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static partial class RightFormalLoadContracts
    {
        internal static void Run()
        {
            EntryReboundTests();
            Check.Run("204 release-linked right first opportunities preserve eight misses and the four loaded controls", Handoff204);
            Check.Run("right formal load preserves per-solve gate, fresh callback, schedule and impulse order", Timeline);
            Check.Run("right formal load separates zero, partial, missing, unread, discontinuity and open stop", Evidence);
            Check.Run("right formal load keeps outcomes past the detail limit and matches the first opposite opportunity", CapacityAndOrder);
            Check.Run("right handoff joins the first matching ordinary window across epoch changes", OppositeWindow);
            Check.Run("200 unattributable callback invalidates that full solve even with a measured hit", UnmatchedWithHit);
            Check.Run("200 late PRE cannot reopen a released window or rewind the current ledger", OutOfOrderPre);
            Check.Run("200 duplicate opposite-foot opportunities cannot fill the event buffer or hide a handoff", StaleOpportunities);
            Check.Run("right formal steady PRE and collision observation allocate no managed bytes", SteadyCost);
            Check.Run("v191 right 3493 native load and sparse 5042 zero-impact evidence retain their original coverage", Historical);
        }

        private static Audit.Step Sample(int n, bool formal = true)
        {
            var f = LeftReleaseContactContracts.Sample(n, n + 3450, n + 200, -9820, 1f / 60f);
            f.Floor = -12212; f.Root = 54660;
            return new Audit.Step {
                Frame = f, Formal = formal, Authorized = formal ? f.Floor : 0, Motion = "STEADY",
                Strong = formal, Identity = true, FivePoints = true, Geometry = "GATE", Inside = true,
                Min = .001f, Pred = .001f, GapY = .001f, Gate = "WAIT_TWO_FIXED_SAMPLES", Base = "READY",
                Ready = 1, LoadsKnown = true, Loads = Load.Collider, Life = formal ? "HELD" : "RELEASE_ON_STRONG_STANCE_EXIT"
            };
        }

        private static Audit.Step Full(int n)
        {
            var s = Sample(n);
            s.Loads = Load.Full; s.Ready = 2; s.Eligible = true; s.Gate = "ADMITTED";
            return s;
        }

        private static void Hit(Audit a, in Audit.Step s, float j) => a.Callback(s.Frame, s.Authorized, false, "STAY", j);

        private static string Finish(Audit a)
        {
            a.Seal(); var b = new StringBuilder(); a.Append(b); return b.ToString();
        }

        private static void Timeline()
        {
            var a = new Audit();
            var first = Sample(5042);
            first.Base = "AWAIT_FRESH_FORMAL_CALLBACK"; first.Gate = "NO_AUTHORIZED_CONTACT"; first.Ready = 0;
            first.LinkedPrecontact = 5019;
            a.Pre(first, Audit.Start.Ordinary);
            var beforeEnable = first.Frame; beforeEnable.Floor = 0;
            a.Callback(beforeEnable, first.Authorized, false, "ENTER", 0f);
            a.Pre(first, Audit.Start.Ordinary); // A repeated PRE cannot erase the actual ENTER.
            var wait = Sample(5043); a.Pre(wait); Hit(a, wait, 0f);
            var high = Sample(5044); high.Min = .00314802f; high.Gate = "WAIT_CLEARANCE"; high.Ready = 0;
            a.Pre(high); Hit(a, high, .015f);
            var ready = Sample(5045); a.Pre(ready); Hit(a, ready, 0f);
            var full = Full(5046); a.Pre(full); Hit(a, full, 5.5f); Hit(a, full, -.1f);
            var last = Full(5047); a.Pre(last); Hit(a, last, 5.9f);
            a.Pre(Sample(5048, false));
            var t = Finish(a);
            Check.That(t.Contains("seen-closed-incomplete-nonzero-fullScheduled-joined=6|6|0|3|2|2"), "unloaded nonzero separated from loaded");
            Check.That(t.Contains("firstBaseWait-local=AWAIT_FRESH_FORMAL_CALLBACK|5042") &&
                t.Contains("firstGateBlock-local=WAIT_CLEARANCE|5044") &&
                t.Contains("firstReady-lostReady-eligible-full-nonzero-joined=5043|5044|5046|5046|5044|5046"), "original gate and lost first ready retained");
            Check.That(t.Contains("joinedSignedNs=11.300") && t.Contains("outcome=CLOSED_LOADED_IMPULSE") &&
                t.Contains("enter-stay-exit-nonzero-unread-rejected=1|0|0|0|0|0"), "signed same-solve sum and new collider receipt");
            Check.That(t.Split("RIGHT_FORMAL_LOAD_STEP_V041920").Length - 1 == 6, "one detail per actual PRE");
            Check.That(t.Contains("RIGHT_FORMAL_LOAD_RELEASE_V041920/origin=5042/reason=RELEASE_ON_STRONG_STANCE_EXIT/epoch-shared-local-source=4|8498|5048|5248"),
                "release posture uses the actual next PRE without creating a formal solve");
        }

        private static void Evidence()
        {
            foreach (var kind in new[]{"zero","cancel","unloaded","partial","unread","noHit","unknownSchedule","foreign","stale","preview","body","source","exit","floorChange","stepGap","stop","carry","fault"})
            {
                var a = new Audit(); var s = Full(100);
                if (kind == "unloaded") s = Sample(100);
                if (kind == "partial") s.Loads &= ~Load.UpperPair;
                if (kind == "unknownSchedule") s.LoadsKnown = false;
                a.Pre(s, kind == "carry" ? Audit.Start.None : Audit.Start.Recovery);
                var f = s.Frame;
                if (kind == "body") f.Body++;
                if (kind == "source") f.Source.Time += 1f;
                if (kind == "stale") f.Step = Sample(99).Frame.Step;
                if (kind != "noHit")
                    a.Callback(f, kind == "foreign" ? 99 : s.Authorized, kind == "preview", "STAY",
                        kind == "unread" ? float.NaN : kind == "zero" || kind == "carry" ? 0f : 5f);
                if (kind == "exit") a.Callback(s.Frame,s.Authorized,false,"EXIT",float.NaN);
                if (kind == "cancel") Hit(a,s,-5f);
                if (kind == "fault") a.Fault();
                else if (kind != "stop")
                {
                    var next = Sample(kind == "stepGap" ? 102 : 101, false);
                    if (kind == "floorChange") next.Frame.Floor++;
                    a.Pre(next);
                }
                string result = Finish(a);
                string expected = kind == "zero" ? "READABLE_ZERO_ONLY" :
                    kind == "cancel" ? "NET_ZERO_AT_FULL_LOAD" :
                    kind == "unloaded" || kind == "partial" ? "NONZERO_WITHOUT_FULL_LOAD" : "INCOMPLETE";
                Check.That(result.Contains("/outcome=" + expected) && !result.Contains("closedJoined=101|True"), "no borrowed or open impulse " + kind);
                if (kind == "noHit" || kind == "unread") Check.That(result.Contains("readableSignedNormalNs=NA"), "missing impulse is not a measured zero");
                if (kind == "unknownSchedule") Check.That(result.Contains("/loadMask=NA/") && result.Contains("/readableSignedNormalNs=5/"),
                    "schedule read fault preserves measured impulse");
                a.Callback(f, s.Authorized, false, "STAY", 10f);
                Check.That(result == Finish(a), "sealed evidence immutable " + kind);
            }
        }

        private static void CapacityAndOrder()
        {
            var a = new Audit();
            for (int n = 100; n <= 142; n++)
            {
                var row = n < 138 ? Sample(n) : Full(n);
                if (n == 135) { row.Gate = "WAIT_PREDICTED_CLEARANCE"; row.Ready = 0; }
                a.Pre(row, n == 100 ? Audit.Start.Ordinary : Audit.Start.None);
                Hit(a,row,n < 138 ? 0f : 5f);
            }
            a.Pre(Sample(143,false));
            var left = Sample(150, false).Frame; left.Body = -9726;
            a.NoteRightOpportunity(Sample(148).Frame, false);
            a.NoteRightOpportunity(Sample(150).Frame, true); a.NoteLeftRelease(90,left);
            a.NoteRightOpportunity(Sample(160).Frame,false);
            var otherFloor = Sample(155,false).Frame; otherFloor.Floor++;
            a.NoteLeftRelease(92,otherFloor);
            var r = Finish(a);
            Check.That(r.Contains("43|43|0|5|5|5") && r.Contains("middleRowsOmitted=10") &&
                r.Contains("detail=FIRST_GATE_BLOCK") && r.Contains("detail=FIRST_LOST_READY") &&
                r.Contains("detail=FIRST_JOINED"), "full-window census and late witnesses survive prefix cutoff");
            Check.That(r.Contains("leftOrigin-releaseLocal-shared=90|150|3600/nextKind-local-shared=FirstMiss|150|3600") &&
                r.Contains("rightOutcome=NO_FORMAL_AT_FIRST") && r.Contains("nextKind-local-shared=IDENTITY_BREAK|160|3610"),
                "same-step join order independent, later ordinary never hides earlier miss");
            a = new Audit();
            for (int w = 0; w < Audit.WindowLimit + 2; w++)
            {
                var row=Sample(100+w*4); a.Pre(row,Audit.Start.Ordinary); Hit(a,row,0f);
                row=Sample(row.Frame.Local+1); a.Pre(row); Hit(a,row,0f); a.Pre(Sample(row.Frame.Local+1,false));
            }
            Check.That(Finish(a).Contains("windows-dropped-invalidSteps-readFaults=64|2|0|0"), "overflow counts each new window once");
        }

        private static void OppositeWindow()
        {
            var a = new Audit();
            var older = Sample(260).Frame;
            older.Step.Epoch--; older.Source.Epoch--;
            a.NoteRightOpportunity(older, true);
            var left = Sample(148, false).Frame;
            left.Body = -9726;
            var entry = Sample(150);
            a.NoteRightOpportunity(entry.Frame, false);
            a.Pre(entry, Audit.Start.Ordinary); Hit(a, entry, 0f);
            var full = Full(151);
            a.Pre(full); Hit(a, full, 5.375f); a.Pre(Sample(152, false));
            a.NoteLeftRelease(90, left);
            var sameBody = left; sameBody.Body = entry.Frame.Body;
            a.NoteLeftRelease(91, sameBody);
            var differentSource = entry.Frame; differentSource.Body = left.Body; differentSource.Source.Time += 1f;
            a.NoteLeftRelease(92, differentSource);
            var following = Sample(155, false).Frame; following.Body = left.Body;
            a.NoteLeftRelease(93, following);
            a.NoteRightOpportunity(Sample(160).Frame, false);
            string[] links = Finish(a).Split('\n').Where(line => line.StartsWith("LEFT_NEXT_RIGHT_")).ToArray();
            Check.That(links.Length == 4 && links[0].Contains("nextKind-local-shared=Ordinary|150|3600") &&
                links[0].Contains("rightOutcome=CLOSED_LOADED_IMPULSE/firstJoined-joinedSteps-signedNs=151|1|5.375"),
                "exact right window and native impulse belong to first chronological opportunity");
            Check.That(links[1].Contains("rightOutcome=UNMATCHED") && links[2].Contains("rightOutcome=UNMATCHED"),
                "same rigidbody or differing source on same shared step cannot prove a handoff");
            Check.That(links[3].Contains("rightOutcome=FORMAL_WINDOW_UNAVAILABLE"),
                "a recorded entry without its window cannot inherit another outcome");
        }

        private static void UnmatchedWithHit()
        {
            var a=new Audit();
            var row=Full(110); a.Pre(row,Audit.Start.Ordinary); Hit(a,row,6f);
            a.UnmatchedCallback();
            var next=Full(111); a.Pre(next); Hit(a,next,4f); a.Pre(Sample(112,false));
            var result=Finish(a);
            Check.That(result.Contains("seen-closed-incomplete-nonzero-fullScheduled-joined=2|2|1|2|2|1") &&
                result.Contains("joinedSignedNs=4/"),"only the independently closed 111 can join");
            Check.That(result.Contains("enter-stay-exit-nonzero-unread-rejected=0|1|0|1|0|1") &&
                result.Contains("readableSignedNormalNs=6/"),"retain the readable portion and its uncertainty");
        }

        private static void OutOfOrderPre()
        {
            var a=new Audit();
            var first=Full(120); a.Pre(first,Audit.Start.Ordinary); Hit(a,first,5f);
            var next=Full(121); a.Pre(next); Hit(a,next,2f);
            a.Pre(first,Audit.Start.Ordinary); // Late during a later solve.
            var release=Sample(122,false); a.Pre(release);
            a.Pre(first,Audit.Start.Ordinary); // Late again, after release.
            a.Pre(release);
            var result=Finish(a);
            Check.That(result.Contains("windows-dropped-invalidSteps-readFaults=1|0|0|0") &&
                result.Contains("seen-closed-incomplete-nonzero-fullScheduled-joined=2|2|0|2|2|2") &&
                result.Contains("joinedSignedNs=7/"),"two real solves, one window, no invented re-entry");
        }

        private static void StaleOpportunities()
        {
            var a=new Audit();var first=Sample(104);
            a.NoteRightOpportunity(first.Frame,false);a.Pre(first,Audit.Start.Ordinary);Hit(a,first,0f);
            a.Pre(Sample(105,false));var peer=Sample(107,false).Frame;peer.Body++;
            a.NoteLeftRelease(90,peer);
            for (int i=0;i<300;i++) a.NoteRightOpportunity(first.Frame,false);
            // The stale 107 would be incorrectly selected as the next right opportunity after the left release.
            a.Pre(Sample(108,false));a.NoteRightOpportunity(Sample(107).Frame,true);
            var right=Full(110);
            a.NoteRightOpportunity(right.Frame,false);a.NoteRightOpportunity(right.Frame,false);
            a.Pre(right,Audit.Start.Ordinary);Hit(a,right,3f);a.Pre(Sample(111,false));
            var result=Finish(a);
            Check.That(result.Contains("leftEnds-omitted-rightOpportunities-omitted=1|0|2|0") &&
                result.Contains("nextKind-local-shared=Ordinary|110|3560/") &&
                result.Contains("rightOutcome=CLOSED_LOADED_IMPULSE/firstJoined-joinedSteps-signedNs=110|1|3"),
                "only the two real opportunities use capacity and the 110 impulse belongs to this handoff");
        }

        private static void SteadyCost()
        {
            // Exercise the transition from retained detail to counters before measuring the hot path.
            // The measured run uses a new ledger and checks every native solve, including its prefix.
            var warm = new Audit();
            for (int n = 1; n <= Audit.DetailLimit + 2; n++)
            {
                var row = Full(n);
                warm.Pre(row, n == 1 ? Audit.Start.Ordinary : Audit.Start.None);
                Hit(warm, row, 5f);
            }
            var a = new Audit();
            var first = Full(100);
            a.Pre(first, Audit.Start.Ordinary); Hit(a, first, 5f);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int n = 101; n < 2101; n++)
            {
                var row = Full(n);
                a.Pre(row); Hit(a, row, 5f);
            }
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            a.Pre(Sample(2101, false));
            Check.That(bytes == 0, "right formal steady PRE and callbacks allocated " + bytes + " bytes");
            Check.That(Finish(a).Contains("2001|2001|0|2001|2001|2001"), "all 2001 native load receipts must be present");
        }

        private static void Handoff204()
        {
            using var stream=typeof(RightFormalLoadContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightHandoff204");
            using var reader=new StreamReader(stream);
            var rows=reader.ReadToEnd().Split('\n').Where(s=>s.Length>0 && s[0]!='#').Select(s=>s.TrimEnd('\r').Split('\t')).ToArray();
            var opportunities=rows.Where(r=>r[0]=="O").ToArray();
            int misses=0,lateStrong=0,joined=0,otherFormal=0;
            foreach (var o in opportunities)
            {
                int first=int.Parse(o[4]);
                var steps=rows.Where(r=>r[0]=="H" && r[1]==o[1] && r[2]==o[4]).ToArray();
                Check.That(steps.Length==31 && int.Parse(steps[0][3])==first-30 && int.Parse(steps[^1][3])==first,"complete bounded prehistory");
                if (o[5]=="FirstMiss")
                {
                    misses++;
                    Check.That(o[6]=="NO_FORMAL_AT_FIRST" && o[14]=="HoldEnded" && o[12]=="STEADY" && o[13]=="Continuous",
                        "initial miss and outcome in the same hold");
                    var close=rows.Single(r=>r[0]=="C" && r[1]==o[1] && r[2]==o[4]);
                    Check.That(close[3]==o[10] && float.IsFinite(ReadMm(close[4])),"actual shoe height at the preceding close");
                    if (o[1]=="A" && first==5700)
                    {
                        Check.That(close[7]=="5665" && ReadMm(close[10])<-.008f && ReadMm(steps[^3][9])>-.002f,
                            "earlier penetration, resurfacing and a second crossing before decision");
                    }
                    int crossed=steps.Length-1;
                    Check.That(ReadMm(steps[crossed][9])<-.002f && int.Parse(o[10])<first,"box below -2 mm at first decision after precontact closed");
                    while (crossed>0 && ReadMm(steps[crossed-1][9])<-.002f) crossed--;
                    var strong=steps.Skip(crossed).First(r=>(int.Parse(r[5])&1)!=0);
                    int lead=int.Parse(strong[3])-int.Parse(steps[crossed][3]);
                    Check.That(crossed>0 && lead>=0,"observed crossing, no estimate before history");
                    if (lead>0)
                    {
                        Check.That(lead>=3 && lead<=7 && int.Parse(strong[3])==first,"three to seven fixed intervals to strong landing");
                        lateStrong++;
                    }
                }
                else if (o[6]=="CLOSED_LOADED_IMPULSE")
                {
                    Check.That(int.Parse(o[7])>=first && int.Parse(o[8])>0 && float.Parse(o[9],CultureInfo.InvariantCulture)>0f,"same-window loaded controls");
                    joined++;
                }
                else
                {
                    Check.That(o[6] is "READABLE_ZERO_ONLY" or "NONZERO_WITHOUT_FULL_LOAD","formal entry evidence");
                    otherFormal++;
                }
            }
            Check.That(opportunities.Length==14 && misses==8 && lateStrong==7 && joined==4 && otherFormal==2,"fixed denominator of right opportunities");
        }

        private static float ReadMm(string s) => s == "NA" ? float.NaN : float.Parse(s,CultureInfo.InvariantCulture)*.001f;

        private static void Historical()
        {
            using var source=typeof(RightFormalLoadContracts).Assembly.GetManifestResourceStream("ARL.Contracts.RightFormalLoad191");
            using var reader=new StreamReader(source);
            var rows=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries)
                .Where(l=>char.IsDigit(l[0])).Select(l=>l.Split('\t')).GroupBy(f=>f[0]);
            foreach (var window in rows)
            {
                var a=new Audit();
                foreach (string[] v in window)
                {
                    int local=int.Parse(v[1]);
                    var s=Sample(local,v[4]!="RELEASE");
                    s.Frame.Step.Epoch=s.Frame.Source.Epoch=7;
                    s.Frame.Step.Sequence=int.Parse(v[2]); s.Frame.Step.SourceSequence=s.Frame.Source.Sequence=int.Parse(v[3]);
                    // The excerpt preserves source and solve sequence numbers. The clock below
                    // only orders them; the replay makes no timing or velocity inference.
                    s.Frame.Source.Time=s.Frame.Source.Sequence/60f; s.Frame.Gap=ReadMm(v[8]);
                    s.Motion=v[5]; s.Min=ReadMm(v[6]); s.Pred=ReadMm(v[7]); s.GapY=s.GapXZ=float.NaN;
                    s.Geometry=v[6]=="NA" ? null : v[4]=="ENTRY" ? "ENTRY" : "OBSERVER";
                    // The old solved ledger proves eligibility when all native loads were issued.
                    // It did not save the actual gate text, ready counter or per-tick gate geometry.
                    s.Base=v[9]=="FULL" ? "READY" : null; s.Gate=v[9]=="FULL" ? "FROM_NATIVE_SCHEDULE" : null;
                    s.Ready=-1; s.Eligible=s.LoadsKnown=v[9]=="FULL"; s.Loads=s.Eligible ? Load.Full : Load.None;
                    a.Pre(s,v[4]=="ENTRY" ? Audit.Start.Ordinary : Audit.Start.None);
                    if (v[10]=="ENTER" || v[10]=="STAY")
                        a.Callback(s.Frame,s.Authorized,false,v[10],float.Parse(v[11],CultureInfo.InvariantCulture));
                    // The old 5042 first-impact summary recorded a readable zero of unknown phase.
                    // Do not fill any of the missing callbacks, schedules or geometry.
                    if (v[10]=="HIT") Check.That(v[11]=="0", "old first impact was measured zero");
                }
                var t=Finish(a);
                if (window.Key=="3491")
                    Check.That(t.Contains("/outcome=CLOSED_LOADED_IMPULSE") && t.Contains("/joinedSignedNs=17.269") &&
                        t.Contains("3493|3493|3493|3493"), "all three closed native positive controls");
                else Check.That(t.Contains("IDENTITY_OR_CLOCK_BREAK") && t.Contains("outcome=INCOMPLETE") &&
                    !t.Contains("outcome=READABLE_ZERO_ONLY") && !t.Contains("CLOSED_LOADED_IMPULSE"),
                    "sparse 5042 excerpt cannot identify the first failed gate or a fully witnessed zero window");
            }
        }
    }
}
