using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Pre = MakemitAGA.ActiveRagdollLab.Physics.RightFootPrecontact;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private static Near.Trial? ArchivedTrial(string s,float dt,Near.Offset before=default)
        {
            if (s=="NA") return null;
            if (s=="NATIVE_HOLD") return new Near.Trial { State=Near.Status.Hold };
            var v=s.Split('|');var t=new Near.Trial { State=Enum.Parse<Near.Status>(v[0]) };
            if (!t.Issued) return t;
            t.KneeY=F(v[1]); t.FootY=F(v[2]); t.End.LowerY=F(v[3])*.001f; t.End.FootY=F(v[4])*.001f;
            t.End.LowerV=(t.End.LowerY-before.LowerY)/dt; t.End.FootV=(t.End.FootY-before.FootY)/dt;
            t.End.Altered=before.Altered || t.State==Near.Status.Shift;
            t.Min=F(v[5])*.001f; t.Projected=F(v[6])*.001f; t.Gap=F(v[7])*.001f;
            return t;
        }
        private static H.Law ArchivedLaw(H.Law l,string s)
        {
            if (s=="NA") return default;
            var v=s.Split('|'); l.Raw=l.Issued=new Vector3(F(v[0]),F(v[1]),F(v[2]));
            l.Cap=F(v[3]); l.Selected=F(v[4]); return l;
        }
        private static string Get(string report,string label) => report.Split('/').Single(s=>s.StartsWith(label+"="))[(label.Length+1)..].Split('\n')[0];
        private static IEnumerable<string[]> RowsFrom(params string[] resources)
        {
            foreach (var resource in resources)
            {
                using var reader=new StreamReader(typeof(RightBeforeFirstContracts).Assembly.GetManifestResourceStream("ARL.Contracts."+resource));
                for (string line;(line=reader.ReadLine())!=null;)
                    if (line.Length>0 && !line.StartsWith('#')) yield return line.Split('\t');
            }
        }

        private static Pre.EntryProof ArchivedProof(in Frame f,int prior,string[] p)
        {
            Check.That(I(p[1])==f.Local && I(p[2])==prior,"ordinary entry and linked origin");
            if (prior==0 || p[3]=="NA") return default;
            var stamp=p[3].Split('|'); var close=p[4].Split('|');
            var unload=p[6].Split('|'); var callbacks=p[7].Split('|');
            if (I(stamp[0])!=f.Step.Epoch || I(stamp[2])!=prior || I(stamp[4])!=f.Floor ||
                I(stamp[1])+f.Local-prior!=f.Step.Sequence || I(stamp[3])>f.Source.Sequence ||
                unload[1]!="0" || callbacks[1]!="0") return default;
            // The source log records the right-only episode and the following formal body separately.
            // Root/body continuity and callback identity on the live emitter have their own contract.
            return new Pre.EntryProof(f,prior,Enum.Parse<Pre.End>(close[0]),I(close[1]),I(p[5]),I(unload[0]),I(callbacks[0]));
        }
        private static Audit.Step ArchivedRow(string[] p,string[] ids)
        {
            var clock=p[1].Split('|'); var timing=p[2].Split('|');float dt=F(timing[0])*.001f;
            int local=I(clock[2]);
            var f=LeftReleaseContactContracts.Sample(local,I(clock[1]),I(clock[3]),I(ids[1]),dt);
            f.Step.Epoch=f.Source.Epoch=I(clock[0]); f.Age=F(timing[1])*.001f;
            f.Root=I(ids[0]); f.Floor=I(ids[2]); f.Continuity=I(ids[3]);
            var r=RightNearGroundContracts.Row(f);
            if (p[0]=="X") { r.Formal=false; r.Authorized=0; r.Life=p[3]; return r; }
            var g=p[4].Split('|');var m=p[3].Split('|');var gap=p[5].Split('|');var gate=p[7].Split('|');
            r.Frame.Gap=F(gap[0])*.001f; r.GapY=F(gap[1])*.001f; r.GapXZ=F(gap[2])*.001f;
            r.Gait=m[1]; r.Motion=m[0];r.Strong=bool.Parse(m[2]); r.Identity=bool.Parse(m[3]); r.FivePoints=bool.Parse(m[4]);
            r.Geometry=g[0]; r.Inside=bool.Parse(g[1]); r.Min=F(g[2])*.001f; r.Pred=F(g[3])*.001f;
            r.Base=p[6]=="NA" ? null : p[6]; r.Gate=gate[0]=="NA" ? null : gate[0]; r.Ready=I(gate[1]); r.Eligible=bool.Parse(gate[2]);
            r.LoadsKnown=p[8]!="NA"; if (r.LoadsKnown) r.Loads=(LeftHandoffAudit.Load)I(p[8]);
            return r;
        }
        private static H.Input ArchivedInput(in Audit.Step r,string[] p,ref bool peerLoaded)
        {
            var i=Input(r); i.State=p[11]=="NA" ? H.Status.MissingReceipt : Enum.Parse<H.Status>(p[11]);
            if (p[12]!="NA")
            {
                var b=p[12].Split('|'); i.Hips.Parent=I(b[0]); i.Hips.Left=I(b[1]);
                i.Hips.Right=i.Upper=I(b[2]); i.Lower=I(b[3]); i.Foot=I(b[4]);
                var peer=p[13].Split('|'); i.Right.Foot.Local=I(peer[0]); i.Right.Foot.Body=I(peer[1]);
                i.Right.Loaded=bool.Parse(peer[2]); i.Right.Normal=bool.Parse(peer[3]); i.Hips.Known=bool.Parse(peer[4]);
                i.Right.Foot.Was=peerLoaded; i.Right.Foot.Active=peerLoaded=i.Right.Loaded;
                i.Right.Geometry=i.Right.Inside=i.Right.Loaded && i.Right.Normal;
            }
            i.Ankle=ArchivedLaw(i.Ankle,p[14]); i.Knee=ArchivedLaw(i.Knee,p[15]);
            return i;
        }
        private static void History()
        {
            var expected=new Dictionary<(string,int),(int pick,float mm,float h1min,float h2min,string verdict)> {
                {("193B1",2740),(2743,-.480447084f,1.95001423f,float.NaN,"SECOND_COMMAND_REQUIRED")},
                {("193B",5777),(5780,-.0751217604f,1.94998336f,float.NaN,"SECOND_COMMAND_REQUIRED")},
                {("195B",2688),(2693,-.372784555f,1.94999349f,-.0227772985f,"TWO_CONDITIONAL_PRE")},
                {("196A",4081),(4084,-.149869472f,1.94997978f,1.02321458f,"TWO_CONDITIONAL_PRE")},
                {("196A",5012),(5015,-.327144623f,1.95000613f,1.4194901f,"TWO_CONDITIONAL_PRE")},
                {("197A",2904),(2907,-.358432651f,1.94998074f,.795106769f,"TWO_CONDITIONAL_PRE")},
                {("197B",5010),(5013,-.484943032f,1.9499886f,1.67704594f,"TWO_CONDITIONAL_PRE")} };
            var episodes=RowsFrom("RightAdjacentPrecontact193198").ToDictionary(p=>(p[0],I(p[1])));
            var scoped=new HashSet<(string,int)> { ("193B1",2740),("193B",5777),("196A",4081),("196A",5012),("197A",2904),("197B",5010) };
            int observed=0,pulses=0,scopedPairs=0;
            int windows=0,steps=0,positives=0,selected=0,two=0,physical=0,origin=0,prior=0;
            string run=null; string[] ids=null,native=null;
            Audit audit=null, applied=null; Shoe observer=null,actuator=null;
            Frame last=default; Near.Trial? lastSeed=null;
            bool peerLoaded=false,wrote=false,amended=false;
            foreach (var p in RowsFrom("RightBeforeFirst193196","RightBeforeFirst197"))
            {
                if (p[0]=="W")
                {
                    audit=new Audit(beforeFirst:true,earlyPolicy:RightBeforeFirstAudit.Policy.Observe050);
                    applied=new Audit(beforeFirst:true,earlyPolicy:RightBeforeFirstAudit.Policy.Apply050);
                    observer=new Shoe(); actuator=new Shoe(); amended=false; windows++;
                    run=p[1]; origin=I(p[2]); ids=p[3].Split('|'); prior=I(p[4]); native=p[5].Split('|');
                    last=default; lastSeed=null; peerLoaded=wrote=false; continue;
                }
                var r=ArchivedRow(p,ids);
                var f=r.Frame; int local=f.Local; float dt=f.Step.Dt;
                if (p[0]=="X")
                {
                    audit.Pre(r);
                    if (!amended) applied.Pre(r);
                    var simulated=Report(applied);
                    bool inScope=scoped.Contains((run,origin));
                    Check.That(amended==inScope && actuator.PreWrites==(inScope ? 1 : 0) && observer.PreWrites==0,"prospective A/B scope "+run+"/"+origin);
                    if (amended) Has(simulated,"/immediate=Unknown/H2JoinedSignedNs=NA");
                    var text=Report(audit); bool positive=I(native[3])>0;
                    bool picked=expected.TryGetValue((run,origin),out var want);
                    if (positive) positives++;
                    bool paired=picked && want.verdict=="TWO_CONDITIONAL_PRE";
                    string slice=wrote ? "0|0|0|1" : positive ? "1|0|0|0" : "0|1|0|0";
                    Has(text,"steady-selected-twoPRE=1|"+(picked ? 1 : 0)+"|"+(paired ? 1 : 0));
                    Has(text,(picked ? "/selected" : "/untouched")+"-joined-noJoin-unknown-physical="+slice);
                    var detail=text.Split('\n').Single(s=>s.StartsWith("RIGHT_BEFORE_FIRST_WINDOW_"));
                    var report=Get(detail,"nativeFirstReady-firstFull-firstJoined-count-signedNs").Split('|');
                    for(int j=0;j<4;j++) Check.That(report[j]==native[j],"native solve chronology "+run+"/"+origin);
                    Check.Near(F(report[4]),F(native[4]),.0002f,"archived signed load "+run+"/"+origin);
                    if (wrote) { physical++; Check.That(run=="196B" && origin==4364 && I(report[3])==17,"physical control"); }
                    if (picked)
                    {
                        selected++; if (paired) two++;
                        Has(text,"/scope="+(inScope ? "ADJACENT_VERIFIED/action=Observed" : "OUTSIDE/action=None"));
                        if (inScope) { Check.That(!positive && !wrote,"originally unjoined, uncontaminated"); if (paired) scopedPairs++; }
                        else { Check.That(run=="195B" && origin==2688 && positive,"protected native positive"); Check.Near(F(native[4]),5.80609f,.00002f,"untouched floor impulse"); }
                        Check.That(Get(detail,"origin-pick-high").StartsWith(origin+"|"+want.pick+"|") && Get(detail,"geometry")==want.verdict,"first feasible same-state event");
                        Check.Near(F(Get(detail,"firstOffsetMm")),want.mm,.000001f,"N shoe delta");
                        var h1=Get(detail,"H1-local-state-nativeMinPredGap-virtualMinPredGap-ready-mask").Split('|');
                        Check.Near(F(h1[5]),want.h1min,.00001f,"first conditional minimum");
                        if (paired)
                        {
                            var h2=Get(detail,"H2-local-state-nativeMinPredGap-virtualMinPredGap-ready-mask").Split('|');
                            Check.Near(F(h2[5]),want.h2min,.00001f,"second conditional minimum");
                            Check.That(I(h2[0])==want.pick+2 && h1[1]=="VerifiedGeometry" && h2[1]=="VerifiedGeometry","two observed adjacent PREs");
                        }
                    }
                    continue;
                }
                steps++;
                r.LinkedPrecontact=prior;
                var start=local==origin ? Audit.Start.Ordinary : Audit.Start.None;
                var proof=local==origin ? ArchivedProof(f,prior,episodes[(run,origin)]) : default;
                audit.Pre(r,start,proof);
                if (!amended) applied.Pre(r,start,proof);
                var i=ArchivedInput(r,p,ref peerLoaded);
                var seed=ArchivedTrial(p[16],dt);var follow=ArchivedTrial(p[17],dt,lastSeed.GetValueOrDefault().End);
                // Old game logs omit raw limb vectors. Pass only already-computed PRE law receipts.
                // The current observer independently rechecks chronology, callbacks, net budgets and both endpoints.
                Rescue.SeedReceipt? atN=seed.HasValue ? new Rescue.SeedReceipt(f,seed.Value) : null;
                RightBeforeFirstAudit.FollowReceipt? atNext=follow.HasValue && lastSeed.HasValue ?
                    new RightBeforeFirstAudit.FollowReceipt(last,f,lastSeed.Value.End,follow.Value) : null;
                audit.BeforeFirst.Visit(f.Step,local,i,atN,atNext);
                observer.Ready=actuator.Ready=r.Ready;
                if (audit.BeforeFirst.IssueSelected(f.Step,local,RightBeforeFirstAudit.Policy.Observe050,observer)==Rescue.Result.Observed) observed++;
                if (!amended)
                {
                    applied.BeforeFirst.Visit(f.Step,local,i,atN,atNext);
                    if (applied.BeforeFirst.IssueSelected(f.Step,local,RightBeforeFirstAudit.Policy.Apply050,actuator)==Rescue.Result.Applied)
                    {
                        Check.That(expected.TryGetValue((run,origin),out var chosen) && chosen.pick==local,"exact physical choice PRE "+run);
                        Check.Near(actuator.Delta,seed.Value.FootY-i.Ankle.Issued.y,.000001f,"world-Y amendment to issued acceleration");
                        Check.Near(seed.Value.End.FootY*1000f,chosen.mm,.00001f,"archived first-step displacement after damping");
                        pulses++; amended=true; // Stop feeding native observations at the first changed solve.
                    }
                }
                if (p[18]=="Applied")
                {
                    audit.NoteFirstReady(f.Step,local,Rescue.Result.Applied); wrote=true;
                    if (!amended) applied.NoteFirstReady(f.Step,local,Rescue.Result.Applied);
                }
                var cb=p[9].Split('|');
                Check.That(I(cb[0])+I(cb[1])==1 && cb[2]=="0" && cb[4]=="0" && cb[5]=="0","one matched readable callback");
                float impulse=F(p[10]); Check.That(I(cb[3])==(impulse!=0 ? 1 : 0),"signed impulse");
                audit.Callback(f,f.Floor,false,cb[0]=="1" ? "ENTER" : "STAY",impulse);
                if (!amended) applied.Callback(f,f.Floor,false,cb[0]=="1" ? "ENTER" : "STAY",impulse);
                last=f; lastSeed=seed;
            }
            Check.That(windows==79 && episodes.Count==98 && steps==723 && positives==31 && selected==7 && two==5 && physical==1 &&
                observed==6 && pulses==6 && scopedPairs==4,"native historical cohort");
        }
    }
}
