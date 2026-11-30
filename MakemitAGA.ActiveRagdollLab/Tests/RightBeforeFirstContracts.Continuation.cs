using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using MakemitAGA.ActiveRagdollLab.Physics;
using UnityEngine;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        private const string ContinuationPrefix="RIGHT_SHOE_H2_CONTINUATION_WINDOW_V042320/";
        private static void ContinuationTests()
        {
            Check.Run("229 nine B runs separate the H1 selection from H2 and measured whole-window load",ContinuationHistory);
            Check.Run("229 repeats the three 228 H1 clearances with signed geometry where captured and bounded unknown directions",ContinuationReplays);
            Check.Run("229 H1/H2 receipts, censored solves, native controls and read-only owner checks",ContinuationGuards);
            Check.Run("229 endpoint capture and native totals survive the formal detail cap",ContinuationCapacity);
            Check.Run("229 all windows counted beyond retained detail without live heap allocations",ContinuationAllocation);
        }

        private static List<string[]> ContinuationFixture()
        {
            using var s=Assembly.GetExecutingAssembly().GetManifestResourceStream("ARL.Contracts.RightShoeH2Continuation228");
            using var reader=new StreamReader(s);
            var rows=new List<string[]>();
            string line;
            while ((line=reader.ReadLine())!=null)
                if (line.Length>0 && line[0]!='#') rows.Add(line.Split('\t'));
            return rows;
        }

        private static float[] Numbers(string s) => s.Split('|').Select(F).ToArray();
        private static Vector3 XYZ(float[] n) => new Vector3(n[0],n[1],n[2]);

        // Archived compact output gives a gap length for every H1. The triangle bound
        // certifies the historical shortlist without inferring its direction from H2.
        private static void ContinuationHistory()
        {
            var rows=ContinuationFixture().Where(x=>x[0]=="W").ToArray();
            var selected=new List<string>();
            int first=0, adjacent=0, height=0, current=0, currentLoaded=0;
            foreach (var c in rows)
            {
                if (c[1]=="228")
                {
                    current++; if (c[16]=="CLOSED_LOADED_IMPULSE") currentLoaded++;
                }
                if (I(c[4])==0) continue;
                first++;
                if (I(c[6])!=I(c[4])-1 || I(c[5])!=I(c[6]) || c[8]!="Captured|Hold|Native") continue;
                adjacent++;
                var g=Numbers(c[10]);
                if (g[0]<=2f && g[1]<=2f) continue;
                float down=MathF.Max(g[0]-1.95f,(g[1]-1.95f)*.5f);
                if (down>.90f || g[0]-down<0f || g[1]-2f*down < -1.75f) continue;
                height++;
                if (g[2]+down>4.75f) continue;
                selected.Add(c[1]+"/"+c[2]);
                var observed=c[12].Split('|');
                Check.That(c[16]=="READABLE_ZERO_ONLY" && c[13]=="NA" && observed[1]=="WAIT_CLEARANCE","observed control outcome");
                Check.Near(F(observed[4]),g[0],.001f,"observed minimum vs H1-issued forecast, mm");
                Check.Near(F(observed[5]),g[1],.001f,"observed projected vs H1-issued forecast, mm");
            }
            Check.That(rows.Length==84 && first==59 && adjacent==17 && height==7 && current==8 && currentLoaded==4,"all eligible and control windows remain in the fixture");
            Check.That(string.Join(",",selected)=="220/2773,221/3420,226/3437,228/3388,228/4918,228/5638","selection uses H1-only information");
            var success=rows.Single(c=>c[1]=="228" && c[2]=="4854");
            Check.That(success[6]=="4858" && success[12].StartsWith("4859|ADMITTED|2|") && F(success[13])>5.77f &&
                success[14].EndsWith("|4|4") && F(success[15])>23.61f,"genuine successful existing post-first command and four loaded solves");
            Check.That(rows.Single(c=>c[1]=="228" && c[2]=="5574")[4]=="0","fourth zero-only window never acquired H1");
        }

        private static Row ContinuationRow(int local,float dt)
        {
            var r=RowAt(local);
            r.Frame.Step.Dt=dt;
            return r;
        }

        // Feed both real issuers in their normal order. For the two historical rows with
        // no signed XYZ, test deliberately chosen gap directions, never a fabricated receipt.
        private static (string detail,string totals,Shoe owner) ContinuationRun(string arm,string mode,float[] forecast,
            float[] actual,Vector3 freeGap,Vector3 shoeXYZ,int first=44,int origin=40,
            float[] h1=null,Vector3 freeKnee=default,Vector3 kneeXYZ=default)
        {
            var a=new Audit(withNearGround:true,firstReady:Rescue.ForArm(arm),beforeFirst:true,
                earlyPolicy:RightBeforeFirstAudit.ForArm(arm),postBand:Post216Mode(arm),shoeContinuation:Rescue.Mode.Observe);
            var foot=new Shoe();
            void Observe229(in Row row,in H.Input data,H.Input? measured=null) =>
                a.CompleteShoe(row.Frame.Step,row.Frame.Local,data,RightBeforeFirstAudit.ForArm(arm),
                    Rescue.ForArm(arm),foot,null,null,Post216Mode(arm),measured,Rescue.Mode.Observe);
            const float dt=1f/60f;
            for (int n=origin;n<first;n++)
            {
                var r=ContinuationRow(n,dt);
                r.LinkedPrecontact=origin-8;
                a.Pre(r,n==origin ? Audit.Start.Ordinary : Audit.Start.None,n==origin ? Proof(r.Frame,r.LinkedPrecontact) : default);
                var i=Input(r,n==first-1 && mode!="nativeOnly" ? .00235f : .001f);
                foot.Ready=0;
                Observe229(r,i);
                if (mode!="priorMissing" || n!=first-1) Hit(a,r,n==first-1 && mode=="priorImpulse" ? 1f : 0f);
            }
            var one=RightNearGroundContracts.Ready(ContinuationRow(first,dt));
            if (h1!=null) { one.Min=h1[0]*.001f; one.Pred=h1[1]*.001f; one.GapY=one.Frame.Gap=h1[2]*.001f; }
            if (mode=="motionFirst") one.Motion="TURN";
            if (mode=="noFirst") { one.Ready=0; one.Gate="WAIT_CLEARANCE"; }
            a.Pre(one);
            var input=Input(one,forecast[0]*.001f,forecast[1]*.001f);
            input.Ankle.Raw=input.Ankle.Issued=shoeXYZ; input.Ankle.Drag=.25f;
            input.Knee.Raw=input.Knee.Issued=kneeXYZ;
            input.FreeDelta=freeGap; input.FreeKnee=freeKnee;
            if (mode=="overCap") input.FreeSole=.0031f;
            if (mode=="needsShin") input.FreeDelta=new Vector3(.003f,-.0045f,0f);
            if (mode=="budget") input.Ankle.Raw=input.Ankle.Issued=new Vector3(36f,0f,48f);
            if (mode=="foreignInput") input.Foot++;
            if (mode=="inside") input.FreeSole=input.FreeProjected=.001f;
            if (mode=="owner") foot.WrongOwner=true;
            foot.Ready=one.Ready;
            Observe229(one,input);
            if (mode=="duplicate") Observe229(one,input);
            if (mode!="noFirstCallback") Hit(a,one,mode=="firstImpulse" ? .03f : 0f);
            if (mode=="unmatched") a.UnmatchedCallback();
            if (mode=="release") Release(a,first+1);
            else if (mode!="stop")
            {
                var two=ContinuationRow(first+1,mode=="dt" ? .025f : dt);
                if (mode=="inside") two=RightNearGroundContracts.Full(two);
                if (mode=="motionSecond") two.Motion="TURN";
                if (mode=="floor") { two.Frame.Floor++; two.Authorized++; }
                two.Min=(mode=="inside" ? 1f : actual[0])*.001f;
                two.Pred=(mode=="inside" ? 1f : actual[1])*.001f;
                if (mode=="residual") two.Min+=.00001f;
                two.Frame.Gap=actual[2]*.001f;
                Vector3 gap=freeGap*(two.Frame.Gap/freeGap.magnitude);
                two.GapY=gap.y; two.GapXZ=MathF.Sqrt(gap.x*gap.x+gap.z*gap.z);
                a.Pre(two);
                var next=Input(two);next.State=H.Status.Endpoint;next.KneeGap=freeKnee;
                if (mode=="peer") next.Right.Foot.Body--;
                if (mode=="missing") next.State=H.Status.MissingReceipt;
                if (mode!="noHook")
                {
                    if (mode=="ok")
                        Check.That(a.BeforeFirst.WantsContinuationEndpoint(two.Frame.Step,two.Frame.Local),"production hook asks for exactly the adjacent endpoint");
                    if (mode=="missingNewCommand")
                    {
                        var failed=next;
                        failed.State=H.Status.ShinMotion;
                        Observe229(two,failed,next);
                    }
                    else Observe229(two,next);
                    if (mode=="duplicate") Observe229(two,next);
                }
                Hit(a,two,mode=="inside" ? 5.771392f : 0f);
                Release(a,first+2);
            }
            var report=Report(a);
            return (Event(report,ContinuationPrefix),Event(report,"RIGHT_SHOE_H2_CONTINUATION_SUMMARY_"),foot);
        }

        private static void ContinuationReplays()
        {
            var records=ContinuationFixture();
            var v=records.Single(c=>c[0]=="V" && c[1]=="228");
            var endpoint=records.Single(c=>c[0]=="E" && c[1]=="228");
            foreach (var c in records.Where(x=>x[0]=="W" && x[1]=="228" && x[2] is "3388" or "4918" or "5638"))
            {
                var g=Numbers(c[10]);
                var a=c[12].Split('|'); float[] actual={F(a[4]),F(a[5]),F(a[6])};
                var h=c[11].Split('|'); float[] h1={F(h[4]),F(h[5]),F(h[6])};
                float expected=c[2]=="3388" ? .593257f : c[2]=="4918" ? .408455f : .122928f;
                if (c[2]==endpoint[2])
                {
                    var measuredSecond=Numbers(endpoint[4]);
                    float readGap=MathF.Sqrt(measuredSecond[3]*measuredSecond[3]+MathF.Pow(measuredSecond[2]-expected,2));
                    Check.That(I(endpoint[3])==I(c[4])+1 && measuredSecond[0]-expected<2f && measuredSecond[1]-2f*expected<2f &&
                        readGap<4.75f,"actual signed 3393 endpoint independently fits the proposed vertical translation");
                }
                bool measured=c[2]==v[2];
                var gaps=measured ? new[]{XYZ(Numbers(v[6]))*.001f} :
                    new[]{Vector3.up*g[2]*.001f,-Vector3.up*g[2]*.001f,new Vector3(g[2]*.001f,0,0)};
                foreach (var gap in gaps)
                {
                    var xyz=measured ? XYZ(Numbers(v[4])) : new Vector3(0,F(c[9]),0);
                    var run=ContinuationRun(ArmB,"ok",g,actual,gap,xyz,I(c[4]),I(c[2]),h1,
                        measured ? XYZ(Numbers(v[7]))*.001f : default,measured ? XYZ(Numbers(v[5])) : default);
                    Check.That(Get(run.detail,"state")=="ConditionalPair" && Get(run.detail,"selected")=="True",run.detail);
                    var choice=Numbers(Get(run.detail,"candidateAy-offsetMm"));
                    Check.Near(choice[1],-expected,.0001f,"minimum additional shift from actual H1, mm");
                    if (measured)
                    {
                        Check.Near(choice[0],6.026747f,.0001f,"recorded 5638 XYZ produces the reduced shoe command");
                        var net=xyz; net.y=choice[0];
                        Check.Near(net.magnitude,8.25768f,.0001f,"complete native sphere budget");
                        Check.Near(Numbers(Get(run.detail,"candidateH2-min-projected-gapMm"))[2],3.49442f,.0001f,"signed 3D ankle geometry");
                        var stored=Numbers(Get(run.detail,"originalXYZ-base-selected"));
                        Check.Near((XYZ(stored)-xyz).magnitude,0f,.00001f,"original XYZ available in compact report");
                        Check.That(stored[3]==Numbers(v[4])[3] && stored[4]==Numbers(v[4])[4],"both recorded budgets");
                    }
                    Check.That(run.owner.PreWrites==1 && run.owner.PostWrites==0 && run.owner.Published==1 &&
                        Get(run.detail,"actualH2JoinedSignedNs")=="NA" && Get(run.detail,"actualWindow-firstJoined-count-signedNs-unknown")=="0|0|NA|0",
                        "conditional H2 does not produce a physical command, callback or load");
                }
            }
        }

        private static void ContinuationGuards()
        {
            var cases=new Dictionary<string,string> { ["ok"]="ConditionalPair",["duplicate"]="ConditionalPair",
                ["priorMissing"]="PriorSolveUnknown",["priorImpulse"]="PriorSolveUnknown",["motionFirst"]="Motion",
                ["motionSecond"]="Motion",["needsShin"]="RequiresShin",["budget"]="PlanRejected",["overCap"]="OutsideCap",
                ["owner"]="OwnerUnavailable",["foreignInput"]="MissingInput",["noFirstCallback"]="ReadCut",
                ["firstImpulse"]="ReadCut",["unmatched"]="ReadCut",["peer"]="ReadCut",["missing"]="ReadCut",
                ["missingNewCommand"]="ConditionalPair",["dt"]="DifferentDt",["release"]="Released",["stop"]="Censored",["floor"]="Discontinuity",
                ["noHook"]="EndpointMissing",["residual"]="NativeEndpointMismatch",["inside"]="NativeHeightInBand",
                ["noFirst"]="NoFirst",["nativeOnly"]="NoAdjacentWrite" };
            foreach (var arm in new[]{ArmA,ArmB})
            foreach (var c in cases)
            {
                float[] forecast={2.54f,3.13f,2f};
                var result=ContinuationRun(arm,c.Key,forecast,forecast,Vector3.up*.002f,new Vector3(1,5,2));
                Check.That(Get(result.detail,"state")==c.Value,c.Key+" "+result.detail);
                if (c.Key!="nativeOnly")
                    Check.That(result.owner.PreWrites==1 && result.owner.PostWrites==0 && result.owner.Published==1,"sole physical write is the pre-existing one "+c.Key);
                if (c.Key=="inside")
                    Check.Near(F(Get(result.detail,"actualH2JoinedSignedNs")),5.771392f,1e-5f,"genuine native signed load is retained");
                if (c.Key=="duplicate") Check.That(result.owner.Checks==2,"one native N check and one observational H1 check");
            }
        }

        private static void FeedContinuation(Audit audit,Shoe foot,int start,string arm=ArmA,bool observeArchive=false)
        {
            for (int j=0;j<5;j++)
            {
                var r=RowAt(start+j);
                r.LinkedPrecontact=start-5;
                if (j==3) r=RightNearGroundContracts.Ready(r);
                if (j==4) { r.Min=.0024f; r.Pred=.0027f; r.GapY=r.Frame.Gap=.002f; }
                audit.Pre(r,j==0 ? Audit.Start.Ordinary : Audit.Start.None,j==0 ? Proof(r.Frame,r.LinkedPrecontact) : default);
                var i=Input(r,j==2 || j==3 ? .0024f : .001f,j==3 ? .0027f : .001f);
                foot.Ready=r.Ready;
                if (observeArchive)
                    audit.CompleteShoe(r.Frame.Step,r.Frame.Local,i,RightBeforeFirstAudit.ForArm(arm),Rescue.ForArm(arm),foot,
                        null,null,Rescue.ForArm(arm),liveContinuation:Rescue.Mode.Observe);
                else audit.CompleteShoe(r.Frame.Step,r.Frame.Local,i,arm,foot,null,null);
                Hit(audit,r);
            }
            Release(audit,start+5);
        }

        private static void ContinuationAllocation()
        {
            for (int pass=0;pass<2;pass++)
            {
                var audit=new Audit(firstReady:Rescue.ForArm(ArmB),beforeFirst:true,earlyPolicy:RightBeforeFirstAudit.ForArm(ArmB),
                    postBand:Rescue.ForArm(ArmA),shoeContinuation:Rescue.Mode.Observe);
                var foot=new Shoe();
                long allocated=Check.HotPathBytes(() =>
                {
                    for (int j=0;j<80;j++) FeedContinuation(audit,foot,40+j*8,observeArchive:true);
                });
                if (pass==0) continue;
                Check.That(allocated==0 && foot.PreWrites==80 && foot.PostWrites==0,
                    "hot read-only hook has zero managed allocations and zero extra writes, bytes="+allocated);
                var report=Report(audit);
                Has(report,"entries-saved-omitted=80|64|16/selected-actualWindowJoined-actualH2Joined=80|0|0");
                Has(report,"ConditionalPair=80|0|0");
            }
        }

        private static void ContinuationCapacity()
        {
            float[] g={2.36f,2.77f,3f};
            var r=ContinuationRun(ArmB,"ok",g,g,Vector3.up*.003f,new Vector3(1,5,2),first:82);
            Check.That(Get(r.detail,"state")=="ConditionalPair" && Get(r.totals,"selected-actualWindowJoined-actualH2Joined")=="1|0|0","capture beyond 32-solve near-ground prefix");
        }
    }
}
