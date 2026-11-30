using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Policy = MakemitAGA.ActiveRagdollLab.Physics.RightBeforeFirstAudit.Policy;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;

namespace ARL.Contracts
{
    internal static partial class RightBeforeFirstContracts
    {
        // The native PREs, contact callbacks, two evaluated offsets and the selected
        // command are recorded. Unprinted owner and free-motion inputs use the contract port.
        private static void Shared200B()
        {
            var fixture=RowsFrom("RightShoeRecheck200").ToArray();
            var window=fixture.Single(p=>p[0]=="W");var ids=window[3].Split('|');
            var expected=fixture.Single(p=>p[0]=="R");var q=fixture.Single(p=>p[0]=="Q");
            var link=fixture.Single(p=>p[0]=="L")[1].Split('|');
            var at=expected[2].Split('|').Select(I).ToArray();var offsets=expected[3].Split('|').Select(F).ToArray();
            var issued=q[5].Split('|').Select(F).ToArray();var forecast=q[6].Split('|').Select(F).ToArray();
            foreach (string arm in new[]{ArmA,ArmB})
            {
                Check.That(RightBeforeFirstAudit.ForArm(arm)==Policy.ObserveShallowExit && Rescue.ForArm(arm)==Rescue.Mode.Apply,"both current arms retain the established 200 B actuator");
                var a=new Audit(withNearGround:true,withHighClearance:true,firstReady:Rescue.ForArm(arm),
                    beforeFirst:true,earlyPolicy:RightBeforeFirstAudit.ForArm(arm),postBand:Rescue.ForArm(arm));
                var shoe=new Shoe();
                foreach (var p in fixture.Where(x=>x[0] is "P" or "X"))
                {
                    var r=ArchivedRow(p,ids);var f=r.Frame;int n=f.Local;
                    if (p[0]=="X") {a.Pre(r);continue;}
                    r.LinkedPrecontact=I(window[4]);
                    var proof=n==at[0] ? new RightFootPrecontact.EntryProof(f,I(link[1]),RightFootPrecontact.End.Handoff,
                        I(link[3]),I(link[4]),I(link[5]),I(link[6])) : default;
                    a.Pre(r,n==at[0] ? Audit.Start.Ordinary : Audit.Start.None,proof);
                    var i=Input(r);Rescue.SeedReceipt? seed=null;
                    if (n==at[1] || n==at[2])
                    {
                        float offset=offsets[n==at[1] ? 0 : 1]*.001f;
                        i.FreeSole=.00195f-offset;i.FreeProjected=i.FreeSole;
                        if (n==at[2])
                        {
                            i.Ankle.Raw=i.Ankle.Issued=new Vector3(issued[0],issued[1],issued[2]);
                            i.Ankle.Cap=issued[4];i.Ankle.Selected=issued[5];
                        }
                        var candidate=Near.Plan(r,i,default,false);
                        Check.That(candidate.State==Near.Status.Shift,"bounded shoe-only fixture at "+n+" got "+candidate.State);
                        candidate.End.FootY=offset;
                        if (n==at[2])
                        {
                            candidate.FootY=issued[3];candidate.Min=forecast[1]*.001f;
                            candidate.Projected=forecast[2]*.001f;candidate.Gap=forecast[3]*.001f;
                        }
                        seed=new Rescue.SeedReceipt(f,candidate);
                    }
                    shoe.Ready=r.Ready;
                    var action=a.CompleteShoe(f.Step,n,i,arm,shoe,seed,null);
                    if (n==at[1] || n==at[2])
                        Check.That(action==(n==at[1] ? Rescue.Result.None : Rescue.Result.Applied),"actual issue local "+n+" seed "+seed?.Trial.State+" returned "+action);
                    ArchivedHit(a,r,p);
                }
                var report=Report(a);
                Check.That(report.Contains("\nRIGHT_SHOE_RECHECK_V") && report.Contains("\nRIGHT_SHOE_BEFORE_FIRST_V"),"missing historical recheck detail");
                string answer=Event(report,"RIGHT_SHOE_RECHECK_V");
                Check.That(Get(answer,"entry-first-next")==expected[2] && Get(answer,"nativeFirst-full-joined")==expected[4]
                    && shoe.PreWrites==1 && shoe.PostWrites==0 && shoe.Published==1,"one live-port write and native ready/full timing");
                var joined=Get(answer,"windowJoined-signedNs").Split('|');var refJoined=expected[5].Split('|');
                Check.That(joined[0]==refJoined[0],"three native loaded intervals");
                Check.Near(F(joined[1]),F(refJoined[1]),.00003f,"whole recorded 200 B window impulse");
                Check.Near(F(Get(Event(report,"RIGHT_SHOE_BEFORE_FIRST_V"),"H2JoinedSignedNs")),F(q[7]),.00002f,"recorded first full impulse");
            }
            Check.That(RightBeforeFirstAudit.ForArm("retired")==Policy.Off,"unknown arm stays off");
        }

        private static void RecheckHistory()
        {
            var links=RowsFrom("RightAdjacentPrecontact193198","RightAdjacentPrecontact199").ToDictionary(p=>(p[0],I(p[1])));
            var additional=new Dictionary<(string,int),(int first,float drop,string geometry)> {
                {("194B",4042),(4041,.794f,"SECOND_COMMAND_REQUIRED")},
                {("197B",4356),(4355,.857f,"TWO_CONDITIONAL_PRE")},
                {("199A",4269),(4268,.774786234f,"TWO_CONDITIONAL_PRE")} };
            int windows=0,physical=0,common=0,triggers=0,added=0,protectedWindows=0,origin=0,prior=0,aw=0,bw=0;
            string run=null;string[] ids=null,native=null;
            Audit a=null,b=null,shadow=null;Shoe portA=null,portB=null,portShadow=null;
            bool skip=false,peer=false;Frame previous=default;Near.Trial? priorTrial=null;
            foreach (var p in RowsFrom("RightBeforeFirst193196","RightBeforeFirst197","RightBeforeFirst198","RightBeforeFirst199"))
            {
                if (p[0]=="W")
                {
                    windows++;run=p[1];origin=I(p[2]);ids=p[3].Split('|');prior=I(p[4]);native=p[5].Split('|');
                    // 196's post-first command predates the optional issued-command W field.
                    skip=run=="196B" && origin==4364 || p.Length>6 && p[6]!="NA";
                    if (skip) {physical++;continue;}
                    a=new Audit(beforeFirst:true,earlyPolicy:Policy.ObserveNext090);
                    b=new Audit(beforeFirst:true,earlyPolicy:Policy.ApplyNext090);
                    shadow=new Audit(beforeFirst:true,earlyPolicy:Policy.ApplyNext090);
                    portA=new Shoe();portB=new Shoe();portShadow=new Shoe();
                    aw=bw=0;previous=default;priorTrial=null;peer=false;continue;
                }
                if (skip) continue;
                var r=ArchivedRow(p,ids);var f=r.Frame;int n=f.Local;
                if (p[0]=="X")
                {
                    if (aw==0) a.Pre(r);
                    if (bw==0) b.Pre(r);
                    shadow.Pre(r);
                    var control=Report(a);var applied=Report(b);
                    if (control.Contains("\nRIGHT_SHOE_RECHECK_V")) triggers++;
                    if (aw!=0) {common++;Check.That(aw==bw,"identical first choice");}
                    else if (bw!=0)
                    {
                        added++;
                        Check.That(additional.ContainsKey((run,bw)) && I(native[3])==0,"new decision on an actual unjoined window "+run+"/"+bw);
                        var expected=additional[(run,bw)];
                        string decision=Event(applied,"RIGHT_SHOE_RECHECK_V");
                        Check.That(Get(decision,"entry-first-next")==origin+"|"+expected.first+"|"+bw &&
                            Get(decision,"result")=="Qualified" && Get(decision,"action")=="Applied","exact next solve");
                        Check.Near(-F(Get(decision,"original-next-offsetMm").Split('|')[1]),expected.drop,.0011f,"recorded drop on the second choice");
                        Has(control,"/action=WITHHELD_AT_RECHECK/");
                        Has(control,"/windowFirstJoined-count-signedNs=0|0|0");
                        Has(applied,"/immediate=Unknown/H2JoinedSignedNs=NA");
                        var conditional=Event(Report(shadow),"RIGHT_BEFORE_FIRST_WINDOW_");
                        Check.That(Get(conditional,"geometry")==expected.geometry,"future samples used only for conditional scoring: "+run);
                    }
                    if (run=="196A" && origin==4209)
                    {
                        Has(control,"entry-first-next=4209|4212|4213");
                        Has(control,"/windowJoined-signedNs=11|63.929");
                        Check.That(aw==0 && bw==0 && native[2]=="4221","leave the successful 11-solve window intact");
                        protectedWindows++;
                    }
                    continue;
                }
                r.LinkedPrecontact=prior;
                var start=n==origin ? Audit.Start.Ordinary : Audit.Start.None;
                var proof=n==origin ? ArchivedProof(f,prior,links[(run,origin)]) : default;
                var i=ArchivedInput(r,p,ref peer);
                var trial=ArchivedTrial(p[16],f.Step.Dt);
                var follow=ArchivedTrial(p[17],f.Step.Dt,priorTrial.GetValueOrDefault().End);
                Rescue.SeedReceipt? seed=trial.HasValue ? new Rescue.SeedReceipt(f,trial.Value) : null;
                RightBeforeFirstAudit.FollowReceipt? held=priorTrial.HasValue && follow.HasValue ?
                    new RightBeforeFirstAudit.FollowReceipt(previous,f,priorTrial.Value.End,follow.Value) : null;
                portA.Ready=portB.Ready=portShadow.Ready=r.Ready;
                if (aw==0)
                {
                    a.Pre(r,start,proof);
                    if (a.CompleteShoe(f.Step,n,i,Policy200(ArmA),Rescue.ForArm(ArmA),portA,seed,held)==Rescue.Result.Applied) aw=n;
                    else ArchivedHit(a,r,p);
                }
                if (bw==0)
                {
                    b.Pre(r,start,proof);
                    if (b.CompleteShoe(f.Step,n,i,Policy200(ArmB),Rescue.ForArm(ArmB),portB,seed,held)==Rescue.Result.Applied) bw=n;
                    else ArchivedHit(b,r,p);
                }
                // Only this separate read-only trajectory gets the historical PREs after a hypothetical write.
                shadow.Pre(r,start,proof);
                shadow.BeforeFirst.Visit(f.Step,n,i,seed,held);
                if (bw==0) shadow.BeforeFirst.IssueSelected(f.Step,n,Policy.ApplyNext090,portShadow);
                ArchivedHit(shadow,r,p);previous=f;priorTrial=trial;
            }
            Check.That(windows==117 && physical==6 && common==18 && triggers==22 && added==3 && protectedWindows==1,
                "117 windows: six changed solves, 18 common, 22 original oversizes, three adjacent choices; got "+
                windows+"/"+physical+"/"+common+"/"+triggers+"/"+added+"/"+protectedWindows);
        }

        private static void Recorded199()
        {
            var links=RowsFrom("RightAdjacentPrecontact199").ToDictionary(p=>(p[0],I(p[1])));
            foreach (string arm in new[]{ArmA,ArmB})
            {
                string[] ids=null,native=null,command=null,forecast=null;
                int origin=0,prior=0,tested=0;bool peer=false;
                Audit audit=null;Shoe shoe=null;
                foreach (var p in RowsFrom("RightBeforeFirst199"))
                {
                    if (p[0]=="W")
                    {
                        origin=I(p[2]);bool chosen=p[1]=="199B" && (origin==3972 || p[6]!="NA");
                        audit=chosen ? Actuator(arm) : null;
                        if (!chosen) continue;
                        ids=p[3].Split('|');native=p[5].Split('|');prior=I(p[4]);command=p[6]=="NA" ? null : p[6].Split('|');
                        forecast=p[7].Split('|');shoe=new Shoe();peer=false;continue;
                    }
                    if (audit==null) continue;
                    var row=ArchivedRow(p,ids);var f=row.Frame;int n=f.Local;
                    if (p[0]=="X")
                    {
                        audit.Pre(row);var text=RightNearGroundContracts.Finish(audit);
                        string h2=Event(text,"RIGHT_SHOE_H2_FORECAST_V");
                        Check.That(Get(h2,"comparison")==forecast[6] && Get(h2,"H2JoinedSignedNs")==forecast[5],"recorded measured H2");
                        var predicted=Get(h2,"forecastH2-min-projected-gapMm").Split('|');
                        for (int j=0;j<3;j++) Check.Near(F(predicted[j]),F(forecast[j+2]),2e-5f,"forecast from native issued command");
                        if (command!=null)
                        {
                            string action=Event(text,"RIGHT_SHOE_BEFORE_FIRST_V");
                            Check.That(shoe.PreWrites==1 && shoe.PostWrites==0 && shoe.Published==1 && Get(action,"immediate")=="FullJoined",
                                "real 199 command still issued once in each arm");
                            var window=Get(action,"windowFirstJoined-count-signedNs").Split('|');
                            Check.That(window[0]==native[2] && window[1]==native[3],"real native joins");
                            Check.Near(F(window[2]),F(native[4]),2e-5f,"whole-window signed native impulse");
                            Check.That(Get(h2,"postFirstOver050-offset-min-projected-gapMm")=="NA","no second amendment");
                        }
                        else
                        {
                            var candidate=Get(h2,"postFirstOver050-offset-min-projected-gapMm").Split('|');
                            Check.That(shoe.PreWrites+shoe.PostWrites+shoe.Published==0 && candidate.Length==4,"late oversize stays read-only");
                            float[] expected={-.680903614f,1.71818471f,1.94999993f,2.65701699f};
                            for (int j=0;j<4;j++) Check.Near(F(candidate[j]),expected[j],2e-5f,"3976 same-state candidate");
                            Has(h2,"/H2=3977|WAIT_CLEARANCE|0|2|");Has(h2,"/H2JoinedSignedNs=NA");
                        }
                        tested++;continue;
                    }
                    row.LinkedPrecontact=prior;
                    audit.Pre(row,n==origin ? Audit.Start.Ordinary : Audit.Start.None,n==origin ? ArchivedProof(f,prior,links[("199B",origin)]) : default);
                    var i=ArchivedInput(row,p,ref peer);
                    var trial=ArchivedTrial(p[16],f.Step.Dt);
                    if (command!=null && n==I(command[1]))
                    {
                        i=Input(row);i.Ankle.Raw=i.Ankle.Issued=new Vector3(F(command[3]),F(command[4]),F(command[5]));
                        i.Ankle.Cap=F(command[7]);i.Ankle.Selected=F(command[8]);
                        var t=new Near.Trial {State=Near.Status.Shift,KneeY=i.Knee.Issued.y,FootY=F(command[6]),
                            Min=F(command[9])*.001f,Projected=F(command[10])*.001f,Gap=F(command[11])*.001f};
                        t.End.Altered=true;t.End.FootY=F(command[2])*.001f;t.End.FootV=t.End.FootY/f.Step.Dt;trial=t;
                    }
                    if (n==I(forecast[0]))
                    {
                        // 199 saved the native issued Y and free forecast, including after an earlier physical pulse.
                        if (command!=null) i=Input(row);
                        var issued=i.Ankle.Issued;issued.y=F(forecast[1]);i.Ankle.Raw=i.Ankle.Issued=issued;
                        i.FreeSole=F(forecast[2])*.001f;i.FreeProjected=F(forecast[3])*.001f;i.FreeDelta=Vector3.up*(F(forecast[4])*.001f);
                    }
                    shoe.Ready=row.Ready;
                    var actionAtN=audit.CompleteShoe(f.Step,n,i,Policy200(arm),Rescue.ForArm(arm),shoe,trial.HasValue ? new Rescue.SeedReceipt(f,trial.Value) : null,null);
                    Check.That((actionAtN==Rescue.Result.Applied)==(command!=null && n==I(command[1])),"exact archived physical PRE");
                    ArchivedHit(audit,row,p);
                }
                Check.That(tested==3,"two physical controls plus the unmodified native-first loss");
            }
        }
    }
}
