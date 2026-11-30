using System;
using System.Collections.Generic;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Physics;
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
        private struct PostReplay
        {
            internal int Selected, Written, Cut;
            internal Near.Trial Trial;
            internal double Joined;
        }

        private static PostReplay ReplayPostWindow(string[] w,string[][] rows,string[] episode,Rescue.Mode extra)
        {
            var a=new Audit(firstReady:Rescue.Mode.Apply,beforeFirst:true,
                earlyPolicy:RightBeforeFirstAudit.ForArm(ArmB),postBand:extra);
            var shoe=new Shoe();
            var result=new PostReplay();
            var ids=w[3].Split('|');
            int entry=I(w[2]),linked=I(w[4]);
            int recordedWrite=w.Length>6 && w[6]!="NA" ? I(w[6].Split('|')[1]) : 0;
            bool peer=false;
            Frame last=default;
            Near.Trial? lastTrial=null;
            foreach (var p in rows)
            {
                var r=ArchivedRow(p,ids);
                if (p[0]=="X") { a.Pre(r); break; }
                var f=r.Frame;
                int n=f.Local;
                r.LinkedPrecontact=linked;
                var proof=n==entry ? ArchivedProof(f,linked,episode) : default;
                a.Pre(r,n==entry ? Audit.Start.Ordinary : Audit.Start.None,proof);
                var i=ArchivedInput(r,p,ref peer);
                i.Ankle.Drag=.25f;
                var trial=ArchivedTrial(p[16],f.Step.Dt);
                var follow=ArchivedTrial(p[17],f.Step.Dt,lastTrial.GetValueOrDefault().End);
                if (p.Length>19 && p[19]!="NA")
                {
                    var free=p[19].Split('|');
                    i.FreeSole=F(free[0])*.001f; i.FreeProjected=F(free[1])*.001f;
                }
                else if (trial.HasValue && trial.Value.Issued)
                {
                    // Older rows retain the original law's endpoint and the commanded offset.
                    var original=trial.Value;
                    i.FreeSole=original.Min-original.End.FootY;
                    i.FreeProjected=original.Projected-original.End.FootY-original.End.FootV*f.Step.Dt;
                }
                if (!trial.HasValue) i.State=H.Status.MissingReceipt;
                Rescue.SeedReceipt? seed=trial.HasValue ? new Rescue.SeedReceipt(f,trial.Value) : null;
                RightBeforeFirstAudit.FollowReceipt? carried=lastTrial.HasValue && follow.HasValue ?
                    new RightBeforeFirstAudit.FollowReceipt(last,f,lastTrial.Value.End,follow.Value) : null;
                shoe.Ready=r.Ready;
                var action=a.CompleteShoe(f.Step,n,i,RightBeforeFirstAudit.ForArm(ArmB),Rescue.Mode.Apply,shoe,seed,carried,extra);
                if (a.FirstReady.AdditionalScope==Rescue.BandScope.Qualified)
                {
                    Check.That(result.Selected==0 && (extra==Rescue.Mode.Observe ? action==Rescue.Result.Observed :
                        action==Rescue.Result.Applied),"one qualified H1 with the expected owner");
                    result.Selected=n; result.Trial=trial.Value;
                }
                if (action==Rescue.Result.Applied) result.Written=n;
                // A changed solve has no measured successor in this archive.
                if (result.Written!=0 || recordedWrite==n || p[18]=="Applied")
                { result.Cut=n; break; }
                ArchivedHit(a,r,p);
                if (r.Full) result.Joined+=F(p[10]);
                last=f;lastTrial=trial;
            }
            return result;
        }

        private static void PostBandHistory()
        {
            var rows=RowsFrom("RightBeforeFirst193196","RightBeforeFirst197","RightBeforeFirst198",
                "RightBeforeFirst199","RightSteady201","RightPostFirst202213215").ToArray();
            var links=RowsFrom("RightAdjacentPrecontact193198","RightAdjacentPrecontact199")
                .ToDictionary(p=>(p[0],p[1]));
            var expected=new Dictionary<(string,int),float> {
                {("199B",3976),.680904f}, {("201B01",5925),.546440f}, {("215B",6028),.701533f} };
            int total=0,selected=0,positive=0,early196=0,protected213=0,protected215=0;
            foreach (var w in rows.Where(p=>p[0]=="W"))
            {
                total++;
                var key=(w[1],w[2]);
                if (!links.TryGetValue(key,out var episode))
                {
                    var d=rows.Single(p=>p[0]=="D" && p[1]==w[1] && p[2]==w[2]);
                    episode=new[]{w[1],w[2],w[4],d[3],d[4],d[5],d[6],d[7]};
                }
                var window=FixtureWindow(w,rows).ToArray();
                var old=ReplayPostWindow(w,window,episode,Rescue.Mode.Off);
                var a=ReplayPostWindow(w,window,episode,Rescue.Mode.Observe);
                var b=ReplayPostWindow(w,window,episode,Rescue.Mode.Apply);
                bool loaded=I(w[5].Split('|')[3])>0;
                if (loaded) positive++;
                Check.That(old.Cut==a.Cut && old.Written==a.Written && old.Joined==a.Joined &&
                    a.Selected==b.Selected,"A preserves 215 B chronology; both 216 arms select the same PRE "+key);
                if (a.Selected==0) Check.That(b.Written==a.Written && b.Cut==a.Cut,"unselected native chronology");
                else
                {
                    selected++;
                    Check.That(!loaded && a.Cut==0 && a.Joined==0 && b.Cut==a.Selected &&
                        expected.ContainsKey((w[1],a.Selected)),"additional selection "+key+"/"+a.Selected);
                    Check.Near(-a.Trial.End.FootY*1000f,expected[(w[1],a.Selected)],.0001f,"decision-time shoe drop (mm)");
                    var next=ArchivedRow(window.Single(p=>p[0]=="P" && I(p[1].Split('|')[2])==a.Selected+1),w[3].Split('|'));
                    float dy=a.Trial.End.FootY;
                    float gapY=next.GapY+dy;
                    Check.That(next.Gate=="WAIT_CLEARANCE" && Near.InBand(next.Min+dy) &&
                        Near.InBand(next.Pred+dy+a.Trial.End.FootV*next.Frame.Step.Dt) &&
                        MathF.Sqrt(next.GapXZ*next.GapXZ+gapY*gapY)<=StanceLoadAdmission.MaxAnchorMeters,
                        "native H2 lost; conditional geometry independently read back at the next PRE");
                }
                if (key==("196A","5012")) { Check.That(a.Written==5015 && b.Written==5015,"pre-first write supersedes 5019"); early196++; }
                if (key==("213B","2685"))
                { Check.That(b.Cut==0 && b.Selected==0 && Math.Abs(b.Joined-5.85422325)<.00001,"unlinked carried control"); protected213++; }
                if (key==("215B","4360"))
                { Check.That(b.Cut==0 && Math.Abs(b.Joined-29.5421429)<.00002,"naturally loaded five-solve control"); protected215++; }
                if (key==("215B","3543")) Check.That(a.Cut==3547 && b.Cut==3547 && a.Selected==0,"stop at the recorded shared physical write; archived per-step commands are missing");
            }
            Check.That(total==196 && selected==expected.Count && early196==1 && protected213==1 && protected215==1 && positive==82,
                $"archived selection totals {total}/{selected}/{positive}/{early196}/{protected213}/{protected215}");
        }
    }
}
