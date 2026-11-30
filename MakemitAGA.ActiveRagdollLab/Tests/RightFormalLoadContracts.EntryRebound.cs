using System;
using System.Globalization;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace ARL.Contracts
{
    internal static partial class RightFormalLoadContracts
    {
        private const string ReboundSummary="RIGHT_CALLBACK_REBOUND_SUMMARY_V042300/ordinary-unknownEntry-inBand-missingNext-rebound-joined=";
        private static void EntryReboundTests()
        {
            Check.Run("230 right entry geometry is selected before native return and load across the 220-229 archives",ReboundArchive);
            Check.Run("230 preserves same-solve zero and signed load after an entry rebound, including 229/2701",ReboundStreams);
            Check.Run("230 native ENTRY labels reproduce all eight windows and 86 closed solves",NativeEntry230);
            Check.Run("230 right entry quiet geometries, boundaries, unknown geometry and breaks cannot create rebound evidence",ReboundEdges);
        }

        private static float ArchiveNumber(string n)=>float.Parse(n,CultureInfo.InvariantCulture);
        private static void ReboundArchive()
        {
            var all=LeftLoadedBrakeContracts.Fixture("RightShoeEntry229").ToArray();
            int seen=0, selected=0, joined=0, zero=0, partial=0, onFourthJoined=0;
            foreach (var w in all.Where(r=>r[0]=="W"))
            {
                var s=all.Where(r=>r[0]=="S" && r[1]==w[1] && r[2]==w[2]).Take(2).ToArray();seen++;
                if (s.Length<2 || !Audit.EntryInBand(ArchiveNumber(s[0][4])*.001f,ArchiveNumber(s[0][5])*.001f) ||
                    Math.Max(ArchiveNumber(s[1][4]),ArchiveNumber(s[1][5]))<=2f) continue;
                Check.That(int.Parse(s[0][3])+1==int.Parse(s[1][3]) && s[0][7].StartsWith("Zero|"),"matching first solve");
                selected++;
                if (w[3]=="CLOSED_LOADED_IMPULSE")
                { joined++;if (int.Parse(w[4])==int.Parse(w[2])+4) onFourthJoined++; }
                if (w[3]=="READABLE_ZERO_ONLY") zero++;
                if (w[3]=="NONZERO_WITHOUT_FULL_LOAD") partial++;
            }
            Check.That(seen==38 && selected==15 && joined==8 && zero==6 && partial==1 && onFourthJoined==8,
                "entry rebound spans divergent later outcomes");
        }

        private static string ReboundArchiveStream(string version,string entry)
        {
            var a=new Audit(withNearGround:true,entryRebound:true);
            var rows=LeftLoadedBrakeContracts.Fixture("RightShoeEntry229").Where(r=>r[0]=="S" && r[1]==version && r[2]==entry).ToArray();
            foreach (var r in rows)
            {
                int local=int.Parse(r[3]);var s=Sample(local);
                var baseGate=r[6].Split('|');
                s.Base=baseGate[0];s.Gate=baseGate[1];s.Ready=int.Parse(baseGate[2]);s.Loads=(Load)int.Parse(baseGate[3]);
                s.Eligible=s.Gate=="ADMITTED"; s.Min=ArchiveNumber(r[4])*.001f;s.Pred=ArchiveNumber(r[5])*.001f;
                a.Pre(s,local==int.Parse(entry) ? Audit.Start.Ordinary : Audit.Start.None);
                // The compact 209 archive prints native issued height only. Its projected
                // forecast is deliberately unavailable here. No synthetic value certifies H2.
                if (r[9]!="NA" && r[11]!="NA")
                {
                    var split=r[9].Split('|');var cmd=r[10].Split('|');
                    var i=new LeftHandoffHeight.Input { State=LeftHandoffHeight.Status.Captured, Step=s.Frame.Step, Source=s.Frame.Source, Local=local, Foot=s.Frame.Body,
                        FreeSole=ArchiveNumber(r[11].Split('|')[0])*.001f, FreeProjected=float.NaN };
                    var parts=new RightNearGroundCandidate.Parts { FootKnown=true, FootCoast=ArchiveNumber(split[0])*.001f,
                        FootTether=ArchiveNumber(split[1])*.001f,SoleRotation=ArchiveNumber(split[2])*.001f };
                    if (cmd.Length==5) parts.AnkleY=new RightCallbackAnkle { Known=true, Spring=ArchiveNumber(cmd[0])*.001f, Damper=ArchiveNumber(cmd[1])*.001f,
                        Transport=ArchiveNumber(cmd[2])*.001f, Limit=ArchiveNumber(cmd[3])*.001f, Other=ArchiveNumber(cmd[4])*.001f };
                    a.AttachNearGround(s.Frame.Step,local,i,parts,out _);
                }
                if (r[8]=="True") a.NoteFirstReady(s.Frame.Step,local,RightFirstReadyRescue.Result.Applied);
                var receipt=r[7].Split('|');
                if (receipt[0]!="NoMatchingReading" && receipt[0]!="Unclosed")
                    a.Callback(s.Frame,s.Authorized,false,receipt[1]=="0" ? "STAY" : "ENTER",ArchiveNumber(receipt[7]));
            }
            a.Pre(Sample(int.Parse(rows[^1][3])+1,false));a.Seal();
            var b=new StringBuilder();a.Append(b);return b.ToString();
        }

        private static void ReboundStreams()
        {
            var zero=ReboundArchiveStream("229","2701");
            var success=ReboundArchiveStream("221","3355");
            Check.That(zero.Contains(ReboundSummary+"1|0|1|0|1|0") && zero.Contains("prefix-read-returnedInBand=7|0/firstReady-firstJoined-joinedSteps-signedNs=0|0|0|NA"),
                "nine native zero callbacks, first seven retained in compact output");
            var step=zero.Split('\n').Single(l=>l.StartsWith("RIGHT_CALLBACK_REBOUND_STEP_V042300/entry-local=2701|2701/"));
            var parts=step.Split("/coast-tether-cornerMm=")[1].Split('/')[0].Split('|');
            Check.Near(ArchiveNumber(parts[1]),5.34206f,.00005f,"native vertical tether displacement");
            Check.That(step.Contains("/spring-damper-parent-cap-otherMm=") && step.Contains("/measuredNext-minusIssuedMm="),"issued forecast and independent readback");
            Check.That(success.Contains(ReboundSummary+"1|0|1|0|1|1") && success.Contains("prefix-read-returnedInBand=6|3359/firstReady-firstJoined-joinedSteps-signedNs=3359|3360|1|"),
                "positive control reaches a real signed full-load solve using the original ledger");
        }

        private static void NativeEntry230()
        {
            var rows=LeftLoadedBrakeContracts.Fixture("RightOrdinary230").ToArray();
            var a=new Audit(entryRebound:true);
            var windows=rows.Where(r=>r[0]=="W").ToArray();
            int solves=0;
            foreach (var w in windows)
            {
                int entry=int.Parse(w[1]), epoch=int.Parse(w[2]), foot=int.Parse(w[4]), floor=int.Parse(w[5]);
                foreach (var r in rows.Where(x=>x[1]==w[1] && x[0]!="W"))
                {
                    bool formal=r[0]=="S";
                    int local=int.Parse(r[3]);
                    var s=Sample(local,formal);
                    s.Frame=LeftReleaseContactContracts.Sample(local,int.Parse(r[2]),int.Parse(r[4]),foot,ArchiveNumber(r[5])*.001f);
                    s.Frame.Step.Epoch=s.Frame.Source.Epoch=epoch;
                    s.Frame.Root=int.Parse(w[3]);s.Frame.Floor=floor;s.Frame.Continuity=int.Parse(w[6]);
                    s.Frame.Age=ArchiveNumber(r[6])*.001f;s.Frame.Gap=ArchiveNumber(r[7])*.001f;
                    s.Authorized=formal ? floor : 0;
                    var g=r[8].Split('|');s.Geometry=g[0];s.Inside=bool.Parse(g[1]);
                    s.Min=ArchiveNumber(g[2])*.001f;s.Pred=ArchiveNumber(g[3])*.001f;s.GeometryReadFault=bool.Parse(r[9]);
                    var motion=r[10].Split('|');s.Motion=motion[0];s.Gait=motion[1];s.Strong=bool.Parse(motion[2]);
                    s.Identity=bool.Parse(motion[3]);s.FivePoints=bool.Parse(motion[4]);
                    if (formal)
                    {
                        var gate=r[12].Split('|');s.Base=r[11];s.Gate=gate[0];s.Ready=int.Parse(gate[1]);
                        s.Eligible=bool.Parse(gate[2]);s.Loads=(Load)int.Parse(r[13]);
                    }
                    a.Pre(s,local==entry ? Audit.Start.Ordinary : Audit.Start.None);
                    if (!formal) continue;
                    solves++;
                    if (r[16]!="-")
                    {
                        var wr=r[16].Split('|');var owner=Enum.Parse<RightReturnHandoff.Owner>(wr[0]);
                        var original=new UnityEngine.Vector3(ArchiveNumber(wr[1]),ArchiveNumber(wr[2]),ArchiveNumber(wr[3]));
                        a.NoteShoeWrite(s.Frame.Step,local,owner==RightReturnHandoff.Owner.BeforeFirst,
                            new RightReturnHandoff.Write(owner,original,ArchiveNumber(wr[4])));
                    }
                    var receipt=r[14].Split('|');
                    Check.That(int.Parse(receipt[0])+int.Parse(receipt[1])==1 && receipt[2]=="0" && receipt[4]=="0" && receipt[5]=="0","unique attributed callback");
                    a.Callback(s.Frame,floor,false,receipt[0]=="1" ? "ENTER" : "STAY",ArchiveNumber(r[15]));
                }
            }
            var log=Finish(a).Split('\n');
            Check.That(windows.Length==8 && solves==86 && log.Any(l=>l.StartsWith(ReboundSummary+"8|0|7|0|7|5/releasedBeforeNext=0/")),"native ordinary denominator, unknown, in-band, missing H1, rebound and joined");
            foreach (var w in windows)
            {
                string key="|"+w[1]+"|";
                string window=log.Single(l=>l.StartsWith("RIGHT_FORMAL_LOAD_WINDOW_V041920/") && l.Split('/')[1].Split('=')[1].Split('|')[2]==w[1]);
                Check.That(window.Contains("/seen-closed-incomplete-nonzero-fullScheduled-joined="+w[7]+"|"+w[7]+"|0|") && window.Contains("/outcome="+w[12]+"/"),"native outcome "+key);
                Check.That(window.Contains("/rightFirstReadyPhysicalAttempt="+w[13]+"/rightBeforeFirstPhysicalAttempt="+w[14]),"independently recorded native writes "+key);
                if (w[1]=="2700") continue; // The sole starts above the band.
                string rebound=log.Single(l=>l.StartsWith("RIGHT_CALLBACK_REBOUND_WINDOW_V042300/entry="+w[1]+"/"));
                Check.That(rebound.Contains("/anyPhysicalShoeWrite="+(bool.Parse(w[13]) || bool.Parse(w[14]))+"/"),"do not label an assisted success as an unaided control");
                string[] joined=rebound.Split("/firstReady-firstJoined-joinedSteps-signedNs=")[1].Split('/')[0].Split('|');
                Check.That(joined[0]==w[8] && joined[1]==w[9] && joined[2]==w[10],"independent gate and signed-load timing "+key);
                if (joined[2]=="0") Check.That(joined[3]=="NA","no load credit "+key);
                else Check.Near(ArchiveNumber(joined[3]),ArchiveNumber(w[11]),.0001f,"window impulse "+key);
            }
        }

        private static void ReboundEdges()
        {
            string Run(string fault)
            {
                var a=new Audit(entryRebound:true);var first=Sample(32);var second=Sample(33);
                first.Min=.002f;first.Pred=-.003f;second.Min=.003f;
                if (fault=="unknown") first.Geometry="UNAVAILABLE";
                if (fault=="entry" || fault=="lateEntry" || fault=="foreign") first.Geometry="ENTRY";
                if (fault=="lateEntry") second.Geometry="ENTRY";
                if (fault=="foreign") first.Authorized++;
                if (fault=="readFault") first.GeometryReadFault=true;
                if (fault=="nan") first.Pred=float.NaN;
                if (fault=="outside") first.Min=.00201f;
                if (fault=="quiet") second.Min=.002f;
                if (fault=="clock") second.Frame.Continuity++;
                if (fault=="release") second=Sample(33,false);
                if (fault=="turn") first.Motion="TURN";
                a.Pre(first,Audit.Start.Ordinary);a.Callback(first.Frame,first.Authorized,false,"STAY",0f);
                if (fault!="stop") a.Pre(second);
                a.Seal();var b=new StringBuilder();a.Append(b);return b.ToString();
            }
            foreach (var fault in new[]{"unknown","readFault","nan"}) Check.That(Run(fault).Contains(ReboundSummary+"1|1|0|0|0|0"),fault);
            Check.That(Run("entry").Contains(ReboundSummary+"1|0|1|0|1|0"),"authorized origin geometry");
            Check.That(Run("lateEntry").Contains(ReboundSummary+"1|0|1|1|0|0"),"stale entry geometry cannot stand in for next solve");
            Check.That(Run("foreign").Contains(ReboundSummary+"0|0|0|0|0|0"),"mismatched floor cannot start an ordinary window");
            Check.That(Run("outside").Contains(ReboundSummary+"1|0|0|0|0|0"),"entry outside band");
            Check.That(Run("quiet").Contains(ReboundSummary+"1|0|1|0|0|0"),"upper band edge inclusive");
            foreach (var fault in new[]{"clock","stop"}) Check.That(Run(fault).Contains(ReboundSummary+"1|0|1|1|0|0"),fault);
            Check.That(Run("release").Contains(ReboundSummary+"1|0|1|0|0|0/releasedBeforeNext=1"),"confirmed release before H1 is distinct from a missing next read");
            Check.That(Run("turn").Contains(ReboundSummary+"0|0|0|0|0|0"),"turns stay outside steady cohort");
        }
    }
}
