using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Physics;
using Audit = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit;
using Budget = MakemitAGA.ActiveRagdollLab.Physics.RightReturnBudget;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;

namespace ARL.Contracts
{
    internal static partial class RightReturnContracts
    {
        private static Audit.Step ArchiveRow(string[] p)
        {
            var f=LeftReleaseContactContracts.Sample(I(p[2]),I(p[3]),I(p[4]),dt:F(p[5])*.001f);
            f.Age=F(p[6])*.001f;
            float y=F(p[9])*.001f, xz=F(p[10])*.001f;
            f.Gap=MathF.Sqrt(y*y+xz*xz);
            var r=RightNearGroundContracts.Row(f);
            r.Min=F(p[7])*.001f; r.Pred=F(p[8])*.001f; r.GapY=y; r.GapXZ=xz;
            r.Base=p[11]; r.Gate=p[12]; r.Ready=I(p[13]); r.Loads=(Load)I(p[14]); r.Eligible=r.Gate=="ADMITTED";
            r.Next=I(p[17]); r.Enter=I(p[18]); r.Stay=I(p[19]); r.Exit=I(p[20]); r.Unread=I(p[21]);
            r.Rejected=I(p[22]); r.Nonzero=I(p[23]); r.Impulse=double.Parse(p[24],CultureInfo.InvariantCulture);
            r.ShoeWriteAttempt=bool.Parse(p[25]);
            return r;
        }

        private static void ArchivedProjection()
        {
            using var reader=new StreamReader(typeof(RightReturnContracts).Assembly.GetManifestResourceStream("ARL.Contracts.ProjectedReturn212"));
            var data=reader.ReadToEnd().Split('\n',StringSplitOptions.RemoveEmptyEntries).Where(l=>l[0]!='#').Select(l=>l.Split('\t')).ToArray();
            int windows=0, originalSeeds=0, projectedSeeds=0, verifiedPairs=0;
            foreach (var w in data.Where(p=>p[0]=="W"))
            {
                windows++;
                int entry=I(w[1]);
                var original=new Budget.Lane(); var projected=new Budget.Lane(); var recheck=new Budget.Lane();
                var poses=data.Where(p=>p[0]=="P" && p[1]==w[1]).ToDictionary(p=>I(p[2]),ArchiveRow);
                foreach (var p in data.Where(p=>p[0]=="P" && p[1]==w[1]))
                {
                    var r=poses[I(p[2])];
                    // The compact logs retain the forecasts, not every vector needed to issue a fresh command.
                    // Exercise the production seed decision and stop at its first request for a command.
                    var receipt=new Height.Input { Local=r.Frame.Local, Foot=r.Frame.Body, Step=r.Frame.Step, Source=r.Frame.Source,
                        State=Height.Status.Captured, FreeSole=F(p[15])*.001f, FreeProjected=F(p[16])*.001f };
                    original.Visit(r,float.IsFinite(receipt.FreeSole),receipt);
                    projected.Visit(r,float.IsFinite(receipt.FreeSole),receipt,Budget.Policy.Projected);
                    recheck.Visit(r,float.IsFinite(receipt.FreeSole),receipt,Budget.Policy.Recheck);
                }
                Check.That(original.Seed==I(w[3]) && projected.Seed==(entry==6007 ? 0 : original.Seed),"archived seed "+entry);
                Check.That(recheck.Seed==projected.Seed && recheck.SeedFromVeto==0,"214 preserves the older comparison "+entry);
                if (original.Seed>0) originalSeeds++;
                if (projected.Seed>0) projectedSeeds++;
                if (entry==6007)
                {
                    Check.That(projected.Reason==Budget.End.NativeAdmission && projected.Last==6011 && projected.Vetoes==1 &&
                        projected.FirstVeto==6009 && !projected.Altered && projected.Commands==0,"6007 remains native through first readiness");
                    Check.Near(projected.VetoFree*1000,3.403745f,.00001f,"6009 free sole");
                    Check.Near(projected.VetoProjected*1000,2.369824f,.00001f,"6009 forecast from the same PRE");
                    Check.That(recheck.Reviews==1 && !recheck.Altered && recheck.Last==6011 && recheck.Reason==Budget.End.NativeAdmission,
                        "the sole recheck at 6010 leaves the native 6007 load intact");
                    Check.That(I(w[8])==6012 && I(w[9])==4 && poses[6012].Joined,"6007 native full control");
                    Check.Near(F(w[10]),23.5940275f,.00001f,"6007 native signed sum");
                }
                if (entry==4323)
                {
                    Check.That(projected.Reason==Budget.End.NativeNonzero && projected.NonzeroLocal==4323 && projected.Last==4324 &&
                        !projected.Altered && I(w[8])==4325 && I(w[9])==11 && poses[4325].Joined,"4323 contact predates full load");
                    Check.Near((float)projected.NonzeroImpulse,.0258792564f,1e-9f,"first nonzero comes from 4323");
                    Check.Near(F(w[10]),66.1246514f,.00001f,"4323 native signed sum");
                }
                // Reconstruct the archived readbacks from actual PRE geometry and the recorded
                // conditional offsets. This does not reconstruct missing budgets or solver impulses.
                var shifts=data.Where(p=>p[0]=="T" && p[1]==w[1]).ToDictionary(p=>I(p[2]));
                int previousVerified=0;
                foreach (var e in data.Where(p=>p[0]=="E" && p[1]==w[1]))
                {
                    int local=I(e[2]);
                    var pose=poses[local]; var shift=shifts[local-1];
                    float foot=F(shift[4]), shin=F(shift[3]), prior=shifts.TryGetValue(local-2,out var old) ? F(old[4]) : 0f;
                    float min=pose.Min*1000+foot, pred=pose.Pred*1000+foot+(foot-prior)*pose.Frame.Step.Dt/poses[local-1].Frame.Step.Dt;
                    float dy=pose.GapY*1000+foot-shin, xz=pose.GapXZ*1000;
                    float gap=MathF.Sqrt(dy*dy+xz*xz);
                    Check.Near(min,F(e[4]),.00003f,"archived sole "+local);
                    Check.Near(pred,F(e[5]),.00003f,"archived velocity projection "+local);
                    Check.Near(gap,F(e[6]),.00003f,"archived ankle distance "+local);
                    bool verified=Near.InBand(min*.001f) && Near.InBand(pred*.001f) && gap<=1000*StanceLoadAdmission.MaxAnchorMeters;
                    Check.That(verified==(e[3]=="VerifiedGeometry"),"eligibility on archived geometry "+local);
                    if (verified && previousVerified==local-1)
                    {
                        Check.That(I(w[5])==local-1 && I(w[6])==local,"same two archived PREs");
                        if (projected.Seed==original.Seed) verifiedPairs++;
                    }
                    previousVerified=verified ? local : 0;
                }
                if (entry==6170) Check.That(I(w[9])==0 && poses.Count==9 && poses.Values.All(r=>r.HasReading &&
                    r.Nonzero==0 && !r.ShoeWriteAttempt) && projected.Seed==6172 && I(w[5])==6174 && I(w[6])==6175,
                    "6170 retained pair has zero native load and no right shoe write");
            }
            Check.That(windows==6 && originalSeeds==5 && projectedSeeds==4 && verifiedPairs==1,"five original seed cases plus a known contact control");
        }

        private static void ProjectionBounds()
        {
            foreach (float forecast in new[]{float.NaN,float.PositiveInfinity,float.NegativeInfinity,MathF.BitDecrement(Budget.StartAbove),
                Budget.StartAbove,MathF.BitIncrement(Budget.StartAbove)})
            {
                var lane=Prefix(2); var r=Row(2); var i=Input(r,2);
                // The measured PRE projection has the opposite sign of the threshold decision.
                r.Pred=Budget.AboveStart(forecast) ? -.001f : .009f;
                i.FreeProjected=forecast; lane.Visit(r,true,i,Budget.Policy.Projected);
                if (!float.IsFinite(forecast))
                    Check.That(lane.Reason==Budget.End.MissingReceipt && lane.Vetoes==0 && lane.Seed==0,"unavailable forecast is not a veto");
                else if (forecast<=Budget.StartAbove)
                {
                    Check.That(lane.Reason==Budget.End.Open && lane.FirstVeto==62 && lane.Commands==0,"inclusive veto at the boundary");
                    var later=Row(3); lane.Visit(later,true,Input(later,3),Budget.Policy.Projected);
                    Check.That(lane.Seed==63 && lane.Commands==1 && lane.FirstVeto==62,"a veto excludes only one PRE");
                }
                else Check.That(lane.Seed==62 && lane.Altered && lane.Vetoes==0,"just above threshold permits bounded preparation");
            }
            var native=Prefix(2); var seed=Row(2); var law=Input(seed,2); law.FreeSole=Budget.StartAbove;
            law.FreeProjected=.02f; native.Visit(seed,true,law,Budget.Policy.Projected);
            Check.That(native.Seed==0 && native.Vetoes==0 && native.Reason==Budget.End.Open,"both entry bounds are strict");
            native=Prefix(2); law=Input(seed,2); law.Local--; native.Visit(seed,true,law,Budget.Policy.Projected);
            Check.That(native.Reason==Budget.End.MissingReceipt && native.Seed==0 && native.Vetoes==0,"foreign forecast never vetoes or seeds");
            native=Prefix(2); seed=RightNearGroundContracts.Ready(seed); seed.LoadsKnown=false;
            native.Visit(seed,true,law,Budget.Policy.Projected);
            Check.That(native.Reason==Budget.End.Evidence,"a missing scheduling receipt cannot prove native admission");
        }

        private static void ReturnReceipts()
        {
            foreach (bool altered in new[]{false,true})
            foreach (bool release in new[]{false,true})
            foreach (string kind in new[]{"known","cancelled","mixed","rejected","exit","absent","nonfinite","write","clock"})
            {
                var lane=Prefix(2);
                var r=Row(2); var i=Input(r,2);
                i.FreeProjected=altered ? i.FreeProjected : Budget.StartAbove;
                r.Nonzero=kind=="cancelled" ? 2 : 1; r.Stay=r.Nonzero;
                r.Impulse=kind=="cancelled" ? 0d : -.025d;
                if (kind=="mixed") { r.Stay++; r.Unread++; }
                if (kind=="rejected") r.Rejected++;
                if (kind=="exit") r.Exit++;
                if (kind=="absent") { r.Stay=r.Nonzero=0; r.Impulse=0; }
                if (kind=="nonfinite") r.Impulse=double.NaN;
                if (kind=="write") r.ShoeWriteAttempt=true;
                if (kind=="clock") r.Next=0;
                lane.Visit(r,true,i,Budget.Policy.Projected);
                Check.That(lane.Reason==Budget.End.Open && lane.Altered==altered && lane.NonzeroLocal==0,"a PRE cannot see its upcoming receipt");
                if (release) lane.Close(kind!="clock");
                else { var next=Row(3); lane.Visit(next,true,Input(next,3),Budget.Policy.Projected); }
                var wanted=kind switch { "known" or "cancelled"=>Budget.End.NativeNonzero, "write"=>Budget.End.NativeIntervention,
                    "clock"=>release ? Budget.End.Censored : Budget.End.Clock, _=>Budget.End.ContactUnknown };
                Check.That(lane.Reason==wanted && lane.Second==0 && lane.Altered==altered,"closed solve classification "+kind);
                if (wanted==Budget.End.NativeNonzero) Check.That(lane.NonzeroLocal==62 && lane.NonzeroImpulse==r.Impulse,"signed receipt belongs to the preceding solve");
            }
            var open=new Budget.Lane(); var entry=Row(0); entry.Nonzero=1; entry.Impulse=.025;
            open.Visit(entry,true,Input(entry,0),Budget.Policy.Projected); open.Close(false);
            Check.That(open.Reason==Budget.End.Censored && open.NonzeroLocal==0,"a stop before the release cannot close contact evidence");
        }

        private static void ProjectedReport()
        {
            foreach (string path in new[]{"shared","deferred","protected","known","ambiguous","afterAltered"})
            {
                var audit=new Audit(withNearGround:true,landingPhase:true);
                var left=Row(0).Frame; left.Body=-41;
                audit.NoteLeftRelease(50,left); audit.NoteLeftRelease(51,left);
                audit.NoteRightOpportunity(Row(0).Frame,false);
                for (int n=0;n<6;n++)
                {
                    var r=Row(n); r.Stay=r.Next=0;
                    if (path=="protected" && n==3) r=RightNearGroundContracts.Ready(r);
                    if (n==4 && (path=="known" || path=="ambiguous" || path=="protected" || path=="afterAltered"))
                        r=RightNearGroundContracts.Full(r);
                    audit.Pre(r,n==0 ? Audit.Start.Ordinary : Audit.Start.None);
                    var i=Input(r,n);
                    if (n==2 && (path=="deferred" || path=="protected"))
                    {
                        i.FreeProjected=Budget.StartAbove;
                        if (path=="deferred") i.Ankle.Cap=0; // The original lane has already ended when the deferred lane later starts.
                    }
                    audit.AttachNearGround(r.Frame.Step,r.Frame.Local,i,default);
                    bool early=n==0 && (path=="known" || path=="ambiguous") || n==2 && path=="afterAltered";
                    audit.Callback(r.Frame,r.Frame.Floor,false,"STAY",early ? .025f : r.Full ? 5f : 0f);
                    if (path=="ambiguous" && n==0) audit.Callback(r.Frame,r.Frame.Floor,false,"STAY",float.NaN);
                }
                var end=RightNearGroundContracts.Row(LeftReleaseContactContracts.Next(Row(5).Frame));
                end.Formal=false; end.Authorized=0; end.Life="RELEASE_ON_STRONG_STANCE_EXIT"; audit.Pre(end); audit.Seal();
                var buffer=new StringBuilder(); audit.Append(buffer);
                var lines=buffer.ToString().Split('\n');
                var summary=lines.Single(s=>s.StartsWith("RIGHT_RETURN_PROJECTED_SUMMARY_V042130/"));
                var results=lines.Where(s=>s.StartsWith("RIGHT_RETURN_PROJECTED_WINDOW_V042130/")).ToArray();
                var specific=lines.Where(s=>s.StartsWith("RIGHT_RETURN_PROJECTED_STEP_V042130/")).ToArray();
                Check.That(results.Length==2 && summary.Contains("leftTargets-ordinaryLinks-uniqueWindows=2|2|1/"),"two links share one native window");
                Check.That(results.All(s=>s.Contains("/noLoadCredit=True")) && summary.Contains("/authority=READ_ONLY"),"no geometric outcome feeds back");
                if (path=="shared") Check.That(specific.Length==0 && results.All(s=>s.Contains("/sharedWith210=True/")) &&
                    summary.Contains("seeded-altered-pairs-cleanZeroPairs=1|1|1|1"),"both policies share the same zero-contact pair");
                if (path=="deferred") Check.That(specific.Any(s=>s.Contains("entry-local-shared-source=60|63|")) &&
                    results.All(s=>s.Contains("seed-last-solves-first-second=63|")) && summary.Contains("projectionVeto-windows-steps=1|1/"),
                    "diverging replay continues after an original budget rejection");
                if (path=="protected") Check.That(results.All(s=>s.Contains("/outcome=NativeAdmission/seed-last-solves-first-second=0|63|0|")) &&
                    summary.Contains("nativePositive-altered-unresolved=1|0|0/nativePositiveUntouched=1"),"veto leaves eventual full load untouched");
                if (path=="known") Check.That(results.All(s=>s.Contains("/outcome=NativeNonzero/") && s.Contains("/nonzeroPre-signedNs=60|")) &&
                    summary.Contains("nativePositiveUntouched=1/nativeNonzero-beforeAltered-afterAltered=1|0"),"known early callback with later native load");
                if (path=="ambiguous") Check.That(results.All(s=>s.Contains("/outcome=ContactUnknown/")) &&
                    summary.Contains("nativePositive-altered-unresolved=1|0|1/nativePositiveUntouched=0"),"mixed callback leaves positive control unresolved");
                if (path=="afterAltered") Check.That(results.All(s=>s.Contains("/nonzeroPre-signedNs=62|")) &&
                    summary.Contains("nativePositive-altered-unresolved=1|1|0/nativePositiveUntouched=0/nativeNonzero-beforeAltered-afterAltered=0|1"),
                    "a nonzero after an altered command never protects a positive control");
            }
        }
    }
}
