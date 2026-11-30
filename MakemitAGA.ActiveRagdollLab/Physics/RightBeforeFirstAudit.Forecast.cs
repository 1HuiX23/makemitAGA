using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using H = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Rescue = MakemitAGA.ActiveRagdollLab.Physics.RightFirstReadyRescue;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightBeforeFirstAudit
    {
        private enum DropBand { None, Common, Additional }
        private struct BandTotals
        {
            internal int Scoped, Withheld, Written, OwnerMiss, Fault, Immediate, Joined, NoJoin, Unknown, OtherWrite;
        }
        private readonly BandTotals[] _bands=new BandTotals[3];

        private void CollectBand(in Window w,Actual outcome)
        {
            // Keep the historical first-choice bands distinct from the adjacent recheck cohort.
            if (w.Band==DropBand.None || w.Recheck.First!=0) return;
            ref var t=ref _bands[(int)w.Band];
            t.Scoped++;
            if (w.CapControl && w.EarlyAction==Rescue.Result.Observed) t.Withheld++;
            else if (w.EarlyAction==Rescue.Result.Applied) t.Written++;
            else
            {
                if (w.EarlyAction==Rescue.Result.OwnerUnavailable) t.OwnerMiss++;
                else if (!Rescue.Safe(w.EarlyAction)) t.Fault++;
                return;
            }
            if (outcome==Actual.FullJoined) t.Immediate++;
            // A's capped window may later use the shared native-first policy. Keep that
            // outcome separate even when its write came after the immediate readback.
            if ((w.CapControl && w.PhysicalAt!=0) || Rescue.WroteOrAttempted(w.Continuation.Action)) t.OtherWrite++;
            else if (w.Joined>0) t.Joined++;
            else if (w.UnknownSolves==0) t.NoJoin++;
            else t.Unknown++;
        }

        private enum ForecastCommand { NotVisited, InvalidFirst, MissingInput, CommandFault, CaptureFault, Native, PostFirst, Continuation }
        private enum Comparison { NoForecast, OpenFirst, Release, FirstCallbackUnknown, FirstImpulse,
            NoGateGeometry, DifferentStepLength, Compared }
        private struct SecondStepForecast
        {
            internal Row First, Second;
            internal ForecastCommand Command;
            internal H.Status Capture;
            internal Near.Status Evidence;
            internal Near.Trial PostCapCandidate;
            internal Rescue.BandScope PostScope;
            internal Rescue.Result PostAction;
            internal float OriginalY, UnchangedMin, UnchangedProjected, UnchangedGap;
            internal float Min, Projected, Gap, IssuedY;
            internal bool Available => Command is ForecastCommand.Native or ForecastCommand.PostFirst or ForecastCommand.Continuation;
        }
        private readonly int[] _comparisons=new int[(int)Comparison.Compared+1];
        private int _postCapCandidates, _noHandoff, _historyCut, _forecastMismatch;
        private BandTotals _postBand;
        private readonly int[,] _geometryPairs=new int[2,2];

        internal bool WantsForecast(in PhysicsStepContext step,int local) => Tracking &&
            _w.Forecast.First.Frame.Local==local && local>0 && _row.Frame.Local==local &&
            _row.Frame.Step.Matches(step) && _w.Forecast.Command==ForecastCommand.NotVisited;

        internal void CaptureForecast(in H.Input input,Rescue.Result post,Rescue rescue)
        {
            ref var f=ref _w.Forecast;
            f.Capture=input.State;
            if (!Near.HasFirst(_row) || !_row.LoadsKnown || _row.Loads!=Load.Collider)
            { f.Command=ForecastCommand.InvalidFirst; return; }
            f.UnchangedMin=input.FreeSole; f.UnchangedProjected=input.FreeProjected; f.UnchangedGap=input.FreeDelta.magnitude;
            if (rescue?.AbovePostCapAt(_row.Frame) is Rescue.SeedReceipt extra)
            {
                if (Fits(extra.Trial.Min,extra.Trial.Projected,extra.Trial.Gap)) f.PostCapCandidate=extra.Trial;
                f.PostScope=rescue.AdditionalScope; f.PostAction=post;
                f.OriginalY=input.Ankle.Issued.y;
            }
            if (!Rescue.Safe(post)) { f.Command=ForecastCommand.CommandFault; return; }
            f.Command=ForecastCommand.MissingInput;
            f.Evidence=Near.Evidence(_row,input);
            if (f.Evidence!=Near.Status.Hold) return;
            f.Evidence=Near.CommandEvidence(input);
            if (f.Evidence!=Near.Status.Hold) return;
            // At 1/2 the observed pose and velocity already contain any earlier shoe pulse.
            // All three predictions start at this actual PRE. They use the command left in the solver.
            if (post==Rescue.Result.Applied)
            {
                if (!(rescue?.AppliedAt(_row.Frame) is Rescue.SeedReceipt issued)) return;
                f.Min=issued.Trial.Min; f.Projected=issued.Trial.Projected; f.Gap=issued.Trial.Gap; f.IssuedY=issued.Trial.FootY;
            }
            else
            {
                f.Min=input.FreeSole; f.Projected=input.FreeProjected; f.Gap=input.FreeDelta.magnitude; f.IssuedY=input.Ankle.Issued.y;
            }
            if (float.IsFinite(f.Min) && float.IsFinite(f.Projected) && float.IsFinite(f.Gap) && f.Gap>=0f && float.IsFinite(f.IssuedY))
                f.Command=post==Rescue.Result.Applied ? ForecastCommand.PostFirst : ForecastCommand.Native;
        }

        internal void ForecastFault() => _w.Forecast.Command=ForecastCommand.CaptureFault;

        private void CloseForecastRow(in Row row)
        {
            ref var f=ref _w.Forecast;
            if (f.First.Frame.Local==0) return;
            if (row.Frame.Local==f.First.Frame.Local) f.First=row;
            else if (row.Frame.Local==f.First.Next && row.Frame.Follows(f.First.Frame)) f.Second=row;
        }

        private static Comparison CompareForecast(in Window w)
        {
            ref readonly var f=ref w.Forecast;
            if (!f.Available) return Comparison.NoForecast;
            if (f.First.Next!=f.First.Frame.Local+1) return Comparison.OpenFirst;
            if (!Readable(f.First)) return Comparison.FirstCallbackUnknown;
            if (f.First.Nonzero!=0) return Comparison.FirstImpulse;
            if (f.Second.Frame.Local==0) return ReleaseAfter(f.First,w) ? Comparison.Release : Comparison.OpenFirst;
            ref readonly var r=ref f.Second;
            if (r.Geometry!="GATE" || r.GeometryReadFault || !r.Formal || !r.Inside || !r.Identity || !r.FivePoints ||
                r.Authorized!=r.Frame.Floor || r.Gate==null || r.Base!="READY" || !r.Strong ||
                !r.Frame.FreshSequence || !float.IsFinite(r.Frame.Age) || r.Frame.Age<0f || r.Frame.Age>StanceLoadAdmission.MaxAgeSeconds ||
                !float.IsFinite(r.Min) || !float.IsFinite(r.Pred) || !float.IsFinite(r.Frame.Gap) || r.Frame.Gap<0f) return Comparison.NoGateGeometry;
            // The native projected clearance at the second PRE is expressed over its own dt.
            return r.Frame.Step.Dt==f.First.Frame.Step.Dt ? Comparison.Compared : Comparison.DifferentStepLength;
        }
        private static bool Fits(float min,float projected,float gap) => Near.InBand(min) && Near.InBand(projected) &&
            gap>=0f && gap<=StanceLoadAdmission.MaxAnchorMeters;

        private void CollectForecast(in Window w)
        {
            ref readonly var f=ref w.Forecast;
            if (f.First.Frame.Local==0) return;
            if (f.PostCapCandidate.State==Near.Status.Shift && !Rescue.WroteOrAttempted(f.PostAction)) _postCapCandidates++;
            if (f.PostScope!=Rescue.BandScope.Off) CollectPostBand(w);
            var result=CompareForecast(w);
            _comparisons[(int)result]++;
            if (result==Comparison.Compared)
                _geometryPairs[Fits(f.Min,f.Projected,f.Gap) ? 1 : 0,Fits(f.Second.Min,f.Second.Pred,f.Second.Frame.Gap) ? 1 : 0]++;
        }
        private static bool JoinedSecond(in Row row) =>
            Readable(row) && Near.NewlyAdmitted(row) && Near.ReadyGeometry(row) && row.Joined;

        private void CollectPostBand(in Window w)
        {
            ref readonly var f=ref w.Forecast;
            switch (f.PostScope)
            {
                case Rescue.BandScope.NoDirectHandoff: _noHandoff++; return;
                case Rescue.BandScope.PriorSolve: _historyCut++; return;
                case Rescue.BandScope.ForecastMismatch: _forecastMismatch++; return;
                case Rescue.BandScope.Qualified: break;
                default: return;
            }
            _postBand.Scoped++;
            switch (f.PostAction)
            {
                case Rescue.Result.Applied: _postBand.Written++; break;
                case Rescue.Result.Observed: _postBand.Withheld++; break;
                case Rescue.Result.OwnerUnavailable: _postBand.OwnerMiss++; return;
                default: _postBand.Fault++; return;
            }
            if (Readable(f.First) && JoinedSecond(f.Second)) _postBand.Immediate++;
            if (f.PostAction==Rescue.Result.Observed && w.PhysicalAt!=0) _postBand.OtherWrite++;
            else if (w.Joined>0) _postBand.Joined++;
            else if (w.UnknownSolves==0) _postBand.NoJoin++;
            else _postBand.Unknown++;
        }

        private static void TripleMm(StringBuilder b,float min,float projected,float gap) =>
            b.Append(Mm(min)).Append('|').Append(Mm(projected)).Append('|').Append(Mm(gap));
        private static void AppendForecast(StringBuilder b,in Window w)
        {
            ref readonly var f=ref w.Forecast;
            if (f.First.Frame.Local==0) return;
            var comparison=CompareForecast(w);
            b.Append("\nRIGHT_SHOE_H2_FORECAST_V041990/entry-first=").Append(w.Entry.Local).Append('|').Append(f.First.Frame.Local)
                .Append("/earlyPick-physicalAt=").Append(w.High.Pick).Append('|').Append(w.PhysicalAt)
                .Append("/band=").Append(w.Band).Append("/capture-evidence-command=").Append(f.Capture).Append('|').Append(f.Evidence).Append('|').Append(f.Command)
                .Append("/issuedY=").Append(f.Available ? N(f.IssuedY) : "NA").Append("/forecastH2-min-projected-gapMm=");
            if (f.Available) TripleMm(b,f.Min,f.Projected,f.Gap); else b.Append("NA");
            b.Append("/postFirstOver050-offset-min-projected-gapMm=");
            if (f.PostCapCandidate.State==Near.Status.Shift)
            {
                b.Append(Mm(f.PostCapCandidate.End.FootY)).Append('|');
                TripleMm(b,f.PostCapCandidate.Min,f.PostCapCandidate.Projected,f.PostCapCandidate.Gap);
            }
            else b.Append("NA");
            if (f.PostScope!=Rescue.BandScope.Off)
            {
                b.Append("/postScope-action=").Append(f.PostScope).Append('|').Append(f.PostAction)
                    .Append("/prior-close-solves-verified=").Append(w.PriorPrecontact).Append('|').Append(w.Scope.CloseLocal)
                    .Append('|').Append(w.Scope.Solves).Append('|').Append(w.Scope.Verified)
                    .Append("/original-candidateAy=").Append(N(f.OriginalY)).Append('|')
                    .Append(f.PostCapCandidate.State==Near.Status.Shift ? N(f.PostCapCandidate.FootY) : "NA")
                    .Append("/unmodifiedH2-min-projected-gapMm=");
                TripleMm(b,f.UnchangedMin,f.UnchangedProjected,f.UnchangedGap);
                b.Append("/window-firstJoined-count-signedNs-unknownSolves=").Append(w.FirstJoined)
                    .Append('|').Append(w.Joined).Append('|').Append(N(w.Signed)).Append('|').Append(w.UnknownSolves);
            }
            b.Append("/H1="); ActualStep(b,f.First);
            b.Append("/H2="); ActualStep(b,f.Second);
            b.Append("/comparison=").Append(comparison).Append("/actualMinusForecastMm=");
            if (comparison==Comparison.Compared) TripleMm(b,f.Second.Min-f.Min,f.Second.Pred-f.Projected,f.Second.Frame.Gap-f.Gap);
            else b.Append("NA");
            b.Append("/H2JoinedSignedNs=").Append(JoinedSecond(f.Second) ? N(f.Second.Impulse) : "NA")
                .Append("/end-local=").Append(w.End).Append('|').Append(w.EndLocal);
        }
        private void AppendBandAndForecastTotals(StringBuilder b)
        {
            for (int j=(int)DropBand.Common;j<_bands.Length;j++)
            {
                ref var t=ref _bands[j];
                b.Append("\nRIGHT_SHOE_BAND_V041990/capMm=").Append(CapMm).Append("/band=").Append((DropBand)j)
                    .Append("/scoped-withheld-written-ownerMiss-fault=").Append(t.Scoped).Append('|').Append(t.Withheld).Append('|')
                    .Append(t.Written).Append('|').Append(t.OwnerMiss).Append('|').Append(t.Fault)
                    .Append("/immediateJoined=").Append(t.Immediate).Append("/windowJoined-noJoin-unknown-postFirst=").Append(t.Joined)
                    .Append('|').Append(t.NoJoin).Append('|').Append(t.Unknown).Append('|').Append(t.OtherWrite);
            }
            b.Append("\nRIGHT_SHOE_H2_SUMMARY_V041990/capMm=").Append(CapMm).Append("/comparisons=");
            for (int j=0;j<_comparisons.Length;j++) b.Append((Comparison)j).Append('=').Append(_comparisons[j]).Append(',');
            b.Append("/forecastAndActualFit-inIn-inOut-outIn-outOut=").Append(_geometryPairs[1,1]).Append('|')
                .Append(_geometryPairs[1,0]).Append('|').Append(_geometryPairs[0,1]).Append('|').Append(_geometryPairs[0,0])
                .Append("/readOnlyPostFirst050To090=").Append(_postCapCandidates);
            b.Append("\nRIGHT_POST_FIRST_BAND_SUMMARY_V042160/noHandoff-priorSolve-forecastMismatch=").Append(_noHandoff)
                .Append('|').Append(_historyCut).Append('|').Append(_forecastMismatch)
                .Append("/qualified-withheld-written-ownerMiss-fault=").Append(_postBand.Scoped).Append('|').Append(_postBand.Withheld)
                .Append('|').Append(_postBand.Written).Append('|').Append(_postBand.OwnerMiss).Append('|').Append(_postBand.Fault)
                .Append("/secondJoined=").Append(_postBand.Immediate)
                .Append("/windowJoined-noJoin-unknown-laterWrite=").Append(_postBand.Joined).Append('|').Append(_postBand.NoJoin)
                .Append('|').Append(_postBand.Unknown).Append('|').Append(_postBand.OtherWrite);
        }
    }
}
