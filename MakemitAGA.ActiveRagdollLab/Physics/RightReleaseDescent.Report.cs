using System;
using System.Collections.Generic;
using System.Text;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseDescent
    {
        private const int PrefixRows=31;
        private readonly List<Row> _detail=new List<Row>(PrefixRows+12);
        private int _observed;
        private void SavePrevious()
        {
            // Wait one PRE before saving a row so it can be marked as the predecessor
            // of an actual crossing or of the first empty height budget.
            if (_observed>0 && (_observed<=PrefixRows || _last.Marks!=Mark.None)) _detail.Add(_last);
            _observed++;
        }

        private static string Mm(float meters) => RightFormalLoadAudit.Number(meters*1000d);
        private int Count(PairScore s) => _scores[(int)s];
        internal void Append(StringBuilder b,int origin,string end,string priorLoad,string nextLoad)
        {
            int scoredWarnings=Count(PairScore.Confirmed)+Count(PairScore.BufferOnly)+Count(PairScore.WarningNoCross);
            b.Append("\nRIGHT_RELEASE_DESCENT_WINDOW_V042200/origin=").Append(origin)
                .Append("/formalEnd=").Append(end).Append("/freeEnd-local=").Append(_freeEnd==FreeEnd.Open ? end : _freeEnd.ToString())
                .Append('|').Append(_freeEnd==FreeEnd.Open ? _last.At.Local : _freeEndLocal)
                .Append("/observed-paired-omitted=").Append(_observed).Append('|').Append(_paired).Append('|')
                .Append(Math.Max(0,_observed-_detail.Count-1))
                .Append("/warn-confirmed-bufferOnly-noCross-censored=").Append(_warnings).Append('|').Append(Count(PairScore.Confirmed))
                .Append('|').Append(Count(PairScore.BufferOnly)).Append('|').Append(Count(PairScore.WarningNoCross)).Append('|').Append(_warnings-scoredWarnings)
                .Append("/holdCross-holdClear-unknownCross-unqualifiedCross=").Append(Count(PairScore.MissedCross)).Append('|')
                .Append(Count(PairScore.Held)).Append('|').Append(Count(PairScore.UnknownCross)).Append('|').Append(Count(PairScore.UnqualifiedCross))
                .Append("/pose-nativeBox-deltaClosureFaults=").Append(_poseFaults).Append('|').Append(_nativeBoxFaults).Append('|').Append(_closureFaults)
                .Append("/priorFormal=").Append(priorLoad).Append("/nextNativeFormal=").Append(nextLoad).Append("/authority=READ_ONLY");
            foreach (var r in _detail) AppendRow(b,origin,r);
            if (_observed>0) AppendRow(b,origin,_last);
        }

        private static void AppendRow(StringBuilder b,int origin,in Row r)
        {
            var p=r.At;
            b.Append("\nRIGHT_RELEASE_DESCENT_STEP_V042200/origin-local-shared-source=").Append(origin).Append('|').Append(p.Local)
                .Append('|').Append(p.Shared).Append('|').Append(p.Source).Append("/marks=").Append(r.Marks)
                .Append("/epoch-root-foot-lower-floor=").Append(p.Epoch).Append('|').Append(p.Root).Append('|')
                .Append(p.FootBody).Append('|').Append(p.Shoe.LowerBody).Append('|').Append(p.Floor)
                .Append("/dt-sourceDt-ageMs-fresh-held=").Append(Mm(p.Dt)).Append('|').Append(Mm(p.SourceDt)).Append('|')
                .Append(Mm(p.Age)).Append('|').Append(p.Fresh).Append('|').Append(p.Held)
                .Append("/phase-strong-near-full-qualified-inside=").Append(p.Gait).Append('|').Append(p.Strong).Append('|')
                .Append(p.Near).Append('|').Append(p.Full).Append('|').Append(p.Qualified).Append('|').Append(p.Inside)
                .Append("/formal-pre=").Append(p.Formal).Append('|').Append(p.Precontact)
                .Append("/ref=").Append(p.Reference).Append("/goal-native-box-predMm=").Append(Mm(p.Goal)).Append('|')
                .Append(Mm(p.Actual)).Append('|').Append(Mm(p.Box)).Append('|').Append(Mm(p.Pred))
                .Append("/forecast=").Append(r.FreeNext ? p.Forecast : Forecast.Closed)
                .Append("/gapX-Y-Zmm=").Append(Mm(p.Gap.x)).Append('|').Append(Mm(p.Gap.y)).Append('|').Append(Mm(p.Gap.z))
                .Append("/fit=").Append(p.Room.Status).Append("/need-lower-upper-shortfallMm=").Append(Mm(p.Room.Need)).Append('|')
                .Append(Mm(p.Room.Lower)).Append('|').Append(Mm(p.Room.Upper)).Append('|').Append(Mm(p.Room.Shortfall))
                .Append("/lowerAbovePlane-leverMm=").Append(Mm(p.LowerY-p.Plane)).Append('|')
                .Append(Mm(p.Shoe.Known ? p.Shoe.LowestLeverY : float.NaN));
            if (p.Identity.Observed && !p.Qualified) p.Identity.Append(b,p.Floor);
            if (!r.Paired) { b.Append("/pair=None"); return; }
            b.Append("/pair=").Append(r.Score)
                .Append("/fromLocal-source-dtMs-forecast-predMm=").Append(r.From).Append('|').Append(r.FromSource).Append('|')
                .Append(Mm(r.FromDt)).Append('|').Append(r.FromForecast).Append('|').Append(Mm(r.FromPred))
                .Append("/deltaBox-lower-gapY-lever-plane-closureMm=").Append(Mm(r.DBox)).Append('|').Append(Mm(r.DLower)).Append('|')
                .Append(Mm(r.DGap)).Append('|').Append(Mm(r.DLever)).Append('|').Append(Mm(r.DPlane)).Append('|').Append(Mm(r.Closure))
                .Append("/deltaLowerCom-comToAnchorMm=").Append(Mm(r.DCom)).Append('|').Append(Mm(r.DLower-r.DCom));
        }
    }
}
