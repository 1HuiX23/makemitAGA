using System.Text;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        // Clocks, owner, ground schedule and bodies were joined by Settle. Keep only the
        // completed interval; an attempted brake does not certify either native write.
        private readonly struct TravelRow
        {
            private readonly int _shared,_endShared,_source,_endSource;
            private readonly float _dt;
            private readonly Rise.Solve _solve;

            internal TravelRow(in Interval i)
            {
                _shared=i.Pre.Frame.Step.Sequence; _endShared=i.End.Step.Sequence;
                _source=i.Pre.Frame.Source.Sequence; _endSource=i.End.Source.Sequence;
                _dt=i.Pre.Frame.Step.Dt; _solve=i.Solve;
            }

            internal bool FollowsCommand(int pre) => _solve.From==pre+1 && _solve.To==pre+2 && _endShared==_shared+1;

            internal void Append(StringBuilder b,int origin,string role,string closure)
            {
                var s=_solve;
                if (s.From<=0 || s.To!=s.From+1 || _endShared!=_shared+1) return;
                b.Append("\nLEFT_LOADED_TRAVEL_V042190/origin-role-pre-end=").Append(origin).Append('|').Append(role)
                    .Append('|').Append(s.From).Append('|').Append(s.To)
                    .Append("/closure=").Append(closure).Append("/sharedPre-end-sourcePre-end=").Append(_shared).Append('|')
                    .Append(_endShared).Append('|').Append(_source).Append('|').Append(_endSource)
                    .Append("/dtMs=").Append(Mm(_dt)).Append("/anklePre-endMm=").Append(Mm(s.Before.magnitude)).Append('|').Append(Mm(s.After.magnitude))
                    .Append("/gapYChange-relativeCom-relativeLeverMm=").Append(Mm(s.After.y-s.Before.y)).Append('|').Append(Mm(s.ComY)).Append('|').Append(Mm(s.LeverY))
                    .Append("/lowerPoint-shoePointMm=").Append(Mm(s.LowerY)).Append('|').Append(Mm(s.FootY))
                    .Append("/lowerCom-lowerLever-shoeCom-shoeLeverMm=");
                if (s.Travel.Closes(s))
                    b.Append(Mm(s.Travel.LowerCom)).Append('|').Append(Mm(s.Travel.LowerLever)).Append('|')
                        .Append(Mm(s.Travel.FootCom)).Append('|').Append(Mm(s.Travel.FootLever));
                else b.Append("NA|NA|NA|NA");
                b.Append("/groundY_Ns=").Append(s.ReadImpulse ? N(s.GroundY) : "NA");
            }
        }

        private static void AppendBrakeTravel(StringBuilder b,in PhysicalEvent e)
        {
            if (e.Issue!=Brake.Issue.Applied) return;
            string closure=e.End??"Open";
            int origin=e.Origin.Local, lastApplied=origin;
            bool issuedClean=true;
            e.BrakeEnd.Append(b,origin,"Brake",closure);
            for (int h=1;h<=3;h++)
            {
                ref readonly var slot=ref (h==1 ? ref e.FirstLimit : ref (h==2 ? ref e.SecondLimit : ref e.ThirdLimit));
                if (Brake.Failed(slot.Issue)) issuedClean=false;
                if (slot.Issue!=Brake.Issue.Applied || slot.Local!=origin+h) continue;
                slot.Travel.Append(b,origin,h==1 ? "Limit1" : h==2 ? "Limit2" : "Carry",closure);
                lastApplied=slot.Local;
            }
            bool covered=issuedClean && e.LastAmended==lastApplied && e.FirstOrdinary.FollowsCommand(lastApplied);
            if (covered) e.FirstOrdinary.Append(b,origin,"FirstOrdinary",closure);
            b.Append("\nLEFT_LOADED_TRAVEL_COVERAGE_V042190/origin-lastApplied-firstOrdinaryEnd=").Append(origin)
                .Append('|').Append(lastApplied).Append('|').Append(covered ? (lastApplied+2).ToString() : "NA")
                .Append("/closure=").Append(closure);
        }
    }
}
