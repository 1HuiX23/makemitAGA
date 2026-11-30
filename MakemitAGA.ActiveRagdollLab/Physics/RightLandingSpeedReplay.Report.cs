using System.Text;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightLandingSpeedReplay
    {
        private static StringBuilder V(StringBuilder b,Vector3 v) =>
            b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
        private static StringBuilder Q(StringBuilder b,Quaternion q) =>
            b.Append(N(q.x)).Append(',').Append(N(q.y)).Append(',').Append(N(q.z)).Append(',').Append(N(q.w));

        // A value snapshot, emitted once per retained native solve and only at STOP.
        private static void AppendInput(StringBuilder b,in Row r,bool shin=false)
        {
            ref readonly var p=ref r.P; ref readonly var box=ref p.Box;
            b.Append(shin ? "\nRIGHT_SHIN_LANDING_SHOE_V042390/epoch-shared-local-source=" : "\nRIGHT_LANDING_SPEED_INPUT_V042380/epoch-shared-local-source=").Append(p.Step.Epoch).Append('|').Append(p.Step.Sequence)
                .Append('|').Append(p.Local).Append('|').Append(p.Source.Sequence).Append("/root-shoe-shin-floor=").Append(p.Root).Append('|')
                .Append(p.Body).Append('|').Append(p.Input.Lower).Append('|').Append(p.Floor)
                .Append("/dt-sourceTime-sourceDt-age=").Append(N(p.Step.Dt)).Append('|').Append(N(p.Source.Time)).Append('|').Append(N(p.Source.Dt)).Append('|').Append(N(p.Age))
                .Append("/owner-phase-strong-quiet-latch-miss=").Append(p.Owner).Append('|').Append(p.Phase).Append('|').Append(p.Strong).Append('|')
                .Append(r.Quiet).Append('|').Append(p.Latch).Append('|').Append(r.Pending).Append("/entry-held-legacy-confirmed-five-qualified=")
                .Append(p.HasEntry).Append('|').Append(p.HeldIdentity).Append('|').Append(p.LegacyReady).Append('|').Append(p.Confirmed).Append('|')
                .Append(p.Five).Append('|').Append(p.Qualified).Append("/trail-start-ready-depth=").Append(r.Trail.StrongStart).Append('|')
                .Append(r.Trail.ReadySamples).Append('|').Append(r.Trail.DepthLatch).Append("/seedGate=").Append(r.SeedGate??"Eligible")
                .Append("/free-issued-prepared=").Append(r.Free).Append('|').Append(r.Issued).Append('|').Append(r.Prepared)
                .Append("/shoe-shin-ankleM="); V(b,box.FootAnkle).Append('|'); V(b,box.LowerAnkle);
            b.Append("/boxCenter-half-floorCenter-half-up="); V(b,box.Center).Append('|');V(b,box.Half).Append('|');V(b,box.FloorCenter).Append('|');V(b,box.FloorHalf).Append('|');V(b,p.Input.Up);
            b.Append("/shoeR-minMm=");Q(b,box.FootR).Append('|').Append(Mm(box.Box));
            p.Identity.Append(b,p.Floor);
            b.Append("/upper-parent-kneeDeltaM-hipGapM=");
            if (p.Input.Joints) { b.Append(p.Input.Upper).Append('|').Append(p.Input.Parent).Append('|');V(b,p.Input.KneeDelta).Append('|').Append(N(p.Input.HipGap)); }
            else b.Append("NA");
            if (!r.Issued) return;
            b.Append("/com-v-w=");V(b,r.Com).Append('|');V(b,r.V).Append('|');V(b,r.W);
            b.Append("/issuedCom-foot-r-boxMm=");V(b,r.Native.Com).Append('|');V(b,r.Native.Foot).Append('|');Q(b,r.Native.R).Append('|').Append(Mm(r.Native.Box));
            b.Append("/causalForecastAnkleMinusShinM=");if (r.HasTrend) V(b,r.ForecastGap);else b.Append("NA");
            var law=r.Law;var tether=law.Tether;
            b.Append("/lawLocal-rawA-appliedA=").Append(tether.IssuedLocal).Append('|');V(b,tether.Raw).Append('|');V(b,law.Applied);
            b.Append("/kp-kd-base-selected-baselineY-hardGap-drag=").Append(N(tether.Kp)).Append('|').Append(N(tether.Kd))
                .Append('|').Append(N(tether.BaseCap)).Append('|').Append(N(tether.SelectedCap)).Append('|').Append(N(tether.BaselineAppliedY))
                .Append('|').Append(N(tether.HardGap)).Append('|').Append(N(law.Drag));
        }
    }
}
