using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class FootStanceOnlyAuthorizedContactLifecycle
    {
        internal bool FinishIssuedCrossing(in PhysicsStepContext step, int local, float issued, bool inside,
            Collider ground, FootQualifiedContactShadow shadow, BoxCollider foot, Transform root,
            Model.FootAnkleFoundationReport report, FootStanceContactFrictionIsolation friction)
        {
            // Both arms validate the identical material pair before recording an eligible event.
            if (!Precontact.WantsIssuedCrossing(step,local) || shadow == null || shadow.Active || root == null || ground == null ||
                !Precontact.CrossingFloorMatches(ground.GetInstanceID()) || foot == null ||
                foot.enabled || UnloadedCollider || OrdinaryEnabledThisStep || RecoveryEnabledThisStep ||
                FirstMissThisStep || MissInProgress || CurrentDepthLatch != 0) return true;
            if (!ValidatePrecontactFriction(friction,ground,foot,report)) return false;
            if (Precontact.SelectCrossing(step,local,issued,inside) != RightFootPrecontact.CrossingMode.Apply) return true;
            if (!EnableSupport(ground.GetInstanceID(), ground, root, shadow, foot, report))
            {
                Precontact.CrossingDecision(local,false,false,false,false);
                return false;
            }
            if (!foot.enabled || !shadow.Active || shadow.AuthorizedCollider != ground || !shadow.RuntimeContractValid(foot))
            {
                Precontact.CrossingDecision(local,false,false,false,false);
                bool disabled = shadow.DisableColliderPreservePreparation(report,out string error);
                Invalidate(disabled ? "RIGHT_ZERO_CROSSING_NATIVE_READBACK" : "RIGHT_ZERO_CROSSING_RELEASE_FAILED:" + Clean(error), report);
                return false;
            }
            Precontact.Open(crossing:true);
            Precontact.CountSolve();
            PrecontactEventOrigin = local;
            AwaitingFormalCallback = report.PrecontactColliderActive = true;
            return true;
        }
    }
}
