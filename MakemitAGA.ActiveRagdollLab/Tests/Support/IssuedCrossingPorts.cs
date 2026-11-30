// Native test ports for the production contact lifecycle's issued-crossing commit.
// PhysX motion, callbacks and reaction impulses remain external to this fixture.
namespace UnityEngine
{
    internal class Collider
    {
        internal int InstanceId = 42;
        internal int GetInstanceID() => InstanceId;
    }
    internal sealed class BoxCollider : Collider { internal bool enabled; }
    internal sealed class Transform { }
}

namespace MakemitAGA.ActiveRagdollLab.Model
{
    internal sealed partial class FootAnkleFoundationReport { internal bool PrecontactColliderActive; }
}

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    using MakemitAGA.ActiveRagdollLab.Model;
    using UnityEngine;

    internal sealed class FootQualifiedContactShadow
    {
        internal bool Active, EnableReturns = true, Readback = true, DisableReturns = true;
        internal int Enables, Disables;
        internal BoxCollider Shoe;
        internal Collider AuthorizedCollider;
        internal bool RuntimeContractValid(BoxCollider shoe) => Readback && Active && shoe == Shoe && shoe.enabled;
        internal bool DisableColliderPreservePreparation(FootAnkleFoundationReport report, out string error)
        {
            Disables++;
            error = DisableReturns ? null : "native";
            if (DisableReturns) { Active = false; Shoe.enabled = false; }
            return DisableReturns;
        }
    }
    internal sealed class FootStanceContactFrictionIsolation { internal bool Compatible = true; }

    internal sealed partial class FootStanceOnlyAuthorizedContactLifecycle
    {
        internal readonly RightFootPrecontact Precontact;
        internal bool OtherPreview, OrdinaryEnabledThisStep, RecoveryEnabledThisStep, FirstMissThisStep, MissInProgress;
        internal bool UnloadedCollider => OtherPreview || Precontact.Physical;
        internal int CurrentDepthLatch, PrecontactEventOrigin;
        internal bool AwaitingFormalCallback;
        internal string InvalidReason;
        internal FootStanceOnlyAuthorizedContactLifecycle(RightFootPrecontact precontact) { Precontact = precontact; }
        private bool ValidatePrecontactFriction(FootStanceContactFrictionIsolation friction, Collider ground, BoxCollider foot,
            FootAnkleFoundationReport report) => friction.Compatible;
        private bool EnableSupport(int id, Collider floor, Transform root, FootQualifiedContactShadow shadow,
            BoxCollider shoe, FootAnkleFoundationReport report)
        {
            shadow.Enables++;
            if (!shadow.EnableReturns) return false;
            shadow.AuthorizedCollider = floor; shadow.Shoe = shoe;
            shadow.Active = shoe.enabled = true;
            return true;
        }
        private void Invalidate(string reason, FootAnkleFoundationReport report) => InvalidReason = reason;
        private static string Clean(string text) => text;
    }
}
