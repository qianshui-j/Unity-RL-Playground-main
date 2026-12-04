using System;
using System.Reflection;
using NUnit.Framework;
using UnityEngine;

public class CompoundTargetContactTests
{
    [TestCase(false)]
    [TestCase(true)]
    public void SeparatingLidDoesNotEraseBodyContactAndLastPairExitClearsIt(bool exitFirst)
    {
        Type type = Type.GetType("ElderCareTargetItem, Assembly-CSharp", true);
        GameObject target = new GameObject("compound contact target");
        GameObject jaw = new GameObject("jaw");
        target.SetActive(false);
        try
        {
            Component item = target.AddComponent(type);
            Collider collider = jaw.AddComponent<BoxCollider>();
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            void Sample(double step, bool touching, bool supported) =>
                type.GetMethod("RecordContactSample", flags).Invoke(item, new object[] { collider, step, touching, supported });
            void Exit(double step) => type.GetMethod("RecordContactExit", flags).Invoke(item, new object[] { collider, step });
            bool Has(string method) => (bool)type.GetMethod(method).Invoke(item, new object[] { collider });
            Sample(1d, true, true);
            if (exitFirst) Exit(2d);
            Sample(2d, true, true); // body still touches
            Sample(2d, false, false); // lid has only speculative contacts
            if (!exitFirst) Exit(2d);
            Assert.IsTrue(Has("HasPhysicalContact"));
            Assert.IsTrue(Has("HasSupportContact"));
            Sample(3d, false, false); // no physical pair remains
            Assert.IsFalse(Has("HasPhysicalContact"));
            Assert.IsFalse(Has("HasSupportContact"));
            Sample(4d, true, false);
            Exit(5d); // last touching pair leaves
            Assert.IsFalse(Has("HasPhysicalContact"));
            Sample(6d, true, true);
            type.GetMethod("ClearSupportContacts").Invoke(item, null);
            Assert.IsFalse(Has("HasPhysicalContact"));
            Assert.IsFalse(Has("HasSupportContact"));
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(target);
            UnityEngine.Object.DestroyImmediate(jaw);
        }
    }
}
