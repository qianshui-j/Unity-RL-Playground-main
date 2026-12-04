using System;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using Unity.Sentis;
using UnityEngine;

namespace NavigationSimulation
{
    /// <summary>Skips unused feed-forward inference while retaining the standing action callback.</summary>
    [DisallowMultipleComponent]
    public sealed class X02DecisionRequester : DecisionRequester
    {
        private static readonly bool continuousDecisions =
            Array.IndexOf(Environment.GetCommandLineArgs(), "--continuous-gait-decisions") >= 0;
        private X02LocomotionAgent gait;
        private BehaviorParameters behavior;
        private ModelAsset checkedModel;
        private bool memoryless;

        protected override bool ShouldRequestDecision(DecisionRequestContext context)
        {
            if (!base.ShouldRequestDecision(context)) return false;
            if (gait == null) gait = GetComponent<X02LocomotionAgent>();
            if (gait != null && !gait.IsPolicyControlStep) return false;
            if (behavior == null) behavior = GetComponent<BehaviorParameters>();
            if (continuousDecisions || gait == null || !gait.competitionMode || gait.train ||
                gait.UsesPolicyActions || behavior == null || !behavior.DeterministicInference ||
                behavior.BrainParameters.NumStackedVectorObservations != 1 ||
                behavior.BehaviorType == BehaviorType.HeuristicOnly || Academy.Instance.IsCommunicatorOn)
                return true;
            if (behavior.Model == null) return true;
            if (checkedModel != behavior.Model)
            {
                Model model = ModelLoader.Load(behavior.Model);
                try { memoryless = IsMemorylessPolicy(model); }
                finally
                {
                    foreach (Constant constant in model.constants)
                        constant.weights?.Dispose();
                }
                checkedModel = behavior.Model;
            }
            return !memoryless;
        }

        protected override bool ShouldRequestAction(DecisionRequestContext context)
        {
            if (gait == null) gait = GetComponent<X02LocomotionAgent>();
            if (gait != null && !gait.IsPolicyControlStep) return false;
            // RequestDecision normally also requests an action. Preserve that cadence even
            // when no inference is needed: frozen-root standing writes drives in OnActionReceived.
            return base.ShouldRequestAction(context) || base.ShouldRequestDecision(context);
        }

        internal static bool IsMemorylessPolicy(Model model)
        {
            if (model.inputs.Count != 1 || model.inputs[0].name != "obs_0")
                return false;
            int memoryIndex = -1;
            bool deterministicOutput = false;
            foreach (Model.Output output in model.outputs)
            {
                if (output.name == "memory_size") memoryIndex = output.index;
                if (output.name == "deterministic_continuous_actions") deterministicOutput = true;
            }
            if (memoryIndex < 0 || !deterministicOutput) return false;

            // Accept only a literal zero (possibly forwarded by Identity), never guess from
            // the absence of a layer name. Unknown or recurrent models retain normal decisions.
            for (int remaining = model.layers.Count + 1; remaining > 0; remaining--)
            {
                foreach (Constant constant in model.constants)
                    if (constant.index == memoryIndex)
                        return constant.dataType == DataType.Float && constant.shape.length == 1 &&
                            constant.weights != null && constant.weights.Get<float>(0) == 0f;
                bool forwarded = false;
                foreach (Layer layer in model.layers)
                {
                    if (layer.outputs.Length != 1 || layer.outputs[0] != memoryIndex) continue;
                    if (layer.opName != "Identity" || layer.inputs.Length != 1) return false;
                    memoryIndex = layer.inputs[0];
                    forwarded = true;
                    break;
                }
                if (!forwarded) return false;
            }
            return false;
        }
    }
}
