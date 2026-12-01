import { useSyncExternalStore } from "react";
import { GetAiFramework, GetSkillStandoffCm, GetSpatialModel, GetSplitReach, SubscribeAiFramework, type AiFramework } from "./AiFramework";

// The AI framework (lib/AiFramework.ts) as React state, for Settings and the AI tab's picker: both read the one stored
// value, so a choice made in either shows in the other at once.

/** The chosen framework, kept current wherever it is changed. */
export function UseAiFramework(): AiFramework {
  return useSyncExternalStore(SubscribeAiFramework, GetAiFramework);
}
/** Qwen + Spatial's pointing model (empty: the task's own model), kept current the same way. */
export function UseSpatialModel(): string {
  return useSyncExternalStore(SubscribeAiFramework, GetSpatialModel);
}
/** The skills frameworks' split reach (on unless switched off) and its standoff in cm, kept current the same way. */
export function UseSplitReach(): boolean {
  return useSyncExternalStore(SubscribeAiFramework, GetSplitReach);
}
export function UseSkillStandoffCm(): number {
  return useSyncExternalStore(SubscribeAiFramework, GetSkillStandoffCm);
}
