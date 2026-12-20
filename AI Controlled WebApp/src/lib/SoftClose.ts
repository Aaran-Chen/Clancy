import type { GripStrengthName } from "./GripStrength";

// SOFT OBJECTS (Aaran 2026-12-03, variable grasp tightness): what gets the partial close (GraspPlan.ts THE SOFT CLOSE)
// instead of a full one. Soft: the grasp's grip strength is gentle (the task's words, Settings, or the model's
// grip_strength for "anything that crushes, dents or bursts": lib/GraspChoice.ts), or the object's own name says it
// crushes: the task's word for it or the label it was measured under.
const SoftWords = /\b(crumpled|crushed|scrunched|wadded|paper|tissue|napkin|wrapper|packet|pouch|bag|foil|cloth|rag|sponge|foam|plush|cotton|soft)\b/i;
// ... unless that name is of something rigid made of it or holding it ("paper cup" stays gentle by the model's choice alone).
const RigidWords = /\b(box|book|notebook|cup|roll|tube|clip|weight|holder|tray)\b/i;

/** Whether an object is closed on partway: a gentle grasp, or a name that says it is soft or crushable. */
export function IsSoftObject(Names: (string | null | undefined)[], Grip: GripStrengthName | null | undefined): boolean {
  if (Grip === "gentle") return true;
  if (Grip === "firm") return false;
  return Names.some(Name => !!Name && SoftWords.test(Name) && !RigidWords.test(Name));
}
