// THE GRIPPER THE ARM WEARS: the planner's numbers that come from the jaws' shape rather than from the CAD files (which
// GripperParts.json, GripperHull.json and back end/CadModel.json carry). Since b6329b9 (2026-11-07) the arm wears the soft
// TPU Fin Ray gripper (Cad/PrepareSoftGripper.py). The stock SO-101 jaws' numbers stay here for tests that replay what the
// planner did with them: their bundles swap this file's choice and the three JSON files for the 11496b1 ones
// (UiTestLib.mjs StockGripper). The live app always uses Gripper below.

export type GripperProfile = {
  Name: "soft" | "stock";
  // The hand-measured stock "jaw window" table (GraspPlan JawWindow) plans objects: only the stock jaws have one.
  JawTableOn: boolean;
  // The finger's half-width plus 0.25: the band of the footprint the jaws close across (GraspRules.FingerBandHalfCm).
  FingerBandHalfCm: number;
  // Half the fingers' thickness across the jaws' plane (SweepRules.FingerHalfThickCm).
  FingerHalfThickCm: number;
  // Narrower across the jaws than this is too thin: a commanded full close leaves about this between the pads (GraspRules.ThinCm).
  ThinCm: number;
  // Narrower across the jaws than this, a close on it can read like a miss (AiMeasurements NarrowCm, report C 2f): the
  // full-close gap plus the stock jaws' 0.34 cm of margin.
  NarrowCm: number;
  // The widest object the open jaws close across (GraspPlan MaxWindowCm); null: the jaw table's last row.
  MaxWindowCm: number | null;
  // The fixed pad's corners (gripper_link, cm), where the tool point sits (GraspPlan PadCorners; BuildGripperParts.py checks them).
  PadCorners: [number, number, number][];
  // The desk reach the model is told (AiMeasurements DeskReachCm, DeskReachMaxCm): how far from the pan axis each wrist pitch
  // reaches at desk grasp heights (Z -1.3 and 0.7) with the slider limits, rounded down to 0.5 cm, and the farthest at all.
  DeskReachCm: [number, number][];
  DeskReachMaxCm: number;
};

export const GripperProfiles: Record<GripperProfile["Name"], GripperProfile> = {
  // The soft gripper (2026-11-07): TPU fingers 2.6 cm wide, a commanded full close (calibrated -5.1 deg) leaves 1.06 cm between
  // the pads, the fingertips 11 cm apart at a small adult hand's opening, held 10 cm wide (its 2D grasp check holds 10.8); the
  // fixed finger's flat tip pad at x -0.10, y -1.32..1.28, z -12.71..-11.91.
  soft: { Name: "soft", JawTableOn: false, FingerBandHalfCm: 1.55, FingerHalfThickCm: 1.3, ThinCm: 1.1, NarrowCm: 1.4, MaxWindowCm: 10.0,
    PadCorners: [[-0.1, -1.32, -12.705], [-0.1, 1.28, -12.705], [-0.1, -1.32, -11.905], [-0.1, 1.28, -11.905]],
    // (The tool point 2.5 cm farther out: -90 deg reaches 27.1 cm at Z -1.3 but 26.2 at Z 0.7, so 26.)
    DeskReachCm: [[-90, 26], [-75, 31.5], [-60, 36.5], [-45, 40.5], [-30, 44]], DeskReachMaxCm: 45 },
  // The stock SO-101 jaws (to 11496b1): the fixed pad y -0.53..0.49, a full close leaves 0.86 cm, the pad x -0.79 at z -10.35..-9.45.
  stock: { Name: "stock", JawTableOn: true, FingerBandHalfCm: 0.75, FingerHalfThickCm: 0.5, ThinCm: 0.9, NarrowCm: 1.2, MaxWindowCm: null,
    PadCorners: [[-0.79, -0.53, -10.35], [-0.79, 0.49, -10.35], [-0.79, -0.53, -9.45], [-0.79, 0.49, -9.45]],
    DeskReachCm: [[-90, 27], [-75, 31.5], [-60, 35.5], [-45, 39], [-30, 41.5]], DeskReachMaxCm: 42.5 },
};

export const Gripper: GripperProfile = GripperProfiles.soft;
