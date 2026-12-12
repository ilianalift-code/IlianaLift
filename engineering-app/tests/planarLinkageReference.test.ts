/* global describe, expect, it */
import { simulateAssemblyMotion, solveAssemblyKinematics, type CadJoint } from "../src/engineering/cadKernel";
import type { EngineeringPart } from "../src/engineering/engineeringProjectModel";

type Point = { x: number; y: number };
const part = (id: string, point: Point, rotationZ = 0): EngineeringPart => ({
  id, kind: "linkage-reference", name: id, x: point.x, y: point.y, z: 0,
  width: 2, depth: 2, height: 2, material: "reference", editable: true, rotationZ,
});
const joint = (id: string, parentPartId: string, childPartId: string, offset: Point, childOffset: Point = { x: 0, y: 0 }, motionDriven = false, value = 0): CadJoint => ({
  id, kind: "revolute", parentPartId, childPartId,
  offset: { x: offset.x, y: offset.y, z: 0 },
  childOffset: { x: childOffset.x, y: childOffset.y, z: 0 },
  axis: "z", value, motionDriven,
});

function appendFourBar(
  parts: EngineeringPart[],
  joints: CadJoint[],
  prefix: string,
  anchor: Point,
  groundLength: number,
  crankLength: number,
  couplerLength: number,
  rockerLength: number,
  inputAngle: number,
  drive = false,
  sharedGroundId?: string,
  branchSign = 1,
) {
  const groundEnd = { x: anchor.x + groundLength, y: anchor.y };
  const crankEnd = { x: anchor.x + crankLength * Math.cos(inputAngle), y: anchor.y + crankLength * Math.sin(inputAngle) };
  const dx = groundEnd.x - crankEnd.x, dy = groundEnd.y - crankEnd.y;
  const centerDistance = Math.hypot(dx, dy);
  if (centerDistance > couplerLength + rockerLength || centerDistance < Math.abs(couplerLength - rockerLength)) throw new Error("Reference four-bar dimensions do not close.");
  const along = (couplerLength ** 2 - rockerLength ** 2 + centerDistance ** 2) / (2 * centerDistance);
  const height = Math.sqrt(Math.max(0, couplerLength ** 2 - along ** 2));
  const ux = dx / centerDistance, uy = dy / centerDistance;
  const couplerEnd = { x: crankEnd.x + along * ux - branchSign * height * uy, y: crankEnd.y + along * uy + branchSign * height * ux };
  const couplerAngle = Math.atan2(couplerEnd.y - crankEnd.y, couplerEnd.x - crankEnd.x);
  const rockerAngle = Math.atan2(groundEnd.y - couplerEnd.y, groundEnd.x - couplerEnd.x);
  const groundId = sharedGroundId || prefix + "ground";
  const crankId = prefix + "crank";
  const couplerId = prefix + "coupler";
  const rockerId = prefix + "rocker";
  if (!parts.some(item => item.id === groundId)) parts.push(part(groundId, { x: 0, y: 0 }));
  parts.push(part(crankId, anchor, inputAngle), part(couplerId, crankEnd, couplerAngle), part(rockerId, couplerEnd, rockerAngle));
  joints.push(
    joint(prefix + "A", groundId, crankId, anchor, { x: 0, y: 0 }, drive, inputAngle),
    joint(prefix + "B", crankId, couplerId, { x: crankLength, y: 0 }),
    joint(prefix + "C", couplerId, rockerId, { x: couplerLength, y: 0 }),
    joint(prefix + "D", rockerId, groundId, { x: rockerLength, y: 0 }, groundEnd),
  );
}

function fourBar(inputAngle: number, drive = false) {
  const parts: EngineeringPart[] = [], joints: CadJoint[] = [];
  appendFourBar(parts, joints, "fb-", { x: 0, y: 0 }, 100, 30, 80, 50, inputAngle, drive);
  return { parts, joints };
}

function coupledWattSixBar(inputAngle: number, drive = false) {
  const parts: EngineeringPart[] = [], joints: CadJoint[] = [];
  const groundId = "coupled-ground", commonId = "coupled-common-link";
  const commonLength = 80, crankLength = 30, rockerLength = 50, groundLength = 100;
  const commonAngle = inputAngle;
  const rotate = (point: Point): Point => ({
    x: point.x * Math.cos(commonAngle) - point.y * Math.sin(commonAngle),
    y: point.x * Math.sin(commonAngle) + point.y * Math.cos(commonAngle),
  });
  const closeLoop = (inputPivot: Point, groundPivot: Point, branchSign = 1) => {
    const dx = groundPivot.x - inputPivot.x, dy = groundPivot.y - inputPivot.y;
    const distance = Math.hypot(dx, dy);
    const along = (crankLength ** 2 - rockerLength ** 2 + distance ** 2) / (2 * distance);
    const height = Math.sqrt(Math.max(0, crankLength ** 2 - along ** 2));
    const ux = dx / distance, uy = dy / distance;
    const rockerPivot = {
      x: inputPivot.x + along * ux - branchSign * height * uy,
      y: inputPivot.y + along * uy + branchSign * height * ux,
    };
    return {
      rockerPivot,
      crankAngle: Math.atan2(rockerPivot.y - inputPivot.y, rockerPivot.x - inputPivot.x),
      rockerAngle: Math.atan2(groundPivot.y - rockerPivot.y, groundPivot.x - rockerPivot.x),
    };
  };
  const rows = [
    { key: "one", localPivot: { x: commonLength, y: 0 }, groundPivot: { x: groundLength, y: 0 } },
    { key: "two", localPivot: { x: 0, y: commonLength }, groundPivot: { x: 0, y: groundLength } },
  ];
  parts.push(part(groundId, { x: 0, y: 0 }), part(commonId, { x: 0, y: 0 }, commonAngle));
  joints.push(joint("coupled-driver", groundId, commonId, { x: 0, y: 0 }, { x: 0, y: 0 }, drive, inputAngle));
  for (const row of rows) {
    const inputPivot = rotate(row.localPivot);
    const solved = closeLoop(inputPivot, row.groundPivot);
    const crankId = "coupled-" + row.key + "-crank";
    const rockerId = "coupled-" + row.key + "-rocker";
    parts.push(part(crankId, inputPivot, solved.crankAngle), part(rockerId, solved.rockerPivot, solved.rockerAngle));
    joints.push(
      joint("coupled-" + row.key + "-A", commonId, crankId, row.localPivot),
      joint("coupled-" + row.key + "-B", crankId, rockerId, { x: crankLength, y: 0 }),
      joint("coupled-" + row.key + "-C", rockerId, groundId, { x: rockerLength, y: 0 }, row.groundPivot),
    );
  }
  return { parts, joints };
}

describe("Planar linkage reference mechanisms", () => {
  it("drives a four-bar input crank to a new angle while preserving loop closure", () => {
    const source = fourBar(0.8, true);
    source.joints[0] = { ...source.joints[0], value: 1.0 };
    const result = solveAssemblyKinematics(source.parts, source.joints, "fb-ground", { mode: "planar" });
    const crank = result.parts.find(item => item.id === "fb-crank");
    expect(result.status.solved).toBe(true);
    expect(crank?.rotationZ).toBeCloseTo(1.0, 2);
    expect(result.status.mechanismDiagnostics?.loops[0].state).toBe("satisfied");
  });

  it("tracks a driven four-bar through successive planar motion frames", () => {
    const source = fourBar(0.8, true);
    const frames = simulateAssemblyMotion(source.parts, source.joints, "fb-A", 0.8, 1.0, 5, { mode: "planar" });
    expect(frames).toHaveLength(5);
    expect(frames.every(frame => frame.status.solved)).toBe(true);
    expect(frames[0].driverValue).toBeCloseTo(0.8);
    expect(frames[4].driverValue).toBeCloseTo(1.0);
    expect(frames[4].status.degreesOfFreedom).toBe(0);
  });

  it("solves a regular four-bar reference with one mobility degree of freedom", () => {
    const source = fourBar(0.8);
    const result = solveAssemblyKinematics(source.parts, source.joints, "fb-ground", { mode: "planar" });
    expect(result.status.solved).toBe(true);
    expect(result.status.degreesOfFreedom).toBe(1);
    expect(result.status.mechanismDiagnostics?.fourBarCandidates).toMatchObject([{ expectedPlanarDof: 1, observedDof: 1, matches: true }]);
    expect(result.status.mechanismDiagnostics?.loops).toHaveLength(1);
    expect(result.status.mechanismDiagnostics?.loops[0].state).toBe("satisfied");
  });

  it("retains one mobility degree near the outer dead-center while flagging the singular neighborhood", () => {
    const source = fourBar(Math.PI - 0.001);
    const result = solveAssemblyKinematics(source.parts, source.joints, "fb-ground", { mode: "planar" });
    expect(result.status.solved).toBe(true);
    expect(result.status.degreesOfFreedom).toBe(1);
    expect(result.status.singularity?.state).not.toBe("regular");
  });

  it("reports the instantaneous mobility change at the exact outer dead-center", () => {
    const source = fourBar(Math.PI);
    const result = solveAssemblyKinematics(source.parts, source.joints, "fb-ground", { mode: "planar" });
    expect(result.status.solved).toBe(true);
    expect(result.status.degreesOfFreedom).toBeGreaterThan(1);
    expect(result.status.singularity?.state).toBe("near-singular");
  });

  it("rejects contradictory parallel revolute constraints between the same two rigid parts", () => {
    const parts = [part("fixed-frame", { x: 0, y: 0 }), part("moving-link", { x: 0, y: 0 })];
    const joints = [
      joint("pivot-near", "fixed-frame", "moving-link", { x: 0, y: 0 }, { x: 0, y: 0 }),
      joint("pivot-far", "fixed-frame", "moving-link", { x: 10, y: 0 }, { x: 20, y: 0 }),
    ];
    const result = solveAssemblyKinematics(parts, joints, "fixed-frame", { mode: "planar" });
    expect(result.status.solved).toBe(false);
    expect(result.status.constraintState).toBe("inconsistent");
    expect(result.status.residual).toBeGreaterThan(0.05);
    expect(result.status.jointDiagnostics?.some(item => item.state === "violated")).toBe(true);
  });


  it("preserves either valid four-bar assembly branch from its own initial configuration", () => {
    const upperParts: EngineeringPart[] = [], upperJoints: CadJoint[] = [];
    const lowerParts: EngineeringPart[] = [], lowerJoints: CadJoint[] = [];
    appendFourBar(upperParts, upperJoints, "upper-branch-", { x: 0, y: 0 }, 100, 30, 80, 50, 0.8, true, undefined, 1);
    appendFourBar(lowerParts, lowerJoints, "lower-branch-", { x: 0, y: 0 }, 100, 30, 80, 50, 0.8, true, undefined, -1);
    const upper = solveAssemblyKinematics(upperParts, upperJoints, "upper-branch-ground", { mode: "planar" });
    const lower = solveAssemblyKinematics(lowerParts, lowerJoints, "lower-branch-ground", { mode: "planar" });
    const branchSide = (solvedParts: EngineeringPart[], prefix: string) => {
      const crank = solvedParts.find(item => item.id === prefix + "crank")!;
      const rocker = solvedParts.find(item => item.id === prefix + "rocker")!;
      const crankEnd = { x: crank.x + 30 * Math.cos(crank.rotationZ || 0), y: crank.y + 30 * Math.sin(crank.rotationZ || 0) };
      const dx = 100 - crankEnd.x, dy = -crankEnd.y;
      return dx * (rocker.y - crankEnd.y) - dy * (rocker.x - crankEnd.x);
    };
    expect(upper.status.solved).toBe(true);
    expect(lower.status.solved).toBe(true);
    expect(branchSide(upper.parts, "upper-branch-")).toBeGreaterThan(1);
    expect(branchSide(lower.parts, "lower-branch-")).toBeLessThan(-1);
    expect(upper.status.mechanismDiagnostics?.loops[0].state).toBe("satisfied");
    expect(lower.status.mechanismDiagnostics?.loops[0].state).toBe("satisfied");
  });

  it("continues the driven four-bar through its outer toggle without a branch-sized pose jump", () => {
    const source = fourBar(3.0, true);
    const frames = simulateAssemblyMotion(source.parts, source.joints, "fb-A", 3.0, 3.28, 9, { mode: "planar" });
    expect(frames).toHaveLength(9);
    expect(frames.every(frame => frame.status.solved)).toBe(true);
    expect(frames[0].driverValue).toBeCloseTo(3.0);
    expect(frames[8].driverValue).toBeCloseTo(3.28);
    expect(Math.max(...frames.slice(1).map(frame => frame.status.motionContinuityDelta || 0))).toBeLessThan(12);
    expect(frames.every(frame => frame.status.mechanismDiagnostics?.loops.every(loop => loop.state === "satisfied"))).toBe(true);
  });


  it("solves and drives two four-bar loops coupled through one shared moving rigid link", () => {
    const source = coupledWattSixBar(0.5, true);
    const initial = solveAssemblyKinematics(source.parts, source.joints, "coupled-ground", { mode: "planar" });
    expect(initial.status.solved).toBe(true);
    expect(initial.status.mechanismDiagnostics?.componentCount).toBe(1);
    expect(initial.status.mechanismDiagnostics?.independentLoopCount).toBe(2);
    expect(initial.status.mechanismDiagnostics?.loops.every(loop => loop.state === "satisfied")).toBe(true);

    const frames = simulateAssemblyMotion(source.parts, source.joints, "coupled-driver", 0.5, 0.6, 5, { mode: "planar" });
    expect(frames).toHaveLength(5);
    expect(frames.every(frame => frame.status.solved)).toBe(true);
    expect(frames.every(frame => frame.status.mechanismDiagnostics?.loops.every(loop => loop.state === "satisfied"))).toBe(true);
    const initialSecondCrank = source.parts.find(item => item.id === "coupled-two-crank")!;
    const movedSecondCrank = frames[4].parts.find(item => item.id === "coupled-two-crank")!;
    const movedCommonLink = frames[4].parts.find(item => item.id === "coupled-common-link")!;
    expect(Math.hypot(movedSecondCrank.x - initialSecondCrank.x, movedSecondCrank.y - initialSecondCrank.y)).toBeGreaterThan(0.1);
    expect(movedCommonLink.rotationZ).toBeCloseTo(0.6, 2);
  });

  it("solves three four-bar loops in one connected grounded multi-loop assembly", () => {
    const parts: EngineeringPart[] = [], joints: CadJoint[] = [];
    appendFourBar(parts, joints, "lower-", { x: 0, y: 0 }, 100, 30, 80, 50, 0.8);
    appendFourBar(parts, joints, "middle-", { x: 0, y: 100 }, 100, 30, 80, 50, -0.6, false, "lower-ground");
    appendFourBar(parts, joints, "upper-", { x: 0, y: 200 }, 100, 30, 80, 50, 1.1, false, "lower-ground");
    const result = solveAssemblyKinematics(parts, joints, "lower-ground", { mode: "planar" });
    expect(result.status.solved).toBe(true);
    expect(result.status.degreesOfFreedom).toBe(3);
    expect(result.status.mechanismDiagnostics?.componentCount).toBe(1);
    expect(result.status.mechanismDiagnostics?.independentLoopCount).toBe(3);
    expect(result.status.mechanismDiagnostics?.loops).toHaveLength(3);
    expect(result.status.mechanismDiagnostics?.loops.every(loop => loop.state === "satisfied")).toBe(true);
  });

  it("solves two four-bar loops sharing one grounded frame and reports two independent mobilities", () => {
    const parts: EngineeringPart[] = [], joints: CadJoint[] = [];
    appendFourBar(parts, joints, "left-", { x: 0, y: 0 }, 100, 30, 80, 50, 0.8);
    appendFourBar(parts, joints, "upper-", { x: 0, y: 100 }, 100, 30, 80, 50, -0.6, false, "left-ground");
    const result = solveAssemblyKinematics(parts, joints, "left-ground", { mode: "planar" });
    expect(result.status.solved).toBe(true);
    expect(result.status.degreesOfFreedom).toBe(2);
    expect(result.status.mechanismDiagnostics?.componentCount).toBe(1);
    expect(result.status.mechanismDiagnostics?.independentLoopCount).toBe(2);
    expect(result.status.mechanismDiagnostics?.loops).toHaveLength(2);
    expect(result.status.mechanismDiagnostics?.loops.every(loop => loop.state === "satisfied")).toBe(true);
  });
});
