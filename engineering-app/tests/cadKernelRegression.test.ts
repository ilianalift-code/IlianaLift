/* global describe, expect, it */
import { detectMeshInterferences, detectSweptMeshInterferences, solveAssemblyKinematics, solveSketchNumerically, type CadJoint, type CadKernelSketch } from "../src/engineering/cadKernel";
import { getGroupTransformAnchorPartId, getRigidAssemblyPartIds, translateEngineeringParts } from "../src/engineering/cadAdvanced";
import type { EngineeringPart } from "../src/engineering/engineeringProjectModel";

const lineSketch = (constraints: CadKernelSketch["constraints"]): CadKernelSketch => ({
  id: "sketch-line",
  name: "Regression line",
  plane: "XY",
  entities: [{
    id: "line-1",
    kind: "polyline",
    points: [{ x: 0, y: 0 }, { x: 10, y: 0 }],
  }],
  constraints,
});

const part = (id: string, x: number, width: number, y = 0, z = 0, depth = 10, height = 10): EngineeringPart => ({
  id,
  kind: "test-solid",
  name: id,
  x,
  y,
  z,
  width,
  depth,
  height,
  material: "test",
  editable: true,
});

describe("CAD kernel deterministic regression cases", () => {
  it("reports the exact degrees of freedom for an unconstrained two-point line", () => {
    const source = lineSketch([]);
    const first = solveSketchNumerically(source);
    const second = solveSketchNumerically(source);

    expect(first.solverStatus).toMatchObject({
      state: "under-constrained",
      converged: true,
      degreesOfFreedom: 4,
      equationCount: 0,
      residual: 0,
    });
    expect(second.solverStatus).toEqual(first.solverStatus);
    expect(source.entities[0].points).toEqual([{ x: 0, y: 0 }, { x: 10, y: 0 }]);
  });

  it("reports redundant constraints separately from a converged solution", () => {
    const source = lineSketch([
      { id: "horizontal-a", kind: "horizontal", entityIds: ["line-1"] },
      { id: "horizontal-b", kind: "horizontal", entityIds: ["line-1"] },
    ]);
    const result = solveSketchNumerically(source);

    expect(result.solverStatus?.converged).toBe(true);
    expect(result.solverStatus?.state).toBe("over-constrained");
    expect(result.solverStatus?.equationCount).toBe(2);
    expect(result.solverStatus?.jacobianRank).toBe(1);
    expect(result.solverStatus?.redundantEquations).toBe(1);
    expect(Math.abs(result.entities[0].points[1].y - result.entities[0].points[0].y)).toBeLessThanOrEqual(1e-5);
  });

  it("rejects mutually contradictory horizontal and vertical-distance constraints", () => {
    const source = lineSketch([
      { id: "horizontal", kind: "horizontal", entityIds: ["line-1"] },
      { id: "vertical-distance", kind: "vertical-distance", entityIds: ["line-1"], value: 10 },
    ]);
    const first = solveSketchNumerically(source);
    const second = solveSketchNumerically(source);

    expect(first.solverStatus?.state).toBe("inconsistent");
    expect(first.solverStatus?.converged).toBe(false);
    expect(first.solverStatus?.residual).toBeGreaterThan(1e-5);
    expect(second.solverStatus).toEqual(first.solverStatus);
  });


  it("detects a mesh collision that occurs between clear motion endpoints", () => {
    const start = [part("moving", 0, 10), part("obstacle", 50, 10)];
    const end = [part("moving", 100, 10), part("obstacle", 50, 10)];
    expect(detectMeshInterferences(start)).toEqual([]);
    expect(detectMeshInterferences(end)).toEqual([]);
    const swept = detectSweptMeshInterferences(start, end, { maxStepMm: 2 });
    expect(swept).toHaveLength(1);
    expect([swept[0].firstId, swept[0].secondId].sort()).toEqual(["moving", "obstacle"]);
    expect(swept[0].sampleAlpha).toBeGreaterThan(0);
    expect(swept[0].sampleAlpha).toBeLessThan(1);
  });

  it("expands a rigid group and keeps its external revolute and internal fixed joints satisfied after a group edit", () => {
    const parts = [part("frame", 0, 20), part("arm", 0, 10), part("bracket", 10, 5)];
    const joints: CadJoint[] = [
      { id: "frame-arm-hinge", kind: "revolute", parentPartId: "frame", childPartId: "arm", offset: { x: 0, y: 0, z: 0 }, childOffset: { x: 0, y: 0, z: 0 }, axis: "z", value: 0 },
      { id: "arm-bracket-fixed", kind: "fixed", parentPartId: "arm", childPartId: "bracket", offset: { x: 10, y: 0, z: 0 }, childOffset: { x: 0, y: 0, z: 0 }, axis: "z", rotationOffset: { x: 0, y: 0, z: 0 } },
    ];
    const groupIds = getRigidAssemblyPartIds(parts, [], joints, ["arm"]);
    expect(groupIds).toEqual(["arm", "bracket"]);
    const edited = translateEngineeringParts(parts, groupIds, { x: 15, y: 7, z: 0 });
    const anchorId = getGroupTransformAnchorPartId(parts, joints, groupIds, groupIds[0]);
    expect(anchorId).toBe("frame");
    const solved = solveAssemblyKinematics(edited, joints, anchorId, { mode: "planar" });
    expect(solved.status.solved).toBe(true);
    expect(solved.status.jointDiagnostics?.every(item => item.state === "satisfied")).toBe(true);
    expect(solved.parts.find(item => item.id === "frame")?.x).toBeCloseTo(0, 3);
    expect(solved.parts.find(item => item.id === "arm")?.x).toBeCloseTo(0, 1);
    expect(solved.parts.find(item => item.id === "bracket")?.x).toBeCloseTo(10, 1);
    expect(joints[0].offset).toEqual({ x: 0, y: 0, z: 0 });
    expect(joints[1].offset).toEqual({ x: 10, y: 0, z: 0 });
  });

  it("detects intersecting closed box meshes and reports the same pair on repeat runs", () => {
    const input = [part("left", 0, 10), part("overlap", 5, 10)];
    const first = detectMeshInterferences(input);
    const second = detectMeshInterferences(input);

    expect(first.map((item) => [item.first.id, item.second.id, item.method])).toEqual([
      ["left", "overlap", "mesh-bvh"],
    ]);
    expect(second.map((item) => [item.first.id, item.second.id, item.method])).toEqual(
      first.map((item) => [item.first.id, item.second.id, item.method]),
    );
  });

  it("does not report separated box meshes as interference", () => {
    const result = detectMeshInterferences([part("left", 0, 10), part("right", 11, 10)]);
    expect(result).toEqual([]);
  });

  it("detects a fully contained closed mesh even when the surfaces do not intersect", () => {
    const result = detectMeshInterferences([part("outer", 0, 20, 0, 0, 20, 20), part("inner", 5, 2, 5, 5, 2, 2)]);
    expect(result.map((item) => [item.first.id, item.second.id, item.method])).toEqual([
      ["outer", "inner", "mesh-containment"],
    ]);
  });
});
