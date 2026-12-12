import type { EngineeringPart } from "./engineeringProjectModel";
import { detectMeshInterferences, solveSketchNumerically, type CadKernelSketch, type CadJoint } from "./cadKernel";

export type CadAssembly = { id: string; name: string; partIds: string[]; parentAssemblyId?: string };
export type SketchEntity = { id: string; kind: "polyline" | "circle" | "ellipse" | "arc" | "spline"; points: Array<{ x: number; y: number }>; radius?: number; minorRadius?: number; startAngleRad?: number; endAngleRad?: number; degree?: number; weights?: number[]; knots?: number[]; dimensionMm?: number; closed?: boolean };
export type SketchConstraintKind = "horizontal" | "vertical" | "parallel" | "perpendicular" | "coincident" | "equal" | "equal-radius" | "concentric" | "tangent" | "distance" | "radius" | "minor-radius" | "ellipse-ratio" | "angle" | "horizontal-distance" | "vertical-distance" | "midpoint" | "point-on-line" | "point-on-circle" | "point-on-ellipse" | "fixed" | "point-distance" | "x-distance" | "y-distance" | "lock-point";
export type SketchConstraint = { id: string; kind: SketchConstraintKind; entityIds: string[]; value?: number; segmentIndex?: number; secondSegmentIndex?: number; pointIndex?: number; secondPointIndex?: number; reference?: { points: Array<{x:number;y:number}>; radius?: number; minorRadius?: number; startAngleRad?: number; endAngleRad?: number } };
export type CadSketch = CadKernelSketch & { entities: SketchEntity[]; constraints: SketchConstraint[] };
export type Interference = { first: EngineeringPart; second: EngineeringPart; method: "mesh-bvh" | "mesh-containment" };
export type { CadJoint };

export function detectOrientedBoxInterferences(parts: EngineeringPart[]): Interference[] {
  return detectMeshInterferences(parts);
}
export function translateEngineeringParts(parts: EngineeringPart[], ids: string[], delta: { x: number; y: number; z: number }): EngineeringPart[] {
  const selected=new Set(ids);
  return parts.map(part=>selected.has(part.id)&&part.editable?{...part,x:part.x+delta.x,y:part.y+delta.y,z:part.z+delta.z}:part);
}
export function getAssemblyPartIds(assemblies: CadAssembly[], assemblyId: string): string[] {
  const byId=new Map(assemblies.map(a=>[a.id,a])),result=new Set<string>(),visited=new Set<string>();
  const visit=(id:string)=>{if(visited.has(id))return;visited.add(id);const a=byId.get(id);if(!a)return;a.partIds.forEach(p=>result.add(p));assemblies.filter(child=>child.parentAssemblyId===id).forEach(child=>visit(child.id));};
  visit(assemblyId);return [...result];
}
export function getRigidAssemblyPartIds(parts: EngineeringPart[], assemblies: CadAssembly[], joints: CadJoint[], selectedPartIds: string[]): string[] {
  const knownParts = new Set(parts.map(part => part.id));
  const selected = new Set(selectedPartIds.filter(id => knownParts.has(id)));
  if (!selected.size) return [];
  const assembliesById = new Map(assemblies.map(assembly => [assembly.id, assembly]));
  const assemblyIdsByPart = new Map<string, Set<string>>();
  for (const assembly of assemblies) for (const partId of assembly.partIds) {
    const memberships = assemblyIdsByPart.get(partId) || new Set<string>();
    memberships.add(assembly.id);
    assemblyIdsByPart.set(partId, memberships);
  }
  const addAssemblyTree = (assemblyId: string, visited = new Set<string>()) => {
    if (visited.has(assemblyId)) return;
    visited.add(assemblyId);
    const assembly = assembliesById.get(assemblyId);
    if (!assembly) return;
    for (const partId of assembly.partIds) if (knownParts.has(partId)) selected.add(partId);
    for (const child of assemblies) if (child.parentAssemblyId === assemblyId) addAssemblyTree(child.id, visited);
  };
  const addAssemblyAncestors = (assemblyId: string, visited = new Set<string>()) => {
    if (visited.has(assemblyId)) return;
    visited.add(assemblyId);
    addAssemblyTree(assemblyId);
    const parentId = assembliesById.get(assemblyId)?.parentAssemblyId;
    if (parentId) addAssemblyAncestors(parentId, visited);
  };
  for (const partId of [...selected]) for (const assemblyId of assemblyIdsByPart.get(partId) || []) addAssemblyAncestors(assemblyId);
  // Fixed joints define rigid subassemblies. Movable joints remain kinematic boundaries
  // and are resolved by solveAssemblyKinematics after the parent transform is committed.
  let changed = true;
  while (changed) {
    changed = false;
    for (const joint of joints) {
      if (joint.kind !== "fixed") continue;
      if (selected.has(joint.parentPartId) && knownParts.has(joint.childPartId) && !selected.has(joint.childPartId)) {
        selected.add(joint.childPartId); changed = true;
      } else if (selected.has(joint.childPartId) && knownParts.has(joint.parentPartId) && !selected.has(joint.parentPartId)) {
        selected.add(joint.parentPartId); changed = true;
      }
    }
  }
  return parts.filter(part => selected.has(part.id)).map(part => part.id);
}
export function moveAssemblyTree(parts: EngineeringPart[], assemblies: CadAssembly[], assemblyId: string, delta: { x: number; y: number; z: number }): EngineeringPart[] {
  return translateEngineeringParts(parts,getAssemblyPartIds(assemblies,assemblyId),delta);
}

export function getGroupTransformAnchorPartId(
  parts: EngineeringPart[],
  joints: CadJoint[],
  transformedPartIds: string[],
  fallbackPartId?: string,
): string | undefined {
  const known = new Set(parts.map(part => part.id));
  const transformed = new Set(transformedPartIds.filter(id => known.has(id)));
  if (!transformed.size) return fallbackPartId && known.has(fallbackPartId) ? fallbackPartId : parts[0]?.id;
  const externalParents = joints
    .filter(joint => transformed.has(joint.childPartId) && !transformed.has(joint.parentPartId) && known.has(joint.parentPartId))
    .map(joint => joint.parentPartId);
  if (externalParents.length) return externalParents[0];
  if (fallbackPartId && known.has(fallbackPartId)) return fallbackPartId;
  return parts.find(part => !transformed.has(part.id))?.id || [...transformed][0];
}
export function solveSketchConstraints<T extends CadSketch>(sketch:T,maxIterations=80,tolerance=1e-5):T {
  return solveSketchNumerically(sketch,maxIterations,tolerance);
}
export function createCadId():string{return crypto.randomUUID();}
