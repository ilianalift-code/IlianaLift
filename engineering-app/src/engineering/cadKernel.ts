import * as THREE from "three";
import { MeshBVH } from "three-mesh-bvh";
import type { EngineeringPart } from "./engineeringProjectModel";
import { sampleArcCurve, sampleRationalBSpline } from "./sketchCurves";

export type CadPoint = { x: number; y: number };
export type CadGeometryDefinition = {
  kind: "extrude" | "revolve";
  plane: "XY" | "XZ" | "YZ";
  profile: CadPoint[];
  depthMm?: number;
  segments?: number;
  sourceSketchId?: string;
  profileLoops?: CadPoint[][];
  revolveAngleDeg?: number;
  revolveAxis?: { point: { x: number; y: number; z: number }; direction: { x: number; y: number; z: number } };
};
export type CadDimension = { id: string; entityId: string; kind: "length" | "radius" | "diameter"; value: number; driving: boolean; segmentIndex?: number };
export type CadJoint = {
  id: string;
  kind: "fixed" | "revolute" | "slider" | "distance" | "cylindrical" | "screw" | "gear" | "belt" | "planar" | "ball";
  parentPartId: string;
  childPartId: string;
  offset: { x: number; y: number; z: number };
  childOffset?: { x: number; y: number; z: number };
  axis: "x" | "y" | "z";
  value?: number;
  secondaryValue?: number;
  tertiaryValue?: number;
  ratio?: number;
  pitchMm?: number;
  rotationOffset?: { x: number; y: number; z: number };
  motionDriven?: boolean;
};
export type CadSolveStatus = {
  state: "under-constrained" | "fully-constrained" | "over-constrained" | "inconsistent";
  converged: boolean;
  degreesOfFreedom: number;
  equationCount: number;
  jacobianRank: number;
  residual: number;
  iterations: number;
  message: string;
  redundantEquations?: number;
};
export type CadKernelSketch = {
  id: string; name: string; plane: "XY" | "XZ" | "YZ"; offsetMm?: number;
  entities: Array<{ id: string; kind: "polyline" | "circle" | "ellipse" | "arc" | "spline"; points: CadPoint[]; radius?: number; minorRadius?: number; startAngleRad?: number; endAngleRad?: number; degree?: number; weights?: number[]; knots?: number[]; dimensionMm?: number; closed?: boolean }>;
  constraints: Array<{ id: string; kind: string; entityIds: string[]; value?: number; segmentIndex?: number; secondSegmentIndex?: number; pointIndex?: number; secondPointIndex?: number; reference?: { points: CadPoint[]; radius?: number; minorRadius?: number; startAngleRad?: number; endAngleRad?: number } }>;
  dimensions?: CadDimension[];
  solverStatus?: CadSolveStatus;
};
type Variable = { entityId: string; pointIndex: number; axis: "x" | "y" | "radius" | "minorRadius" | "startAngle" | "endAngle" };
type SketchEntity = CadKernelSketch["entities"][number];

const cloneSketch = <T extends CadKernelSketch>(sketch: T): T => ({
  ...sketch,
  entities: sketch.entities.map(e => ({ ...e, points: e.points.map(p => ({ ...p })), weights: e.weights ? [...e.weights] : undefined, knots: e.knots ? [...e.knots] : undefined })),
  constraints: sketch.constraints.map(c => ({ ...c, entityIds: [...c.entityIds], reference: c.reference ? { ...c.reference, points: c.reference.points.map(p => ({ ...p })) } : undefined })),
  dimensions: (sketch.dimensions || []).map(d => ({ ...d })),
});
const distance = (a: CadPoint, b: CadPoint) => Math.hypot(b.x-a.x,b.y-a.y);
const sampledLength = (entity:SketchEntity,segments=128) => {const points=sampleSketchEntity(entity,segments);return points.slice(1).reduce((sum,point,index)=>sum+distance(points[index],point),0);};
function sketchEntityMidpoint(entity: SketchEntity, segmentIndex?: number): CadPoint | null {
  if ((entity.kind === "arc" || entity.kind === "spline") && segmentIndex === undefined) {
    const points = sampleSketchEntity(entity, 128);
    return points.length ? points[Math.floor((points.length - 1) / 2)] : null;
  }
  const segment = segmentAt(entity, segmentIndex);
  return segment ? { x: (segment[0].x + segment[1].x) / 2, y: (segment[0].y + segment[1].y) / 2 } : null;
}
function sketchEntityLength(entity: SketchEntity, segmentIndex?: number): number | null {
  if ((entity.kind === "arc" || entity.kind === "spline") && segmentIndex === undefined) return sampledLength(entity);
  const segment = segmentAt(entity, segmentIndex);
  return segment ? distance(segment[0], segment[1]) : null;
}
const clampIndex = (index: number, length: number) => Math.max(0, Math.min(Math.max(0,length-1), Math.floor(index)));
function pointAt(entity: SketchEntity, index?: number): CadPoint | undefined {
  if (!entity.points.length) return undefined;
  return entity.points[clampIndex(index ?? 0,entity.points.length)];
}
function constraintPointAt(entity:SketchEntity,index?:number):CadPoint|undefined {
  if(entity.kind==="arc"){
    const points=sampleSketchEntity(entity,128);
    if(!points.length)return undefined;
    if(index===undefined||index===0)return points[0];
    if(index===1)return points[points.length-1];
  }
  if(entity.kind==="spline"){
    const points=sampleSketchEntity(entity,128);
    if(!points.length)return undefined;
    if(index===undefined||index===0)return points[0];
    if(index===entity.points.length-1)return points[points.length-1];
  }
  return pointAt(entity,index);
}
function directionSegmentAt(entity:SketchEntity,index?:number):[CadPoint,CadPoint]|null {
  if(entity.kind==="arc"||entity.kind==="spline"){
    const sampled=sampleSketchEntity(entity,128);
    if(sampled.length<2)return null;
    const i=index===undefined?0:clampIndex(index,sampled.length-1);
    return [sampled[i],sampled[i+1]];
  }
  return segmentAt(entity,index);
}
function segmentAt(entity: SketchEntity, index?: number): [CadPoint,CadPoint] | null {
  if (entity.kind === "polyline") {
    if (entity.points.length < 2) return null;
    if (index !== undefined) { const i=clampIndex(index,entity.points.length); return [entity.points[i],entity.points[(i+1)%entity.points.length]]; }
    return entity.closed ? [entity.points[entity.points.length-1],entity.points[0]] : [entity.points[0],entity.points[entity.points.length-1]];
  }
  if (entity.kind === "arc" || entity.kind === "spline") {
    const sampled=sampleSketchEntity(entity,128); if(sampled.length<2)return null;
    if(index!==undefined){const i=clampIndex(index,sampled.length-1);return [sampled[i],sampled[i+1]];}
    return [sampled[0],sampled[sampled.length-1]];
  }
  return null;
}
const wrapAngle=(value:number)=>{while(value>Math.PI)value-=Math.PI*2;while(value< -Math.PI)value+=Math.PI*2;return value;};
const angleOnArc=(entity:SketchEntity,angle:number)=>{if(entity.kind!=="arc")return true;const start=entity.startAngleRad||0,sweep=(entity.endAngleRad??Math.PI)-start;if(Math.abs(sweep)>=Math.PI*2-1e-8)return true;const positive=(value:number)=>((value%(Math.PI*2))+Math.PI*2)%(Math.PI*2);const delta=sweep>=0?positive(angle-start):positive(start-angle);return delta<=Math.abs(sweep)+1e-6;};
type SketchSegment = { start: CadPoint; end: CadPoint };
function sketchSegments(entity: SketchEntity, sampleCount = 64, selectedIndex?: number): SketchSegment[] {
  const points = sampleSketchEntity(entity, sampleCount);
  if (points.length < 2) return [];
  const segments: SketchSegment[] = [];
  for (let index = 0; index + 1 < points.length; index++) segments.push({ start: points[index], end: points[index + 1] });
  if (entity.kind === "circle" || entity.kind === "ellipse" || (entity.kind === "polyline" && entity.closed)) {
    segments.push({ start: points[points.length - 1], end: points[0] });
  }
  const usable = segments.filter(segment => distance(segment.start, segment.end) > 1e-10);
  if (selectedIndex === undefined) return usable;
  const index = clampIndex(selectedIndex, usable.length);
  return usable[index] ? [usable[index]] : [];
}
function closestPointOnSegment(point: CadPoint, segment: SketchSegment): CadPoint {
  const dx = segment.end.x - segment.start.x, dy = segment.end.y - segment.start.y;
  const lengthSquared = dx * dx + dy * dy;
  const t = lengthSquared > 1e-20
    ? Math.max(0, Math.min(1, ((point.x - segment.start.x) * dx + (point.y - segment.start.y) * dy) / lengthSquared))
    : 0;
  return { x: segment.start.x + t * dx, y: segment.start.y + t * dy };
}
function segmentIntersection(a: CadPoint, b: CadPoint, c: CadPoint, d: CadPoint): CadPoint | null {
  const rx = b.x - a.x, ry = b.y - a.y, sx = d.x - c.x, sy = d.y - c.y;
  const denominator = rx * sy - ry * sx;
  if (Math.abs(denominator) < 1e-12) return null;
  const qx = c.x - a.x, qy = c.y - a.y;
  const t = (qx * sy - qy * sx) / denominator;
  const u = (qx * ry - qy * rx) / denominator;
  if (t < -1e-9 || t > 1 + 1e-9 || u < -1e-9 || u > 1 + 1e-9) return null;
  return { x: a.x + Math.max(0, Math.min(1, t)) * rx, y: a.y + Math.max(0, Math.min(1, t)) * ry };
}
function closestCurveContact(first: SketchEntity, second: SketchEntity, firstSegmentIndex?: number, secondSegmentIndex?: number): { gap: number; tangentCross: number } | null {
  const firstSegments = sketchSegments(first, 64, firstSegmentIndex), secondSegments = sketchSegments(second, 64, secondSegmentIndex);
  let best: { gap: number; tangentCross: number } | null = null;
  for (const a of firstSegments) for (const b of secondSegments) {
    const dxA = a.end.x - a.start.x, dyA = a.end.y - a.start.y;
    const dxB = b.end.x - b.start.x, dyB = b.end.y - b.start.y;
    const lenA = Math.hypot(dxA, dyA), lenB = Math.hypot(dxB, dyB);
    if (lenA < 1e-10 || lenB < 1e-10) continue;
    const intersection = segmentIntersection(a.start, a.end, b.start, b.end);
    let gap: number;
    if (intersection) {
      gap = 0;
    } else {
      const candidates = [
        [a.start, closestPointOnSegment(a.start, b)],
        [a.end, closestPointOnSegment(a.end, b)],
        [closestPointOnSegment(b.start, a), b.start],
        [closestPointOnSegment(b.end, a), b.end],
      ] as Array<[CadPoint, CadPoint]>;
      gap = Math.min(...candidates.map(([left, right]) => distance(left, right)));
    }
    const tangentCross = (dxA * dyB - dyA * dxB) / (lenA * lenB);
    if (!best || gap < best.gap) best = { gap, tangentCross };
  }
  return best;
}

function constraintResiduals(sketch: CadKernelSketch): number[] {
  const byId = new Map(sketch.entities.map(entity => [entity.id, entity]));
  const values: number[] = [];
  const invalid=()=>values.push(1e3);
  for (const constraint of sketch.constraints) {
    const first=byId.get(constraint.entityIds[0]);
    const second=byId.get(constraint.entityIds[1]);
    if(!first){invalid();continue;}
    const p1=pointAt(first,constraint.pointIndex ?? (constraint.kind==="coincident" ? first.points.length-1 : 0));
    const p2=second?pointAt(second,constraint.secondPointIndex ?? 0):undefined;
    const s1=segmentAt(first,constraint.segmentIndex);
    const d1=directionSegmentAt(first,constraint.segmentIndex);
    const d2=second?directionSegmentAt(second,constraint.secondSegmentIndex):null;
    switch(constraint.kind){
      case "horizontal": values.push(d1?d1[1].y-d1[0].y:1e3);break;
      case "vertical": values.push(d1?d1[1].x-d1[0].x:1e3);break;
      case "coincident":
      case "point-coincident":{
        const a=constraintPointAt(first,constraint.pointIndex??(first.points.length-1)),b=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(a&&b)values.push(a.x-b.x,a.y-b.y);else invalid();break;
      }
      case "concentric":
        if(second&&["circle","ellipse","arc"].includes(first.kind)&&["circle","ellipse","arc"].includes(second.kind)&&p1&&p2)values.push(p1.x-p2.x,p1.y-p2.y);else invalid();break;
      case "parallel":
        if(d1&&d2){const a=d1[1].x-d1[0].x,b=d1[1].y-d1[0].y,c=d2[1].x-d2[0].x,d=d2[1].y-d2[0].y;values.push((a*d-b*c)/Math.max(1e-9,distance(d1[0],d1[1])*distance(d2[0],d2[1])));}else invalid();break;
      case "perpendicular":
        if(d1&&d2){const a=d1[1].x-d1[0].x,b=d1[1].y-d1[0].y,c=d2[1].x-d2[0].x,d=d2[1].y-d2[0].y;values.push((a*c+b*d)/Math.max(1e-9,distance(d1[0],d1[1])*distance(d2[0],d2[1])));}else invalid();break;
      case "equal":{
        const firstLength=sketchEntityLength(first,constraint.segmentIndex);
        const secondLength=second?sketchEntityLength(second,constraint.secondSegmentIndex):null;
        if(firstLength!==null&&secondLength!==null)values.push(firstLength-secondLength);
        else if(second&&["circle","ellipse","arc"].includes(first.kind)&&["circle","ellipse","arc"].includes(second.kind))values.push((first.radius||0)-(second.radius||0));
        else invalid();break;
      }
      case "equal-radius":
        if(second&&["circle","ellipse","arc"].includes(first.kind)&&["circle","ellipse","arc"].includes(second.kind))values.push((first.radius||0)-(second.radius||0));else invalid();break;
      case "tangent":{
        if(!second){invalid();break;}
        const contact=closestCurveContact(first,second,constraint.segmentIndex,constraint.secondSegmentIndex);
        if(contact)values.push(contact.gap,contact.tangentCross);
        else invalid();
        break;
      }
      case "horizontal-distance": values.push(s1?(s1[1].x-s1[0].x)-(constraint.value||0):1e3);break;
      case "vertical-distance": values.push(s1?(s1[1].y-s1[0].y)-(constraint.value||0):1e3);break;
      case "angle":
        if(d1&&d2)values.push(wrapAngle(Math.atan2(d2[1].y-d2[0].y,d2[1].x-d2[0].x)-Math.atan2(d1[1].y-d1[0].y,d1[1].x-d1[0].x)-(constraint.value??90)*Math.PI/180));else invalid();break;
      case "midpoint":{
        const midpoint=sketchEntityMidpoint(first,constraint.segmentIndex);
        const target=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(midpoint&&target)values.push(midpoint.x-target.x,midpoint.y-target.y);else invalid();break;
      }
      case "point-on-line":{
        const target=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(s1&&target){const dx=s1[1].x-s1[0].x,dy=s1[1].y-s1[0].y;values.push((dx*(target.y-s1[0].y)-dy*(target.x-s1[0].x))/Math.max(1e-9,Math.hypot(dx,dy)));}else invalid();break;
      }
      case "point-distance":{
        const a=constraintPointAt(first,constraint.pointIndex),b=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(a&&b)values.push(distance(a,b)-(constraint.value||0));else invalid();break;
      }
      case "x-distance":{
        const a=constraintPointAt(first,constraint.pointIndex),b=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(a&&b)values.push((b.x-a.x)-(constraint.value||0));else invalid();break;
      }
      case "y-distance":{
        const a=constraintPointAt(first,constraint.pointIndex),b=second?constraintPointAt(second,constraint.secondPointIndex):undefined;
        if(a&&b)values.push((b.y-a.y)-(constraint.value||0));else invalid();break;
      }
      case "distance": values.push(s1?((first.kind==="arc"||first.kind==="spline")&&constraint.segmentIndex===undefined?sampledLength(first):distance(s1[0],s1[1]))-(constraint.value||0):1e3);break;
      case "radius":
        values.push(["circle","ellipse","arc"].includes(first.kind)?(first.radius||0)-(constraint.value||0):1e3);break;
      case "diameter":
        values.push(["circle","ellipse","arc"].includes(first.kind)?2*(first.radius||0)-(constraint.value||0):1e3);break;
      case "minor-radius": values.push(first.kind==="ellipse"?(first.minorRadius||0)-(constraint.value||0):1e3);break;
      case "ellipse-ratio":
        values.push(first.kind==="ellipse"&&(first.radius||0)>1e-9?(first.minorRadius||0)/(first.radius||1)-(constraint.value||0):1e3);break;
      case "point-on-ellipse":{
        const ellipse=first.kind==="ellipse"?first:second?.kind==="ellipse"?second:undefined;
        const pt=ellipse===first&&second?constraintPointAt(second,constraint.secondPointIndex):constraintPointAt(first,constraint.pointIndex);
        if(ellipse&&pt){const center=ellipse.points[0],rx=Math.max(1e-9,ellipse.radius||0),ry=Math.max(1e-9,ellipse.minorRadius||0);values.push(((pt.x-center.x)/rx)**2+((pt.y-center.y)/ry)**2-1);}else invalid();break;
      }
      case "point-on-circle":{
        const circle=first.kind==="circle"||first.kind==="arc"?first:second?.kind==="circle"||second?.kind==="arc"?second:undefined;
        const pt=circle===first&&second?constraintPointAt(second,constraint.secondPointIndex):constraintPointAt(first,constraint.pointIndex);
        if(circle&&pt){values.push(distance(circle.points[0],pt)-(circle.radius||0));if(circle.kind==="arc")values.push(angleOnArc(circle,Math.atan2(pt.y-circle.points[0].y,pt.x-circle.points[0].x))?0:1e3);}else invalid();break;
      }
      case "fixed":{
        const reference=constraint.reference;
        if(!reference||reference.points.length!==first.points.length){invalid();break;}
        first.points.forEach((point,index)=>values.push(point.x-reference.points[index].x,point.y-reference.points[index].y));
        if(reference.radius!==undefined)values.push((first.radius||0)-reference.radius);
        if(reference.minorRadius!==undefined)values.push((first.minorRadius||0)-reference.minorRadius);
        if(reference.startAngleRad!==undefined)values.push((first.startAngleRad||0)-reference.startAngleRad);
        if(reference.endAngleRad!==undefined)values.push((first.endAngleRad??Math.PI)-reference.endAngleRad);
        break;
      }
      case "lock-point":{
        const reference=constraint.reference?.points?.[0],locked=constraintPointAt(first,constraint.pointIndex);
        if(locked&&reference)values.push(locked.x-reference.x,locked.y-reference.y);else invalid();break;
      }
      default: invalid();
    }
  }
  for(const dimension of sketch.dimensions||[]){
    if(!dimension.driving)continue;
    const entity=byId.get(dimension.entityId);
    if(!entity){invalid();continue;}
    if(dimension.kind==="radius"||dimension.kind==="diameter"){
      if(entity.kind!=="circle"&&entity.kind!=="ellipse"&&entity.kind!=="arc"){invalid();continue;}
      const radius=entity.radius||0;
      values.push((dimension.kind==="diameter"?radius*2:radius)-dimension.value);
    }else{
      const segment=dimension.segmentIndex===undefined&&(entity.kind==="arc"||entity.kind==="spline")?null:segmentAt(entity,dimension.segmentIndex);
      const points=sampleSketchEntity(entity,128);
      const measured=segment?distance(segment[0],segment[1]):points.slice(1).reduce((sum,point,index)=>sum+distance(points[index],point),0);
      values.push(Number.isFinite(measured)&&measured>0?measured-dimension.value:1e3);
    }
  }
  return values;
}
function solveLinear(a:number[][],b:number[]):number[]|null{
  const n=b.length,m=a.map((row,index)=>[...row,b[index]]);
  for(let col=0;col<n;col++){
    let pivot=col;
    for(let row=col+1;row<n;row++)if(Math.abs(m[row][col])>Math.abs(m[pivot][col]))pivot=row;
    if(!Number.isFinite(m[pivot][col])||Math.abs(m[pivot][col])<1e-14)return null;
    [m[col],m[pivot]]=[m[pivot],m[col]];
    const divisor=m[col][col];
    for(let j=col;j<=n;j++)m[col][j]/=divisor;
    for(let row=0;row<n;row++)if(row!==col){const factor=m[row][col];for(let j=col;j<=n;j++)m[row][j]-=factor*m[col][j];}
  }
  const solution=m.map(row=>row[n]);
  return solution.every(Number.isFinite)?solution:null;
}
function matrixRank(input:number[][],epsilon=1e-8):number{
  if(!input.length||!input[0]?.length)return 0;
  const a=input.map(row=>[...row]);let rank=0,row=0;
  const scale=Math.max(1,...a.flat().map(value=>Math.abs(value)));
  for(let col=0;col<a[0].length&&row<a.length;col++){
    let pivot=row;
    for(let candidate=row+1;candidate<a.length;candidate++)if(Math.abs(a[candidate][col])>Math.abs(a[pivot][col]))pivot=candidate;
    if(Math.abs(a[pivot][col])<=epsilon*scale)continue;
    [a[row],a[pivot]]=[a[pivot],a[row]];
    const divisor=a[row][col];
    for(let j=col;j<a[row].length;j++)a[row][j]/=divisor;
    for(let candidate=0;candidate<a.length;candidate++)if(candidate!==row){const factor=a[candidate][col];for(let j=col;j<a[candidate].length;j++)a[candidate][j]-=factor*a[row][j];}
    rank++;row++;
  }
  return rank;
}
function matrixConditionRatio(input: number[][]): number {
  const rowCount = input.length, columnCount = input[0]?.length || 0;
  if (!rowCount || !columnCount) return 1;
  const normalized = input.map(row => {
    const length = Math.sqrt(row.reduce((sum, value) => sum + value * value, 0));
    return row.map(value => value / Math.max(length, 1e-12));
  });
  const gram = Array.from({ length: rowCount }, (_, i) => Array.from({ length: rowCount }, (_, j) =>
    normalized[i].reduce((sum, value, k) => sum + value * normalized[j][k], 0)
  ));
  for (let iteration = 0; iteration < Math.min(1500, rowCount * rowCount * 30); iteration++) {
    let p = 0, q = 0, largest = 0;
    for (let i = 0; i < rowCount; i++) for (let j = i + 1; j < rowCount; j++) {
      if (Math.abs(gram[i][j]) > largest) { largest = Math.abs(gram[i][j]); p = i; q = j; }
    }
    if (largest < 1e-12) break;
    const angle = 0.5 * Math.atan2(2 * gram[p][q], gram[q][q] - gram[p][p]);
    const c = Math.cos(angle), s = Math.sin(angle);
    const app = gram[p][p], aqq = gram[q][q], apq = gram[p][q];
    gram[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq;
    gram[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq;
    gram[p][q] = gram[q][p] = 0;
    for (let k = 0; k < rowCount; k++) if (k !== p && k !== q) {
      const akp = gram[k][p], akq = gram[k][q];
      gram[k][p] = gram[p][k] = c * akp - s * akq;
      gram[k][q] = gram[q][k] = s * akp + c * akq;
    }
  }
  const eigenvalues = gram.map((row, index) => Math.max(0, row[index]));
  const largest = Math.max(...eigenvalues);
  const smallest = Math.min(...eigenvalues);
  return largest > 1e-14 ? Math.sqrt(smallest / largest) : 0;
}

export function solveSketchNumerically<T extends CadKernelSketch>(source:T,maxIterations=100,tolerance=1e-5):T{
  const sketch=cloneSketch(source);
  const vars:Variable[]=[];
  for(const entity of sketch.entities){
    entity.points.forEach((_,pointIndex)=>{vars.push({entityId:entity.id,pointIndex,axis:"x"},{entityId:entity.id,pointIndex,axis:"y"});});
    if(entity.kind==="circle"||entity.kind==="arc")vars.push({entityId:entity.id,pointIndex:0,axis:"radius"});
    if(entity.kind==="arc")vars.push({entityId:entity.id,pointIndex:0,axis:"startAngle"},{entityId:entity.id,pointIndex:0,axis:"endAngle"});
    if(entity.kind==="ellipse")vars.push({entityId:entity.id,pointIndex:0,axis:"radius"},{entityId:entity.id,pointIndex:0,axis:"minorRadius"});
  }
  const byId=new Map(sketch.entities.map(entity=>[entity.id,entity]));
  const get=(variable:Variable)=>{const entity=byId.get(variable.entityId)!;if(variable.axis==="radius")return entity.radius||0;if(variable.axis==="minorRadius")return entity.minorRadius||0;if(variable.axis==="startAngle")return entity.startAngleRad||0;if(variable.axis==="endAngle")return entity.endAngleRad??Math.PI;return entity.points[variable.pointIndex][variable.axis];};
  const set=(variable:Variable,value:number)=>{
    const entity=byId.get(variable.entityId)!;
    if(variable.axis==="radius")entity.radius=Math.max(1e-8,value);
    else if(variable.axis==="minorRadius")entity.minorRadius=Math.max(1e-8,value);
    else if(variable.axis==="startAngle")entity.startAngleRad=value;
    else if(variable.axis==="endAngle")entity.endAngleRad=value;
    else entity.points[variable.pointIndex][variable.axis]=value;
  };
  const coordinates=sketch.entities.flatMap(entity=>entity.points.flatMap(point=>[point.x,point.y]));
  const xValues=coordinates.filter((_,index)=>index%2===0),yValues=coordinates.filter((_,index)=>index%2===1);
  const minX=xValues.length?Math.min(...xValues):0,maxX=xValues.length?Math.max(...xValues):0;
  const minY=yValues.length?Math.min(...yValues):0,maxY=yValues.length?Math.max(...yValues):0;
  const radii=sketch.entities.flatMap(entity=>[entity.radius||0,entity.minorRadius||0]);
  const scale=Math.max(1,maxX-minX,maxY-minY,...radii);
  const evaluate=()=>constraintResiduals(sketch);
  let residuals=evaluate(),iteration=0,damping=1e-3;
  const norm=(values:number[])=>Math.sqrt(values.reduce((sum,value)=>sum+value*value,0));
  let score=norm(residuals);
  for(iteration=0;iteration<maxIterations&&score>tolerance&&vars.length&&residuals.length;iteration++){
    const jacobian=Array.from({length:residuals.length},()=>new Array(vars.length).fill(0));
    for(let column=0;column<vars.length;column++){
      const variable=vars[column],original=get(variable),h=Math.max(1e-6,Math.abs(original)*1e-6,scale*1e-7);
      set(variable,original+h);const plus=evaluate();
      set(variable,original-h);const minus=evaluate();
      set(variable,original);
      for(let row=0;row<residuals.length;row++)jacobian[row][column]=((plus[row]??residuals[row])-(minus[row]??residuals[row]))/(2*h)*scale;
    }
    const normal=Array.from({length:vars.length},()=>new Array(vars.length).fill(0));
    const gradient=new Array(vars.length).fill(0);
    for(let i=0;i<vars.length;i++){
      for(let row=0;row<residuals.length;row++)gradient[i]+=jacobian[row][i]*residuals[row];
      for(let j=0;j<vars.length;j++)for(let row=0;row<residuals.length;row++)normal[i][j]+=jacobian[row][i]*jacobian[row][j];
      normal[i][i]+=damping*Math.max(1,normal[i][i]);
    }
    const delta=solveLinear(normal,gradient.map(value=>-value));
    if(!delta){damping=Math.min(1e12,damping*10);if(damping>=1e12)break;continue;}
    const before=vars.map(get);
    let accepted=false,step=1;
    for(let attempt=0;attempt<12;attempt++,step*=.5){
      vars.forEach((variable,index)=>set(variable,before[index]+Math.max(-scale*.5,Math.min(scale*.5,delta[index]*scale*step))));
      const next=evaluate(),nextScore=norm(next);
      if(Number.isFinite(nextScore)&&nextScore<score-1e-12){
        residuals=next;score=nextScore;accepted=true;damping=Math.max(1e-12,damping*.35);break;
      }
    }
    if(!accepted){vars.forEach((variable,index)=>set(variable,before[index]));damping=Math.min(1e12,damping*10);if(damping>=1e12)break;}
  }
  residuals=evaluate();
  const maxResidual=residuals.reduce((maximum,value)=>Math.max(maximum,Math.abs(value)),0);
  const finalJacobian=Array.from({length:residuals.length},()=>new Array(vars.length).fill(0));
  for(let column=0;column<vars.length;column++){
    const variable=vars[column],original=get(variable),h=Math.max(1e-6,Math.abs(original)*1e-6,scale*1e-7);
    set(variable,original+h);const plus=evaluate();
    set(variable,original-h);const minus=evaluate();
    set(variable,original);
    for(let row=0;row<residuals.length;row++)finalJacobian[row][column]=((plus[row]??residuals[row])-(minus[row]??residuals[row]))/(2*h)*scale;
  }
  const rank=matrixRank(finalJacobian),degreesOfFreedom=Math.max(0,vars.length-rank),redundantEquations=Math.max(0,residuals.length-rank);
  const converged=maxResidual<=tolerance;
  const state:CadSolveStatus["state"]=!converged?"inconsistent":redundantEquations>0?"over-constrained":degreesOfFreedom===0?"fully-constrained":"under-constrained";
  const messages={
    "under-constrained":"قیود همگرا شده‌اند؛ مدل هنوز درجات آزادی دارد.",
    "fully-constrained":"مدل با تلرانس عددی کاملاً مقید شده است.",
    "over-constrained":"مدل همگرا شده اما قیود افزونه یا بیش‌ازحد تعریف شده‌اند.",
    "inconsistent":"حل‌گر به تلرانس نرسید؛ قیود متناقض، تکین یا نیازمند مقداردهی اولیه بهتر هستند."
  };
  return {...sketch,solverStatus:{state,converged,degreesOfFreedom,equationCount:residuals.length,jacobianRank:rank,residual:maxResidual,iterations:iteration,redundantEquations,message:messages[state]}} as T;
}
export type CadJointIssue = { jointId: string; code: "missing-part" | "self-link" | "duplicate-parent" | "cycle"; message: string };

export function validateCadJoints(parts: EngineeringPart[], joints: CadJoint[]): CadJointIssue[] {
  const partIds = new Set(parts.map(part => part.id));
  const issues: CadJointIssue[] = [];
  const seenIds = new Set<string>();
  for (const joint of joints) {
    if (!partIds.has(joint.parentPartId) || !partIds.has(joint.childPartId)) {
      issues.push({ jointId: joint.id, code: "missing-part", message: "قطعه والد یا فرزند اتصال در مدل موجود نیست." });
      continue;
    }
    if (joint.parentPartId === joint.childPartId) {
      issues.push({ jointId: joint.id, code: "self-link", message: "یک قطعه نمی‌تواند به خودش متصل شود." });
      continue;
    }
    if (seenIds.has(joint.id)) {
      issues.push({ jointId: joint.id, code: "duplicate-parent", message: "شناسه اتصال تکراری است و باید یکتا باشد." });
      continue;
    }
    seenIds.add(joint.id);
    if (![joint.offset.x, joint.offset.y, joint.offset.z].every(Number.isFinite)) {
      issues.push({ jointId: joint.id, code: "duplicate-parent", message: "مختصات آفست اتصال باید عددی و متناهی باشد." });
    }
    if (joint.childOffset && ![joint.childOffset.x, joint.childOffset.y, joint.childOffset.z].every(Number.isFinite)) {
      issues.push({ jointId: joint.id, code: "duplicate-parent", message: "مختصات آفست محور روی قطعه فرزند باید عددی و متناهی باشد." });
    }
    if (joint.value !== undefined && !Number.isFinite(joint.value)) {
      issues.push({ jointId: joint.id, code: "duplicate-parent", message: "پارامتر حرکتی اتصال معتبر نیست." });
    }
  }
  // Closed loops and multiple constraints between the same pair are intentionally
  // retained for the numerical solver; rank and residual diagnostics decide whether
  // they are redundant, solvable, or contradictory.
  return issues;
}

export type CadJointResidual = { jointId: string; residual: number; state: "satisfied" | "violated" };
export type CadLoopDiagnostic = { jointIds: string[]; residual: number; state: "satisfied" | "inconsistent" };
export type CadKinematicStatus = { solved: boolean; jointCount: number; movableDof: number; issues: CadJointIssue[]; message: string; equationCount?: number; redundantEquations?: number; constraintState?: "under-constrained" | "fully-constrained" | "redundant" | "inconsistent"; jointDiagnostics?: CadJointResidual[]; referenceMobility?: { expected: number; observed: number; matches: boolean; jointKind: CadJoint["kind"] }; mechanismDiagnostics?: { componentCount: number; independentLoopCount: number; loops: CadLoopDiagnostic[]; fourBarCandidates: Array<{ partIds: string[]; jointIds: string[]; expectedPlanarDof: number; observedDof: number; matches: boolean }> }; singularity?: { state: "regular" | "near-singular" | "singular" | "indeterminate"; currentRank: number; perturbedRank: number; rankDrop: number; conditionRatio: number } };

export function applyCadJoints(parts: EngineeringPart[], joints: CadJoint[]): EngineeringPart[] {
  const result = parts.map(part => ({ ...part }));
  const byId = new Map(result.map(part => [part.id, part]));
  const issues = validateCadJoints(result, joints);
  const invalid = new Set(issues.map(issue => issue.jointId));
  const pending = joints.filter(joint => !invalid.has(joint.id));
  const rootQuaternion = (part: EngineeringPart) => new THREE.Quaternion().setFromEuler(
    new THREE.Euler(part.rotationX || 0, part.rotationY || 0, part.rotationZ || 0, "XYZ")
  );
  while (pending.length) {
    const index = pending.findIndex(joint => !pending.some(other => other.childPartId === joint.parentPartId));
    if (index < 0) break;
    const [joint] = pending.splice(index, 1);
    const parent = byId.get(joint.parentPartId), child = byId.get(joint.childPartId);
    if (!parent || !child) continue;
    const parentQ = rootQuaternion(parent);
    const localOffset = new THREE.Vector3(joint.offset.x, joint.offset.y, joint.offset.z);
    const axis = new THREE.Vector3(joint.axis === "x" ? 1 : 0, joint.axis === "y" ? 1 : 0, joint.axis === "z" ? 1 : 0).normalize();
    const localRotation = new THREE.Quaternion().setFromEuler(new THREE.Euler(
      joint.rotationOffset?.x || 0, joint.rotationOffset?.y || 0, joint.rotationOffset?.z || 0, "XYZ"
    ));
    if (joint.kind === "slider" || joint.kind === "cylindrical") localOffset.add(axis.clone().multiplyScalar(joint.value || 0));
    if (joint.kind === "screw") localOffset.add(axis.clone().multiplyScalar((joint.pitchMm || 0) * (joint.value || 0) / (Math.PI * 2)));
    if (joint.kind === "planar") { const u = Math.abs(axis.x) > .5 ? new THREE.Vector3(0,1,0) : new THREE.Vector3(1,0,0); const v = new THREE.Vector3().crossVectors(axis,u).normalize(); localOffset.add(u.multiplyScalar(joint.value || 0)).add(v.multiplyScalar(joint.secondaryValue || 0)); }
    if (joint.kind === "distance") {
      const length = localOffset.length();
      if (length > 1e-9) localOffset.multiplyScalar((joint.value || 0) / length);
    }
    const worldOffset = localOffset.applyQuaternion(parentQ);
    const childPosition = new THREE.Vector3(parent.x, parent.y, parent.z).add(worldOffset);
    let childQ = parentQ.clone().multiply(localRotation);
    if (joint.kind === "revolute" || joint.kind === "cylindrical" || joint.kind === "screw") {
      const angle = joint.kind === "cylindrical" ? (joint.secondaryValue || 0) : (joint.value || 0);
      childQ = parentQ.clone().multiply(new THREE.Quaternion().setFromAxisAngle(axis, angle)).multiply(localRotation);
    }
    if (joint.kind === "ball") {
      const ballRotation = new THREE.Quaternion().setFromEuler(new THREE.Euler(joint.value || 0, joint.secondaryValue || 0, joint.tertiaryValue || 0, "XYZ"));
      childQ = parentQ.clone().multiply(ballRotation).multiply(localRotation);
    }
    if (joint.kind === "gear" || joint.kind === "belt") {
      const parentEuler = new THREE.Euler().setFromQuaternion(parentQ, "XYZ");
      const parentAngle = joint.axis === "x" ? parentEuler.x : joint.axis === "y" ? parentEuler.y : parentEuler.z;
      const ratio = Number.isFinite(joint.ratio) ? Number(joint.ratio) : 1;
      childQ = new THREE.Quaternion().setFromAxisAngle(axis, -ratio * parentAngle + (joint.value || 0)).multiply(localRotation);
    }
    child.x = childPosition.x; child.y = childPosition.y; child.z = childPosition.z;
    const euler = new THREE.Euler().setFromQuaternion(childQ, "XYZ");
    child.rotationX = euler.x; child.rotationY = euler.y; child.rotationZ = euler.z;
  }
  return result;
}

function analyzeAssemblyGraph(parts: EngineeringPart[], joints: CadJoint[], jointDiagnostics: CadJointResidual[], dof: number) {
  const parent = new Map(parts.map(part => [part.id, part.id]));
  const find = (id: string): string => { const p = parent.get(id); if (!p || p === id) return id; const root = find(p); parent.set(id, root); return root; };
  const tree = new Map<string, Array<{ partId: string; jointId: string }>>(parts.map(part => [part.id, []]));
  const loops: CadLoopDiagnostic[] = [];
  const pathBetween = (start: string, end: string): string[] => {
    const queue: Array<{ id: string; joints: string[] }> = [{ id: start, joints: [] }], visited = new Set([start]);
    while (queue.length) { const item = queue.shift()!; if (item.id === end) return item.joints;
      for (const edge of tree.get(item.id) || []) if (!visited.has(edge.partId)) { visited.add(edge.partId); queue.push({ id: edge.partId, joints: [...item.joints, edge.jointId] }); }
    } return [];
  };
  const diagnostics = new Map(jointDiagnostics.map(item => [item.jointId, item]));
  let independentLoopCount = 0;
  for (const joint of joints) {
    if (!parent.has(joint.parentPartId) || !parent.has(joint.childPartId)) continue;
    const a = find(joint.parentPartId), b = find(joint.childPartId);
    if (a !== b) { parent.set(a, b); tree.get(joint.parentPartId)?.push({ partId: joint.childPartId, jointId: joint.id }); tree.get(joint.childPartId)?.push({ partId: joint.parentPartId, jointId: joint.id }); }
    else {
      independentLoopCount++;
      const jointIds = [...pathBetween(joint.parentPartId, joint.childPartId), joint.id];
      const residual = Math.sqrt(jointIds.reduce((sum, id) => sum + (diagnostics.get(id)?.residual || 0) ** 2, 0));
      loops.push({ jointIds, residual, state: residual <= 0.05 ? "satisfied" : "inconsistent" });
    }
  }
  const roots = new Set(parts.map(part => find(part.id)));
  const fourBarCandidates: Array<{ partIds: string[]; jointIds: string[]; expectedPlanarDof: number; observedDof: number; matches: boolean }> = [];
  for (const root of roots) {
    const componentParts = parts.filter(part => find(part.id) === root);
    const componentIds = new Set(componentParts.map(part => part.id));
    const componentJoints = joints.filter(joint => componentIds.has(joint.parentPartId) && componentIds.has(joint.childPartId));
    if (roots.size === 1 && componentParts.length === 4 && componentJoints.length === 4 && componentJoints.every(joint => joint.kind === "revolute")) {
      const worldAxes = componentJoints.map(joint => {
        const parentPart = componentParts.find(part => part.id === joint.parentPartId)!;
        const rotation = new THREE.Quaternion().setFromEuler(new THREE.Euler(parentPart.rotationX || 0, parentPart.rotationY || 0, parentPart.rotationZ || 0, "XYZ"));
        const axis = new THREE.Vector3(joint.axis === "x" ? 1 : 0, joint.axis === "y" ? 1 : 0, joint.axis === "z" ? 1 : 0);
        return axis.applyQuaternion(rotation).normalize();
      });
      const axesParallel = worldAxes.every(axis => Math.abs(axis.dot(worldAxes[0])) >= 0.999);
      if (axesParallel) fourBarCandidates.push({ partIds: componentParts.map(part => part.id), jointIds: componentJoints.map(joint => joint.id), expectedPlanarDof: 1, observedDof: dof, matches: dof === 1 });
    }
  }
  return { componentCount: roots.size, independentLoopCount, loops, fourBarCandidates };
}

export function solveAssemblyKinematics(parts: EngineeringPart[], joints: CadJoint[], anchorPartId?: string, options: { mode?: "spatial" | "planar" } = {}): { parts: EngineeringPart[]; status: CadKinematicStatus & { residual: number; iterations: number; jacobianRank: number; degreesOfFreedom: number } } {
  const result = parts.map(part => ({ ...part }));
  if (!result.length) return { parts: result, status: { solved: true, jointCount: 0, movableDof: 0, issues: [], residual: 0, iterations: 0, jacobianRank: 0, degreesOfFreedom: 0, message: "مونتاژ خالی است." } };
  const byId = new Map(result.map(part => [part.id, part]));
  const issues: CadJointIssue[] = [];
  const valid = joints.filter(joint => {
    if (!byId.has(joint.parentPartId) || !byId.has(joint.childPartId)) {
      issues.push({ jointId: joint.id, code: "missing-part", message: "قطعه والد یا فرزند اتصال در مدل موجود نیست." });
      return false;
    }
    if (joint.parentPartId === joint.childPartId) {
      issues.push({ jointId: joint.id, code: "self-link", message: "یک قطعه نمی‌تواند به خودش متصل شود." });
      return false;
    }
    return true;
  });
  const rootId = anchorPartId && byId.has(anchorPartId) ? anchorPartId : result[0].id;
  type PoseVariable = { partId: string; axis: "x" | "y" | "z" | "rx" | "ry" | "rz" };
  const variables: PoseVariable[] = [];
  for (const part of result) if (part.id !== rootId) {
    variables.push({ partId: part.id, axis: "x" }, { partId: part.id, axis: "y" }, { partId: part.id, axis: "z" },
      { partId: part.id, axis: "rx" }, { partId: part.id, axis: "ry" }, { partId: part.id, axis: "rz" });
  }
  const get = (v: PoseVariable) => {
    const part = byId.get(v.partId)!;
    return v.axis === "x" ? part.x : v.axis === "y" ? part.y : v.axis === "z" ? part.z :
      v.axis === "rx" ? (part.rotationX || 0) : v.axis === "ry" ? (part.rotationY || 0) : (part.rotationZ || 0);
  };
  const set = (v: PoseVariable, value: number) => {
    const part = byId.get(v.partId)!;
    if (v.axis === "x") part.x = value;
    else if (v.axis === "y") part.y = value;
    else if (v.axis === "z") part.z = value;
    else if (v.axis === "rx") part.rotationX = value;
    else if (v.axis === "ry") part.rotationY = value;
    else part.rotationZ = value;
  };
  const poseQuaternion = (part: EngineeringPart) => new THREE.Quaternion().setFromEuler(new THREE.Euler(part.rotationX || 0, part.rotationY || 0, part.rotationZ || 0, "XYZ"));
  const planarMode = options.mode === "planar";
  const residualVector = (sourceJoints: CadJoint[] = valid): number[] => {
    const values: number[] = [];
    if (planarMode && sourceJoints === valid) {
      const anchor = byId.get(rootId)!;
      for (const part of result) if (part.id !== rootId) values.push(part.z - anchor.z, (part.rotationX || 0) - (anchor.rotationX || 0), (part.rotationY || 0) - (anchor.rotationY || 0));
    }
    for (const joint of sourceJoints) {
      const parent = byId.get(joint.parentPartId)!, child = byId.get(joint.childPartId)!;
      const parentQ = poseQuaternion(parent), childQ = poseQuaternion(child);
      const localAxis = new THREE.Vector3(joint.axis === "x" ? 1 : 0, joint.axis === "y" ? 1 : 0, joint.axis === "z" ? 1 : 0);
      const worldAxis = localAxis.clone().applyQuaternion(parentQ).normalize();
      const offset = new THREE.Vector3(joint.offset.x, joint.offset.y, joint.offset.z);
      const basisU = Math.abs(localAxis.x) > .5 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
      const basisV = new THREE.Vector3().crossVectors(localAxis, basisU).normalize();
      if (joint.kind === "slider" || joint.kind === "cylindrical") offset.add(localAxis.clone().multiplyScalar(joint.value || 0));
      if (joint.kind === "screw") offset.add(localAxis.clone().multiplyScalar((joint.pitchMm || 0) * (joint.value || 0) / (Math.PI * 2)));
      if (joint.kind === "planar") offset.add(basisU.clone().multiplyScalar(joint.value || 0)).add(basisV.clone().multiplyScalar(joint.secondaryValue || 0));
      if (joint.kind === "distance") {
        const length = offset.length();
        if (length > 1e-9) offset.multiplyScalar((joint.value || 0) / length);
      }
      const target = new THREE.Vector3(parent.x, parent.y, parent.z).add(offset.applyQuaternion(parentQ));
      const childOffset = new THREE.Vector3(joint.childOffset?.x || 0, joint.childOffset?.y || 0, joint.childOffset?.z || 0);
      const childPivot = new THREE.Vector3(child.x, child.y, child.z).add(childOffset.applyQuaternion(childQ));
      const delta = childPivot.sub(target);
      if (joint.kind === "distance") values.push(delta.length() - (joint.value || 0));
      else if (planarMode && joint.kind === "revolute") values.push(delta.x, delta.y);
      else if (joint.kind === "planar") values.push(delta.dot(worldAxis));
      else if (joint.kind === "cylindrical" || joint.kind === "slider" || joint.kind === "screw") {
        const u = basisU.clone().applyQuaternion(parentQ), v = basisV.clone().applyQuaternion(parentQ);
        values.push(delta.dot(u), delta.dot(v));
      } else values.push(delta.x, delta.y, delta.z);

      if (["fixed", "slider"].includes(joint.kind)) {
        const localRotation = new THREE.Quaternion().setFromEuler(new THREE.Euler(joint.rotationOffset?.x || 0, joint.rotationOffset?.y || 0, joint.rotationOffset?.z || 0, "XYZ"));
        const targetRotation = parentQ.clone().multiply(localRotation);
        const difference = targetRotation.invert().multiply(childQ).normalize();
        values.push(difference.x * 200, difference.y * 200, difference.z * 200);
      } else if (["revolute", "cylindrical", "screw", "planar", "gear", "belt"].includes(joint.kind)) {
        const childAxis = localAxis.clone().applyQuaternion(childQ).normalize();
        const alignment = new THREE.Vector3().crossVectors(worldAxis, childAxis);
        if (!(planarMode && joint.kind === "revolute")) values.push(alignment.x * 200, alignment.y * 200, alignment.z * 200);
        if (joint.kind === "gear" || joint.kind === "belt" || joint.kind === "screw") {
          const relative = parentQ.clone().invert().multiply(childQ).normalize();
          const projection = new THREE.Vector3(relative.x, relative.y, relative.z).dot(localAxis);
          const childAngle = 2 * Math.atan2(projection, relative.w);
          if (joint.kind === "gear" || joint.kind === "belt") {
            const parentEuler = new THREE.Euler().setFromQuaternion(parentQ, "XYZ");
            const parentAngle = joint.axis === "x" ? parentEuler.x : joint.axis === "y" ? parentEuler.y : parentEuler.z;
            const ratio = Number.isFinite(joint.ratio) ? Number(joint.ratio) : 1;
            values.push((childAngle + ratio * parentAngle - (joint.value || 0)) * 100);
          } else {
            values.push((childAngle - (joint.value || 0)) * 100);
          }
        } else if (joint.kind === "revolute" && joint.motionDriven) {
          const localRotation = new THREE.Quaternion().setFromEuler(new THREE.Euler(joint.rotationOffset?.x || 0, joint.rotationOffset?.y || 0, joint.rotationOffset?.z || 0, "XYZ"));
          const targetRotation = parentQ.clone().multiply(localRotation);
          const relative = targetRotation.invert().multiply(childQ).normalize();
          const projection = new THREE.Vector3(relative.x, relative.y, relative.z).dot(localAxis);
          const drivenAngle = 2 * Math.atan2(projection, relative.w);
          values.push((drivenAngle - (joint.value || 0)) * 100);
        }
      }
    }
    return values;
  };
  let residuals = residualVector();
  const norm = (values: number[]) => Math.sqrt(values.reduce((sum, value) => sum + value * value, 0));
  let residual = norm(residuals), iterations = 0, jacobian: number[][] = [];
  const maxIterations = 80, tolerance = 0.05, epsilon = 1e-4;
  let damping = 1e-2;
  const buildJacobian = () => variables.map(variable => {
    const before = get(variable);
    const step = variable.axis === "x" || variable.axis === "y" || variable.axis === "z" ? epsilon : epsilon * 0.1;
    set(variable, before + step); const plus = residualVector();
    set(variable, before - step); const minus = residualVector();
    set(variable, before);
    return residuals.map((value, index) => ((plus[index] ?? value) - (minus[index] ?? value)) / (2 * step));
  });
  for (; iterations < maxIterations && residual > tolerance && variables.length && residuals.length; iterations++) {
    jacobian = buildJacobian();
    const gradient = variables.map((_, i) => residuals.reduce((sum, value, j) => sum + jacobian[i][j] * value, 0));
    const normal = variables.map((_, i) => variables.map((_, k) =>
      residuals.reduce((sum, _value, j) => sum + jacobian[i][j] * jacobian[k][j], 0) +
      (i === k ? damping * Math.max(1, residuals.reduce((sum, _value, j) => sum + jacobian[i][j] ** 2, 0)) : 0)
    ));
    const delta = solveLinear(normal, gradient.map(value => -value));
    if (!delta || delta.some(value => !Number.isFinite(value))) break;
    const before = variables.map(get);
    const limits = variables.map(variable => variable.axis === "x" || variable.axis === "y" || variable.axis === "z" ? 250 : 0.2);
    const scaled = delta.map((value, index) => Math.max(-limits[index], Math.min(limits[index], value)));
    variables.forEach((variable, index) => set(variable, before[index] + scaled[index]));
    const candidate = residualVector(), candidateNorm = norm(candidate);
    if (Number.isFinite(candidateNorm) && candidateNorm < residual) {
      const improvement = residual - candidateNorm;
      residuals = candidate; residual = candidateNorm;
      damping = Math.max(1e-9, damping * (improvement > residual * 0.25 ? 0.35 : 0.7));
    } else {
      variables.forEach((variable, index) => set(variable, before[index]));
      damping = Math.min(1e9, damping * 8);
      if (damping >= 1e8) break;
    }
  }
  residuals = residualVector(); residual = norm(residuals);
  jacobian = variables.map(variable => {
    const before = get(variable); set(variable, before + epsilon);
    const shifted = residualVector(); set(variable, before);
    return residuals.map((value, index) => ((shifted[index] ?? value) - value) / epsilon);
  });
  const rows = residuals.map((_, row) => variables.map((_, column) => jacobian[column]?.[row] || 0));
  const rank = matrixRank(rows), degreesOfFreedom = Math.max(0, variables.length - rank);
  const equationCount = residuals.length;
  const redundantEquations = Math.max(0, equationCount - rank);
  const jointDiagnostics: CadJointResidual[] = valid.map(joint => {
    const jointValues = residualVector([joint]);
    const jointResidual = Math.sqrt(jointValues.reduce((sum, value) => sum + value * value, 0));
    return { jointId: joint.id, residual: jointResidual, state: jointResidual <= tolerance ? "satisfied" : "violated" };
  });
  const mechanismDiagnostics = analyzeAssemblyGraph(result, valid, jointDiagnostics, degreesOfFreedom);
  const solved = issues.length === 0 && residual <= tolerance;
  const constraintState = !solved ? "inconsistent" :
    degreesOfFreedom > 0 ? "under-constrained" :
    redundantEquations > 0 ? "redundant" : "fully-constrained";
  const currentRank = rank;
  const beforePerturbation = variables.map(get);
  variables.forEach((variable, index) => set(variable, beforePerturbation[index] + (variable.axis === "x" || variable.axis === "y" || variable.axis === "z" ? 0.01 : 1e-4) * (index % 2 ? -1 : 1)));
  const perturbedResiduals = residualVector();
  const perturbedJacobian = variables.map(variable => {
    const before = get(variable), step = variable.axis === "x" || variable.axis === "y" || variable.axis === "z" ? 1e-3 : 1e-5;
    set(variable, before + step); const plus = residualVector();
    set(variable, before - step); const minus = residualVector(); set(variable, before);
    return perturbedResiduals.map((value, index) => ((plus[index] ?? value) - (minus[index] ?? value)) / (2 * step));
  });
  const perturbedRank = matrixRank(perturbedResiduals.map((_, row) => variables.map((_, column) => perturbedJacobian[column]?.[row] || 0)));
  variables.forEach((variable, index) => set(variable, beforePerturbation[index]));
  const rankDrop = Math.max(0, perturbedRank - currentRank);
  const conditionRatio = matrixConditionRatio(rows);
  const singularity = { state: rankDrop > 0 || conditionRatio < 0.005 ? "near-singular" as const : currentRank < Math.min(variables.length, residuals.length) && degreesOfFreedom === 0 ? "indeterminate" as const : "regular" as const, currentRank, perturbedRank, rankDrop, conditionRatio };
  return {
    parts: result,
    status: {
      solved, jointCount: valid.length, movableDof: degreesOfFreedom, issues,
      residual, iterations, jacobianRank: rank, degreesOfFreedom,
      equationCount, redundantEquations, constraintState, jointDiagnostics, mechanismDiagnostics, singularity,
      ...(result.length === 2 && valid.length === 1 ? (() => {
        const expectedByKind: Partial<Record<CadJoint["kind"], number>> = { fixed: 0, revolute: 1, slider: 1, cylindrical: 2, planar: 3, ball: 3, distance: 5, screw: 1 };
        const expected = expectedByKind[valid[0].kind];
        return expected === undefined ? {} : { referenceMobility: { expected, observed: degreesOfFreedom, matches: expected === degreesOfFreedom, jointKind: valid[0].kind } };
      })() : {}),
      message: issues.length ? "برخی اتصالات به قطعات ناموجود یا اتصال خودارجاعی اشاره می‌کنند." :
        constraintState === "inconsistent" ? "مجموعه قیود به‌طور همزمان ارضا نشده است؛ اتصال‌های دارای باقیمانده بالا را بررسی کنید." :
        constraintState === "redundant" ? "حل عددی همگرا شد، اما بخشی از معادلات افزونه‌اند و باید از نظر طراحی بررسی شوند." :
        constraintState === "under-constrained" ? "حل عددی همگرا شد، اما مجموعه هنوز درجه آزادی باقی‌مانده دارد." :
        "حل عددی قیود مونتاژ همگرا شد و مجموعه نسبت به قطعه لنگر کاملاً مقید است."
    }
  };
}
export type CadMotionFrame = {
  index: number;
  driverValue: number;
  parts: EngineeringPart[];
  status: CadKinematicStatus & { residual: number; iterations: number; jacobianRank: number; degreesOfFreedom: number; motionContinuityDelta?: number; collisionPairs?: Array<{ firstId: string; secondId: string; method: "mesh-bvh" | "mesh-containment" }>; collisionCount?: number; sweptCollisionPairs?: CadSweptCollisionPair[]; degreesOfFreedomDelta?: number };
};


export type CadSweptCollisionPair = { firstId: string; secondId: string; method: "mesh-bvh" | "mesh-containment"; sampleAlpha: number };

export function detectSweptMeshInterferences(
  previousParts: EngineeringPart[],
  currentParts: EngineeringPart[],
  options: { maxStepMm?: number; maxAngularStepRad?: number; maxSamples?: number } = {},
): CadSweptCollisionPair[] {
  const previousById = new Map(previousParts.map(part => [part.id, part]));
  const common = currentParts.filter(part => previousById.has(part.id));
  if (!common.length) return [];
  const maxSamples = Math.max(1, Math.min(512, Math.floor(options.maxSamples || 256)));
  let maxPathDistance = 0, maxAngle = 0, minFeature = Infinity, maxDimensionChange = 0;
  for (const current of common) {
    const previous = previousById.get(current.id)!;
    const dx = current.x - previous.x, dy = current.y - previous.y, dz = current.z - previous.z;
    const q0 = new THREE.Quaternion().setFromEuler(new THREE.Euler(previous.rotationX || 0, previous.rotationY || 0, previous.rotationZ || 0, "XYZ"));
    const q1 = new THREE.Quaternion().setFromEuler(new THREE.Euler(current.rotationX || 0, current.rotationY || 0, current.rotationZ || 0, "XYZ"));
    const angle = q0.angleTo(q1);
    const radius = 0.5 * Math.max(
      Math.hypot(previous.width, previous.depth, previous.height),
      Math.hypot(current.width, current.depth, current.height),
    );
    maxPathDistance = Math.max(maxPathDistance, Math.hypot(dx, dy, dz) + angle * radius);
    maxAngle = Math.max(maxAngle, angle);
    minFeature = Math.min(minFeature, previous.width, previous.depth, previous.height, current.width, current.depth, current.height);
    maxDimensionChange = Math.max(maxDimensionChange,
      Math.abs(current.width - previous.width), Math.abs(current.depth - previous.depth), Math.abs(current.height - previous.height));
  }
  const maxStepMm = Math.max(0.1, options.maxStepMm ?? Math.max(0.5, Math.min(5, minFeature * 0.5)));
  const maxAngularStepRad = Math.max(0.005, options.maxAngularStepRad ?? Math.PI / 36);
  const requestedSteps = Math.max(1, Math.ceil(maxPathDistance / maxStepMm), Math.ceil(maxAngle / maxAngularStepRad), Math.ceil(maxDimensionChange / maxStepMm));
  const steps = Math.min(maxSamples, requestedSteps);
  const collisions = new Map<string, CadSweptCollisionPair>();
  for (let index = 0; index <= steps; index++) {
    const alpha = index / steps;
    const interpolated = currentParts.map(current => {
      const previous = previousById.get(current.id);
      if (!previous) return { ...current };
      const startQ = new THREE.Quaternion().setFromEuler(new THREE.Euler(previous.rotationX || 0, previous.rotationY || 0, previous.rotationZ || 0, "XYZ"));
      const endQ = new THREE.Quaternion().setFromEuler(new THREE.Euler(current.rotationX || 0, current.rotationY || 0, current.rotationZ || 0, "XYZ"));
      const rotation = startQ.slerp(endQ, alpha);
      const euler = new THREE.Euler().setFromQuaternion(rotation, "XYZ");
      return {
        ...current,
        x: previous.x + (current.x - previous.x) * alpha,
        y: previous.y + (current.y - previous.y) * alpha,
        z: previous.z + (current.z - previous.z) * alpha,
        width: previous.width + (current.width - previous.width) * alpha,
        depth: previous.depth + (current.depth - previous.depth) * alpha,
        height: previous.height + (current.height - previous.height) * alpha,
        rotationX: euler.x, rotationY: euler.y, rotationZ: euler.z,
      };
    });
    for (const pair of detectMeshInterferences(interpolated)) {
      const ids = [pair.first.id, pair.second.id].sort();
      const key = ids.join("|");
      if (!collisions.has(key)) collisions.set(key, {
        firstId: pair.first.id, secondId: pair.second.id, method: pair.method, sampleAlpha: alpha,
      });
    }
  }
  return [...collisions.values()];
}

export function simulateAssemblyMotion(parts: EngineeringPart[], joints: CadJoint[], driverJointId: string, fromValue: number, toValue: number, frameCount = 24, options: { mode?: "spatial" | "planar" } = {}): CadMotionFrame[] {
  const driver = joints.find(joint => joint.id === driverJointId);
  if (!driver) throw new Error("اتصال محرک برای شبیه‌سازی پیدا نشد.");
  if (!["revolute", "slider", "screw"].includes(driver.kind)) throw new Error("برای محرک حرکت فقط اتصال لولایی، کشویی یا پیچی پشتیبانی می‌شود.");
  if (!Number.isFinite(fromValue) || !Number.isFinite(toValue)) throw new Error("محدوده حرکت معتبر نیست.");
  const count = Math.max(2, Math.min(180, Math.floor(frameCount)));
  const frames: CadMotionFrame[] = [];
  let seed = parts.map(part => ({ ...part }));
  let failedAt: number | null = null;
  for (let index = 0; index < count; index++) {
    const ratio = index / (count - 1);
    const driverValue = fromValue + (toValue - fromValue) * ratio;
    const frameJoints = joints.map(joint => joint.id === driverJointId
      ? { ...joint, value: driverValue, motionDriven: true }
      : joint);
    const solved = solveAssemblyKinematics(seed, frameJoints, driver.parentPartId, options);
    const continuity = index === 0 ? 0 : Math.sqrt(solved.parts.reduce((sum, part, partIndex) => {
      const previous = seed[partIndex];
      if (!previous || previous.id !== part.id) return sum;
      return sum + (part.x-previous.x)**2 + (part.y-previous.y)**2 + (part.z-previous.z)**2;
    }, 0));
    const frameCollisions = detectMeshInterferences(solved.parts);
    const collisionPairs = frameCollisions.map(pair => ({ firstId: pair.first.id, secondId: pair.second.id, method: pair.method }));
    const sweptCollisionPairs = index > 0 && solved.status.solved
      ? detectSweptMeshInterferences(seed, solved.parts)
      : collisionPairs.map(pair => ({ ...pair, sampleAlpha: 1 }));
    const degreesOfFreedomDelta = index > 0 ? solved.status.degreesOfFreedom - (frames[index - 1].status.degreesOfFreedom || 0) : 0;
    const frameStatus = { ...solved.status, motionContinuityDelta: continuity, collisionPairs, collisionCount: collisionPairs.length, sweptCollisionPairs, degreesOfFreedomDelta, ...(failedAt === null && !solved.status.solved ? { motionFailure: true } : {}) };
    if (!solved.status.solved && failedAt === null) failedAt = index;
    frames.push({ index, driverValue, parts: solved.parts.map(part => ({ ...part })), status: frameStatus });
    if (solved.status.solved) seed = solved.parts;
  }
  return frames;
}

export function createExtrudedProfile(profile:CadGeometryDefinition):THREE.BufferGeometry {
  if(profile.profile.length<3)throw new Error("پروفیل اکسترود باید حداقل سه رأس داشته باشد.");
  const shape=new THREE.Shape();shape.moveTo(profile.profile[0].x,profile.profile[0].y);
  profile.profile.slice(1).forEach(p=>shape.lineTo(p.x,p.y));shape.closePath();
  const geometry=new THREE.ExtrudeGeometry(shape,{depth:Math.max(0.1,profile.depthMm||1),bevelEnabled:false,curveSegments:24});
  geometry.computeVertexNormals();
  if(profile.plane==="XZ")geometry.rotateX(-Math.PI/2);
  if(profile.plane==="YZ")geometry.rotateY(Math.PI/2);
  return geometry;
}
export function createRevolvedProfile(profile:CadGeometryDefinition):THREE.BufferGeometry {
  if(profile.profile.length<2)throw new Error("پروفیل دوران باید حداقل دو نقطه داشته باشد.");
  const points=profile.profile.map(p=>new THREE.Vector2(Math.max(0,p.x),p.y));
  const geometry=new THREE.LatheGeometry(points,Math.max(12,Math.min(128,profile.segments||48)));
  if(profile.plane==="XZ")geometry.rotateX(Math.PI/2);
  if(profile.plane==="YZ")geometry.rotateZ(Math.PI/2);
  geometry.computeVertexNormals();return geometry;
}
function hasInteriorVertex(target:{bvh:MeshBVH;mesh:THREE.Mesh},candidate:THREE.Mesh):boolean {
  const position=candidate.geometry.getAttribute("position");
  if(!position||position.count<4)return false;
  const inverse=target.mesh.matrixWorld.clone().invert();
  const direction=new THREE.Vector3(1,0.371390676,0.173205081).normalize();
  const stride=Math.max(1,Math.floor(position.count/48));
  for(let i=0;i<position.count;i+=stride){
    const point=new THREE.Vector3().fromBufferAttribute(position,i).applyMatrix4(candidate.matrixWorld).applyMatrix4(inverse);
    const ray=new THREE.Ray(point,direction);
    const hits=target.bvh.raycast(ray,THREE.DoubleSide).filter(hit=>hit.distance>1e-6).sort((x,y)=>x.distance-y.distance);
    let unique=0,lastDistance=-Infinity;
    for(const hit of hits){if(Math.abs(hit.distance-lastDistance)>1e-5){unique++;lastDistance=hit.distance;}}
    if(unique%2===1)return true;
  }
  return false;
}
export function detectMeshInterferences(parts:EngineeringPart[],toleranceMm=0.01):Array<{first:EngineeringPart;second:EngineeringPart;method:"mesh-bvh"|"mesh-containment"}> {
  const result:Array<{first:EngineeringPart;second:EngineeringPart;method:"mesh-bvh"|"mesh-containment"}>=[];
  const candidates=parts.filter(part=>part.kind!=="shaft"&&part.width>0&&part.depth>0&&part.height>0);
  const meshes=candidates.map(part=>{
    let geometry:THREE.BufferGeometry;
    if(part.occtMesh?.positions?.length&&part.occtMesh.indices?.length){
      const source=part.occtMesh.positions,normals=part.occtMesh.normals,positions=new Float32Array(source.length),mappedNormals=new Float32Array(normals.length),indices=Uint32Array.from(part.occtMesh.indices);
      for(let i=0;i<source.length;i+=3){positions[i]=source[i];positions[i+1]=source[i+2];positions[i+2]=source[i+1];mappedNormals[i]=normals[i];mappedNormals[i+1]=normals[i+2];mappedNormals[i+2]=normals[i+1];}
      for(let i=0;i+2<indices.length;i+=3){const swap=indices[i+1];indices[i+1]=indices[i+2];indices[i+2]=swap;}
      geometry=new THREE.BufferGeometry();geometry.setAttribute("position",new THREE.BufferAttribute(positions,3));geometry.setAttribute("normal",new THREE.BufferAttribute(mappedNormals,3));geometry.setIndex(new THREE.BufferAttribute(indices,1));geometry.computeBoundingBox();
      const center=geometry.boundingBox?.getCenter(new THREE.Vector3())||new THREE.Vector3(),size=geometry.boundingBox?.getSize(new THREE.Vector3())||new THREE.Vector3(1,1,1);
      geometry.translate(-center.x,-center.y,-center.z);geometry.scale(part.width/Math.max(size.x,.001),part.height/Math.max(size.y,.001),part.depth/Math.max(size.z,.001));
    }else{
      geometry=part.cadGeometry?(part.cadGeometry.kind==="extrude"?createExtrudedProfile(part.cadGeometry):createRevolvedProfile(part.cadGeometry)):new THREE.BoxGeometry(part.width,part.height,part.depth);
      geometry.computeBoundingBox();
      if(part.cadGeometry){const center=geometry.boundingBox?.getCenter(new THREE.Vector3())||new THREE.Vector3();geometry.translate(-center.x,-center.y,-center.z);geometry.computeBoundingBox();}
    }
    const mesh=new THREE.Mesh(geometry);
    mesh.position.set(part.x+part.width/2,part.z+part.height/2,part.y+part.depth/2);
    mesh.rotation.set(part.rotationX||0,part.rotationY||0,part.rotationZ||0);
    mesh.updateMatrixWorld(true);
    const worldBounds=new THREE.Box3().setFromObject(mesh);
    return {part,mesh,bvh:new MeshBVH(geometry),worldBounds};
  });
  const tolerance=Math.max(0,toleranceMm);
  const broadphase=meshes.sort((a,b)=>a.worldBounds.min.x-b.worldBounds.min.x);
  for(let i=0;i<broadphase.length;i++)for(let j=i+1;j<broadphase.length;j++){
    const first=broadphase[i],second=broadphase[j];
    if(second.worldBounds.min.x>first.worldBounds.max.x+tolerance)break;
    if(!first.worldBounds.clone().expandByScalar(tolerance).intersectsBox(second.worldBounds))continue;
    const relative=first.mesh.matrixWorld.clone().invert().multiply(second.mesh.matrixWorld);
    const surfaceHit=first.bvh.intersectsGeometry(second.mesh.geometry,relative);
    const contained=!surfaceHit&&(hasInteriorVertex(first,second.mesh)||hasInteriorVertex(second,first.mesh));
    if(surfaceHit||contained)result.push({first:first.part,second:second.part,method:surfaceHit?"mesh-bvh":"mesh-containment"});
  }
  meshes.forEach(item=>item.mesh.geometry.dispose());
  return result;
}
export function sampleSketchEntity(entity:{kind:"polyline"|"circle"|"ellipse"|"arc"|"spline";points:CadPoint[];radius?:number;minorRadius?:number;startAngleRad?:number;endAngleRad?:number;degree?:number;weights?:number[];knots?:number[];closed?:boolean},segments=64):CadPoint[] {
  if(entity.kind==="polyline")return entity.points.map(p=>({...p}));
  if(entity.kind==="circle"||entity.kind==="ellipse"){const c=entity.points[0]||{x:0,y:0},rx=entity.radius||1,ry=entity.kind==="ellipse"?(entity.minorRadius||rx):rx;return Array.from({length:Math.max(16,segments)},(_,i)=>({x:c.x+Math.cos(i*Math.PI*2/Math.max(16,segments))*rx,y:c.y+Math.sin(i*Math.PI*2/Math.max(16,segments))*ry}));}
  if(entity.kind==="arc")return sampleArcCurve(entity as import("./sketchCurves").SketchCurveDefinition,segments);
  const rational=sampleRationalBSpline(entity as import("./sketchCurves").SketchCurveDefinition,segments);if(rational)return rational;
  const pts=entity.points;if(pts.length<2)return pts.map(p=>({...p}));const count=Math.max(16,segments),out:CadPoint[]=[];const at=(i:number)=>pts[Math.max(0,Math.min(pts.length-1,i))];for(let j=0;j<=count;j++){const t=j/count*(pts.length-1),i=Math.floor(t),u=t-i,p0=at(i-1),p1=at(i),p2=at(i+1),p3=at(i+2),u2=u*u,u3=u2*u;out.push({x:.5*((2*p1.x)+(-p0.x+p2.x)*u+(2*p0.x-5*p1.x+4*p2.x-p3.x)*u2+(-p0.x+3*p1.x-3*p2.x+p3.x)*u3),y:.5*((2*p1.y)+(-p0.y+p2.y)*u+(2*p0.y-5*p1.y+4*p2.y-p3.y)*u2+(-p0.y+3*p1.y-3*p2.y+p3.y)*u3)});}return out;
}
export function sketchEntityToProfile(entity:{kind:"polyline"|"circle"|"ellipse"|"arc"|"spline";points:CadPoint[];radius?:number;minorRadius?:number;startAngleRad?:number;endAngleRad?:number;degree?:number;weights?:number[];closed?:boolean},operation:"extrude"|"revolve"):CadPoint[] {
  const profile=sampleSketchEntity(entity,96);
  return operation==="revolve"?profile.map(p=>({x:Math.abs(p.x-300),y:180-p.y})):profile;
}
export function refreshSketchDrivenParts<T extends EngineeringPart & {cadGeometry?:CadGeometryDefinition}>(parts:T[],sketches:Array<{id:string;entities:Array<{id:string;kind:"polyline"|"circle"|"ellipse"|"arc"|"spline";points:CadPoint[];radius?:number;minorRadius?:number;startAngleRad?:number;endAngleRad?:number;degree?:number;weights?:number[];knots?:number[];closed?:boolean}>}>):T[] {
  const byId=new Map(sketches.map(s=>[s.id,s]));
  return parts.map(part=>{
    const definition=part.cadGeometry;if(!definition?.sourceSketchId)return part;
    const sketch=byId.get(definition.sourceSketchId);const entity=sketch?.entities.slice().reverse().find(e=>e.closed);
    if(!entity)return part;
    const profile=sketchEntityToProfile(entity,definition.kind);
    const valid=validateClosedProfile(profile);if(!valid.valid)return part;
    const xs=profile.map(p=>p.x),ys=profile.map(p=>p.y),minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys);
    const radial=Math.max(1,...xs.map(x=>Math.abs(x)));
    const width=definition.kind==="revolve"?radial*2:Math.max(1,maxX-minX);
    const depth=definition.kind==="revolve"?radial*2:definition.plane==="XY"?Math.max(1,maxY-minY):Math.max(1,definition.depthMm||100);
    const height=definition.kind==="revolve"?Math.max(1,maxY-minY):definition.plane==="XY"?Math.max(1,definition.depthMm||100):Math.max(1,maxY-minY);
    return {...part,width,depth,height,cadGeometry:{...definition,profile}};
  });
}
export function validateClosedProfile(points:CadPoint[]):{valid:boolean;area:number;message:string} {
  if(points.length<3)return {valid:false,area:0,message:"پروفیل باید حداقل سه رأس داشته باشد."};
  let area=0;for(let i=0;i<points.length;i++){const a=points[i],b=points[(i+1)%points.length];area+=a.x*b.y-b.x*a.y;}
  area=Math.abs(area)/2;
  if(area<1e-6)return {valid:false,area,message:"مساحت پروفیل صفر یا بسیار کوچک است."};
  for(let i=0;i<points.length;i++)for(let j=i+1;j<points.length;j++){
    if(Math.abs(i-j)<=1||(i===0&&j===points.length-1))continue;
    const a=points[i],b=points[(i+1)%points.length],c=points[j],d=points[(j+1)%points.length];
    const orient=(p:CadPoint,q:CadPoint,r:CadPoint)=>(q.x-p.x)*(r.y-p.y)-(q.y-p.y)*(r.x-p.x);
    if(orient(a,b,c)*orient(a,b,d)<0&&orient(c,d,a)*orient(c,d,b)<0)return {valid:false,area,message:"پروفیل خودمتقاطع است و قابل تبدیل به حجم نیست."};
  }
  return {valid:true,area,message:"پروفیل بسته و از نظر پایه هندسی معتبر است."};
}
