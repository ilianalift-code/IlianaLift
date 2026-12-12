import type { LiftDesignInput, LiftDesignResult } from "./liftDesignEngine";
import { buildDefaultSpecs, type ElevatorCategory, type Specs } from "./elevatorCatalog";
import { solveCadConstraints, type CadConstraint } from "./parametricCad";
import { liftDesignEngine } from "./liftDesignEngine";
import { buildLiftCadModel, type LiftCadModel, type CadPart } from "./liftCadCore";
import type { EscalatorInput, EscalatorReport } from "./escalatorDesignEngine";
import { calculateEscalator, renderEscalatorSvg } from "./escalatorDesignEngine";
import type { CadAssembly, CadSketch } from "./cadAdvanced";
import type { CadGeometryDefinition, CadJoint } from "./cadKernel";
import { solveAssemblyKinematics, refreshSketchDrivenParts } from "./cadKernel";
import { evaluateEngineeringParameters, type EngineeringExpressionResult, type EngineeringParameterDefinition } from "./parametricExpressions";
import type { ManufacturerEvidence } from "./manufacturerEvidence";
import { reconcilePersistentTopologyNames, type TopologyIdentity, type TopologyEvolutionRecord } from "./persistentTopology";

export type EngineeringEquipmentType = "elevator" | "escalator";
export type EngineeringParameters = LiftDesignInput | EscalatorInput;
export type EngineeringPart = {
  id: string;
  kind: string;
  name: string;
  x: number;
  y: number;
  z: number;
  width: number;
  depth: number;
  height: number;
  material: string;
  editable: boolean;
  featureOperation?: string;
  sourcePartIds?: string[];
  manufacturer?: string;
  manufacturerPartNumber?: string;
  manufacturerEvidence?: ManufacturerEvidence;
  sourceReference?: string;
  certificationReference?: string;
  densityKgM3?: number;
  unitCost?: number;
  currency?: string;
  description?: string;
  groupId?: string;
  groupIndex?: number;
  assemblyPath?: string[];
  color?: string;
  rotationX?: number;
  rotationY?: number;
  rotationZ?: number;
  cadGeometry?: CadGeometryDefinition;
  occtFeature?: { workerType: string; parameters: Record<string, unknown>; sourceSketchId?: string };
  occtMesh?: { positions: number[]; normals: number[]; indices: number[]; brep: string; volumeMm3: number; faceGroups?: number[]; faceGroupsIndexed?: number[]; topologyIdentity?: TopologyIdentity; topologyEvolution?: TopologyEvolutionRecord[] };
};
export type EngineeringFeatureRecord = { id: string; operation: string; label: string; outputPartId?: string; inputPartIds?: string[]; dependencies?: string[]; parameters?: Record<string, unknown>; createdAt: string; status: "active" | "suppressed" | "removed" };
export type EngineeringComponentDefinition = {
  equipmentType: EngineeringEquipmentType;
  kind: string;
  nameFa: string;
  nameEn: string;
  descriptionFa: string;
  material: string;
};

export const ENGINEERING_COMPONENT_LIBRARY: ReadonlyArray<EngineeringComponentDefinition> = [
  { equipmentType: "elevator", kind: "shaft", nameFa: "پاکت چاه", nameEn: "Shaft envelope", descriptionFa: "مرز هندسی چاه و محدوده نصب", material: "معماری / بتن" },
  { equipmentType: "elevator", kind: "car", nameFa: "کابین", nameEn: "Elevator car", descriptionFa: "پاکت پارامتریک کابین و کف", material: "فولاد / مطابق سازنده" },
  { equipmentType: "elevator", kind: "door", nameFa: "درب", nameEn: "Entrance doors", descriptionFa: "بازشوی طبقه و کابین", material: "سیستم درب سازنده" },
  { equipmentType: "elevator", kind: "guide-rail", nameFa: "ریل راهنما", nameEn: "Guide rails", descriptionFa: "مسیر هدایت کابین و وزنه", material: "مقطع فولادی انتخابی" },
  { equipmentType: "elevator", kind: "counterweight", nameFa: "وزنه تعادل", nameEn: "Counterweight", descriptionFa: "پاکت وزنه و قاب آن", material: "فولاد / وزنه پرکن" },
  { equipmentType: "elevator", kind: "buffer", nameFa: "ضربه‌گیر", nameEn: "Buffers", descriptionFa: "محدوده مفهومی ضربه‌گیر چاهک", material: "مطابق گواهی سازنده" },
  { equipmentType: "escalator", kind: "truss", nameFa: "خرپا", nameEn: "Escalator truss", descriptionFa: "سازه باربر مسیر شیب‌دار", material: "فولاد سازه‌ای" },
  { equipmentType: "escalator", kind: "steps", nameFa: "پله و زنجیر", nameEn: "Steps and chain", descriptionFa: "مسیر گردش پله‌ها و زنجیر", material: "آلیاژ / مجموعه سازنده" },
  { equipmentType: "escalator", kind: "handrail", nameFa: "هندریل", nameEn: "Handrail system", descriptionFa: "نوار هندریل و مسیر برگشت", material: "پلیمر / مجموعه سازنده" },
  { equipmentType: "escalator", kind: "landing", nameFa: "پاگردها", nameEn: "Landings", descriptionFa: "پاگرد بالا و پایین و صفحات شانه‌ای", material: "فولاد / آلومینیوم" },
  { equipmentType: "escalator", kind: "drive", nameFa: "ایستگاه محرکه", nameEn: "Drive station", descriptionFa: "پاکت اولیه موتور، گیربکس و ترمز", material: "مطابق سازنده" },
  { equipmentType: "escalator", kind: "tension", nameFa: "ایستگاه کشش", nameEn: "Tension station", descriptionFa: "مجموعه تنظیم کشش زنجیر", material: "مطابق سازنده" },
  { equipmentType: "escalator", kind: "skirt", nameFa: "پنل‌های جانبی", nameEn: "Skirt panels", descriptionFa: "پاکت پنل‌های جانبی و محافظ", material: "فولاد / استیل" },
  { equipmentType: "elevator", kind: "machine", nameFa: "ماشین محرکه", nameEn: "Traction machine", descriptionFa: "پاکت پارامتریک موتور و گیربکس", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "traction-sheave", nameFa: "فلکه کشش", nameEn: "Traction sheave", descriptionFa: "فلکه و شیارهای طناب", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "brake", nameFa: "ترمز", nameEn: "Machine brake", descriptionFa: "مجموعه ترمز محرکه", material: "گواهی و مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "governor", nameFa: "گاورنر", nameEn: "Overspeed governor", descriptionFa: "محدوده گاورنر و طناب آن", material: "گواهی سازنده لازم" },
  { equipmentType: "elevator", kind: "safety-gear", nameFa: "پاراشوت", nameEn: "Safety gear", descriptionFa: "مجموعه ایمنی کابین/وزنه", material: "گواهی سازنده لازم" },
  { equipmentType: "elevator", kind: "hoist-rope", nameFa: "طناب تعلیق", nameEn: "Suspension ropes", descriptionFa: "مسیر و تعداد طناب‌های تعلیق", material: "مشخصات طناب و سازنده لازم" },
  { equipmentType: "elevator", kind: "compensation", nameFa: "زنجیر جبران", nameEn: "Compensation chain", descriptionFa: "مسیر زنجیر یا طناب جبران", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "door-operator", nameFa: "مکانیزم درب", nameEn: "Door operator", descriptionFa: "محرک و مکانیزم درب کابین", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "guide-shoe", nameFa: "کفشک راهنما", nameEn: "Guide shoes", descriptionFa: "کفشک لغزشی یا رولری", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "rail-bracket", nameFa: "براکت ریل", nameEn: "Rail brackets", descriptionFa: "براکت و اتصالات ریل", material: "مقطع و محاسبات سازه‌ای لازم" },
  { equipmentType: "elevator", kind: "controller", nameFa: "تابلو کنترل", nameEn: "Lift controller", descriptionFa: "پاکت تابلو و تجهیزات کنترل", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "traveling-cable", nameFa: "کابل متحرک", nameEn: "Traveling cable", descriptionFa: "مسیر کابل متحرک کابین", material: "مشخصات سازنده لازم" },
  { equipmentType: "elevator", kind: "car-frame", nameFa: "یوک و شاسی کابین", nameEn: "Car sling and frame", descriptionFa: "قاب و شاسی باربر کابین", material: "محاسبات سازه‌ای و سازنده لازم" },
  { equipmentType: "elevator", kind: "pit-ladder", nameFa: "نردبان چاهک", nameEn: "Pit ladder", descriptionFa: "پاکت دسترسی چاهک", material: "مطابق مقررات محل نصب" },
  { equipmentType: "elevator", kind: "overhead-beam", nameFa: "تیر سقف چاه", nameEn: "Overhead lifting beam", descriptionFa: "تیر حمل و نصب تجهیزات", material: "محاسبات سازه‌ای لازم" },
  { equipmentType: "escalator", kind: "combplate", nameFa: "صفحه شانه‌ای", nameEn: "Comb plate", descriptionFa: "صفحه شانه‌ای ورودی و خروجی", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "step-roller", nameFa: "رولر پله", nameEn: "Step rollers", descriptionFa: "رولرهای اصلی و کمکی پله", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "step-chain", nameFa: "زنجیر پله", nameEn: "Step chain", descriptionFa: "زنجیرهای دو طرف مسیر پله", material: "مشخصات سازنده و کشش لازم" },
  { equipmentType: "escalator", kind: "handrail-drive", nameFa: "محرک هندریل", nameEn: "Handrail drive", descriptionFa: "مجموعه محرک و رولرهای هندریل", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "balustrade", nameFa: "نرده و شیشه", nameEn: "Balustrade", descriptionFa: "پاکت نرده، شیشه و پایه‌ها", material: "مشخصات سازنده و شیشه ایمن لازم" },
  { equipmentType: "escalator", kind: "drive-shaft", nameFa: "شفت محرک", nameEn: "Drive shaft", descriptionFa: "شفت و چرخ‌زنجیر محرک", material: "محاسبات محور و سازنده لازم" },
  { equipmentType: "escalator", kind: "tension-carriage", nameFa: "کالسکه کشش", nameEn: "Tension carriage", descriptionFa: "مکانیزم کشش زنجیر پله", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "skirt-switch", nameFa: "کلید ایمنی پنل", nameEn: "Skirt safety switch", descriptionFa: "محدوده حسگر و کلید ایمنی", material: "گواهی سازنده لازم" },
  { equipmentType: "escalator", kind: "emergency-stop", nameFa: "توقف اضطراری", nameEn: "Emergency stop", descriptionFa: "پاکت کلید توقف اضطراری", material: "گواهی و مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "escalator-brake", nameFa: "ترمز پله‌برقی", nameEn: "Escalator brake", descriptionFa: "مجموعه ترمز و محرک", material: "گواهی سازنده لازم" },
  { equipmentType: "escalator", kind: "controller", nameFa: "تابلو کنترل", nameEn: "Escalator controller", descriptionFa: "پاکت تابلو و تجهیزات کنترل", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "track-system", nameFa: "ریل مسیر پله", nameEn: "Step track system", descriptionFa: "ریل‌های مسیر بالا، پایین و برگشت", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "newel", nameFa: "پایه هندریل", nameEn: "Newel assembly", descriptionFa: "مجموعه پایه و برگشت هندریل", material: "مشخصات سازنده لازم" },
  { equipmentType: "escalator", kind: "skirt-panel", nameFa: "اسکرت پنل", nameEn: "Skirt panel", descriptionFa: "پنل جانبی و فاصله تا پله", material: "مشخصات سازنده و استاندارد لازم" },
];
export type EngineeringReviewStatus = "open" | "evidence" | "reviewed" | "not-applicable";
export type EngineeringReviewItem = { id:string; category:string; title:string; reference?:string; edition?:string; status:EngineeringReviewStatus; evidenceUrl?:string; notes?:string; reviewedAt?:string };

export type EngineeringProjectModel = {
  schemaVersion: 2;
  id: string;
  name: string;
  equipmentType: EngineeringEquipmentType;
  revision: number;
  units: "mm";
  parameters: EngineeringParameters;
  partOverrides: Record<string, Partial<EngineeringPart>>;
  additionalParts: EngineeringPart[];
  constraints?: CadConstraint[];
  assemblies?: CadAssembly[];
  sketches?: CadSketch[];
  joints?: CadJoint[];
  featureHistory?: EngineeringFeatureRecord[];
  analysisInputs?: Record<string, number>;
  parametricDefinitions?: EngineeringParameterDefinition[];
  designReviews?: EngineeringReviewItem[];
  legacyDesign?: { category: ElevatorCategory; specs: Specs };
  updatedAt: string;
};
export type EngineeringDerivedModel = {
  project: EngineeringProjectModel;
  calculation: LiftDesignResult | EscalatorReport;
  parts: EngineeringPart[];
  bounds: { width: number; depth: number; height: number };
  drawings: { plan: string; elevation: string; isometric: string };
  elevatorCadModel?: LiftCadModel;
};

export const DEFAULT_ELEVATOR_PARAMETERS: LiftDesignInput = {
  system: "passenger", drive: "traction", floors: 6, travelMm: 18000,
  ratedPersons: 8, carWidthMm: 1100, carDepthMm: 1400, shaftWidthMm: 1800,
  shaftDepthMm: 1900, doorWidthMm: 800, pitMm: 1400, overheadMm: 4200,
  speedMs: 1, carMassKg: 900, balanceFactor: .45, efficiency: .8,
};

export const DEFAULT_ESCALATOR_PARAMETERS: EscalatorInput = {
  riseMm: 5000, inclinationDeg: 30, stepWidthMm: 1000, speedMs: .5,
  stepPitchMm: 400, horizontalStepsTop: 3, horizontalStepsBottom: 3, pitDepthMm: 1000,
};

function makeId(): string {
  return crypto.randomUUID();
}

export function createEngineeringProject(
  equipmentType: "elevator",
  name?: string,
  parameters?: LiftDesignInput,
): EngineeringProjectModel;
export function createEngineeringProject(
  equipmentType: "escalator",
  name?: string,
  parameters?: EscalatorInput,
): EngineeringProjectModel;
export function createEngineeringProject(
  equipmentType: EngineeringEquipmentType,
  name = equipmentType === "elevator" ? "پروژه آسانسور جدید" : "پروژه پله‌برقی جدید",
  parameters?: EngineeringParameters,
): EngineeringProjectModel {
  const defaults = equipmentType === "elevator" ? DEFAULT_ELEVATOR_PARAMETERS : DEFAULT_ESCALATOR_PARAMETERS;
  const reviewTitles=equipmentType==="elevator"?["ابعاد چاه، کابین و فواصل ایمنی","ظرفیت بار و بارگذاری کابین","سیستم تعلیق، طناب و کشش","محرکه، موتور و ترمز","کنترل سرعت، گاورنر و پاراشوت","درب‌ها، قفل‌ها و اینترلاک‌ها","نجات اضطراری و ارتباطات","سازه، ریل‌ها و اتصالات","برق، کنترل و سازگاری الکترومغناطیسی","دسترسی، علائم و الزامات کاربری"]:["هندسه، شیب و پاکت نصب","پله‌ها، زنجیر و مسیر برگشت","سرعت پله و هماهنگی هندریل","محرکه، گیربکس و ترمز","توقف اضطراری و تجهیزات حفاظتی","خرپا، تکیه‌گاه و اتصالات سازه‌ای","برق، کنترل و تجهیزات ایمنی","دسترسی، پاگردها و نگهداری"];
  const designReviews:EngineeringReviewItem[]=reviewTitles.map(title=>({id:makeId(),category:equipmentType,title,status:"open" as const}));
  return {
    schemaVersion: 2, id: makeId(), name, equipmentType, revision: 1, units: "mm",
    parameters: { ...(parameters || defaults) } as EngineeringParameters,
    partOverrides: {}, additionalParts: [], constraints: [], assemblies: [], sketches: [], joints: [], featureHistory: [], designReviews,
    legacyDesign: equipmentType === "elevator" ? { category: "passenger", specs: buildDefaultSpecs("passenger") } : undefined,
    updatedAt: new Date().toISOString(),
  };
}

export function duplicateEngineeringProject(project: EngineeringProjectModel, suffix = " - کپی"): EngineeringProjectModel {
  const copy = JSON.parse(JSON.stringify(project)) as EngineeringProjectModel;
  return {
    ...copy,
    id: makeId(),
    name: `${project.name}${suffix}`,
    revision: 1,
    updatedAt: new Date().toISOString(),
  };
}

export function updateLegacyDesignProfile(project: EngineeringProjectModel, category: ElevatorCategory, specs: Specs): EngineeringProjectModel {
  return { ...project, legacyDesign: { category, specs: { ...specs } }, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringReview(project:EngineeringProjectModel,itemId:string,patch:Partial<EngineeringReviewItem>):EngineeringProjectModel {
  const now=new Date().toISOString();
  return {...project,designReviews:(project.designReviews||[]).map(item=>item.id===itemId?{...item,...patch,reviewedAt:patch.status==="reviewed"?now:item.reviewedAt}:item),revision:project.revision+1,updatedAt:now};
}

export function updateEngineeringParameterDefinitions(project:EngineeringProjectModel,definitions:EngineeringParameterDefinition[]):EngineeringProjectModel {
  return {...project,parametricDefinitions:definitions,revision:project.revision+1,updatedAt:new Date().toISOString()};
}

export function evaluateProjectParameters(project:EngineeringProjectModel):EngineeringExpressionResult {
  return evaluateEngineeringParameters(project.parametricDefinitions||[]);
}

export function resolveProjectParameterValues(project:EngineeringProjectModel):EngineeringParameters {
  const values={...project.parameters} as unknown as Record<string,number|string>;
  const evaluated=evaluateProjectParameters(project);
  const targetDimensions:Record<string,{dimension:string;factor:number}>={
    travelMm:{dimension:"length",factor:1},shaftWidthMm:{dimension:"length",factor:1},shaftDepthMm:{dimension:"length",factor:1},carWidthMm:{dimension:"length",factor:1},carDepthMm:{dimension:"length",factor:1},doorWidthMm:{dimension:"length",factor:1},pitMm:{dimension:"length",factor:1},overheadMm:{dimension:"length",factor:1},riseMm:{dimension:"length",factor:1},stepWidthMm:{dimension:"length",factor:1},stepPitchMm:{dimension:"length",factor:1},pitDepthMm:{dimension:"length",factor:1},
    carMassKg:{dimension:"mass",factor:1},speedMs:{dimension:"speed",factor:1000},inclinationDeg:{dimension:"angle",factor:Math.PI/180},floors:{dimension:"scalar",factor:1},ratedPersons:{dimension:"scalar",factor:1},balanceFactor:{dimension:"scalar",factor:1},efficiency:{dimension:"scalar",factor:1},horizontalStepsTop:{dimension:"scalar",factor:1},horizontalStepsBottom:{dimension:"scalar",factor:1}
  };
  for(const definition of project.parametricDefinitions||[]){
    const target=definition.targetParameter;const quantity=evaluated.values[definition.name];const spec=target?targetDimensions[target]:undefined;
    if(!target||!quantity||!spec||quantity.dimension!==spec.dimension)continue;
    values[target]=quantity.value/spec.factor;
  }
  return values as EngineeringParameters;
}

export function updateEngineeringAnalysisInputs(project: EngineeringProjectModel, patch: Record<string, number>): EngineeringProjectModel {
  return { ...project, analysisInputs: { ...(project.analysisInputs || {}), ...patch }, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringParameters<T extends EngineeringProjectModel>(
  project: T,
  patch: Partial<EngineeringParameters>,
): T {
  return {
    ...project,
    parameters: { ...project.parameters, ...patch } as EngineeringParameters,
    revision: project.revision + 1,
    updatedAt: new Date().toISOString(),
  };
}

export function updateEngineeringConstraints(project: EngineeringProjectModel, constraints: CadConstraint[]): EngineeringProjectModel {
  return { ...project, constraints, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringAssemblies(project: EngineeringProjectModel, assemblies: CadAssembly[]): EngineeringProjectModel {
  return { ...project, assemblies, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringSketches(project: EngineeringProjectModel, sketches: CadSketch[]): EngineeringProjectModel {
  return { ...project, sketches, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringJoints(project: EngineeringProjectModel, joints: CadJoint[]): EngineeringProjectModel {
  return { ...project, joints, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringFeatureOutputs(project: EngineeringProjectModel, parts: EngineeringPart[]): EngineeringProjectModel {
  const outputIds = new Set((project.featureHistory || []).map(feature => feature.outputPartId).filter((id): id is string => Boolean(id)));
  const byId = new Map(parts.map(part => [part.id, part]));
  const existingIds = new Set(project.additionalParts.map(part => part.id));
  const additionalParts = project.additionalParts.map(part => byId.get(part.id) || part);
  for (const part of parts) if (outputIds.has(part.id) && !existingIds.has(part.id)) additionalParts.push(part);
  return { ...project, additionalParts, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringParts(project: EngineeringProjectModel, parts: EngineeringPart[]): EngineeringProjectModel {
  const baseIds = new Set(parts.filter(part => !project.additionalParts.some(extra => extra.id === part.id)).map(part => part.id));
  const additionalIds = new Set(project.additionalParts.map(part => part.id));
  const partOverrides = { ...project.partOverrides };
  for (const part of parts) {
    if (!additionalIds.has(part.id) && baseIds.has(part.id)) {
      const { id, ...patch } = part;
      partOverrides[id] = patch;
    }
  }
  return { ...project, partOverrides, additionalParts: parts.filter(part => additionalIds.has(part.id)), revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringProjectName(project: EngineeringProjectModel, name: string): EngineeringProjectModel {
  return { ...project, name, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function touchEngineeringProject(project: EngineeringProjectModel): EngineeringProjectModel {
  return { ...project, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function updateEngineeringPart(project: EngineeringProjectModel, partId: string, patch: Partial<EngineeringPart>): EngineeringProjectModel {
  const existing = project.additionalParts.find(part => part.id === partId);
  if (existing) {
    return { ...project, additionalParts: project.additionalParts.map(part => part.id === partId ? { ...part, ...patch } : part), revision: project.revision + 1, updatedAt: new Date().toISOString() };
  }
  return { ...project, partOverrides: { ...project.partOverrides, [partId]: { ...project.partOverrides[partId], ...patch } }, revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function addEngineeringPart(project: EngineeringProjectModel, part: EngineeringPart): EngineeringProjectModel {
  const now = new Date().toISOString();
  const featureId = makeId();
  const sourcePartMap = part.sourcePartIds?.length ? new Map(deriveEngineeringProject(project).parts.map(source => [source.id, source])) : new Map<string, EngineeringPart>();
  const topologySources = (part.sourcePartIds || []).map(sourcePartId => ({ partId: sourcePartId, identity: sourcePartMap.get(sourcePartId)?.occtMesh?.topologyIdentity }));
  const normalizedPart: EngineeringPart = part.occtMesh?.topologyIdentity ? { ...part, occtMesh: { ...part.occtMesh, topologyIdentity: reconcilePersistentTopologyNames(part.id, undefined, part.occtMesh.topologyIdentity, part.occtMesh.topologyEvolution, featureId, topologySources) } } : part;
  const workerType = normalizedPart.occtFeature?.workerType || (normalizedPart.occtMesh?.brep && normalizedPart.cadGeometry ? "build-sketch-solid" : normalizedPart.featureOperation || normalizedPart.cadGeometry?.kind || "create");
  const feature: EngineeringFeatureRecord = { id: featureId, operation: workerType, label: normalizedPart.name, outputPartId: normalizedPart.id, inputPartIds: normalizedPart.sourcePartIds || [], parameters: { recordVersion: 1, workerType, operationParameters: normalizedPart.occtFeature?.parameters || (normalizedPart.cadGeometry ? { operation: normalizedPart.cadGeometry.kind, depthMm: normalizedPart.cadGeometry.depthMm, revolveAngleDeg: normalizedPart.cadGeometry.revolveAngleDeg, sourceSketchId: normalizedPart.cadGeometry.sourceSketchId, sketchDefinition: normalizedPart.cadGeometry } : {}), sourceSketchId: normalizedPart.occtFeature?.sourceSketchId || normalizedPart.cadGeometry?.sourceSketchId, partSnapshot: JSON.parse(JSON.stringify(normalizedPart)), sourcePartIds: [...(normalizedPart.sourcePartIds || [])] }, createdAt: now, status: "active" };
  return { ...project, additionalParts: [...project.additionalParts, normalizedPart], featureHistory: [...(project.featureHistory || []), feature], revision: project.revision + 1, updatedAt: now };
}

export function updateEngineeringFeatureLabel(project: EngineeringProjectModel, featureId: string, label: string): EngineeringProjectModel {
  const cleanLabel = label.trim();
  if (!cleanLabel) return project;
  return { ...project, featureHistory: (project.featureHistory || []).map(feature => feature.id === featureId ? { ...feature, label: cleanLabel } : feature), revision: project.revision + 1, updatedAt: new Date().toISOString() };
}

export function toggleEngineeringFeature(project: EngineeringProjectModel, featureId: string): EngineeringProjectModel {
  const now = new Date().toISOString();
  return { ...project, featureHistory: (project.featureHistory || []).map(feature => feature.id === featureId ? { ...feature, status: feature.status === "suppressed" ? "active" as const : "suppressed" as const } : feature), revision: project.revision + 1, updatedAt: now };
}

export function removeEngineeringPart(project: EngineeringProjectModel, partId: string): EngineeringProjectModel {
  const now = new Date().toISOString();
  return { ...project, additionalParts: project.additionalParts.filter(part => part.id !== partId), featureHistory: (project.featureHistory || []).map(feature => feature.outputPartId === partId ? { ...feature, status: "removed" as const } : feature), revision: project.revision + 1, updatedAt: now };
}

export function deriveEngineeringProject(project: EngineeringProjectModel, anchorPartId?: string): EngineeringDerivedModel {
  const suppressedPartIds = new Set((project.featureHistory || []).filter(feature => feature.status === "suppressed" && feature.outputPartId).map(feature => feature.outputPartId as string));
  const activeAdditionalParts = project.additionalParts.filter(part => !suppressedPartIds.has(part.id));
  if (project.equipmentType === "elevator") {
    const parameters = resolveProjectParameterValues(project) as LiftDesignInput;
    const calculation = liftDesignEngine(parameters);
    const baseCadModel = buildLiftCadModel(parameters, project.revision);
    const unconstrainedParts: EngineeringPart[] = [
      ...baseCadModel.parts.map((part: CadPart) => ({ ...part, ...project.partOverrides[part.id] })),
      ...activeAdditionalParts,
    ];
    const parts = solveAssemblyKinematics(refreshSketchDrivenParts(solveCadConstraints(unconstrainedParts, project.constraints || []), project.sketches || []), project.joints || [], anchorPartId).parts;
    const minX = parts.reduce((value, part) => Math.min(value, part.x), 0), minY = parts.reduce((value, part) => Math.min(value, part.y), 0), minZ = parts.reduce((value, part) => Math.min(value, part.z), 0);
    const maxX = parts.reduce((value, part) => Math.max(value, part.x + part.width), baseCadModel.bounds.width), maxY = parts.reduce((value, part) => Math.max(value, part.y + part.depth), baseCadModel.bounds.depth), maxZ = parts.reduce((value, part) => Math.max(value, part.z + part.height), baseCadModel.bounds.height);
    const elevatorCadModel: LiftCadModel = { ...baseCadModel, parts: parts as CadPart[], bounds: { width: maxX - minX, depth: maxY - minY, height: maxZ - minZ } };
    const { renderCadPlan, renderCadElevation, renderCadIsometric } = requireLiftCadRenderers();
    return {
      project, calculation, parts,
      bounds: { ...elevatorCadModel.bounds },
      drawings: {
        plan: renderCadPlan(elevatorCadModel),
        elevation: renderCadElevation(elevatorCadModel),
        isometric: renderCadIsometric(elevatorCadModel),
      },
      elevatorCadModel,
    };
  }
  const parameters = resolveProjectParameterValues(project) as EscalatorInput;
  const calculation = calculateEscalator(parameters);
  const report = calculation;
  const width = Math.max(1, parameters.stepWidthMm);
  const baseParts: EngineeringPart[] = [
    { id: "truss-main", kind: "truss", name: "Inclined truss envelope", x: 0, y: 0, z: 0, width: report.horizontalProjectionMm, depth: width, height: parameters.riseMm, material: "manufacturer-defined steel structure", editable: false },
    { id: "landing-bottom", kind: "landing", name: "Lower landing envelope", x: 0, y: 0, z: 0, width: parameters.horizontalStepsBottom * parameters.stepPitchMm, depth: width, height: 250, material: "manufacturer-defined", editable: false },
    { id: "landing-top", kind: "landing", name: "Upper landing envelope", x: report.horizontalProjectionMm, y: 0, z: parameters.riseMm, width: parameters.horizontalStepsTop * parameters.stepPitchMm, depth: width, height: 250, material: "manufacturer-defined", editable: false },
    { id: "step-run", kind: "steps", name: "Step-chain path (conceptual count)", x: 0, y: 0, z: 0, width: report.inclinedTrussLengthMm, depth: width, height: parameters.stepPitchMm, material: "manufacturer-defined step assembly", editable: false },
    { id: "handrail-left", kind: "handrail", name: "Left handrail envelope", x: 0, y: -90, z: 900, width: report.horizontalProjectionMm, depth: 90, height: parameters.riseMm, material: "manufacturer-defined", editable: false },
    { id: "handrail-right", kind: "handrail", name: "Right handrail envelope", x: 0, y: width, z: 900, width: report.horizontalProjectionMm, depth: 90, height: parameters.riseMm, material: "manufacturer-defined", editable: false },
  ];
  const unconstrainedParts: EngineeringPart[] = [
    ...baseParts.map(part => ({ ...part, ...project.partOverrides[part.id] })),
    ...activeAdditionalParts,
  ];
  const parts = solveAssemblyKinematics(refreshSketchDrivenParts(solveCadConstraints(unconstrainedParts, project.constraints || []), project.sketches || []), project.joints || [], anchorPartId).parts;
  const baseBounds = { width: report.overallEnvelopeLengthMm, depth: width + 180, height: parameters.riseMm + parameters.pitDepthMm };
  const bounds = { width: parts.reduce((value, part) => Math.max(value, part.x + part.width), baseBounds.width), depth: parts.reduce((value, part) => Math.max(value, part.y + part.depth), baseBounds.depth), height: parts.reduce((value, part) => Math.max(value, part.z + part.height), baseBounds.height) };
  return {
    project, calculation, parts,
    bounds,
    drawings: {
      plan: renderEscalatorSvg(parameters, "plan"),
      elevation: renderEscalatorSvg(parameters, "elevation"),
      isometric: renderEscalatorSvg(parameters, "iso"),
    },
  };
}

function requireLiftCadRenderers() {
  return {
    renderCadPlan: (model: LiftCadModel) => renderLiftPlan(model),
    renderCadElevation: (model: LiftCadModel) => renderLiftElevation(model),
    renderCadIsometric: (model: LiftCadModel) => renderLiftIsometric(model),
  };
}

// Re-exported wrappers keep the central project model as the single derivation entry point.
import { renderCadPlan as renderLiftPlan, renderCadElevation as renderLiftElevation, renderCadIsometric as renderLiftIsometric } from "./liftCadCore";

export function serializeEngineeringProject(project: EngineeringProjectModel): string {
  return JSON.stringify({ ...project, derived: deriveEngineeringProject(project) }, null, 2);
}

export function parseEngineeringProjectModel(value: unknown, expectedType?: EngineeringEquipmentType): EngineeringProjectModel {
  if (!value || typeof value !== "object") throw new Error("ساختار پروژه معتبر نیست.");
  const project = value as Partial<EngineeringProjectModel>;
  if (project.schemaVersion !== 2 || !project.id || !project.name || !project.revision || project.units !== "mm") throw new Error("نسخه یا مشخصات مدل پروژه پشتیبانی نمی‌شود.");
  if (project.equipmentType !== "elevator" && project.equipmentType !== "escalator") throw new Error("نوع دستگاه در مدل پروژه معتبر نیست.");
  if (expectedType && project.equipmentType !== expectedType) throw new Error("این پروژه متعلق به نوع دستگاه دیگری است.");
  if (!project.parameters || typeof project.parameters !== "object" || !Array.isArray(project.additionalParts) || !project.partOverrides || typeof project.partOverrides !== "object") throw new Error("پارامترها یا اسمبلی پروژه ناقص است.");
  return { ...project, legacyDesign: project.legacyDesign || (project.equipmentType === "elevator" ? { category: "passenger", specs: buildDefaultSpecs("passenger") } : undefined), constraints: Array.isArray(project.constraints) ? project.constraints : [], assemblies: Array.isArray(project.assemblies) ? project.assemblies : [], sketches: Array.isArray(project.sketches) ? project.sketches : [], joints: Array.isArray(project.joints) ? project.joints : [], featureHistory: Array.isArray(project.featureHistory) ? project.featureHistory : [] } as EngineeringProjectModel;
}