import { useCallback, useMemo, useState } from "react";
import { useEngineeringProjectHistory } from "../engineering/engineeringHistory";
import { createEngineeringProject, deriveEngineeringProject, addEngineeringPart, updateEngineeringParts, updateEngineeringPart, updateEngineeringAssemblies, updateEngineeringSketches, updateEngineeringJoints, updateEngineeringConstraints, updateEngineeringFeatureOutputs, updateEngineeringReview, toggleEngineeringFeature, updateEngineeringFeatureLabel, removeEngineeringPart, updateEngineeringParameters, updateLegacyDesignProfile, type EngineeringPart } from "../engineering/engineeringProjectModel";
import { recomputeEngineeringFeatureGraph } from "../engineering/cadFeatureGraph";
import { createOcctFeatureExecutor } from "../engineering/occtFeatureExecutor";
import type { CadGeometryDefinition, CadJoint } from "../engineering/cadKernel";
import { getGroupTransformAnchorPartId, type CadAssembly, type CadSketch } from "../engineering/cadAdvanced";
import EngineeringViewport from "../components/cad/EngineeringViewport";
import CadAdvancedTools from "../components/cad/CadAdvancedTools";
import CadConstraintPanel from "../components/cad/CadConstraintPanel";
import CadFeatureTree from "../components/cad/CadFeatureTree";
import CadInterchangePanel from "../components/cad/CadInterchangePanel";
import EngineeringAnalysisPanel from "../components/cad/EngineeringAnalysisPanel";
import EngineeringCatalogPanel from "../components/cad/EngineeringCatalogPanel";
import EngineeringDesignReviewPanel from "../components/cad/EngineeringDesignReviewPanel";
import EngineeringParameterExpressionPanel from "../components/cad/EngineeringParameterExpressionPanel";
import SheetMetalPanelTool from "../components/cad/SheetMetalPanelTool";
import EquipmentGroupConfigurator from "../components/cad/EquipmentGroupConfigurator";
import ShaftWizard from "../components/cad/ShaftWizard";
import LegacyLiftDesignerPanel from "../components/cad/LegacyLiftDesignerPanel";
import type { LiftDesignInput } from "../engineering/liftDesignEngine";
import EscalatorWizard from "../components/cad/EscalatorWizard";
import type { ElevatorCategory, Specs } from "../engineering/elevatorCatalog";
import { legacySpecsToLiftParameters } from "../components/cad/LegacyLiftDesignerPanel";
import { useEngineeringCloudPersistence } from "@/lib/useEngineeringCloudPersistence";
function legacySpecsToParams(category:Exclude<ElevatorCategory,"escalator">,specs:Specs){return legacySpecsToLiftParameters(category,specs);}

function partFromMesh(name:string,result:NonNullable<EngineeringPart["occtMesh"]>,sourcePartIds:string[]=[],feature?:{workerType:string;parameters:Record<string,unknown>;sourceSketchId?:string}):EngineeringPart{
 const p=result.positions;let minX=Infinity,minY=Infinity,minZ=Infinity,maxX=-Infinity,maxY=-Infinity,maxZ=-Infinity;
 for(let i=0;i<p.length;i+=3){minX=Math.min(minX,p[i]);maxX=Math.max(maxX,p[i]);minY=Math.min(minY,p[i+1]);maxY=Math.max(maxY,p[i+1]);minZ=Math.min(minZ,p[i+2]);maxZ=Math.max(maxZ,p[i+2]);}
 if(!Number.isFinite(minX))throw new Error("OCCT mesh has no vertices");
 return {id:crypto.randomUUID(),kind:"cad-solid",name,x:minX,y:minY,z:minZ,width:Math.max(.001,maxX-minX),depth:Math.max(.001,maxY-minY),height:Math.max(.001,maxZ-minZ),material:"user-defined",editable:true,featureOperation:feature?.workerType||"occt-solid",sourcePartIds,occtFeature:feature,occtMesh:result};
}
function partFromGeometry(name:string,definition:CadGeometryDefinition):EngineeringPart{
 const points=definition.profile||[],xs=points.map(p=>p.x),ys=points.map(p=>p.y);
 const minX=Math.min(0,...xs),minY=Math.min(0,...ys),maxX=Math.max(1,...xs),maxY=Math.max(1,...ys),depth=Math.max(1,Number(definition.depthMm)||100);
 return {id:crypto.randomUUID(),kind:"cad-solid",name,x:minX,y:minY,z:0,width:maxX-minX,depth:Math.max(1,maxY-minY),height:depth,material:"user-defined",editable:true,featureOperation:definition.kind,cadGeometry:definition};
}
export function AdvancedCadWorkbench({onBack,equipmentType="elevator"}:{onBack:()=>void;equipmentType?:"elevator"|"escalator"}){
 const history=useEngineeringProjectHistory(()=>equipmentType==="elevator"?createEngineeringProject("elevator"):createEngineeringProject("escalator"));
 const project=history.project;
 const [selectedCloudProject,setSelectedCloudProject]=useState("");
 const [selectedPartId,setSelectedPartId]=useState<string>();
 const [selectedPartIds,setSelectedPartIds]=useState<string[]>([]);
 const selectPart=useCallback((id:string,additive=false)=>{if(!additive){setSelectedPartId(id);setSelectedPartIds([id]);return;}setSelectedPartIds(current=>{const next=current.includes(id)?current.filter(item=>item!==id):[...current,id];setSelectedPartId(next[next.length-1]);return next;});},[]);
 const transformParts=useCallback((patches:Array<{id:string;patch:Partial<EngineeringPart>}>)=>history.setProject(current=>{const currentParts=deriveEngineeringProject(current).parts;const patchById=new Map(patches.map(item=>[item.id,item.patch]));const updated=updateEngineeringParts(current,currentParts.map(part=>patchById.has(part.id)?{...part,...patchById.get(part.id)}:part));const joints=(current.joints||[]) as CadJoint[];if(!joints.length)return updated;const anchorId=getGroupTransformAnchorPartId(currentParts,joints,patches.map(item=>item.id),patches[0]?.id);const solved=deriveEngineeringProject(updated,anchorId).parts;return updateEngineeringParts(updated,solved);}),[history.setProject]);
 const [selectedCloudVersion,setSelectedCloudVersion]=useState("");
 const restoreCloudProject=useCallback((model:typeof project)=>history.setProject(model),[history.setProject]);
 const cloud=useEngineeringCloudPersistence(project,restoreCloudProject);
 const derived=useMemo(()=>deriveEngineeringProject(project),[project]);
 const parts=derived.parts;
 const addPart=(part:EngineeringPart)=>history.setProject(current=>addEngineeringPart(current,part));
 const createMeshPart=(name:string,result:NonNullable<EngineeringPart["occtMesh"]>,sourceIds:string[]=[],feature?:{workerType:string;parameters:Record<string,unknown>;sourceSketchId?:string})=>addPart(partFromMesh(name,result,sourceIds,feature));
 const recompute=async()=>{const result=await recomputeEngineeringFeatureGraph(project,createOcctFeatureExecutor(project));if(result.rolledBack||result.failed.length)throw new Error(result.failed.map(x=>x.message).join("; ")||"Recompute rolled back");history.setProject(current=>updateEngineeringFeatureOutputs(current,result.parts));};
 return <div className="min-h-screen bg-slate-100 px-3 py-5 text-slate-800 sm:px-6" dir="auto">
  <div className="mx-auto max-w-[1600px] space-y-4">
   <header className="flex flex-wrap items-center justify-between gap-3 rounded-lg border bg-white p-4"><div className="min-w-[260px] flex-1"><p className="text-xs tracking-widest text-amber-700">ILIANA LIFT / ADVANCED CAD</p><h1 className="text-2xl font-bold">{project.equipmentType==="elevator"?"محیط مهندسی پیشرفته آسانسور":"محیط مهندسی پیشرفته پله‌برقی"}</h1><p className="text-xs text-slate-500">Feature history · Sketch constraints · OCCT B-rep · Assembly · Interference · CAD interchange</p><input aria-label="نام پروژه" className="mt-2 w-full max-w-sm rounded border px-2 py-1 text-sm" value={project.name} onChange={event=>history.setProject(current=>({...current,name:event.target.value,revision:current.revision+1,updatedAt:new Date().toISOString()}))}/><p className="mt-1 text-xs text-slate-500">{cloud.message||"پروژه تا اولین ذخیره صریح فقط محلی است."}</p></div><div className="flex flex-wrap items-center gap-2"><span className="rounded border px-3 py-2 text-xs">REV {project.revision} · {parts.length} قطعه · سرور {cloud.serverRevision||"—"}</span><button className="rounded bg-amber-700 px-3 py-2 text-sm text-white disabled:opacity-50" disabled={cloud.status==="saving"} onClick={()=>void cloud.saveNow()}>{cloud.status==="saving"?"در حال ذخیره…":"ذخیره / همگام‌سازی"}</button><select aria-label="بازیابی پروژه ابری" className="max-w-48 rounded border px-2 py-2 text-xs" value={selectedCloudProject} onChange={event=>{const id=event.target.value;setSelectedCloudProject(id);setSelectedCloudVersion("");if(id)void cloud.load(id).catch(error=>alert(error instanceof Error?error.message:"بازیابی پروژه ناموفق بود"));}}><option value="">بازیابی پروژه…</option>{cloud.projects.map(item=><option key={item.id} value={item.id}>{item.name} · v{item.revision}</option>)}</select>{cloud.projectId&&<select aria-label="تاریخچه نسخه‌های CAD" className="max-w-44 rounded border px-2 py-2 text-xs" value={selectedCloudVersion} onChange={event=>{const revision=event.target.value;setSelectedCloudVersion(revision);if(revision)void cloud.restoreVersion(Number(revision)).catch(error=>alert(error instanceof Error?error.message:"بازیابی نسخه ناموفق بود"));}}><option value="">تاریخچه نسخه‌ها…</option>{cloud.versions.map(version=><option key={version.id} value={version.revision}>نسخه {version.revision} · {new Date(version.createdAt).toLocaleString()}</option>)}</select>}{cloud.recoveryAvailable&&<button className="rounded border border-amber-700 px-3 py-2 text-xs text-amber-800" onClick={cloud.restoreLocalDraft}>بازیابی پیش‌نویس محلی</button>}{cloud.status==="conflict"&&cloud.recoveryAvailable&&<button className="rounded border border-rose-700 px-3 py-2 text-xs text-rose-800" onClick={()=>void cloud.saveRecoveredCopy()}>ذخیره پیش‌نویس به‌عنوان پروژه جداگانه</button>}<button className="rounded bg-slate-800 px-3 py-2 text-sm text-white" onClick={onBack}>بازگشت به CAD پارامتریک</button></div></header>
   {project.equipmentType==="elevator"&&<><LegacyLiftDesignerPanel profile={project.legacyDesign} onChange={(category,specs)=>history.setProject(current=>updateEngineeringParameters(updateLegacyDesignProfile(current,category,specs),legacySpecsToParams(category,specs)))}/><ShaftWizard value={project.parameters as LiftDesignInput} onApply={patch=>history.setProject(current=>updateEngineeringParameters(current,patch))}/></>}
   {project.equipmentType==="escalator"&&<EscalatorWizard value={project.parameters as import("../engineering/escalatorDesignEngine").EscalatorInput} onApply={patch=>history.setProject(current=>updateEngineeringParameters(current,patch))}/>}
   <EngineeringViewport parts={parts} equipmentType={project.equipmentType} bounds={derived.bounds} selectedPartId={selectedPartId} selectedPartIds={selectedPartIds} assemblies={(project.assemblies||[]) as CadAssembly[]} joints={(project.joints||[]) as CadJoint[]} onSelectPart={selectPart} onTransformPart={(id,patch)=>history.setProject(current=>updateEngineeringPart(current,id,patch))} onTransformParts={transformParts}/>
   <CadFeatureTree project={project} parts={parts} canUndo={history.canUndo} canRedo={history.canRedo} onUndo={history.undo} onRedo={history.redo} onRemovePart={id=>history.setProject(current=>removeEngineeringPart(current,id))} onToggleFeature={id=>history.setProject(current=>toggleEngineeringFeature(current,id))} onRenameFeature={(id,label)=>history.setProject(current=>updateEngineeringFeatureLabel(current,id,label))} onRecompute={recompute}/>
   <CadAdvancedTools parts={parts} assemblies={(project.assemblies||[]) as CadAssembly[]} sketches={(project.sketches||[]) as CadSketch[]} joints={(project.joints||[]) as CadJoint[]} onPartsChange={next=>history.setProject(current=>updateEngineeringParts(current,next))} onAssembliesChange={next=>history.setProject(current=>updateEngineeringAssemblies(current,next))} onSketchesChange={next=>history.setProject(current=>updateEngineeringSketches(current,next))} onJointsChange={next=>history.setProject(current=>updateEngineeringJoints(current,next))} onCreateSolid={(definition,name)=>addPart(partFromGeometry(name,definition))} onCreateOcctSolid={(definition,name,result)=>addPart({...partFromMesh(name,result),cadGeometry:definition})} onCreateOcctPart={createMeshPart}/>
   <CadConstraintPanel parts={parts} constraints={project.constraints||[]} onChange={next=>history.setProject(current=>updateEngineeringConstraints(current,next))}/>
   <EquipmentGroupConfigurator equipmentType={project.equipmentType} project={project} parts={parts} onGenerate={generated=>history.setProject(current=>generated.reduce((next,part)=>addEngineeringPart(next,part),current))}/>
   <EngineeringCatalogPanel equipmentType={project.equipmentType} parts={parts} onAdd={addPart}/>
   <EngineeringParameterExpressionPanel project={project} onChange={next=>history.setProject(next)}/>
   <EngineeringAnalysisPanel project={project} onChange={patch=>history.setProject(current=>({...current,analysisInputs:{...(current.analysisInputs||{}),...patch},revision:current.revision+1,updatedAt:new Date().toISOString()}))}/>
   <EngineeringDesignReviewPanel project={project} onUpdate={(id,patch)=>history.setProject(current=>updateEngineeringReview(current,id,patch))}/>
   <SheetMetalPanelTool/>
   <CadInterchangePanel project={project} parts={parts} sketches={(project.sketches||[]) as CadSketch[]} drawings={derived.drawings} onImportPart={addPart} onImportSketches={sketches=>history.setProject(current=>updateEngineeringSketches(current,[...(current.sketches||[]),...sketches]))} onImportProject={next=>history.setProject(next)}/>
  </div>
 </div>;
}
