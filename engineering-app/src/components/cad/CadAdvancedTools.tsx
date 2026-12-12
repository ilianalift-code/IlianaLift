import React,{useMemo,useState} from "react";
import * as THREE from "three";
import type {EngineeringPart} from "../helpers/engineeringProjectModel";
import type {CadAssembly,CadSketch,SketchConstraintKind,SketchEntity,CadJoint} from "../helpers/cadAdvanced";
import {createCadId,detectOrientedBoxInterferences,translateEngineeringParts,moveAssemblyTree,solveSketchConstraints} from "../helpers/cadAdvanced";
import {exportCadSketchDxf} from "../helpers/cadInterchange";
import {OCCT_CAD_WORKER_URL} from "../helpers/occtRuntime";
import { useLanguage } from "../helpers/i18n";
import {validateClosedProfile,sketchEntityToProfile,sampleSketchEntity,validateCadJoints,solveAssemblyKinematics,simulateAssemblyMotion,type CadGeometryDefinition,type CadDimension,type CadMotionFrame} from "../helpers/cadKernel";

type Props={
 parts:EngineeringPart[];assemblies:CadAssembly[];sketches:CadSketch[];joints:CadJoint[];
 onPartsChange:(parts:EngineeringPart[])=>void;onAssembliesChange:(items:CadAssembly[])=>void;
 onSketchesChange:(items:CadSketch[])=>void;onJointsChange:(items:CadJoint[])=>void;
 onCreateSolid:(definition:CadGeometryDefinition,name:string)=>void;
 onCreateOcctSolid:(definition:CadGeometryDefinition,name:string,result:NonNullable<EngineeringPart["occtMesh"]>)=>void;
 onCreateOcctPart:(name:string,result:NonNullable<EngineeringPart["occtMesh"]>,sourcePartIds?:string[],feature?:{workerType:string;parameters:Record<string,unknown>;sourceSketchId?:string})=>void;
};
type OcctWorkerResult = {
 positions?: ArrayLike<number>; normals?: ArrayLike<number>; indices?: ArrayLike<number>;
 brep?: string; volumeMm3?: number; faceGroups?: ArrayLike<number>; faceGroupsIndexed?: ArrayLike<number>;
 topologyIdentity?: NonNullable<EngineeringPart["occtMesh"]>["topologyIdentity"];
 topologyEvolution?: NonNullable<EngineeringPart["occtMesh"]>["topologyEvolution"];
 topology?: { faces?: number; edges?: number; vertices?: number }; valid?: boolean;
 surfaceAreaMm2?: number; centerOfMass?: { x?: number; y?: number; z?: number } | number[];
 results?: Array<{ firstId: string; secondId: string; overlapVolumeMm3?: number; kind: string; message?: string; topology?: Record<string, number> }>;
 checkedPairs?: number;
};
const relations:Array<{value:SketchConstraintKind;label:string}>=[
 {value:"horizontal",label:"افقی"},{value:"vertical",label:"عمودی"},{value:"parallel",label:"موازی"},{value:"perpendicular",label:"عمود"},
 {value:"coincident",label:"هم‌مکان"},{value:"equal",label:"هم‌اندازه"},{value:"equal-radius",label:"شعاع برابر"},{value:"concentric",label:"هم‌مرکز"},{value:"tangent",label:"مماس"},
 {value:"distance",label:"طول / فاصله"},{value:"radius",label:"شعاع اصلی"},{value:"minor-radius",label:"شعاع فرعی بیضی"},{value:"ellipse-ratio",label:"نسبت بیضی"},{value:"angle",label:"زاویه"},{value:"horizontal-distance",label:"فاصله افقی"},{value:"vertical-distance",label:"فاصله عمودی"},{value:"midpoint",label:"نقطه میانی"},{value:"point-on-line",label:"نقطه روی خط"},{value:"point-on-circle",label:"نقطه روی دایره"},{value:"point-on-ellipse",label:"نقطه روی بیضی"},{value:"point-distance",label:"فاصله دو نقطه"},{value:"x-distance",label:"فاصله افقی دو نقطه"},{value:"y-distance",label:"فاصله عمودی دو نقطه"},{value:"fixed",label:"قفل هندسه"},{value:"lock-point",label:"قفل نقطه"}
];
export default function CadAdvancedTools({parts,assemblies,sketches,joints,onPartsChange,onAssembliesChange,onSketchesChange,onJointsChange,onCreateSolid,onCreateOcctSolid,onCreateOcctPart}:Props){
 const { tr, direction } = useLanguage();
 const [selected,setSelected]=useState<string[]>([]),[name,setName]=useState(tr("مونتاژ جدید")),[delta,setDelta]=useState({x:0,y:0,z:0}),[parentAssemblyId,setParentAssemblyId]=useState("");
 const [jointKind,setJointKind]=useState<CadJoint["kind"]>("fixed"),[jointValue,setJointValue]=useState(0),[jointSecondaryValue,setJointSecondaryValue]=useState(0),[jointTertiaryValue,setJointTertiaryValue]=useState(0),[jointRatio,setJointRatio]=useState(1),[jointPitchMm,setJointPitchMm]=useState(10),[edgeModifierValue,setEdgeModifierValue]=useState(2),[shellFaceIndex,setShellFaceIndex]=useState(0),[edgeIndex,setEdgeIndex]=useState(-1),[topologyReport,setTopologyReport]=useState<OcctWorkerResult | null>(null),[materialDensity,setMaterialDensity]=useState(7850),[patternCount,setPatternCount]=useState(3),[patternSpacing,setPatternSpacing]=useState(100),[patternAxis,setPatternAxis]=useState<"x"|"y"|"z">("x"),[patternAngleDeg,setPatternAngleDeg]=useState(360),[loftSketchIds,setLoftSketchIds]=useState<string[]>([]),[loftRuled,setLoftRuled]=useState(false),[sweepPathText,setSweepPathText]=useState("[{\"x\":0,\"y\":0,\"z\":0},{\"x\":0,\"y\":0,\"z\":500},{\"x\":250,\"y\":0,\"z\":750}]"),[primitiveSize,setPrimitiveSize]=useState({width:100,depth:100,height:100,radius:50}),[primitiveType,setPrimitiveType]=useState<"box"|"cylinder">("box"),[offsetDistance,setOffsetDistance]=useState(2),[transformOperation,setTransformOperation]=useState<"translate"|"rotate"|"mirror"|"scale">("translate"),[transformValue,setTransformValue]=useState(100),[transformAxis,setTransformAxis]=useState<"x"|"y"|"z">("x");
 const [kinematicMode,setKinematicMode]=useState<"spatial"|"planar">("spatial");
 const [jointAxis,setJointAxis]=useState<"x"|"y"|"z">("x"),[jointChildOffset,setJointChildOffset]=useState({x:0,y:0,z:0});
  const [motionJointId,setMotionJointId]=useState("");const [motionFrom,setMotionFrom]=useState(0),[motionTo,setMotionTo]=useState(90),[motionSteps,setMotionSteps]=useState(24),[motionFrames,setMotionFrames]=useState<CadMotionFrame[]>([]),[motionFrameIndex,setMotionFrameIndex]=useState(0);
 const [activeId,setActiveId]=useState(sketches[0]?.id||""),[sketchName,setSketchName]=useState(tr("اسکچ جدید")),[sketchPlane,setSketchPlane]=useState<"XY"|"XZ"|"YZ">("XY"),[mode,setMode]=useState<"polyline"|"circle"|"ellipse"|"arc"|"spline">("polyline"),[radius,setRadius]=useState(100),[ellipseMinorRadius,setEllipseMinorRadius]=useState(60),[dimensionMm,setDimensionMm]=useState(250),[dimensionKind,setDimensionKind]=useState<CadDimension["kind"]>("length");
 const [arcStartDeg,setArcStartDeg]=useState(0),[arcEndDeg,setArcEndDeg]=useState(180),[splineControlText,setSplineControlText]=useState("[]");
 const [constraintSegmentIndex,setConstraintSegmentIndex]=useState(0),[constraintSecondSegmentIndex,setConstraintSecondSegmentIndex]=useState(0),[constraintPointIndex,setConstraintPointIndex]=useState(0),[constraintSecondPointIndex,setConstraintSecondPointIndex]=useState(0);
 const [solidOperation,setSolidOperation]=useState<"extrude"|"revolve">("extrude"),[solidDepth,setSolidDepth]=useState(100),[solidName,setSolidName]=useState(tr("قطعه ساخته‌شده از اسکچ"));
 const [occtBusy,setOcctBusy]=useState(false),[occtMessage,setOcctMessage]=useState("");
 const [exactInterferenceResults,setExactInterferenceResults]=useState<Array<{firstId:string;secondId:string;overlapVolumeMm3?:number;kind:string;message?:string;topology?:Record<string,number>}>>([]);
 const [holeDiameter,setHoleDiameter]=useState(12),[holeDepth,setHoleDepth]=useState(100),[holeAxis,setHoleAxis]=useState<"x"|"y"|"z">("z"),[holeOrigin,setHoleOrigin]=useState({x:0,y:0,z:0}),[counterboreDiameter,setCounterboreDiameter]=useState(0),[counterboreDepth,setCounterboreDepth]=useState(5);
 const collisions=useMemo(()=>detectOrientedBoxInterferences(parts),[parts]),jointIssues=useMemo(()=>validateCadJoints(parts,joints),[parts,joints]),kinematic=useMemo(()=>solveAssemblyKinematics(parts,joints,undefined,{mode:kinematicMode}).status,[parts,joints,kinematicMode]),active=sketches.find(s=>s.id===activeId);
 const makeOcctSolid=async()=>{
  if(!active)return;
  const closed=[...active.entities].filter(e=>e.closed);
  if(!closed.length){setOcctMessage(tr("حداقل یک پروفیل بسته برای ساخت حجم لازم است."));return;}
  const area=(e:SketchEntity)=>{const pts=sampleSketchEntity(e,96);return Math.abs(pts.reduce((sum,p,i)=>{const n=pts[(i+1)%pts.length];return sum+p.x*n.y-n.x*p.y;},0)/2);};
  const target=[...closed].sort((a,b)=>area(b)-area(a))[0];
  const profileOf=(entity:SketchEntity)=>sampleSketchEntity(entity,96);
  const profileLoops=closed.map(profileOf);
  setOcctBusy(true);setOcctMessage(tr("در حال آماده‌سازی موتور دقیق OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);
   if(!response.ok)throw new Error(tr("دریافت Worker موتور OCCT ناموفق بود."));
   const source=await response.text();
   blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));
   worker=new Worker(blobUrl,{type:"module"});
   const currentWorker=worker,currentBlobUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{currentWorker.terminate();URL.revokeObjectURL(currentBlobUrl);};
    currentWorker.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای OCCT"));return;}
     if(data?.type==="occt-solid-result"){
      cleanup();
      const plane=active.plane;
      const axis=plane==="XY"?{point:{x:0,y:0,z:0},direction:{x:0,y:1,z:0}}:{point:{x:0,y:0,z:0},direction:{x:0,y:0,z:1}};
      const definition:CadGeometryDefinition={kind:solidOperation,plane,profile:profileOf(target),profileLoops,revolveAngleDeg:solidOperation==="revolve"?360:undefined,revolveAxis:solidOperation==="revolve"?axis:undefined,depthMm:solidDepth,segments:64,sourceSketchId:active.id};
      onCreateOcctSolid(definition,solidName,{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      });
      setOcctMessage(`حجم دقیق OCCT با ${profileLoops.length-1} حلقه داخلی ساخته شد · ${Number(data.volumeMm3).toLocaleString("fa-IR")} mm³`);
      resolve();
     }
    };
    currentWorker.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    currentWorker.postMessage({type:"build-sketch-solid",sketch:{...active,entities:active.entities.map(entity=>entity.kind==="arc"||entity.kind==="spline"?{...entity,kind:"polyline",points:sampleSketchEntity(entity,96)}:entity)},operation:solidOperation,depthMm:solidDepth,revolveAngleDeg:360});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makeLoftOperation=async()=>{
  const sections=loftSketchIds.map(id=>sketches.find(s=>s.id===id)).filter((s):s is CadSketch=>Boolean(s));
  if(sections.length<2){setOcctMessage(tr("برای Loft حداقل دو اسکچ مقطع انتخاب کنید."));return;}
  if(sections.some(s=>!s.entities.some(e=>e.closed))){setOcctMessage(tr("هر اسکچ انتخاب‌شده برای Loft باید یک پروفیل بسته داشته باشد."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال ساخت Loft دقیق با OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);if(!response.ok)throw new Error(tr("دریافت Worker عملیات Loft ناموفق بود."));
   const source=await response.text();blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای Loft OCCT"));return;}
     if(data?.type==="occt-loft-result"){
      cleanup();
      onCreateOcctPart("حجم Loft · "+sections.length+" مقطع",{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      },[],{workerType:"loft-solid",parameters:{sectionSketchIds:loftSketchIds,ruled:loftRuled}});
      setOcctMessage("حجم Loft دقیق ساخته شد · "+sections.length+" مقطع · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");resolve();
     }
    };
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage({type:"loft-solid",sections:sections.map(section=>({...section,entities:section.entities.map(entity=>entity.kind==="arc"||entity.kind==="spline"?{...entity,kind:"polyline",points:sampleSketchEntity(entity,96)}:entity)})),ruled:loftRuled});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makePatternOperation=async(operation:"linear"|"circular")=>{
  const selectedSolids=selected.map(id=>parts.find(p=>p.id===id)).filter((p):p is EngineeringPart=>Boolean(p?.occtMesh?.brep));
  if(selectedSolids.length!==1){setOcctMessage(tr("برای الگو، دقیقاً یک قطعه ساخته‌شده با OCCT را انتخاب کنید."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال تولید الگوی دقیق در OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);if(!response.ok)throw new Error(tr("دریافت Worker الگوی قطعات ناموفق بود."));
   const source=await response.text();blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای الگوی OCCT"));return;}
     if(data?.type==="occt-pattern-result"){
      cleanup();
      onCreateOcctPart("الگوی "+(operation==="linear"?"خطی":"دایره‌ای")+" · "+patternCount+" نمونه",{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      },[selectedSolids[0].id],{workerType:"pattern-solid",parameters:{operation,axis:patternAxis,count:patternCount,spacing:patternSpacing,angleDeg:patternAngleDeg}});
      setOcctMessage("الگوی دقیق OCCT ساخته شد · "+patternCount+" نمونه · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");resolve();
     }
    };
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage({type:"pattern-solid",operation,axis:patternAxis,count:patternCount,spacing:patternSpacing,angleDeg:patternAngleDeg,brep:selectedSolids[0].occtMesh!.brep,sourcePartIds:selectedSolids.map(p=>p.id)});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makeShellOperation=async()=>{
  const selectedSolids=selected.map(id=>parts.find(p=>p.id===id)).filter((p):p is EngineeringPart=>Boolean(p?.occtMesh?.brep));
  if(selectedSolids.length!==1){setOcctMessage(tr("برای پوسته‌سازی، دقیقاً یک قطعه ساخته‌شده با OCCT را انتخاب کنید."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال ایجاد پوسته توخالی با OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);if(!response.ok)throw new Error(tr("دریافت Worker پوسته‌سازی ناموفق بود."));
   const source=await response.text();blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای پوسته‌سازی OCCT"));return;}
     if(data?.type==="occt-modifier-result"){
      cleanup();
      onCreateOcctPart("پوسته توخالی",{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      },[selectedSolids[0].id],{workerType:"shell-solid",parameters:{faceIndex:shellFaceIndex,thickness:edgeModifierValue}});
      setOcctMessage("پوسته توخالی ساخته شد · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");resolve();
     }
    };
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage({type:"shell-solid",faceIndex:shellFaceIndex,thickness:edgeModifierValue,brep:selectedSolids[0].occtMesh!.brep,sourcePartIds:[selectedSolids[0].id]});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makeEdgeModifier=async(operation:"fillet"|"chamfer")=>{
  const selectedSolids=selected.map(id=>parts.find(p=>p.id===id)).filter((p):p is EngineeringPart=>Boolean(p?.occtMesh?.brep));
  if(selectedSolids.length!==1){setOcctMessage(tr("برای فیلتِر یا پخ، دقیقاً یک قطعه ساخته‌شده با OCCT را انتخاب کنید."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال اجرای عملیات لبه در OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);if(!response.ok)throw new Error(tr("دریافت Worker عملیات لبه ناموفق بود."));
   const source=await response.text();blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای عملیات لبه OCCT"));return;}
     if(data?.type==="occt-modifier-result"){
      cleanup();
      onCreateOcctPart("قطعه "+(operation==="fillet"?"لبه‌گرد":"پخ‌خورده"),{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      },[selectedSolids[0].id],{workerType:"edge-modifier",parameters:{operation,value:edgeModifierValue,edgeIndices:edgeIndex>=0?[edgeIndex]:undefined}});
      setOcctMessage("عملیات "+(operation==="fillet"?"Fillet":"Chamfer")+" در OCCT انجام شد · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");resolve();
     }
    };
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage({type:"edge-modifier",operation,value:edgeModifierValue,edgeIndices:edgeIndex>=0?[edgeIndex]:undefined,brep:selectedSolids[0].occtMesh!.brep,sourcePartIds:[selectedSolids[0].id]});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const runOcctFeature=async(payload:Record<string,unknown>,resultType:string,partName:string)=>{
  setOcctBusy(true);setOcctMessage(tr("در حال اجرای عملیات دقیق OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const url=OCCT_CAD_WORKER_URL;
   const response=await fetch(url);if(!response.ok)throw new Error(tr("دریافت موتور OCCT ناموفق بود."));
   blobUrl=URL.createObjectURL(new Blob([await response.text()],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   const data=await new Promise<OcctWorkerResult>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{if(event.data?.type==="occt-solid-error"){cleanup();reject(new Error(event.data.message||"خطای OCCT"));}else if(event.data?.type===resultType){cleanup();resolve(event.data);}};
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage(payload);
   });
   onCreateOcctPart(partName,{positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution},Array.isArray(payload.sourcePartIds)?payload.sourcePartIds as string[]:[],{workerType:String(payload.type),parameters:Object.fromEntries(Object.entries(payload).filter(([key])=>!["type","brep","firstBrep","secondBrep","sourcePartIds"].includes(key))),sourceSketchId:typeof payload.sourceSketchId==="string"?payload.sourceSketchId:undefined});
   setOcctMessage(partName+" ساخته شد · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makeSweepOperation=async()=>{
  if(!active){setOcctMessage(tr("ابتدا اسکچ مقطع Sweep را انتخاب کنید."));return;}
  const profileEntity=[...active.entities].reverse().find(e=>e.closed);
  if(!profileEntity){setOcctMessage(tr("اسکچ مقطع باید بسته باشد."));return;}
  try{const path=JSON.parse(sweepPathText);if(!Array.isArray(path)||path.length<2)throw new Error(tr("مسیر باید آرایه‌ای از حداقل دو نقطه سه‌بعدی باشد."));await runOcctFeature({type:"sweep-solid",profile:profileEntity,profilePlane:active.plane,profileOffsetMm:active.offsetMm||0,path,sourceSketchId:active.id,sourcePartIds:[]},"occt-sweep-result","حجم Sweep");}catch(error){setOcctMessage(error instanceof Error?error.message:"مسیر Sweep معتبر نیست.");}
 };
 const makePrimitiveOperation=()=>runOcctFeature({type:"primitive-solid",primitive:primitiveType,parameters:{...primitiveSize,origin:{x:0,y:0,z:0}}},"occt-primitive-result",primitiveType==="box"?"حجم مکعب‌مستطیل دقیق":"حجم استوانه دقیق");
 const makeHoleOperation=()=>{
  const part=parts.find(p=>p.id===selected[0]);
  if(selected.length!==1||!part?.occtMesh?.brep){setOcctMessage(tr("برای سوراخ‌کاری دقیق یک قطعه OCCT را انتخاب کنید."));return;}
  if(counterboreDiameter>0&&counterboreDiameter<=holeDiameter){setOcctMessage(tr("قطر خزینه باید از قطر سوراخ اصلی بیشتر باشد."));return;}
  return runOcctFeature({type:"hole-solid",brep:part.occtMesh.brep,diameter:holeDiameter,depth:holeDepth,axis:holeAxis,origin:holeOrigin,counterboreDiameter,counterboreDepth,sourcePartIds:[part.id]},"occt-modifier-result","قطعه سوراخ‌کاری‌شده");
 };
 const makeOffsetOperation=()=>{
  const part=parts.find(p=>p.id===selected[0]);if(selected.length!==1||!part?.occtMesh?.brep){setOcctMessage(tr("برای Offset یک قطعه OCCT را انتخاب کنید."));return;}
  return runOcctFeature({type:"offset-solid",brep:part.occtMesh.brep,distance:offsetDistance},"occt-modifier-result","قطعه Offset شده");
 };
 const makeTransformOperation=()=>{
  const part=parts.find(p=>p.id===selected[0]);if(selected.length!==1||!part?.occtMesh?.brep){setOcctMessage(tr("برای تبدیل هندسی یک قطعه OCCT را انتخاب کنید."));return;}
  const axis=transformAxis==="x"?{x:1,y:0,z:0}:transformAxis==="y"?{x:0,y:1,z:0}:{x:0,y:0,z:1};
  const parameters=transformOperation==="translate"?{x:transformAxis==="x"?transformValue:0,y:transformAxis==="y"?transformValue:0,z:transformAxis==="z"?transformValue:0}:transformOperation==="rotate"?{axis,angleDeg:transformValue}:transformOperation==="mirror"?{point:{x:0,y:0,z:0},normal:axis}:{center:{x:0,y:0,z:0},factor:Math.max(.001,transformValue/100)};
  return runOcctFeature({type:"transform-solid",operation:transformOperation,parameters,brep:part.occtMesh.brep,sourcePartIds:[part.id]},"occt-transform-result","قطعه تبدیل‌شده");
 };
 const inspectSelectedTopology=async()=>{
  const part=parts.find(p=>p.id===selected[0]);if(selected.length!==1||!part?.occtMesh?.brep){setOcctMessage(tr("برای تحلیل توپولوژی یک قطعه OCCT را انتخاب کنید."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال استخراج توپولوژی دقیق OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const url=OCCT_CAD_WORKER_URL;
   const response=await fetch(url);if(!response.ok)throw new Error(tr("دریافت Worker توپولوژی ناموفق بود."));
   blobUrl=URL.createObjectURL(new Blob([await response.text()],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   const result=await new Promise<OcctWorkerResult>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{if(event.data?.type==="occt-solid-error"){cleanup();reject(new Error(event.data.message||"خطای توپولوژی"));}else if(event.data?.type==="occt-inspect-result"){cleanup();resolve(event.data);}};
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker"));};
    current.postMessage({type:"inspect-brep",brep:part.occtMesh!.brep});
   });
   setTopologyReport(result);setOcctMessage("توپولوژی قطعه استخراج شد · "+(result.topology?.faces||0)+" سطح · "+(result.topology?.edges||0)+" یال · اعتبار "+(result.valid?"تأیید OCCT":"نامعتبر"));
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const makeBooleanOperation=async(operation:"cut"|"fuse"|"common")=>{
  const selectedSolids=selected.map(id=>parts.find(p=>p.id===id)).filter((p):p is EngineeringPart=>Boolean(p?.occtMesh?.brep));
  if(selectedSolids.length!==2){setOcctMessage(tr("برای عملیات بولی دقیق، دقیقاً دو قطعه ساخته‌شده با OCCT را انتخاب کنید."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال اجرای عملیات بولی دقیق در OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const workerUrl=OCCT_CAD_WORKER_URL;
   const response=await fetch(workerUrl);if(!response.ok)throw new Error(tr("دریافت Worker عملیات بولی ناموفق بود."));
   const source=await response.text();blobUrl=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   await new Promise<void>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{
     const data=event.data;
     if(data?.type==="occt-solid-error"){cleanup();reject(new Error(data.message||"خطای عملیات بولی OCCT"));return;}
     if(data?.type==="occt-boolean-result"){
      cleanup();
      onCreateOcctPart("نتیجه بولی "+(operation==="cut"?"تفریق":operation==="fuse"?"اتحاد":"اشتراک"),{
       positions:Array.from(data.positions as Float32Array),normals:Array.from(data.normals as Float32Array),indices:Array.from(data.indices as Uint32Array),brep:String(data.brep),volumeMm3:Number(data.volumeMm3),faceGroups:data.faceGroups?Array.from(data.faceGroups as Int32Array):undefined,faceGroupsIndexed:data.faceGroupsIndexed?Array.from(data.faceGroupsIndexed as Int32Array):undefined,topologyIdentity:data.topologyIdentity,topologyEvolution:data.topologyEvolution
      },selectedSolids.map(p=>p.id),{workerType:"boolean-op",parameters:{operation}});
      setOcctMessage("عملیات بولی دقیق OCCT انجام شد · حجم "+Number(data.volumeMm3).toLocaleString("fa-IR")+" mm³");resolve();
     }
    };
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker OCCT"));};
    current.postMessage({type:"boolean-op",operation,firstBrep:selectedSolids[0].occtMesh!.brep,secondBrep:selectedSolids[1].occtMesh!.brep,sourcePartIds:selectedSolids.map(p=>p.id)});
   });
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const createAssembly=()=>{if(selected.length>1)onAssembliesChange([...assemblies,{id:createCadId(),name:name.trim()||"مونتاژ جدید",partIds:selected,...(parentAssemblyId?{parentAssemblyId}:{})}]);};
 const createSketch=()=>{const item:CadSketch={id:createCadId(),name:sketchName.trim()||"اسکچ جدید",plane:sketchPlane,offsetMm:0,entities:[],constraints:[]};onSketchesChange([...sketches,item]);setActiveId(item.id);};
 const draw=(e:React.MouseEvent<SVGSVGElement>)=>{
  if(!active)return;const r=e.currentTarget.getBoundingClientRect(),x=(e.clientX-r.left)/r.width*600,y=(e.clientY-r.top)/r.height*360;
  if(mode==="circle"){
   const entity:SketchEntity={id:createCadId(),kind:"circle",points:[{x,y}],radius:Math.max(1,radius),dimensionMm:radius,closed:true};
   onSketchesChange(sketches.map(s=>s.id===active.id?{...s,entities:[...s.entities,entity]}:s));return;
  }
  const previous=active.entities.find(v=>v.kind==="polyline"&&!v.closed);
  const entities=previous?active.entities.map(v=>v.id===previous.id?{...v,points:[...v.points,{x,y}],dimensionMm}:v):[...active.entities,{id:createCadId(),kind:"polyline" as const,dimensionMm,points:[{x,y}],closed:false}];
  onSketchesChange(sketches.map(s=>s.id===active.id?{...s,entities}:s));
 };
 const updateDrivingDimension=(id:string,value:number)=>{
  if(!active||!Number.isFinite(value)||value<=0)return;
  const dimensions=(active.dimensions||[]).map(d=>d.id===id?{...d,value}:d);
  onSketchesChange(sketches.map(s=>s.id===active.id?solveSketchConstraints({...s,dimensions}):s));
 };
 const removeDrivingDimension=(id:string)=>{
  if(!active)return;
  const dimensions=(active.dimensions||[]).filter(d=>d.id!==id);
  onSketchesChange(sketches.map(s=>s.id===active.id?solveSketchConstraints({...s,dimensions}):s));
 };
 const addArcEntity=()=>{if(!active)return;const entity:SketchEntity={id:createCadId(),kind:"arc",points:[{x:300,y:180}],radius:Math.max(1,radius),startAngleRad:arcStartDeg*Math.PI/180,endAngleRad:arcEndDeg*Math.PI/180,closed:false};onSketchesChange(sketches.map(s=>s.id===active.id?{...s,entities:[...s.entities,entity]}:s));};
 const addSplineEntity=()=>{if(!active)return;try{const points=JSON.parse(splineControlText);if(!Array.isArray(points)||points.length<2||points.some(p=>!Number.isFinite(p.x)||!Number.isFinite(p.y)))throw new Error();const entity:SketchEntity={id:createCadId(),kind:"spline",points:points.map(p=>({x:Number(p.x),y:Number(p.y)})),degree:3,closed:false};onSketchesChange(sketches.map(s=>s.id===active.id?{...s,entities:[...s.entities,entity]}:s));}catch{setOcctMessage(tr("نقاط Spline باید آرایه JSON از مختصات x و y معتبر باشد."));}};
 const addDrivingDimension=()=>{
  if(!active)return;const target=active.entities[active.entities.length-1];if(!target)return;
  if((dimensionKind==="length"&&!["polyline","arc","spline"].includes(target.kind))||(dimensionKind!=="length"&&!["circle","ellipse","arc"].includes(target.kind)))return;
  const dimension:CadDimension={id:createCadId(),entityId:target.id,kind:dimensionKind,value:Math.max(0.001,dimensionMm),driving:true,segmentIndex:constraintSegmentIndex};
  const solved=solveSketchConstraints({...active,dimensions:[...(active.dimensions||[]),dimension]});
  onSketchesChange(sketches.map(s=>s.id===active.id?solved:s));
 };
 const closeProfile=()=>{
  if(!active)return;const target=[...active.entities].reverse().find(e=>e.kind==="polyline"&&!e.closed);
  if(!target||target.points.length<3)return;
  onSketchesChange(sketches.map(s=>s.id===active.id?{...s,entities:s.entities.map(e=>e.id===target.id?{...e,closed:true}:e)}:s));
 };
 const downloadSketchDxf=()=>{
  if(!active)return;
  const source=exportCadSketchDxf([active]);
  const url=URL.createObjectURL(new Blob([source],{type:"application/dxf"}));
  const anchor=document.createElement("a");anchor.href=url;anchor.download=(active.name||"IlianaLift-Sketch").replace(/[^a-zA-Z0-9_-]+/g,"-")+".dxf";anchor.click();URL.revokeObjectURL(url);
 };
 const addConstraint=(kind:SketchConstraintKind)=>{
  if(!active||!active.entities.length)return;const target=active.entities[active.entities.length-1];if(kind==="lock-point"&&!target.points.length)return;
  const needsTwo=!["distance","radius","minor-radius","ellipse-ratio","horizontal","vertical","horizontal-distance","vertical-distance","fixed","lock-point"].includes(kind);
  const ids=needsTwo?active.entities.slice(-2).map(e=>e.id):[target.id];
  if(needsTwo&&ids.length<2)return;
  const firstEntity=active.entities.find(e=>e.id===ids[0])||target;
  const suggested=target.kind==="ellipse"?(kind==="minor-radius"?target.minorRadius:kind==="ellipse-ratio"?(target.minorRadius||1)/(target.radius||1):target.radius):target.dimensionMm||(target.radius?target.radius:100);
  const reference=kind==="fixed"?{points:target.points.map(point=>({...point})),radius:target.radius,minorRadius:target.minorRadius,startAngleRad:target.startAngleRad,endAngleRad:target.endAngleRad}:kind==="lock-point"?{points:[{...(target.points[constraintPointIndex]||target.points[0])}]}:undefined;
  const c={id:createCadId(),kind,entityIds:ids,segmentIndex:constraintSegmentIndex,secondSegmentIndex:constraintSecondSegmentIndex,pointIndex:kind==="coincident"&&constraintPointIndex===0?Math.max(0,firstEntity.points.length-1):constraintPointIndex,secondPointIndex:constraintSecondPointIndex,...(reference?{reference}:{}),...(["distance","radius","minor-radius","ellipse-ratio","horizontal-distance","vertical-distance","point-distance","x-distance","y-distance"].includes(kind)?{value:Math.max(0.001,Number(suggested)||1)}:kind==="angle"?{value:90}:{})};
  onSketchesChange(sketches.map(s=>s.id===active.id?solveSketchConstraints({...s,constraints:[...s.constraints,c]}):s));
 };
 const makeSolid=()=>{
  if(!active)return;const target=[...active.entities].reverse().find(e=>e.closed);if(!target)return;
  const profile=sketchEntityToProfile(target,solidOperation),validation=validateClosedProfile(profile);
  if(!validation.valid)return;
  onCreateSolid({kind:solidOperation,plane:active.plane,profile,depthMm:solidDepth,segments:64,sourceSketchId:active.id},solidName);
 };
 const createJoint=()=>{
  if(selected.length<2)return;const parent=parts.find(p=>p.id===selected[0]),child=parts.find(p=>p.id===selected[1]);if(!parent||!child)return;
  const parentQ=new THREE.Quaternion().setFromEuler(new THREE.Euler(parent.rotationX||0,parent.rotationY||0,parent.rotationZ||0,"XYZ"));
  const childQ=new THREE.Quaternion().setFromEuler(new THREE.Euler(child.rotationX||0,child.rotationY||0,child.rotationZ||0,"XYZ"));
  const childPivotWorld=new THREE.Vector3(child.x,child.y,child.z).add(new THREE.Vector3(jointChildOffset.x,jointChildOffset.y,jointChildOffset.z).applyQuaternion(childQ));
  const parentLocalOffset=childPivotWorld.sub(new THREE.Vector3(parent.x,parent.y,parent.z)).applyQuaternion(parentQ.invert());
  onJointsChange([...joints,{id:createCadId(),kind:jointKind,parentPartId:parent.id,childPartId:child.id,offset:{x:parentLocalOffset.x,y:parentLocalOffset.y,z:parentLocalOffset.z},childOffset:{...jointChildOffset},axis:jointAxis,value:jointValue,secondaryValue:jointSecondaryValue,tertiaryValue:jointTertiaryValue,ratio:jointRatio,pitchMm:jointPitchMm,rotationOffset:{x:(child.rotationX||0)-(parent.rotationX||0),y:(child.rotationY||0)-(parent.rotationY||0),z:(child.rotationZ||0)-(parent.rotationZ||0)}}]);
};
const runExactInterferenceCheck=async()=>{
  const candidates=parts.filter(part=>Boolean(part.occtMesh?.brep));
  if(candidates.length<2){setOcctMessage(tr("برای بررسی دقیق حداقل دو قطعه دارای B-rep لازم است."));return;}
  setOcctBusy(true);setOcctMessage(tr("در حال بررسی اشتراک هندسی قطعات با OCCT…"));
  let worker:Worker|undefined,blobUrl:string|undefined;
  try{
   const url=OCCT_CAD_WORKER_URL;
   const response=await fetch(url);if(!response.ok)throw new Error(tr("دریافت Worker برخوردسنجی OCCT ناموفق بود."));
   blobUrl=URL.createObjectURL(new Blob([await response.text()],{type:"text/javascript"}));worker=new Worker(blobUrl,{type:"module"});
   const current=worker,currentUrl=blobUrl;
   const result=await new Promise<OcctWorkerResult>((resolve,reject)=>{
    const cleanup=()=>{current.terminate();URL.revokeObjectURL(currentUrl);};
    current.onmessage=(event:MessageEvent)=>{if(event.data?.type==="occt-solid-error"){cleanup();reject(new Error(event.data.message||"خطای OCCT"));}else if(event.data?.type==="occt-interference-result"){cleanup();resolve(event.data);}};
    current.onerror=(event:ErrorEvent)=>{cleanup();reject(new Error(event.message||"خطای Worker برخوردسنجی"));};
    current.postMessage({type:"interference-check",parts:candidates.map(part=>({id:part.id,brep:part.occtMesh!.brep})),volumeToleranceMm3:.001,distanceToleranceMm:.001});
   });
   setExactInterferenceResults(result.results||[]);
   setOcctMessage("بررسی دقیق OCCT انجام شد · "+result.checkedPairs+" جفت بررسی شد · "+(result.results||[]).length+" مورد برخورد/تماس/خطا");
  }catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
  finally{worker?.terminate();if(blobUrl)URL.revokeObjectURL(blobUrl);setOcctBusy(false);}
 };
 const runMotionSimulation=()=>{
  try{const frames=simulateAssemblyMotion(parts,joints,motionJointId,motionFrom,motionTo,motionSteps,{mode:kinematicMode});setMotionFrames(frames);setMotionFrameIndex(0);if(frames[0])onPartsChange(frames[0].parts);setOcctMessage("شبیه‌سازی حرکت ساخته شد · "+frames.length+" فریم · باقیمانده نهایی "+frames[frames.length-1].status.residual.toExponential(2));}
  catch(error){setOcctMessage(error instanceof Error?error.message:String(error));}
 };
 return <section dir={direction} className="mt-4 space-y-4 rounded-lg border bg-white p-4 text-slate-800">
  <header><span className="text-xs tracking-widest text-amber-700">ADVANCED CAD KERNEL</span><h2 className="text-lg font-bold">{tr("مونتاژ مقید، برخوردسنجی Mesh/BVH و مدل‌سازی Sketch")}</h2></header>
  <div className="grid gap-4 xl:grid-cols-2">
   <section className="space-y-3 rounded border p-3"><h3 className="font-bold">{tr("انتخاب گروهی و مونتاژهای سلسله‌مراتبی")}</h3>
    <div className="max-h-44 space-y-1 overflow-auto">{parts.map(p=><label key={p.id} className="flex min-h-9 items-center gap-2 text-sm"><input type="checkbox" checked={selected.includes(p.id)} onChange={()=>setSelected(v=>v.includes(p.id)?v.filter(id=>id!==p.id):[...v,p.id])}/>{p.name}<small className="text-slate-400">{p.id}</small></label>)}</div>
    <div className="flex flex-wrap gap-2"><select aria-label="مونتاژ والد" className="min-h-10 rounded border px-2" value={parentAssemblyId} onChange={e=>setParentAssemblyId(e.target.value)}><option value="">{tr("مونتاژ ریشه")}</option>{assemblies.map(a=><option key={a.id} value={a.id}>{a.name}</option>)}</select><input aria-label="نام مونتاژ" className="min-h-10 min-w-0 flex-1 rounded border px-2" value={name} onChange={e=>setName(e.target.value)}/><button className="rounded bg-slate-800 px-3 text-sm text-white" disabled={selected.length<2} onClick={createAssembly}>{tr("ثبت مونتاژ")}</button></div>
    <div className="grid grid-cols-3 gap-2">{(["x","y","z"] as const).map(a=><label key={a} className="text-xs">{a.toUpperCase()} mm<input className="mt-1 min-h-10 w-full rounded border px-2" type="number" value={delta[a]} onChange={e=>setDelta(v=>({...v,[a]:Number(e.target.value)}))}/></label>)}</div>
    <button className="min-h-10 w-full rounded border" disabled={!selected.length} onClick={()=>onPartsChange(translateEngineeringParts(parts,selected,delta))}>{tr("جابه‌جایی گروهی")}</button>
    <div className="rounded border-t pt-2"><b className="text-sm">{tr("رابطه مکانیکی قطعات")}</b><div className="mt-2 flex flex-wrap gap-2"><select aria-label="نوع اتصال" className="min-h-10 rounded border px-2" value={jointKind} onChange={e=>setJointKind(e.target.value as CadJoint["kind"])}><option value="fixed">{tr("صلب / ثابت")}</option><option value="revolute">{tr("لولایی")}</option><option value="slider">{tr("کشویی")}</option><option value="distance">{tr("فاصله ثابت")}</option><option value="cylindrical">{tr("استوانه‌ای")}</option><option value="screw">{tr("پیچی")}</option><option value="gear">{tr("چرخ‌دنده")}</option><option value="belt">{tr("تسمه")}</option><option value="planar">{tr("صفحه‌ای")}</option><option value="ball">{tr("کروی")}</option></select><select aria-label="محور اتصال" className="min-h-10 rounded border px-2" value={jointAxis} onChange={e=>setJointAxis(e.target.value as "x"|"y"|"z")}><option value="x">X</option><option value="y">Y</option><option value="z">Z</option></select><input aria-label="آفست محلی محور فرزند X" title="مختصات محلی محور اتصال روی قطعه فرزند، X" type="number" className="min-h-10 w-20 rounded border px-2" value={jointChildOffset.x} onChange={e=>setJointChildOffset(v=>({...v,x:Number(e.target.value)}))}/><input aria-label="آفست محلی محور فرزند Y" title="مختصات محلی محور اتصال روی قطعه فرزند، Y" type="number" className="min-h-10 w-20 rounded border px-2" value={jointChildOffset.y} onChange={e=>setJointChildOffset(v=>({...v,y:Number(e.target.value)}))}/><input aria-label="آفست محلی محور فرزند Z" title="مختصات محلی محور اتصال روی قطعه فرزند، Z" type="number" className="min-h-10 w-20 rounded border px-2" value={jointChildOffset.z} onChange={e=>setJointChildOffset(v=>({...v,z:Number(e.target.value)}))}/><input aria-label="مقدار اصلی اتصال" title="مقدار اصلی: mm یا rad بر اساس نوع اتصال" type="number" className="min-h-10 w-20 rounded border px-2" value={jointValue} onChange={e=>setJointValue(Number(e.target.value))}/><input aria-label="مقدار دوم اتصال" title="مقدار دوم برای استوانه‌ای و صفحه‌ای" type="number" className="min-h-10 w-20 rounded border px-2" value={jointSecondaryValue} onChange={e=>setJointSecondaryValue(Number(e.target.value))}/><input aria-label="مقدار سوم اتصال" title="زاویه سوم برای مفصل کروی برحسب rad" type="number" className="min-h-10 w-20 rounded border px-2" value={jointTertiaryValue} onChange={e=>setJointTertiaryValue(Number(e.target.value))}/><input aria-label="نسبت انتقال" title="نسبت چرخ‌دنده یا تسمه" type="number" step=".01" className="min-h-10 w-20 rounded border px-2" value={jointRatio} onChange={e=>setJointRatio(Number(e.target.value))}/><input aria-label="گام پیچ mm" title="گام پیچ برحسب میلی‌متر" type="number" className="min-h-10 w-20 rounded border px-2" value={jointPitchMm} onChange={e=>setJointPitchMm(Number(e.target.value))}/><button className="rounded bg-slate-800 px-3 text-sm text-white" disabled={selected.length!==2} onClick={createJoint}>{tr("ایجاد اتصال")}</button></div><p className="mt-1 text-xs text-slate-500">{joints.length} اتصال ثبت‌شده؛ روابط پس از تغییر ابعاد و قیود Sketch دوباره حل می‌شوند.</p><div className="mt-2 rounded border p-2 text-xs"><label className="mb-2 flex items-center gap-2">مدل سینماتیک<select aria-label="مدل سینماتیک" className="min-h-8 rounded border px-2" value={kinematicMode} onChange={e=>setKinematicMode(e.target.value as "spatial"|"planar")}><option value="spatial">فضایی سه‌بعدی</option><option value="planar">صفحه‌ای دوبعدی (محورهای لولایی Z)</option></select></label><b>وضعیت حل‌گر اسمبلی:</b> {kinematic.constraintState|| (kinematic.solved?"همگرا":"نامشخص")} · درجه آزادی: {kinematic.degreesOfFreedom??kinematic.movableDof} · رتبه ژاکوبین: {kinematic.jacobianRank??"—"} · معادلات افزونه: {kinematic.redundantEquations??"—"}<p className="mt-1 text-slate-500">{kinematic.message}</p>{kinematic.mechanismDiagnostics&&<p className="mt-1">اجزای مستقل: {kinematic.mechanismDiagnostics.componentCount} · حلقه‌های مستقل: {kinematic.mechanismDiagnostics.independentLoopCount}{kinematic.mechanismDiagnostics.fourBarCandidates.map(loop=><span key={loop.jointIds.join("|")} className={loop.matches?"ml-2 text-emerald-700":"ml-2 text-amber-700"}>چهارمیله‌ای: DOF مرجع ۱ / محاسبه {loop.observedDof} · {loop.matches?"مطابق":"عدم تطابق"}</span>)}</p>}{kinematic.mechanismDiagnostics?.loops.filter(loop=>loop.state==="inconsistent").map((loop,index)=><p key={index} className="text-amber-700">حلقه ناسازگار ({loop.jointIds.join("، ")}): باقیمانده {loop.residual.toExponential(2)}</p>)}{kinematic.singularity&&<p className={kinematic.singularity.rankDrop>0?"text-amber-700":"text-slate-500"}>وضعیت تکینگی: {kinematic.singularity.state} · افت رتبه: {kinematic.singularity.rankDrop} · نسبت شرط: {kinematic.singularity.conditionRatio.toExponential(2)}</p>}{kinematic.referenceMobility&&<p className={kinematic.referenceMobility.matches?"text-emerald-700":"text-amber-700"}>مرجع تک‌اتصالی {kinematic.referenceMobility.jointKind}: درجه آزادی مورد انتظار {kinematic.referenceMobility.expected} · محاسبه‌شده {kinematic.referenceMobility.observed} · {kinematic.referenceMobility.matches?"مطابق":"نیازمند بررسی"}</p>}{kinematic.jointDiagnostics?.filter(item=>item.state==="violated").map(item=><p key={item.jointId} className="text-amber-700">اتصال {item.jointId}: باقیمانده {item.residual.toExponential(2)}</p>)}</div>
     <div className="mt-3 space-y-2 rounded border bg-slate-50 p-2">
      <b className="text-xs">{tr("شبیه‌سازی حرکت مکانیزم")}</b>
      <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
       <label className="text-xs">{tr("اتصال محرک")}<select className="mt-1 min-h-9 w-full rounded border px-2" value={motionJointId} onChange={e=>setMotionJointId(e.target.value)}><option value="">{tr("انتخاب اتصال")}</option>{joints.filter(j=>["revolute","slider","screw"].includes(j.kind)).map(j=><option key={j.id} value={j.id}>{j.kind} · {j.id}</option>)}</select></label>
       <label className="text-xs">{tr("شروع")}<input type="number" className="mt-1 min-h-9 w-full rounded border px-2" value={motionFrom} onChange={e=>setMotionFrom(Number(e.target.value))}/></label>
       <label className="text-xs">{tr("پایان")}<input type="number" className="mt-1 min-h-9 w-full rounded border px-2" value={motionTo} onChange={e=>setMotionTo(Number(e.target.value))}/></label>
       <label className="text-xs">{tr("تعداد فریم")}<input type="number" min="2" max="180" className="mt-1 min-h-9 w-full rounded border px-2" value={motionSteps} onChange={e=>setMotionSteps(Math.max(2,Math.min(180,Number(e.target.value)||2)))}/></label>
      </div>
      <button className="min-h-9 rounded border px-3 text-xs" disabled={!motionJointId||occtBusy} onClick={runMotionSimulation}>{tr("محاسبه مسیر حرکت")}</button>
      {motionFrames.length>0&&<div className="space-y-1"><label className="block text-xs">فریم {motionFrameIndex+1} از {motionFrames.length} · مقدار محرک {motionFrames[motionFrameIndex]?.driverValue.toFixed(3)}</label><input aria-label="انتخاب فریم شبیه‌سازی" type="range" min="0" max={motionFrames.length-1} value={motionFrameIndex} onChange={e=>{const index=Number(e.target.value);setMotionFrameIndex(index);const frame=motionFrames[index];if(frame)onPartsChange(frame.parts);}} className="w-full"/><p className="text-xs text-slate-500">باقیمانده قید: {motionFrames[motionFrameIndex]?.status.residual.toExponential(2)} · جابه‌جایی فریم: {(motionFrames[motionFrameIndex]?.status as typeof motionFrames[number]["status"] & {motionContinuityDelta?:number}).motionContinuityDelta?.toFixed(3)??"—"} mm · برخوردها: {(motionFrames[motionFrameIndex]?.status as typeof motionFrames[number]["status"] & {collisionCount?:number}).collisionCount??0} · {motionFrames[motionFrameIndex]?.status.solved?"همگرا":"نیازمند بازبینی"}</p>{(motionFrames[motionFrameIndex]?.status as typeof motionFrames[number]["status"] & {degreesOfFreedomDelta?:number}).degreesOfFreedomDelta!==0&&<p className="text-amber-700">تغییر درجه آزادی نسبت به فریم قبل: {(motionFrames[motionFrameIndex]?.status as typeof motionFrames[number]["status"] & {degreesOfFreedomDelta?:number}).degreesOfFreedomDelta}</p>}{((motionFrames[motionFrameIndex]?.status as typeof motionFrames[number]["status"] & {sweptCollisionPairs?:Array<{firstId:string;secondId:string}>}).sweptCollisionPairs||[]).map(pair=><p key={pair.firstId+"|"+pair.secondId} className="text-rose-700">برخورد در مسیر نمونه‌برداری‌شده: {pair.firstId} ↔ {pair.secondId}</p>)}{motionFrames[motionFrameIndex]?.status.solved===false&&<p className="text-amber-700">این فریم به جواب معتبر نرسیده است؛ مسیر حرکت در این نقطه قابل تأیید نیست.</p>}</div>}
     </div>{jointIssues.length>0&&<div className="rounded border border-amber-300 bg-amber-50 p-2 text-xs text-amber-900">{jointIssues.map(issue=><p key={issue.jointId}>{issue.message}</p>)}</div>}</div>
    <div className="space-y-2 text-xs text-slate-500">{assemblies.map(a=><div key={a.id} className="flex flex-wrap items-center gap-2"><span>{a.parentAssemblyId?"↳ ":""}{a.name} · {a.partIds.length} قطعه</span><button className="rounded border px-2 py-1" onClick={()=>onPartsChange(moveAssemblyTree(parts,assemblies,a.id,delta))}>{tr("حرکت زیرمونتاژ")}</button></div>)}</div>
   </section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("عملیات دقیق بولی OCCT")}</h3><p className="text-xs text-slate-500">{tr("دو قطعه OCCT-backed را از فهرست انتخاب کنید تا نتیجه B-rep جدید ساخته و به مدل مرکزی افزوده شود.")}</p><div className="flex flex-wrap gap-2"><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==2||occtBusy||selected.some(id=>!parts.find(p=>p.id===id)?.occtMesh?.brep)} onClick={()=>makeBooleanOperation("cut")}>{tr("تفریق (Cut)")}</button><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==2||occtBusy||selected.some(id=>!parts.find(p=>p.id===id)?.occtMesh?.brep)} onClick={()=>makeBooleanOperation("fuse")}>{tr("اتحاد (Fuse)")}</button><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==2||occtBusy||selected.some(id=>!parts.find(p=>p.id===id)?.occtMesh?.brep)} onClick={()=>makeBooleanOperation("common")}>{tr("اشتراک (Common)")}</button></div></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Primitive · حجم‌های پایه دقیق")}</h3><select className="min-h-10 rounded border px-2 text-sm" value={primitiveType} onChange={e=>setPrimitiveType(e.target.value as "box"|"cylinder")}><option value="box">{tr("مکعب‌مستطیل")}</option><option value="cylinder">{tr("استوانه")}</option></select><div className="grid grid-cols-3 gap-2">{primitiveType==="box"?(["width","depth","height"] as const).map(k=><label key={k} className="text-xs">{k} mm<input className="mt-1 min-h-10 w-full rounded border px-2" type="number" min="0.1" value={primitiveSize[k]} onChange={e=>setPrimitiveSize(v=>({...v,[k]:Math.max(.1,Number(e.target.value)||.1)}))}/></label>):(["radius","height"] as const).map(k=><label key={k} className="text-xs">{k} mm<input className="mt-1 min-h-10 w-full rounded border px-2" type="number" min="0.1" value={primitiveSize[k]} onChange={e=>setPrimitiveSize(v=>({...v,[k]:Math.max(.1,Number(e.target.value)||.1)}))}/></label>)}</div><button className="rounded border px-3 py-2 text-sm" disabled={occtBusy} onClick={makePrimitiveOperation}>{tr("ساخت حجم پایه")}</button></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Hole Wizard · سوراخ‌کاری دقیق OCCT")}</h3><p className="text-xs text-slate-500">{tr("سوراخ استوانه‌ای کور/عبوری و خزینه پله‌ای با Boolean دقیق روی B-rep. مبدأ را روی سطح شروع سوراخ و محور را در جهت مثبت تنظیم کنید.")}</p><div className="grid grid-cols-2 gap-2 sm:grid-cols-3"><label className="text-xs">{tr("قطر سوراخ · mm")}<input className="mt-1 min-h-9 w-full rounded border px-2" type="number" min=".1" value={holeDiameter} onChange={e=>setHoleDiameter(Math.max(.1,Number(e.target.value)||.1))}/></label><label className="text-xs">{tr("عمق سوراخ · mm")}<input className="mt-1 min-h-9 w-full rounded border px-2" type="number" min=".1" value={holeDepth} onChange={e=>setHoleDepth(Math.max(.1,Number(e.target.value)||.1))}/></label><label className="text-xs">{tr("محور سوراخ")}<select className="mt-1 min-h-9 w-full rounded border px-2" value={holeAxis} onChange={e=>setHoleAxis(e.target.value as "x"|"y"|"z")}><option value="x">+X</option><option value="y">+Y</option><option value="z">+Z</option></select></label>{(["x","y","z"] as const).map(axis=><label key={axis} className="text-xs">مبدأ {axis.toUpperCase()} · mm<input className="mt-1 min-h-9 w-full rounded border px-2" type="number" value={holeOrigin[axis]} onChange={e=>setHoleOrigin(old=>({...old,[axis]:Number(e.target.value)}))}/></label>)}</div><div className="grid grid-cols-2 gap-2"><label className="text-xs">{tr("قطر خزینه پله‌ای · mm (صفر = بدون خزینه)")}<input className="mt-1 min-h-9 w-full rounded border px-2" type="number" min="0" value={counterboreDiameter} onChange={e=>setCounterboreDiameter(Math.max(0,Number(e.target.value)||0))}/></label><label className="text-xs">{tr("عمق خزینه · mm")}<input className="mt-1 min-h-9 w-full rounded border px-2" type="number" min=".1" value={counterboreDepth} onChange={e=>setCounterboreDepth(Math.max(.1,Number(e.target.value)||.1))}/></label></div><button className="min-h-10 w-full rounded bg-slate-900 px-3 text-sm text-white disabled:opacity-40" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={makeHoleOperation}>{tr("اجرای سوراخ‌کاری دقیق و ثبت Feature")}</button></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Sweep · امتداد پروفیل روی مسیر سه‌بعدی")}</h3><p className="text-xs text-slate-500">{tr("یک اسکچ بسته را به‌عنوان مقطع فعال کنید و مسیر را به‌صورت نقاط XYZ برحسب میلی‌متر وارد کنید.")}</p><textarea aria-label="مسیر سه‌بعدی Sweep به صورت JSON" className="min-h-24 w-full rounded border p-2 font-mono text-xs" value={sweepPathText} onChange={e=>setSweepPathText(e.target.value)}/><button className="rounded border px-3 py-2 text-sm" disabled={!active||occtBusy} onClick={makeSweepOperation}>{tr("ساخت Sweep دقیق")}</button></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Offset · تغییر ضخامت و فاصله سطحی")}</h3><div className="flex flex-wrap items-center gap-2"><label className="text-xs">{tr("فاصله signed mm")}<input className="mr-2 min-h-10 w-24 rounded border px-2" type="number" step=".1" value={offsetDistance} onChange={e=>setOffsetDistance(Number(e.target.value))}/></label><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={makeOffsetOperation}>{tr("اجرای Offset دقیق")}</button></div></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Transform · انتقال، دوران، آینه و مقیاس")}</h3><div className="flex flex-wrap items-center gap-2"><select className="min-h-10 rounded border px-2 text-xs" value={transformOperation} onChange={e=>setTransformOperation(e.target.value as typeof transformOperation)}><option value="translate">{tr("انتقال")}</option><option value="rotate">{tr("دوران")}</option><option value="mirror">{tr("آینه")}</option><option value="scale">{tr("مقیاس درصدی")}</option></select><select className="min-h-10 rounded border px-2 text-xs" value={transformAxis} onChange={e=>setTransformAxis(e.target.value as typeof transformAxis)}><option value="x">{tr("محور X")}</option><option value="y">{tr("محور Y")}</option><option value="z">{tr("محور Z")}</option></select><input aria-label="مقدار تبدیل هندسی" className="min-h-10 w-24 rounded border px-2" type="number" value={transformValue} onChange={e=>setTransformValue(Number(e.target.value))}/><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={makeTransformOperation}>{tr("اعمال تبدیل هندسی")}</button></div><p className="text-xs text-slate-500">{tr("انتقال و زاویه دوران برحسب mm و درجه؛ مقیاس به‌صورت درصد نسبت به ۱۰۰.")}</p></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Fillet / Chamfer دقیق OCCT")}</h3><p className="text-xs text-slate-500">{tr("یک قطعه OCCT-backed انتخاب کنید. شماره یال -۱ یعنی همه یال‌ها؛ شماره مثبت یعنی فقط همان یال توپولوژیک.")}</p><div className="flex flex-wrap items-center gap-2"><label className="text-xs">{tr("شعاع / فاصله mm")}<input aria-label="مقدار فیلتِر یا پخ" className="mr-2 min-h-10 w-24 rounded border px-2" type="number" min="0.01" step="0.1" value={edgeModifierValue} onChange={e=>setEdgeModifierValue(Math.max(0.01,Number(e.target.value)||0.01))}/></label><label className="text-xs">{tr("شماره یال")}<input aria-label="شماره یال برای فیلت یا پخ" className="mr-2 min-h-10 w-20 rounded border px-2" type="number" min="-1" step="1" value={edgeIndex} onChange={e=>setEdgeIndex(e.target.value===""?-1:Math.floor(Number(e.target.value)))}/></label><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={()=>makeEdgeModifier("fillet")}>{tr("گردکردن یال‌ها")}</button><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={()=>makeEdgeModifier("chamfer")}>{tr("پخ‌زنی یال‌ها")}</button><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={inspectSelectedTopology}>{tr("استخراج توپولوژی")}</button></div>{topologyReport&&<div className="rounded bg-slate-50 p-2 text-xs"><b>اعتبار: {topologyReport.valid?"معتبر":"نامعتبر"}</b> · {topologyReport.topology?.faces||0} سطح · {topologyReport.topology?.edges||0} یال · {topologyReport.topology?.vertices||0} رأس · حجم {Number(topologyReport.volumeMm3||0).toLocaleString("fa-IR")} mm³ · سطح {Number(topologyReport.surfaceAreaMm2||0).toLocaleString("fa-IR")} mm²<div className="mt-2 flex items-center gap-2"><label>{tr("چگالی kg/m³")}<input className="mr-2 w-24 rounded border px-2 py-1" type="number" value={materialDensity} onChange={e=>setMaterialDensity(Math.max(0,Number(e.target.value)||0))}/></label><b>جرم تخمینی: {(Number(topologyReport.volumeMm3||0)/1e9*materialDensity).toLocaleString("fa-IR",{maximumFractionDigits:2})} kg</b></div><p className="mt-1">مرکز جرم XYZ: {JSON.stringify(topologyReport.centerOfMass||{})} mm</p><div className="mt-2 flex flex-wrap gap-1">{(topologyReport.topologyIdentity?.faceHashes||[]).map((hash:number,index:number)=><button key={"f"+index} className={"rounded border px-2 py-1 "+(shellFaceIndex===index?"bg-amber-100":"")} onClick={()=>setShellFaceIndex(index)}>Face {index}</button>)}{(topologyReport.topologyIdentity?.edgeHashes||[]).map((hash:number,index:number)=><button key={"e"+index} className={"rounded border px-2 py-1 "+(edgeIndex===index?"bg-amber-100":"")} onClick={()=>setEdgeIndex(index)}>Edge {index}</button>)}</div></div>}</section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Shell · پوسته‌سازی دقیق OCCT")}</h3><p className="text-xs text-slate-500">{tr("یک قطعه OCCT-backed انتخاب کنید، شماره سطح بازشونده را از ترتیب توپولوژی OCCT وارد کنید و ضخامت پوسته را تعیین کنید.")}</p><div className="flex flex-wrap items-center gap-2"><label className="text-xs">{tr("شماره سطح")}<input aria-label="شماره سطح برای بازکردن" className="mr-2 min-h-10 w-20 rounded border px-2" type="number" min="0" step="1" value={shellFaceIndex} onChange={e=>setShellFaceIndex(Math.max(0,Math.floor(Number(e.target.value)||0)))}/></label><label className="text-xs">{tr("ضخامت mm")}<input aria-label="ضخامت پوسته" className="mr-2 min-h-10 w-24 rounded border px-2" type="number" min="0.01" step="0.1" value={edgeModifierValue} onChange={e=>setEdgeModifierValue(Math.max(0.01,Number(e.target.value)||0.01))}/></label><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={makeShellOperation}>{tr("ساخت پوسته")}</button></div></section>
     <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Loft · حجم‌سازی بین مقاطع")}</h3><p className="text-xs text-slate-500">{tr("دو یا چند اسکچ بسته با آفست‌های متفاوت انتخاب کنید؛ هر اسکچ یک مقطع از حجم خواهد بود.")}</p><div className="max-h-36 space-y-1 overflow-auto">{sketches.map(s=><label key={s.id} className="flex min-h-9 items-center gap-2 text-sm"><input type="checkbox" checked={loftSketchIds.includes(s.id)} onChange={()=>setLoftSketchIds(v=>v.includes(s.id)?v.filter(id=>id!==s.id):[...v,s.id])}/>{s.name}<small className="text-slate-400">{s.plane} · {s.offsetMm||0} mm</small></label>)}</div><div className="flex flex-wrap items-center gap-2"><label className="text-xs"><input type="checkbox" checked={loftRuled} onChange={e=>setLoftRuled(e.target.checked)}/>{tr(" سطوح مستقیم (Ruled)")}</label><button className="rounded border px-3 py-2 text-sm" disabled={loftSketchIds.length<2||occtBusy} onClick={makeLoftOperation}>{tr("ساخت Loft دقیق")}</button></div></section>
<section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("Linear / Circular Pattern · الگوی قطعات")}</h3><p className="text-xs text-slate-500">{tr("یک قطعه OCCT-backed انتخاب کنید تا نمونه‌های دقیق خطی یا دایره‌ای ساخته شوند.")}</p><div className="flex flex-wrap items-center gap-2"><label className="text-xs">{tr("تعداد")}<input aria-label="تعداد نمونه‌های الگو" className="mr-2 min-h-10 w-20 rounded border px-2" type="number" min="2" max="500" step="1" value={patternCount} onChange={e=>setPatternCount(Math.max(2,Math.min(500,Math.floor(Number(e.target.value)||2))))}/></label><label className="text-xs">{tr("محور")}<select aria-label="محور الگو" className="mr-2 min-h-10 rounded border px-2" value={patternAxis} onChange={e=>setPatternAxis(e.target.value as "x"|"y"|"z")}><option value="x">X</option><option value="y">Y</option><option value="z">Z</option></select></label><label className="text-xs">{tr("فاصله mm")}<input aria-label="فاصله نمونه‌های الگوی خطی" className="mr-2 min-h-10 w-24 rounded border px-2" type="number" min="0.1" step="1" value={patternSpacing} onChange={e=>setPatternSpacing(Math.max(0.1,Number(e.target.value)||0.1))}/></label><label className="text-xs">{tr("زاویه °")}<input aria-label="زاویه الگوی دایره‌ای" className="mr-2 min-h-10 w-20 rounded border px-2" type="number" min="1" max="360" value={patternAngleDeg} onChange={e=>setPatternAngleDeg(Math.max(1,Math.min(360,Number(e.target.value)||1)))}/></label><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={()=>makePatternOperation("linear")}>{tr("الگوی خطی")}</button><button className="rounded border px-3 py-2 text-sm" disabled={selected.length!==1||occtBusy||!parts.find(p=>p.id===selected[0])?.occtMesh?.brep} onClick={()=>makePatternOperation("circular")}>{tr("الگوی دایره‌ای")}</button></div></section>
   <section className="space-y-2 rounded border p-3"><h3 className="font-bold">{tr("برخوردسنجی Mesh BVH و B-rep دقیق OCCT")}</h3><b className={collisions.length?"text-red-700":"text-emerald-700"}>{collisions.length} برخورد مش شناسایی شد</b><div className="max-h-40 space-y-2 overflow-auto">{collisions.map((c,i)=><div key={c.first.id+c.second.id} className="rounded border border-red-200 bg-red-50 p-2 text-xs"><b>{i+1}. {c.first.name} ↔ {c.second.name}</b><p>{tr("برخورد مثلثی با BVH")}</p></div>)}</div><button className="min-h-10 rounded border border-amber-700 px-3 text-sm disabled:opacity-40" disabled={occtBusy||parts.filter(p=>p.occtMesh?.brep).length<2} onClick={runExactInterferenceCheck}>{tr("بررسی دقیق تداخل با Boolean Common در OCCT")}</button><div className="max-h-48 space-y-2 overflow-auto">{exactInterferenceResults.map((item,index)=><div key={item.firstId+item.secondId} className="rounded border p-2 text-xs"><b>{index+1}. {parts.find(p=>p.id===item.firstId)?.name||item.firstId} ↔ {parts.find(p=>p.id===item.secondId)?.name||item.secondId}</b><p>{item.kind==="volume-interference"?"تداخل حجمی دقیق":item.kind==="geometric-contact"?"تماس هندسی بدون حجم هم‌پوشان":"خطای محاسبه"}</p>{item.overlapVolumeMm3!==undefined&&<p>حجم اشتراک: {item.overlapVolumeMm3.toLocaleString("fa-IR")} mm³</p>}{item.message&&<p>{item.message}</p>}</div>)}</div><p className="text-xs leading-5 text-amber-800">{tr("BVH برای غربال سریع مش است؛ Boolean Common در OCCT اشتراک B-rep قطعات انتخاب‌شده را محاسبه می‌کند. تماس هندسی و خطای محاسبه جداگانه گزارش می‌شوند. قطعات فاقد B-rep در بررسی دقیق شرکت نمی‌کنند.")}</p></section>
  </div>
  <section className="space-y-3 rounded border p-3"><div className="flex flex-wrap items-center gap-2"><h3 className="font-bold">{tr("Sketch و قیود پارامتریک")}</h3><input aria-label="نام اسکچ" className="min-h-10 min-w-0 flex-1 rounded border px-2" value={sketchName} onChange={e=>setSketchName(e.target.value)}/><button className="min-h-10 rounded bg-slate-800 px-3 text-sm text-white" onClick={createSketch}>{tr("اسکچ جدید")}</button><select aria-label="انتخاب اسکچ" className="min-h-10 rounded border px-2" value={activeId} onChange={e=>{setActiveId(e.target.value);const found=sketches.find(s=>s.id===e.target.value);if(found)setSketchPlane(found.plane);}}><option value="">{tr("انتخاب")}</option>{sketches.map(s=><option key={s.id} value={s.id}>{s.name}</option>)}</select></div>
   {active?<><div className="flex flex-wrap items-center gap-3"><label className="text-sm">{tr("صفحه")}<select aria-label="صفحه اسکچ" className="mr-2 min-h-10 rounded border px-2" value={sketchPlane} onChange={e=>setSketchPlane(e.target.value as "XY"|"XZ"|"YZ")}><option value="XY">XY</option><option value="XZ">XZ</option><option value="YZ">YZ</option></select></label><label className="text-sm">{tr("آفست صفحه mm")}<input aria-label="آفست صفحه اسکچ" className="mr-2 min-h-10 w-24 rounded border px-2" type="number" step="1" value={active.offsetMm||0} onChange={e=>onSketchesChange(sketches.map(s=>s.id===active.id?{...s,offsetMm:Number(e.target.value)}:s))}/></label><label className="text-sm">{tr("ابزار")}<select className="mr-2 min-h-10 rounded border px-2" value={mode} onChange={e=>setMode(e.target.value as "polyline"|"circle"|"ellipse")}><option value="polyline">{tr("پروفیل چندخطی")}</option><option value="circle">{tr("دایره")}</option><option value="ellipse">{tr("بیضی")}</option><option value="arc">{tr("قوس دایره‌ای")}</option><option value="spline">Spline</option></select></label><label className="text-sm">{mode==="ellipse"?"نیم‌محور بزرگ":"شعاع"} mm<input className="mr-2 min-h-10 w-24 rounded border px-2" type="number" min="1" value={radius} onChange={e=>setRadius(Math.max(1,Number(e.target.value)))}/></label>{mode==="arc"&&<><label className="text-sm">{tr("زاویه شروع °")}<input className="mr-2 min-h-10 w-20 rounded border px-2" type="number" value={arcStartDeg} onChange={e=>setArcStartDeg(Number(e.target.value))}/></label><label className="text-sm">{tr("زاویه پایان °")}<input className="mr-2 min-h-10 w-20 rounded border px-2" type="number" value={arcEndDeg} onChange={e=>setArcEndDeg(Number(e.target.value))}/></label><button className="min-h-10 rounded border px-3 text-sm" onClick={addArcEntity}>{tr("افزودن قوس")}</button></>}{mode==="spline"&&<div className="w-full"><textarea aria-label="نقاط کنترل Spline به صورت JSON" className="min-h-20 w-full rounded border p-2 font-mono text-xs" value={splineControlText} onChange={e=>setSplineControlText(e.target.value)}/><button className="min-h-10 rounded border px-3 text-sm" onClick={addSplineEntity}>{tr("افزودن Spline")}</button></div>}{mode==="ellipse"&&<label className="text-sm">{tr("نیم‌محور کوچک mm")}<input className="mr-2 min-h-10 w-24 rounded border px-2" type="number" min="1" value={ellipseMinorRadius} onChange={e=>setEllipseMinorRadius(Math.max(1,Math.min(radius,Number(e.target.value))))}/></label>}<label className="text-sm">{tr("مقدار اندازه mm")}<input className="mr-2 min-h-10 w-28 rounded border px-2" type="number" min="0.001" step="0.1" value={dimensionMm} onChange={e=>setDimensionMm(Math.max(0.001,Number(e.target.value)))}/></label><label className="text-sm">{tr("نوع اندازه")}<select className="mr-2 min-h-10 rounded border px-2" value={dimensionKind} onChange={e=>setDimensionKind(e.target.value as CadDimension["kind"])}><option value="length">{tr("طول")}</option><option value="radius">{tr("شعاع")}</option><option value="diameter">{tr("قطر")}</option></select></label><button className="min-h-10 rounded border px-3 text-sm" onClick={addDrivingDimension} disabled={!active.entities.length||(dimensionKind==="length"?!["polyline","arc","spline"].includes(active.entities[active.entities.length-1]?.kind||""):!["circle","ellipse","arc"].includes(active.entities[active.entities.length-1]?.kind||""))}>{tr("اعمال اندازه محرک")}</button><button className="min-h-10 rounded border px-3 text-sm" onClick={closeProfile}>{tr("بستن پروفیل")}</button></div>
    <svg viewBox="0 0 600 360" role="img" aria-label="صفحه ترسیم اسکچ" onClick={draw} className="w-full cursor-crosshair rounded border bg-slate-50"><defs><pattern id="cad-sketch-grid" width="20" height="20" patternUnits="userSpaceOnUse"><path d="M20 0H0V20" fill="none" stroke="#dbe3eb"/></pattern></defs><rect width="600" height="360" fill="url(#cad-sketch-grid)"/>{active.entities.map(v=>v.kind==="circle"?<circle key={v.id} cx={v.points[0]?.x} cy={v.points[0]?.y} r={v.radius} fill="none" stroke="#b7791f" strokeWidth="2"/>:v.kind==="ellipse"?<ellipse key={v.id} cx={v.points[0]?.x} cy={v.points[0]?.y} rx={v.radius} ry={v.minorRadius||v.radius} fill="none" stroke="#0f766e" strokeWidth="2"/>:<polyline key={v.id} points={sampleSketchEntity(v,96).map(p=>p.x+","+p.y).join(" ")+(v.closed&&v.points.length?" "+sampleSketchEntity(v,96)[0].x+","+sampleSketchEntity(v,96)[0].y:"")} fill="none" stroke={v.kind==="arc"?"#b45309":v.kind==="spline"?"#7c3aed":"#2563eb"} strokeWidth="2"/>)}</svg>
    <div className="grid grid-cols-2 gap-2 rounded border bg-slate-50 p-2 sm:grid-cols-4"><label className="text-xs">{tr("شماره قطعه خط اول")}<input type="number" min="0" className="mt-1 min-h-9 w-full rounded border px-2" value={constraintSegmentIndex} onChange={e=>setConstraintSegmentIndex(Math.max(0,Math.floor(Number(e.target.value)||0)))}/></label><label className="text-xs">{tr("شماره قطعه خط دوم")}<input type="number" min="0" className="mt-1 min-h-9 w-full rounded border px-2" value={constraintSecondSegmentIndex} onChange={e=>setConstraintSecondSegmentIndex(Math.max(0,Math.floor(Number(e.target.value)||0)))}/></label><label className="text-xs">{tr("شماره نقطه اول")}<input type="number" min="0" className="mt-1 min-h-9 w-full rounded border px-2" value={constraintPointIndex} onChange={e=>setConstraintPointIndex(Math.max(0,Math.floor(Number(e.target.value)||0)))}/></label><label className="text-xs">{tr("شماره نقطه دوم")}<input type="number" min="0" className="mt-1 min-h-9 w-full rounded border px-2" value={constraintSecondPointIndex} onChange={e=>setConstraintSecondPointIndex(Math.max(0,Math.floor(Number(e.target.value)||0)))}/></label></div><div className="flex flex-wrap gap-2">{relations.map(r=><button key={r.value} className="min-h-9 rounded border px-2 text-xs" onClick={()=>addConstraint(r.value)}>{r.label}</button>)}</div>
    <button type="button" className="min-h-9 rounded border border-emerald-700 px-3 text-xs text-emerald-800" onClick={downloadSketchDxf}>{tr("خروجی DXF اسکچ")}</button>
    <p className="text-xs text-slate-600">محدوده ترسیم ۶۰۰×۳۶۰ میلی‌متر · هر واحد ترسیم برابر ۱ mm · هندسه {active.entities.length} · قید {active.constraints.length} · اندازه محرک {(active.dimensions||[]).length} · وضعیت: {active.solverStatus?.message||"حل‌گر اجرا نشده"}</p>
    {active.solverStatus&&<p className="text-xs text-slate-500">درجات آزادی: {active.solverStatus.degreesOfFreedom} · رتبه ژاکوبین: {active.solverStatus.jacobianRank}/{active.solverStatus.equationCount} · باقیمانده: {active.solverStatus.residual.toExponential(2)} · تکرار: {active.solverStatus.iterations} · معادلات افزونه: {active.solverStatus.redundantEquations||0}</p>}
    {(active.dimensions||[]).length>0&&<div className="space-y-2 rounded border p-2"><b className="text-xs">{tr("اندازه‌های محرک قابل ویرایش")}</b>{(active.dimensions||[]).map(d=><div key={d.id} className="flex items-center gap-2 text-xs"><span className="min-w-16">{d.kind==="length"?"طول":d.kind==="radius"?"شعاع":"قطر"} · {active.entities.find(e=>e.id===d.entityId)?.kind==="circle"?"دایره":"پروفیل"}</span><input aria-label="ویرایش مقدار اندازه" type="number" min="0.001" step="0.1" className="min-h-9 w-28 rounded border px-2" value={d.value} onChange={e=>updateDrivingDimension(d.id,Number(e.target.value))}/><span>mm</span><button className="rounded border px-2 py-1" onClick={()=>removeDrivingDimension(d.id)}>{tr("حذف")}</button></div>)}</div>}
    <div className="rounded border-t pt-3"><b className="text-sm">{tr("تبدیل پروفیل به حجم سه‌بعدی")}</b><div className="mt-2 flex flex-wrap gap-2"><input aria-label="نام قطعه حجمی" className="min-h-10 min-w-0 flex-1 rounded border px-2" value={solidName} onChange={e=>setSolidName(e.target.value)}/><select aria-label="نوع ساخت حجم" className="min-h-10 rounded border px-2" value={solidOperation} onChange={e=>setSolidOperation(e.target.value as "extrude"|"revolve")}><option value="extrude">{tr("اکسترود")}</option><option value="revolve">{tr("دوران ۳۶۰ درجه")}</option></select><input aria-label="عمق اکسترود" type="number" min="1" className="min-h-10 w-24 rounded border px-2" value={solidDepth} onChange={e=>setSolidDepth(Math.max(1,Number(e.target.value)))}/><button className="rounded bg-amber-700 px-3 text-sm text-white" disabled={!active.entities.some(e=>e.closed)} onClick={makeSolid}>{tr("ساخت حجم پشتیبان")}</button><button className="rounded bg-slate-900 px-3 text-sm text-white" disabled={!active.entities.some(e=>e.closed)||occtBusy} onClick={makeOcctSolid}>{occtBusy?"در حال ساخت با OCCT…":`ساخت حجم دقیق با OCCT · ${solidOperation==="extrude"?"اکسترود":"دوران ۳۶۰°"}`}</button></div><p className="mt-1 text-xs text-slate-500">{tr("حجم پشتیبان حفظ شده است؛ OCCT اکنون اکسترود و دوران ۳۶۰ درجه را با حلقه‌های داخلی برای ایجاد سوراخ و پروفیل چندحلقه‌ای در همان نمای سه‌بعدی می‌سازد.")}</p>{occtMessage&&<p role="status" className="text-xs text-slate-700">{occtMessage}</p>}</div>
   </>:<p className="text-sm text-slate-500">{tr("یک اسکچ جدید ایجاد کنید.")}</p>}
  </section>
 </section>;
}
