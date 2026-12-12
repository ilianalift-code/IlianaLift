import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import styles from "./EngineeringViewport.module.css";
import type { EngineeringPart, EngineeringEquipmentType } from "../helpers/engineeringProjectModel";
import { createExtrudedProfile, createRevolvedProfile } from "../helpers/cadKernel";
import { getRigidAssemblyPartIds, type CadAssembly, type CadJoint } from "../helpers/cadAdvanced";

type Props = {
  parts: EngineeringPart[];
  equipmentType: EngineeringEquipmentType;
  bounds: { width: number; depth: number; height: number };
  selectedPartId?: string;
  selectedPartIds?: string[];
  assemblies?: CadAssembly[];
  joints?: CadJoint[];
  onSelectPart?: (id: string, additive?: boolean) => void;
  onTransformPart?: (id: string, patch: Partial<EngineeringPart>) => void;
  onTransformParts?: (patches: Array<{ id: string; patch: Partial<EngineeringPart> }>) => void;
};

const colors: Record<string, string> = {
  shaft: "#91a7ba", car: "#397da8", door: "#e5bd63", "guide-rail": "#d4a84e",
  counterweight: "#8d9ba8", buffer: "#c47d56", truss: "#54738b", steps: "#d5b66d",
  handrail: "#e8d39b", landing: "#6e8799", drive: "#b78f3a", tension: "#8798a5", skirt: "#9baebc",
};

export default function EngineeringViewport({ parts, equipmentType, bounds, selectedPartId, selectedPartIds, assemblies = [], joints = [], onSelectPart, onTransformPart, onTransformParts }: Props) {
  const hostRef = useRef<HTMLDivElement>(null);
  const selectRef = useRef(onSelectPart);
  const transformRef = useRef(onTransformPart);
  const transformPartsRef = useRef(onTransformParts);
  const [transformMode, setTransformMode] = useState<"translate" | "rotate" | "scale">("translate");
  const [snapEnabled, setSnapEnabled] = useState(true);
  const [snapStepMm, setSnapStepMm] = useState(5);
  const activePart = parts.find(part => part.id === selectedPartId);
  const [error, setError] = useState("");
  useEffect(() => { selectRef.current = onSelectPart; transformRef.current = onTransformPart; transformPartsRef.current = onTransformParts; }, [onSelectPart, onTransformPart, onTransformParts]);

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    } catch {
      setError("مرورگر یا دستگاه، WebGL را برای نمایش سه‌بعدی در دسترس قرار نداده است.");
      return;
    }
    setError("");
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(host.clientWidth || 640, host.clientHeight || 520);
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.setClearColor("#101d2c", 1);
    host.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    const maxDimension = Math.max(bounds.width, bounds.depth, bounds.height, 1);
    const unit = 3.2 / maxDimension;
    const center = new THREE.Vector3(bounds.width * unit / 2, bounds.height * unit / 2, bounds.depth * unit / 2);
    const camera = new THREE.PerspectiveCamera(42, Math.max(host.clientWidth, 1) / Math.max(host.clientHeight, 1), 0.001, 100);
    const target = center.clone();
    const radiusBase = Math.max(4.5, maxDimension * unit * 1.55);
    let radius = radiusBase;
    let theta = Math.PI / 4;
    let phi = Math.PI / 2.7;
    const positionCamera = () => {
      camera.position.set(target.x + radius * Math.sin(phi) * Math.sin(theta), target.y + radius * Math.cos(phi), target.z + radius * Math.sin(phi) * Math.cos(theta));
      camera.lookAt(target);
    };
    positionCamera();
    scene.add(new THREE.HemisphereLight("#dbeafe", "#26384b", 2.1));
    const keyLight = new THREE.DirectionalLight("#fff1d2", 2.3);
    keyLight.position.set(5, 8, 6);
    scene.add(keyLight);
    const fillLight = new THREE.DirectionalLight("#8db8dc", 1.1);
    fillLight.position.set(-5, 3, -4);
    scene.add(fillLight);
    const gridSize = Math.max(bounds.width, bounds.depth, 1000) * unit * 1.5;
    const grid = new THREE.GridHelper(gridSize, 24, "#52677c", "#293d51");
    grid.position.set(center.x, 0, center.z);
    scene.add(grid);
    const axis = new THREE.AxesHelper(Math.max(0.7, maxDimension * unit * 0.28));
    axis.position.set(0, 0.015, 0);
    scene.add(axis);

    const selectable: THREE.Object3D[] = [];
    const partMeshes = new Map<string, THREE.Mesh[]>();
    const addMesh = (part: EngineeringPart, geometry: THREE.BufferGeometry, x: number, y: number, z: number, rotationZ = 0) => {
      const selected = part.id === selectedPartId || (selectedPartIds || []).includes(part.id);
      const material = new THREE.MeshStandardMaterial({
        color: selected ? "#ffd36e" : (part.color || colors[part.kind] || "#8fa6b8"),
        roughness: 0.62,
        metalness: part.kind === "guide-rail" || part.kind === "drive" ? 0.48 : 0.16,
        transparent: part.kind === "shaft",
        opacity: part.kind === "shaft" ? 0.13 : 1,
        wireframe: part.kind === "shaft",
      });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(x, y, z);
      mesh.rotation.set(part.rotationX || 0, part.rotationY || 0, part.rotationZ ?? rotationZ);
      mesh.userData.partId = part.id;
      scene.add(mesh);
      selectable.push(mesh);
      const meshesForPart = partMeshes.get(part.id) || []; meshesForPart.push(mesh); partMeshes.set(part.id, meshesForPart);
      if (part.kind !== "shaft") {
        const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry), new THREE.LineBasicMaterial({ color: selected ? "#fff0bd" : "#d6e0e8", transparent: true, opacity: 0.55 }));
        edges.position.set(0, 0, 0);
        edges.rotation.set(0, 0, 0);
        edges.userData.partId = part.id;
        mesh.add(edges);
      }
    };

    parts.forEach(part => {
      const x = part.x * unit, y = part.z * unit, z = part.y * unit;
      const w = Math.max(0.006, part.width * unit), h = Math.max(0.006, part.height * unit), d = Math.max(0.006, part.depth * unit);
      if (part.occtMesh) {
        const sourcePositions = part.occtMesh.positions;
        const sourceNormals = part.occtMesh.normals;
        const positions = new Float32Array(sourcePositions.length);
        const normals = new Float32Array(sourceNormals.length);
        for (let i = 0; i < sourcePositions.length; i += 3) {
          positions[i] = sourcePositions[i];
          positions[i + 1] = sourcePositions[i + 2];
          positions[i + 2] = sourcePositions[i + 1];
          normals[i] = sourceNormals[i];
          normals[i + 1] = sourceNormals[i + 2];
          normals[i + 2] = sourceNormals[i + 1];
        }
        const indices = Uint32Array.from(part.occtMesh.indices);
        for (let i = 0; i + 2 < indices.length; i += 3) {
          const swap = indices[i + 1]; indices[i + 1] = indices[i + 2]; indices[i + 2] = swap;
        }
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
        geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
        geometry.setIndex(new THREE.BufferAttribute(indices, 1));
        geometry.userData.occtFaceGroups = part.occtMesh.faceGroups || null;
        geometry.userData.occtFaceGroupsIndexed = part.occtMesh.faceGroupsIndexed || null;
        geometry.userData.occtTopologyIdentity = part.occtMesh.topologyIdentity || null;
        geometry.userData.occtTopologyEvolution = part.occtMesh.topologyEvolution || null;
        geometry.computeBoundingBox();
        const localCenter = geometry.boundingBox?.getCenter(new THREE.Vector3()) || new THREE.Vector3();
        const localSize = geometry.boundingBox?.getSize(new THREE.Vector3()) || new THREE.Vector3(1, 1, 1);
        geometry.translate(-localCenter.x, -localCenter.y, -localCenter.z);
        geometry.scale(w / Math.max(localSize.x, 0.001), h / Math.max(localSize.y, 0.001), d / Math.max(localSize.z, 0.001));
        addMesh(part, geometry, x + w / 2, y + h / 2, z + d / 2);
      } else if (part.cadGeometry) {
        const geometry = part.cadGeometry.kind === "extrude" ? createExtrudedProfile(part.cadGeometry) : createRevolvedProfile(part.cadGeometry);
        geometry.computeBoundingBox();
        const localCenter = geometry.boundingBox?.getCenter(new THREE.Vector3()) || new THREE.Vector3();
        geometry.translate(-localCenter.x, -localCenter.y, -localCenter.z);
        geometry.scale(unit, unit, unit);
        addMesh(part, geometry, x + w / 2, y + h / 2, z + d / 2);
      } else if (equipmentType === "escalator" && (part.kind === "truss" || part.kind === "steps" || part.kind === "handrail")) {
        const truss = parts.find(item => item.kind === "truss");
        const run = part.kind === "truss" ? w : (truss?.width || part.width) * unit;
        const rise = part.kind === "truss" ? h : (truss?.height || part.height) * unit;
        const diagonal = Math.sqrt(run * run + rise * rise);
        const angle = Math.atan2(rise, Math.max(run, 0.001));
        if (part.kind === "truss") {
          addMesh(part, new THREE.BoxGeometry(diagonal, Math.max(0.045, rise * 0.045), d), x + run / 2, y + rise / 2, z + d / 2, angle);
        } else if (part.kind === "handrail") {
          addMesh(part, new THREE.BoxGeometry(diagonal, Math.max(0.025, h * 0.035), Math.max(0.025, d)), x + run / 2, y + rise / 2, z + d / 2, angle);
        } else {
          const pitch = Math.max(0.08, h);
          const count = Math.max(8, Math.min(42, Math.round(diagonal / pitch)));
          for (let i = 0; i < count; i++) {
            const t = (i + 0.5) / count;
            addMesh(part, new THREE.BoxGeometry(diagonal / count * 0.82, Math.max(0.025, 0.055), Math.max(0.06, d * 0.82)), x + run * t, y + rise * t + 0.07, z + d / 2, angle);
          }
        }
      } else {
        addMesh(part, new THREE.BoxGeometry(w, h, d), x + w / 2, y + h / 2, z + d / 2);
      }
    });

    const selectedIds = selectedPartIds?.length ? selectedPartIds : (selectedPartId ? [selectedPartId] : []);
    const hasEditableSelection = parts.some(part => selectedIds.includes(part.id) && part.editable);
    const rigidGroupIds = getRigidAssemblyPartIds(parts, assemblies, joints, selectedIds);
    const transformableParts = hasEditableSelection ? parts.filter(part => rigidGroupIds.includes(part.id) && (partMeshes.get(part.id)?.length || 0) > 0) : [];
    const transformGroup = new THREE.Group();
    const pivot = new THREE.Vector3();
    if (transformableParts.length) {
      for (const part of transformableParts) pivot.add(new THREE.Vector3((part.x + part.width / 2) * unit, (part.z + part.height / 2) * unit, (part.y + part.depth / 2) * unit));
      pivot.divideScalar(transformableParts.length);
      transformGroup.position.copy(pivot);
      scene.add(transformGroup);
      for (const part of transformableParts) for (const mesh of partMeshes.get(part.id) || []) transformGroup.attach(mesh);
    }
    const transformControls = new TransformControls(camera, renderer.domElement);
    transformControls.setMode(transformMode);
    transformControls.setSize(0.82);
    if (transformableParts.length) transformControls.attach(transformGroup);
    scene.add(transformControls.getHelper());
    transformControls.setTranslationSnap(snapEnabled ? Math.max(0.1, snapStepMm) * unit : null);
    transformControls.setRotationSnap(snapEnabled ? THREE.MathUtils.degToRad(15) : null);
    transformControls.setScaleSnap(snapEnabled ? 0.05 : null);
    transformControls.addEventListener("dragging-changed", event => {
      if (event.value || !transformableParts.length) return;
      const patches = transformableParts.map(part => {
        const originalCenter = new THREE.Vector3((part.x + part.width / 2) * unit, (part.z + part.height / 2) * unit, (part.y + part.depth / 2) * unit);
        const nextCenter = transformGroup.localToWorld(originalCenter.sub(pivot.clone()));
        const width = Math.max(0.001, part.width * transformGroup.scale.x);
        const height = Math.max(0.001, part.height * transformGroup.scale.y);
        const depth = Math.max(0.001, part.depth * transformGroup.scale.z);
        const originalRotation = (partMeshes.get(part.id)?.[0]?.quaternion || new THREE.Quaternion()).clone();
        const nextRotation = transformGroup.quaternion.clone().multiply(originalRotation);
        const euler = new THREE.Euler().setFromQuaternion(nextRotation, "XYZ");
        return { id: part.id, patch: {
          x: nextCenter.x / unit - width / 2,
          y: nextCenter.z / unit - depth / 2,
          z: nextCenter.y / unit - height / 2,
          width, depth, height,
          rotationX: euler.x, rotationY: euler.y, rotationZ: euler.z,
        } };
      });
      if (transformPartsRef.current) transformPartsRef.current(patches);
      else if (patches.length === 1) transformRef.current?.(patches[0].id, patches[0].patch);
    });
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    let dragging = false;
    let moved = false;
    let lastX = 0;
    let lastY = 0;
    const onDown = (event: PointerEvent) => { if (transformControls.dragging) return; dragging = true; moved = false; lastX = event.clientX; lastY = event.clientY; renderer.domElement.setPointerCapture(event.pointerId); };
    const onMove = (event: PointerEvent) => {
      if (transformControls.dragging || !dragging) return;
      const dx = event.clientX - lastX, dy = event.clientY - lastY;
      if (Math.abs(dx) + Math.abs(dy) > 2) moved = true;
      theta -= dx * 0.008;
      phi = Math.max(0.18, Math.min(Math.PI - 0.18, phi + dy * 0.008));
      lastX = event.clientX; lastY = event.clientY;
      positionCamera();
    };
    const onUp = (event: PointerEvent) => {
      if (!dragging) return;
      dragging = false;
      if (moved) return;
      const rect = renderer.domElement.getBoundingClientRect();
      pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
      pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(pointer, camera);
      const hit = raycaster.intersectObjects(selectable, true).find(item => item.object.userData.partId);
      if (hit?.object.userData.partId) selectRef.current?.(String(hit.object.userData.partId), event.shiftKey || event.ctrlKey || event.metaKey);
    };
    const onWheel = (event: WheelEvent) => { event.preventDefault(); radius = Math.max(radiusBase * 0.45, Math.min(radiusBase * 4, radius * Math.exp(event.deltaY * 0.001))); positionCamera(); };
    renderer.domElement.addEventListener("pointerdown", onDown);
    renderer.domElement.addEventListener("pointermove", onMove);
    renderer.domElement.addEventListener("pointerup", onUp);
    renderer.domElement.addEventListener("pointercancel", onUp);
    renderer.domElement.addEventListener("wheel", onWheel, { passive: false });
    const resizeObserver = new ResizeObserver(() => {
      if (!host.clientWidth || !host.clientHeight) return;
      camera.aspect = host.clientWidth / host.clientHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(host.clientWidth, host.clientHeight);
    });
    resizeObserver.observe(host);
    let frame = 0;
    const render = () => { renderer.render(scene, camera); frame = requestAnimationFrame(render); };
    render();

    return () => {
      cancelAnimationFrame(frame);
      resizeObserver.disconnect();
      renderer.domElement.removeEventListener("pointerdown", onDown);
      renderer.domElement.removeEventListener("pointermove", onMove);
      renderer.domElement.removeEventListener("pointerup", onUp);
      renderer.domElement.removeEventListener("pointercancel", onUp);
      renderer.domElement.removeEventListener("wheel", onWheel);
      transformControls.detach();
      transformControls.dispose();
      scene.traverse(object => {
        if (object instanceof THREE.Mesh || object instanceof THREE.LineSegments) {
          object.geometry.dispose();
          const material = object.material;
          if (Array.isArray(material)) material.forEach(item => item.dispose()); else material.dispose();
        }
      });
      renderer.dispose();
      if (renderer.domElement.parentElement === host) host.removeChild(renderer.domElement);
    };
  }, [parts, equipmentType, bounds.width, bounds.depth, bounds.height, selectedPartId, selectedPartIds, assemblies, joints, transformMode, snapEnabled, snapStepMm]);

  return <div className={styles.frame}>
    <div className={styles.toolbar}>
      <div className={styles.toolGroup}><span>مدل سه‌بعدی پارامتریک · {equipmentType === "elevator" ? "آسانسور" : "پله‌برقی"}</span>
      <button type="button" className={transformMode === "translate" ? styles.toolActive : styles.toolButton} onClick={() => setTransformMode("translate")}>جابجایی</button>
      <button type="button" className={transformMode === "rotate" ? styles.toolActive : styles.toolButton} onClick={() => setTransformMode("rotate")}>چرخش</button>
      <button type="button" className={transformMode === "scale" ? styles.toolActive : styles.toolButton} onClick={() => setTransformMode("scale")}>تغییر اندازه</button></div>
      <div className={styles.toolGroup}><label className={styles.snapLabel}><input type="checkbox" checked={snapEnabled} onChange={event => setSnapEnabled(event.target.checked)}/> Snap</label>
      <label className={styles.snapLabel}>گام mm <input className={styles.snapInput} type="number" min="0.1" step="0.5" value={snapStepMm} onChange={event => setSnapStepMm(Math.max(0.1, Number(event.target.value) || 0.1))}/></label>
      {activePart && <div className={styles.coordinateGroup}><b>{activePart.name}</b>{(["x","y","z"] as const).map(axis=><label key={axis}>{axis.toUpperCase()} <input key={activePart.id + "-" + axis + "-" + activePart[axis]} type="number" defaultValue={activePart[axis]} disabled={!activePart.editable} onBlur={event=>{const value=Number(event.target.value);if(Number.isFinite(value)&&value!==activePart[axis])transformRef.current?.(activePart.id,{[axis]:value});}}/></label>)}</div>}
      <small>{selectedPartIds?.length ? `${selectedPartIds.length} قطعه انتخاب شده` : activePart ? "۱ قطعه انتخاب شده" : "بدون انتخاب"} · Shift+کلیک: افزودن/حذف از انتخاب · فضای خالی: چرخش دوربین · چرخ ماوس: بزرگ‌نمایی</small></div>
    </div>
    <div className={styles.viewport} ref={hostRef}>{error && <div className={styles.error}>{error}</div>}</div>
    <div className={styles.footer}><span>ابعاد مرجع: {Math.round(bounds.width).toLocaleString("fa-IR")} × {Math.round(bounds.depth).toLocaleString("fa-IR")} × {Math.round(bounds.height).toLocaleString("fa-IR")} mm</span><span>{parts.length} جزء در اسمبلی · {selectedPartIds?.length || (selectedPartId ? 1 : 0)} انتخاب · واحد مدل: mm</span></div>
  </div>;
}
