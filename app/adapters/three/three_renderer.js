// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// three.js implementation of the hsim Renderer interface (app/web/renderer.js). This adapter is
// the only code allowed to import three.js; the specifiers "three" and "three/addons/..." are
// resolved by the import map in app/web/index.html to the pinned copy (third_party/three).
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

export function createRenderer(container, segmentColors) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio || 1);
  renderer.setClearColor(0x15171a);
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 100000);
  camera.up.set(0, 0, 1);
  camera.position.set(200, -300, 250);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = false;

  scene.add(new THREE.AmbientLight(0xffffff, 0.6));
  const sun = new THREE.DirectionalLight(0xffffff, 0.8);
  sun.position.set(1, -2, 3);
  scene.add(sun);
  const axes = new THREE.AxesHelper(20);
  scene.add(axes);

  const palette = {};
  for (const [k, hex] of Object.entries(segmentColors)) palette[k] = new THREE.Color(hex);

  let stockGroup = null;
  let pathLines = null;
  let partialLine = null;
  let tool = null;
  let markers = null;
  let bounds = new THREE.Box3();

  function disposeObject(obj) {
    if (!obj) return;
    scene.remove(obj);
    obj.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) o.material.dispose();
    });
  }

  function setScene({ stock, path }) {
    disposeObject(stockGroup);
    disposeObject(pathLines);
    disposeObject(partialLine);
    stockGroup = pathLines = partialLine = null;
    bounds = new THREE.Box3();

    if (stock) {
      const min = new THREE.Vector3(...stock.min);
      const max = new THREE.Vector3(...stock.max);
      const size = new THREE.Vector3().subVectors(max, min);
      const center = new THREE.Vector3().addVectors(min, max).multiplyScalar(0.5);
      const box = new THREE.BoxGeometry(size.x, size.y, size.z);
      const mesh = new THREE.Mesh(
        box,
        new THREE.MeshLambertMaterial({ color: 0x9aa4b2, transparent: true, opacity: 0.25, depthWrite: false }),
      );
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(box), new THREE.LineBasicMaterial({ color: 0xc8d0da }));
      stockGroup = new THREE.Group();
      stockGroup.add(mesh, edges);
      stockGroup.position.copy(center);
      scene.add(stockGroup);
      bounds.expandByPoint(min).expandByPoint(max);
    }

    if (path && path.kinds.length) {
      const geom = new THREE.BufferGeometry();
      geom.setAttribute("position", new THREE.BufferAttribute(path.positions, 3));
      const colors = new Float32Array(path.kinds.length * 6);
      for (let s = 0; s < path.kinds.length; ++s) {
        const c = palette[path.kinds[s]] || palette[1];
        for (let v = 0; v < 2; ++v) {
          colors[s * 6 + v * 3] = c.r;
          colors[s * 6 + v * 3 + 1] = c.g;
          colors[s * 6 + v * 3 + 2] = c.b;
        }
      }
      geom.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      geom.setDrawRange(0, 0);
      pathLines = new THREE.LineSegments(geom, new THREE.LineBasicMaterial({ vertexColors: true }));
      pathLines.frustumCulled = false;
      scene.add(pathLines);
      if (!path.bounds.empty) {
        bounds.expandByPoint(new THREE.Vector3(...path.bounds.min)).expandByPoint(new THREE.Vector3(...path.bounds.max));
      }
    }
    const pg = new THREE.BufferGeometry();
    pg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
    partialLine = new THREE.Line(pg, new THREE.LineBasicMaterial({ color: 0xffffff }));
    partialLine.visible = false;
    partialLine.frustumCulled = false;
    scene.add(partialLine);
  }

  let toolDiameterShown = 0;
  function setProgress({ segments, partial, tool: tip, toolDiameter }) {
    if (pathLines) pathLines.geometry.setDrawRange(0, segments * 2);
    if (partial && partialLine) {
      const a = partialLine.geometry.attributes.position;
      a.setXYZ(0, ...partial.from);
      a.setXYZ(1, ...partial.to);
      a.needsUpdate = true;
      partialLine.visible = true;
    } else if (partialLine) {
      partialLine.visible = false;
    }
    const d = toolDiameter > 0 ? toolDiameter : 6;
    if (!tool || d !== toolDiameterShown) {
      disposeObject(tool);
      const len = Math.max(20, d * 3);
      const g = new THREE.CylinderGeometry(d / 2, d / 2, len, 32);
      g.rotateX(Math.PI / 2); // cylinder axis along Z
      g.translate(0, 0, len / 2); // tip at the origin
      tool = new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: 0xe0b341 }));
      scene.add(tool);
      toolDiameterShown = d;
    }
    tool.visible = !!tip;
    if (tip) tool.position.set(...tip);
  }

  function setIssueMarkers(list) {
    disposeObject(markers);
    markers = new THREE.Group();
    const colors = { error: 0xff3b3b, cannot_verify: 0xffb224, warning: 0xf5d90a };
    const size = Math.max(1, bounds.isEmpty() ? 2 : bounds.getSize(new THREE.Vector3()).length() / 80);
    for (const m of list) {
      // Drawn on top of stock and tool so a marker inside the material stays visible.
      const s = new THREE.Mesh(
        new THREE.SphereGeometry(size, 16, 12),
        new THREE.MeshBasicMaterial({ color: colors[m.severity] || 0xff3b3b, depthTest: false, transparent: true, opacity: 0.85 }),
      );
      s.renderOrder = 10;
      s.position.set(...m.position);
      markers.add(s);
    }
    scene.add(markers);
  }

  function frameAll() {
    if (bounds.isEmpty()) return;
    const center = bounds.getCenter(new THREE.Vector3());
    const radius = Math.max(10, bounds.getSize(new THREE.Vector3()).length() / 2);
    const dist = radius / Math.sin((camera.fov * Math.PI) / 360);
    camera.position.copy(center).add(new THREE.Vector3(0.6, -1, 0.8).normalize().multiplyScalar(dist));
    camera.near = dist / 1000;
    camera.far = dist * 100;
    camera.updateProjectionMatrix();
    controls.target.copy(center);
    controls.update();
  }

  function resize() {
    const w = container.clientWidth || 1;
    const h = container.clientHeight || 1;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  const observer = new ResizeObserver(resize);
  observer.observe(container);
  resize();

  let running = true;
  renderer.setAnimationLoop(() => {
    if (running) renderer.render(scene, camera);
  });

  function dispose() {
    running = false;
    renderer.setAnimationLoop(null);
    observer.disconnect();
    for (const o of [stockGroup, pathLines, partialLine, tool, markers]) disposeObject(o);
    controls.dispose();
    renderer.dispose();
    renderer.domElement.remove();
  }

  return { setScene, setProgress, setIssueMarkers, frameAll, dispose };
}
