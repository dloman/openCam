// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// three.js implementation of the hsim Renderer interface (app/web/renderer.js). This adapter is
// the only code allowed to import three.js; the specifiers "three" and "three/addons/..." are
// resolved by the import map in app/web/index.html to the pinned copy (third_party/three).
//
// Scene graph: one group per machine link, placed at the link's translation (setPose); every
// mesh sits in its link's group in home-frame coordinates. The workpiece link's group also holds
// the toolpath, the stock snapshots and the issue markers; the spindle link's group holds one
// group per tool assembly (flutes, shank, holder).
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const kColors = {
  machine: 0x5b6470,
  spindle: 0x7d8794,
  fixture: { vise_jaw: 0x3e7cb1, vise_body: 0x2f5f8a, parallel: 0x8a6d3b, clamp: 0xb15e3e, plate: 0x6b5b95, table: 0x3d444d },
  stock: 0xb8c2cc,
  flutes: 0xe0b341,
  shank: 0xc8c8c8,
  holder: 0x6c7a89,
  highlight: 0xff2020,
  ghost: 0xaab4c0,
  marker: { error: 0xff3b3b, warning: 0xffb224, cannot_verify: 0xc39bff },
};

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

  scene.add(new THREE.HemisphereLight(0xffffff, 0x303540, 0.9));
  const sun = new THREE.DirectionalLight(0xffffff, 1.0);
  sun.position.set(1, -2, 3);
  scene.add(sun);
  const axes = new THREE.AxesHelper(30);
  scene.add(axes);

  const palette = {};
  for (const [k, hex] of Object.entries(segmentColors)) palette[k] = new THREE.Color(hex);

  let world = new THREE.Group();
  scene.add(world);
  let linkGroups = new Map(); // link name -> Group
  let pathParent = world; // workpiece link group, or world without a machine
  let bodies = []; // {name, kind, mesh}
  let toolGroups = new Map(); // tool number -> Group (children: part meshes, userData.part)
  let stockMeshes = [];
  let stockBox = null;
  let pathLines = null;
  let ghostLines = null; // V4's other swept paths and G28/G53/M06 moves (faint)
  let partialLine = null;
  let plainTool = null;
  let plainToolDiameter = 0;
  let markers = null;
  let currentTool = 0;
  let currentStock = -1;
  let highlight = new Set();
  let visible = { machine: true, path: true, stock: true, fixtures: true, tool: true };
  let workBounds = new THREE.Box3();

  function disposeTree(obj) {
    if (!obj) return;
    if (obj.parent) obj.parent.remove(obj);
    obj.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) o.material.dispose();
    });
  }

  function material(color, { opacity = 1 } = {}) {
    return new THREE.MeshStandardMaterial({
      color,
      metalness: 0.15,
      roughness: 0.7,
      transparent: opacity < 1,
      opacity,
      depthWrite: opacity >= 1,
      side: THREE.DoubleSide,
    });
  }

  // Indexed mesh -> flat-shaded mesh (each triangle its own normal: boxes and height maps).
  function meshFrom(positions, indices, mat) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    g.setIndex(new THREE.BufferAttribute(indices, 1));
    const flat = g.toNonIndexed();
    g.dispose();
    flat.computeVertexNormals();
    const m = new THREE.Mesh(flat, mat);
    m.userData.baseColor = mat.color.getHex();
    return m;
  }

  function applyVisibility() {
    for (const b of bodies) {
      b.mesh.visible = b.kind === "fixture" ? visible.fixtures : visible.machine;
    }
    stockMeshes.forEach((m, i) => (m.visible = visible.stock && i === currentStock));
    if (stockBox) stockBox.visible = visible.stock && stockMeshes.length === 0;
    if (pathLines) pathLines.visible = visible.path;
    if (ghostLines) ghostLines.visible = visible.path;
    if (partialLine) partialLine.visible = visible.path && partialLine.userData.active;
    for (const [n, g] of toolGroups) g.visible = visible.tool && n === currentTool;
    if (plainTool) plainTool.visible = visible.tool && plainTool.userData.active;
  }

  function applyHighlight() {
    const tint = (mesh, on) => {
      mesh.material.color.setHex(on ? kColors.highlight : mesh.userData.baseColor);
      mesh.material.emissive.setHex(on ? 0x550000 : 0x000000);
    };
    for (const b of bodies) tint(b.mesh, highlight.has(b.name));
    for (const g of toolGroups.values()) for (const m of g.children) tint(m, highlight.has(m.userData.part));
    for (const m of stockMeshes) tint(m, highlight.has("stock"));
  }

  function clear() {
    disposeTree(world);
    world = new THREE.Group();
    scene.add(world);
    linkGroups = new Map();
    pathParent = world;
    bodies = [];
    toolGroups = new Map();
    stockMeshes = [];
    stockBox = pathLines = ghostLines = partialLine = plainTool = markers = null;
    plainToolDiameter = 0;
    currentTool = 0;
    currentStock = -1;
    workBounds = new THREE.Box3();
  }

  function setScene({ stock, path, machine, machinePaths }) {
    clear();
    if (machine) {
      for (const l of machine.links || []) {
        const g = new THREE.Group();
        g.name = "link:" + l.name;
        world.add(g);
        linkGroups.set(l.name, g);
      }
      const groupOf = (name) => linkGroups.get(name) || world;
      pathParent = groupOf(machine.workpieceLink);
      for (const b of machine.bodies || []) {
        const color =
          b.kind === "fixture" ? kColors.fixture[b.subKind] || 0x3e7cb1 : b.kind === "spindle" ? kColors.spindle : kColors.machine;
        const mesh = meshFrom(b.positions, b.indices, material(color, { opacity: b.kind === "fixture" ? 1 : 0.85 }));
        mesh.name = b.name;
        groupOf(b.link).add(mesh);
        bodies.push({ name: b.name, kind: b.kind, mesh });
        if (b.kind === "fixture") {
          mesh.geometry.computeBoundingBox();
          workBounds.union(mesh.geometry.boundingBox);
        }
      }
      for (const [number, parts] of machine.tools || []) {
        const g = new THREE.Group();
        g.name = "tool:" + number;
        for (const p of parts) {
          const mesh = meshFrom(p.positions, p.indices, material(kColors[p.part] || 0xcccccc));
          mesh.userData.part = p.part;
          g.add(mesh);
        }
        g.visible = false;
        groupOf(machine.spindleLink).add(g);
        toolGroups.set(number, g);
      }
      for (const s of machine.stocks || []) {
        const mesh = meshFrom(s.positions, s.indices, material(kColors.stock, { opacity: 0.9 }));
        mesh.visible = false;
        pathParent.add(mesh);
        stockMeshes.push(mesh);
      }
      if (stockMeshes.length) {
        stockMeshes[0].geometry.computeBoundingBox();
        workBounds.union(stockMeshes[0].geometry.boundingBox);
      }
    }
    if (!stockMeshes.length && stock) {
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
      stockBox = new THREE.Group();
      stockBox.add(mesh, edges);
      stockBox.position.copy(center);
      pathParent.add(stockBox);
      workBounds.expandByPoint(min).expandByPoint(max);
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
      pathParent.add(pathLines);
      if (!path.bounds.empty) {
        workBounds.expandByPoint(new THREE.Vector3(...path.bounds.min)).expandByPoint(new THREE.Vector3(...path.bounds.max));
      }
    }
    if (machinePaths && machinePaths.count > 0) {
      // Faint: G28 / G53 / M06 moves in the rapid colour, alternate swept paths (dog-leg, Z first)
      // in grey. Drawn up to the playback time (setProgress machinePathCount).
      const geom = new THREE.BufferGeometry();
      geom.setAttribute("position", new THREE.BufferAttribute(machinePaths.positions, 3));
      const colors = new Float32Array(machinePaths.count * 6);
      const rapid = palette[0] || new THREE.Color(0xe5484d);
      const alt = new THREE.Color(kColors.ghost);
      for (let s = 0; s < machinePaths.count; ++s) {
        const c = machinePaths.kind[s] === 3 ? alt : rapid;
        for (let v = 0; v < 2; ++v) {
          colors[s * 6 + v * 3] = c.r;
          colors[s * 6 + v * 3 + 1] = c.g;
          colors[s * 6 + v * 3 + 2] = c.b;
        }
      }
      geom.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      geom.setDrawRange(0, 0);
      ghostLines = new THREE.LineSegments(
        geom,
        new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.45, depthWrite: false }),
      );
      ghostLines.frustumCulled = false;
      pathParent.add(ghostLines);
    }
    const pg = new THREE.BufferGeometry();
    pg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
    partialLine = new THREE.Line(pg, new THREE.LineBasicMaterial({ color: 0xffffff }));
    partialLine.userData.active = false;
    partialLine.frustumCulled = false;
    pathParent.add(partialLine);
    markers = new THREE.Group();
    pathParent.add(markers);
    applyVisibility();
    applyHighlight();
  }

  function setPose({ linkOffsets, tool, stockIndex }) {
    if (linkOffsets) for (const [name, off] of linkOffsets) linkGroups.get(name)?.position.set(off[0], off[1], off[2]);
    if (Number.isInteger(tool)) currentTool = tool;
    if (Number.isInteger(stockIndex)) currentStock = Math.min(stockIndex, stockMeshes.length - 1);
    applyVisibility();
  }

  function setProgress({ segments, partial, tool: tip, toolDiameter, machinePathCount = 0 }) {
    if (pathLines) pathLines.geometry.setDrawRange(0, segments * 2);
    if (ghostLines) ghostLines.geometry.setDrawRange(0, machinePathCount * 2);
    if (partialLine) {
      partialLine.userData.active = !!partial;
      if (partial) {
        const a = partialLine.geometry.attributes.position;
        a.setXYZ(0, ...partial.from);
        a.setXYZ(1, ...partial.to);
        a.needsUpdate = true;
      }
    }
    // Without tool assemblies (no machine), the tip is a plain cylinder.
    if (toolGroups.size === 0) {
      const d = toolDiameter > 0 ? toolDiameter : 6;
      if (!plainTool || d !== plainToolDiameter) {
        disposeTree(plainTool);
        const len = Math.max(20, d * 3);
        const g = new THREE.CylinderGeometry(d / 2, d / 2, len, 32);
        g.rotateX(Math.PI / 2);
        g.translate(0, 0, len / 2);
        plainTool = new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: kColors.flutes }));
        pathParent.add(plainTool);
        plainToolDiameter = d;
      }
      plainTool.userData.active = !!tip;
      if (tip) plainTool.position.set(...tip);
    }
    applyVisibility();
  }

  function setIssueMarkers(list) {
    if (!markers) return;
    for (const c of [...markers.children]) disposeTree(c);
    const size = Math.max(1.5, workBounds.isEmpty() ? 2 : workBounds.getSize(new THREE.Vector3()).length() / 90);
    for (const m of list) {
      // Drawn on top of everything so a marker inside material or a body stays visible.
      const color = m.nearMiss ? kColors.marker.warning : kColors.marker[m.severity] || kColors.marker.error;
      const s = new THREE.Mesh(
        new THREE.SphereGeometry(m.selected ? size * 1.6 : size, 16, 12),
        new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: m.selected ? 1 : 0.8 }),
      );
      s.renderOrder = 10;
      s.position.set(...m.position);
      markers.add(s);
      if (m.selected) {
        const ring = new THREE.Mesh(
          new THREE.TorusGeometry(size * 2.4, size * 0.25, 8, 32),
          new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false, transparent: true }),
        );
        ring.renderOrder = 11;
        ring.position.set(...m.position);
        markers.add(ring);
      }
    }
  }

  function setHighlight(names) {
    highlight = new Set(names || []);
    applyHighlight();
  }

  function setVisibility(flags) {
    visible = { ...visible, ...flags };
    applyVisibility();
  }

  function frameAll() {
    scene.updateMatrixWorld(true);
    let box = new THREE.Box3();
    if (!workBounds.isEmpty()) box = workBounds.clone().applyMatrix4(pathParent.matrixWorld);
    else box.setFromObject(world);
    if (box.isEmpty()) return;
    const center = box.getCenter(new THREE.Vector3());
    const radius = Math.max(10, box.getSize(new THREE.Vector3()).length() / 2);
    const dist = (radius / Math.sin((camera.fov * Math.PI) / 360)) * 1.1;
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
    disposeTree(world);
    controls.dispose();
    renderer.dispose();
    renderer.domElement.remove();
  }

  return { setScene, setPose, setProgress, setIssueMarkers, setHighlight, setVisibility, frameAll, dispose };
}
