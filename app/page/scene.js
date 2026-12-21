// The 3D view: the neighbourhood, the drone, its path, and what its camera sees.
// Directions are PX4's, as in the Python code: x = north, y = east, z = down.

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const DRONE_SCALE = 6; // the real drone is so small that you would not see it
const SKY = 0xc9d8de;

export class Scene {
  constructor(box, world) {
    this.box = box;
    this.size = world.size;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    box.append(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(SKY);
    const sky = new THREE.HemisphereLight(0xffffff, 0x8a8f80, 1.6);
    sky.position.set(0, 0, -1); // the sky is up
    this.scene.add(sky);
    const sun = new THREE.DirectionalLight(0xffffff, 1.8);
    sun.position.set(-45, -55, -70); // south-west and up, like the sun that painted the world
    this.scene.add(sun);

    this.camera = new THREE.PerspectiveCamera(45, 1, 0.5, 1500);
    this.camera.up.set(0, 0, -1); // up is negative z
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.maxPolarAngle = Math.PI * 0.48; // never look from under the ground
    this.controls.enableDamping = true;
    this.lookAtTown();

    this.addLand(world);
    this.addDrone();
    this.addLines();

    new ResizeObserver(() => this.resize()).observe(box);
    this.resize();
  }

  addLand({ count, cell, heights, houses }) {
    const picture = new THREE.TextureLoader().load("/pictures/world");
    picture.colorSpace = THREE.SRGBColorSpace;
    picture.anisotropy = this.renderer.capabilities.getMaxAnisotropy();
    const seen = new THREE.MeshBasicMaterial({ map: picture }); // the sun is already in the picture

    const land = heights.map((height, i) => [Math.floor(i / count) * cell, (i % count) * cell, -height]);
    this.scene.add(new THREE.Mesh(this.cloth(land, count), seen));
    for (const rows of houses) {
      this.scene.add(new THREE.Mesh(this.cloth(rows.flat(), rows.length), seen));
      this.addWalls(rows);
    }
  }

  // A surface through a grid of points, colored like the same place on the picture of the world.
  cloth(points, count) {
    const places = points.flatMap(([x, y]) => [y / this.size, x / this.size]); // east is across the picture
    const corners = [];
    for (let i = 0; i < points.length - count; i++) {
      if ((i + 1) % count) corners.push(i, i + 1, i + count + 1, i, i + count + 1, i + count);
    }
    const shape = new THREE.BufferGeometry();
    shape.setAttribute("position", new THREE.Float32BufferAttribute(points.flat(), 3));
    shape.setAttribute("uv", new THREE.Float32BufferAttribute(places, 2));
    shape.setIndex(corners);
    return shape;
  }

  // Walls from the edge of the roof straight down, with windows.
  addWalls(rows) {
    const last = rows.length - 1;
    const sides = [rows[0], rows.map((row) => row[last]), [...rows[last]].reverse(), rows.map((row) => row[0]).reverse()];
    const eaves = Math.max(...sides.flat().map((point) => point[2])); // the lowest point of the roof
    const triangles = [];
    const addPiece = (target, [ax, ay, atop], [bx, by, btop], bottom) => {
      target.push(ax, ay, bottom, bx, by, bottom, bx, by, btop, ax, ay, bottom, bx, by, btop, ax, ay, atop);
    };
    const panes = [];
    for (const side of sides) {
      for (let i = 0; i < last; i++) addPiece(triangles, side[i], side[i + 1], 2); // down into the water
      const [start, end] = [side[0], side[last]];
      const length = Math.hypot(end[0] - start[0], end[1] - start[1]);
      const [dx, dy] = [(end[0] - start[0]) / length, (end[1] - start[1]) / length];
      for (const middle of [length * 0.27, length * 0.73]) {
        const at = (way) => [start[0] + dx * way - dy * 0.04, start[1] + dy * way + dx * 0.04, eaves + 0.6];
        addPiece(panes, at(middle - 0.7), at(middle + 0.7), eaves + 1.8);
      }
    }
    for (const [target, color] of [[triangles, 0xd9d0bd], [panes, 0x3b4a52]]) {
      const shape = new THREE.BufferGeometry();
      shape.setAttribute("position", new THREE.Float32BufferAttribute(target, 3));
      shape.computeVertexNormals();
      this.scene.add(new THREE.Mesh(shape, new THREE.MeshLambertMaterial({ color, side: THREE.DoubleSide })));
    }
  }

  addDrone() {
    this.drone = new THREE.Group();
    this.drone.matrixAutoUpdate = false;
    const dark = new THREE.MeshLambertMaterial({ color: 0x23292c });
    const orange = new THREE.MeshLambertMaterial({ color: 0xf26b21 });
    const blade = new THREE.MeshBasicMaterial({ color: 0x23292c, transparent: true, opacity: 0.35, side: THREE.DoubleSide });

    const add = (shape, material, x, y, z) => {
      const part = new THREE.Mesh(shape, material);
      part.position.set(x, y, z);
      this.drone.add(part);
      return part;
    };
    add(new THREE.BoxGeometry(0.16, 0.1, 0.06), dark, 0, 0, 0);
    add(new THREE.BoxGeometry(0.05, 0.1, 0.062), orange, 0.08, 0, 0); // the nose
    for (const turn of [Math.PI / 4, -Math.PI / 4]) {
      add(new THREE.BoxGeometry(0.4, 0.018, 0.018), dark, 0, 0, 0).rotation.z = turn;
    }
    for (const [x, y] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) {
      add(new THREE.CircleGeometry(0.1, 32), blade, x * 0.141, y * 0.141, -0.035); // above the body
    }
    this.scene.add(this.drone);
    this.moveDrone([0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
  }

  addLines() {
    const line = (kind, color, opacity) => {
      const material = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
      const drawn = new kind(new THREE.BufferGeometry(), material);
      drawn.frustumCulled = false;
      this.scene.add(drawn);
      return drawn;
    };
    this.route = line(THREE.Line, 0xffffff, 0.75);
    this.path = line(THREE.Line, 0xffd21f, 1);
    this.view = line(THREE.LineSegments, 0xf26b21, 0.9);
    this.clearPath();
  }

  showRoute(places) {
    this.route.visible = places.length > 0;
    this.route.geometry.dispose();
    this.route.geometry = new THREE.BufferGeometry();
    this.route.geometry.setAttribute("position", new THREE.Float32BufferAttribute(places.flat(), 3));
  }

  clearPath() {
    this.pathPoints = new Float32Array(3 * 40000);
    this.pathLength = 0;
    this.path.geometry.dispose();
    this.path.geometry = new THREE.BufferGeometry();
    this.path.geometry.setAttribute("position", new THREE.BufferAttribute(this.pathPoints, 3));
    this.path.geometry.setDrawRange(0, 0);
    this.view.visible = false;
  }

  moveDrone(position, rotation) {
    const [x, y, z] = position;
    const [a, b, c] = rotation;
    this.drone.matrix
      .set(a[0], a[1], a[2], x, b[0], b[1], b[2], y, c[0], c[1], c[2], z, 0, 0, 0, 1)
      .scale(new THREE.Vector3(DRONE_SCALE, DRONE_SCALE, DRONE_SCALE));
  }

  showFrame(frame) {
    this.moveDrone(frame.position, frame.rotation);
    if (this.pathLength * 3 < this.pathPoints.length) {
      this.pathPoints.set(frame.position, this.pathLength * 3);
      this.pathLength += 1;
      this.path.geometry.attributes.position.needsUpdate = true;
      this.path.geometry.setDrawRange(0, this.pathLength);
    }
    const points = [];
    frame.corners.forEach((corner, i) => {
      points.push(frame.position, corner, corner, frame.corners[(i + 1) % 4]);
    });
    const raised = points.flatMap(([x, y, z]) => [x, y, z - 0.15]); // just above the ground, so that you can see it
    this.view.geometry.setAttribute("position", new THREE.Float32BufferAttribute(raised, 3));
    this.view.visible = true;
  }

  lookAtTown() {
    this.controls.target.set(this.size * 0.45, this.size / 2, 0);
    this.camera.position.set(-this.size * 0.55, this.size * 0.5, -this.size * 0.6);
  }

  // From behind the place where the drone starts, with the town in the background.
  lookAtStart() {
    this.controls.target.set(0, 0, 0);
    this.camera.position.set(-80, -65, -65);
  }

  // Move the view along with the drone, smoothly, and look a bit below it so that the ground stays visible.
  follow([x, y, z], seconds) {
    const way = new THREE.Vector3(x, y, z * 0.6).sub(this.controls.target).multiplyScalar(1 - Math.exp(-3 * seconds));
    this.controls.target.add(way);
    this.camera.position.add(way);
  }

  resize() {
    const { clientWidth: width, clientHeight: height } = this.box;
    if (!width || !height) return;
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  draw() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
