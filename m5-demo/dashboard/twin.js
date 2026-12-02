// 3D twin (M5 S3, promise P1): M1's URDF (generated from geometry.yaml) posed by the 18 commanded joint angles,
// body roll / pitch / yaw and the body height implied by the feet. Plus the seven ToF rays from the yaml poses.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

export class Twin {
  constructor(el, urdfUrl) {
    this.el = el;
    this.robot = null;
    this.showYaw = true;
    this.showTof = true;
    this.sensors = [];
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setClearColor(0x0b0e13);
    el.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.005, 20);
    this.camera.position.set(0.2, 0.15, 0.22);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 0.05, 0);  // view only
    this.controls.enableDamping = true;
    this.scene.add(new THREE.HemisphereLight(0xdde6ff, 0x202530, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 2.0);
    sun.position.set(0.6, 1.2, 0.4);
    this.scene.add(sun);
    const grid = new THREE.GridHelper(1.0, 20, 0x3a4458, 0x232a36);
    this.scene.add(grid);
    const axes = new THREE.AxesHelper(0.05);
    axes.position.y = 0.0005;
    this.scene.add(axes);
    // URDF is z-up, three.js is y-up
    this.world = new THREE.Group();
    this.world.rotation.x = -Math.PI / 2;
    this.scene.add(this.world);
    this.body = new THREE.Group();   // pose from telemetry
    this.world.add(this.body);
    this.rays = new THREE.Group();
    this.body.add(this.rays);
    const loader = new URDFLoader();
    loader.load(urdfUrl, robot => {
      this.robot = robot;
      robot.traverse(o => { if (o.isMesh) { o.castShadow = false; } });
      this.body.add(robot);
      if (this.standingHeight) this.body.position.z = this.standingHeight;
      this.onLoad && this.onLoad(robot);
    }, undefined, err => { this.error = String(err); this.onError && this.onError(err); });
    new ResizeObserver(() => this.resize()).observe(el);
    this.resize();
    const loop = () => { this.animate(); this.controls.update(); this.renderer.render(this.scene, this.camera); requestAnimationFrame(loop); };
    loop();
  }

  animate() {
    const g = this.glide;
    if (!g || !this.robot) return;
    const a = Math.min(1, (performance.now() - g.start) / g.dur);
    const v = g.to.map((x, i) => g.from[i] + (x - g.from[i]) * a);
    this.shown = v;
    const n = g.names.length;
    for (let i = 0; i < n; i++) this.robot.setJointValue(g.names[i], v[i]);
    this.body.position.z = v[n];
    this.body.rotation.set(v[n + 1], v[n + 2], v[n + 3], 'ZYX');
  }

  resize() {
    const w = this.el.clientWidth || 400, h = this.el.clientHeight || 300;
    this.renderer.setSize(w, h, false);
    this.renderer.domElement.style.width = '100%';
    this.renderer.domElement.style.height = '100%';
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  setSensors(units) {
    this.sensors = units.map(u => {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x3fc4cf, transparent: true, opacity: 0.8 }));
      this.rays.add(line);
      return { ...u, line };
    });
  }

  // Telemetry reaches the page at about 25 Hz and not evenly spaced; the screen draws at 60 Hz. Jumping to each pose
  // looks jerky, so the twin glides from the pose on screen to the newest reported pose over one packet interval
  // (about 40 ms of extra delay). It still only shows poses the robot reported (protocol rule 7).
  update(t, jointNames) {
    if (!this.robot) return;
    const now = performance.now();
    if (this.tLast) this.gap = Math.min(100, 0.8 * (this.gap || 40) + 0.2 * (now - this.tLast));
    this.tLast = now;
    let minZ = 0;
    for (let i = 0; i < 6; i++) minZ = Math.min(minZ, t.foot_pos[3 * i + 2]);
    const to = [...t.q_cmd.slice(0, jointNames.length), -minZ, t.roll, t.pitch, this.showYaw ? t.yaw : 0];
    const from = this.shown || to;
    // yaw is an angle: go the short way round
    const n = to.length - 1, dy = Math.atan2(Math.sin(to[n] - from[n]), Math.cos(to[n] - from[n]));
    to[n] = from[n] + dy;
    this.glide = { from: from.slice(), to, start: now, dur: this.gap || 40, names: jointNames };
    this.rays.visible = this.showTof;
    for (let i = 0; i < this.sensors.length; i++) {
      const s = this.sensors[i], d = t.tof_mm[i];
      const len = d == null ? 0.05 : d / 1000;
      const p = s.line.geometry.attributes.position;
      p.setXYZ(0, s.pos[0], s.pos[1], s.pos[2]);
      p.setXYZ(1, s.pos[0] + s.dir[0] * len, s.pos[1] + s.dir[1] * len, s.pos[2] + s.dir[2] * len);
      p.needsUpdate = true;
      s.line.material.color.set(d == null ? 0x555c66 : d < 150 ? 0xe5484d : 0x3fc4cf);
    }
  }
}
