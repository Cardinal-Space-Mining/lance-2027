// The ground as perception knows it, the robot on it, its route and what it thinks
// of the way, in 3D. Camera: the D-pad, or the mouse. L: the next layer.

import * as THREE from '../../vendor/three/three.module.js';
import { Arena } from './arena.js';
import { ChaseCamera, VIEWS } from './camera.js';
import { outlineOf, Ribbon } from './models.js';
import { Robot } from './robot.js';
import { Surface } from './surface.js';
import { LAYERS } from './surface_material.js';
import { now } from './history.js';

// The ground and the robot's place are those of mission control's own perception,
// which sees more. What the robot plans on is the robot's. On one computer both are
// the same
const OWN = '/station/perception',
    ROBOTS = '/perception';
const TRUTH = '/sim/truth/pose';

const NEXT_CAMERA = 1,
    RESET_CAMERA = 2;
const VIEW_STEP_S = 0.05; // between two /station/view
const FRAME_S = 1 / 30;
const CUT_M = 0.5; // what stands this much over the robot's tracks ends there
const WALL_M = 0.12; // of ground along the walls that isn't drawn: it is half wall
const POSES_KEPT = 40; // two seconds: the robot's come later, over the radio
const TEAL = 0x3fc8b4,
    RED = 0xff5a4d;

const UP = new THREE.Vector3(0, 0, 1);
const SUN = new THREE.Vector3(-5.9, 6, 5.5);

const vectorOf = ({ x, y, z }) => new THREE.Vector3(x, y, z);
const turnOf = ({ x, y, z, w }) => new THREE.Quaternion(x, y, z, w);
const matrixOf = ({ position, orientation }) =>
    new THREE.Matrix4().compose(
        vectorOf(position),
        turnOf(orientation),
        new THREE.Vector3(1, 1, 1),
    );
const keyOf = ({ sec, nanosec }) => `${sec}.${nanosec}`;
const headingOf = (turn) => {
    const ahead = new THREE.Vector3(1, 0, 0).applyQuaternion(turn);
    return Math.atan2(ahead.y, ahead.x);
};

// What the light is, and everything that stands in it. The scene's frame is the
// arena's. Each odometry's is in it, where the boards said, and until then on it.
class World {
    constructor(element, config) {
        THREE.Object3D.DEFAULT_UP.copy(UP);
        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x0e1113);
        this.scene.add(new THREE.HemisphereLight(0xbfd0e6, 0x4a4036, 1.1));
        this.addSun();

        this.arena = new Arena(this.scene, config);
        this.odom = new THREE.Group();
        this.ownPoses = new Map(); // by the scan's stamp
        this.robotsOdom = new THREE.Group();
        this.robotsOdom.matrixAutoUpdate = false;
        this.scene.add(this.odom, this.robotsOdom);
        this.surface = new Surface(this.odom);
        this.robot = new Robot(this.odom, config);

        const outline = outlineOf(config.robots[config.robot], 0.05);
        this.route = new Ribbon(this.robotsOdom, TEAL, 0.05, 0.85);
        this.goal = new Ribbon(this.robotsOdom, TEAL, 0.03, 0.6);
        this.goal.follow(outline);
        this.goal.mesh.visible = false;
        this.truth = new Ribbon(this.scene, RED, 0.03);
        this.truth.follow(outline);
        this.truth.mesh.visible = false;

        this.camera = new THREE.PerspectiveCamera(55, 1, 0.05, 60);
        this.chase = new ChaseCamera(
            this.camera,
            element,
            config.arenas[config.arena].whole,
        );
        this.whole = config.arenas[config.arena].whole;
        this.isAligned = false;
    }

    addSun() {
        this.sun = new THREE.DirectionalLight(0xfff2dd, 3.4);
        this.sun.castShadow = true;
        Object.assign(this.sun.shadow.camera, {
            left: -5,
            right: 5,
            top: 5,
            bottom: -5,
            near: 1,
            far: 18,
        });
        this.sun.shadow.mapSize.set(2048, 2048);
        this.sun.shadow.bias = -0.0006;
        this.sun.shadow.normalBias = 0.01;
        this.scene.add(this.sun, this.sun.target);
    }

    takePose(message) {
        this.robot.takePose(message.odom_from_base);

        this.remember(message);

        const before = headingOf(this.odom.quaternion);
        const { translation, rotation } = message.map_from_odom;
        this.odom.position.copy(vectorOf(translation));
        this.odom.quaternion.copy(turnOf(rotation));
        this.odom.updateMatrix();
        this.odom.updateMatrixWorld();

        const isAligned = Boolean(message.is_aligned); // 0 or 1 in the message
        if (isAligned === this.isAligned) return;

        this.isAligned = isAligned;
        this.arena.group.visible = isAligned;
        this.chase.isInArena = isAligned;
        this.chase.reframe(headingOf(this.odom.quaternion) - before);

        const edge = this.surface.uniforms.arena.value;
        edge.set(0, 0, 0, 0);
        if (isAligned) {
            const [x0, y0, x1, y1] = this.whole;
            edge.set(x0 + WALL_M, y0 + WALL_M, x1 - WALL_M, y1 - WALL_M);
        }
    }

    // Both perceptions have placed the same scan: that tells how their odometries
    // lie to each other, also before the boards were seen
    takeRobotsPose({ header, odom_from_base: pose }) {
        const own = this.ownPoses.get(keyOf(header.stamp));
        if (!own) return;

        const hereFromRobots = own
            .clone()
            .multiply(matrixOf(pose).invert());
        this.robotsOdom.matrix.copy(this.odom.matrix).multiply(hereFromRobots);
        this.robotsOdom.updateMatrixWorld(true);

        // Seen from above: only x and y
        const from = hereFromRobots.clone().invert().elements;
        this.surface.uniforms.planFromHere.value.set(
            ...[from[0], from[4], from[12]],
            ...[from[1], from[5], from[13]],
            ...[0, 0, 1],
        );
    }

    remember({ header, odom_from_base: pose }) {
        const { ownPoses } = this;
        ownPoses.set(keyOf(header.stamp), matrixOf(pose));
        if (ownPoses.size > POSES_KEPT)
            ownPoses.delete(ownPoses.keys().next().value);
    }

    takeRoute({ path }) {
        const heightAt = (x, y) => {
            const place = new THREE.Vector3(x, y, 0);
            this.robotsOdom.localToWorld(place);
            place.z = this.groundUnder(place);
            return place.z === place.z
                ? this.robotsOdom.worldToLocal(place).z
                : 0;
        };
        const places = path.map(({ x_m: x, y_m: y }) => [
            x,
            y,
            heightAt(x, y) + 0.03,
        ]);
        this.route.follow(places);

        const goal = path.at(-1);
        this.goal.mesh.visible = path.length > 1;
        if (!goal) return;
        this.goal.mesh.position.set(...places.at(-1));
        this.goal.mesh.rotation.z = goal.heading_rad;
    }

    takeTruth({ odom_from_base: pose }) {
        this.truth.mesh.visible = this.isAligned;
        this.truth.mesh.position.copy(vectorOf(pose.position));
        this.truth.mesh.quaternion.copy(turnOf(pose.orientation));
    }

    update(seconds, control) {
        this.robot.update(control);
        this.robot.group.updateMatrixWorld();
        const place = new THREE.Vector3();
        const turn = new THREE.Quaternion();
        this.robot.group.getWorldPosition(place);
        this.robot.group.getWorldQuaternion(turn);

        this.surface.uniforms.now.value = now();
        this.surface.uniforms.top.value = place.z + CUT_M;
        this.sun.target.position.copy(place).multiplyScalar(2).round();
        this.sun.target.position.multiplyScalar(0.5);
        this.sun.position.copy(this.sun.target.position).add(SUN);

        if (this.robot.group.visible)
            this.chase.update(seconds, place, headingOf(turn), (at) =>
                this.groundUnder(at),
            );
    }

    // A place in the scene: the ground's height there, in the scene
    groundUnder(place) {
        const at = this.odom.worldToLocal(place.clone());
        at.z = this.surface.heightAt(at.x, at.y);
        return at.z === at.z ? this.odom.localToWorld(at).z : NaN;
    }
}

function makeRenderer(element) {
    const renderer = new THREE.WebGLRenderer({
        antialias: true,
        powerPreference: 'high-performance',
    });
    renderer.setPixelRatio(1);
    renderer.shadowMap.enabled = true;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.15;
    element.prepend(renderer.domElement);
    return renderer;
}

export function reality(element, config, telemetry) {
    element.innerHTML = '<div class="layers"></div><div class="note"></div>';
    const note = element.querySelector('.note');
    const renderer = makeRenderer(element);
    const world = new World(renderer.domElement, config);

    const source = () =>
        [OWN, ROBOTS].find((name) => telemetry.ageOf(`${name}/pose`) < 1);
    for (const name of [OWN, ROBOTS]) {
        telemetry.follow(`${name}/surface`, (m) => world.surface.take(m));
        telemetry.follow(`${name}/pose`, (m) => {
            if (name === source()) world.takePose(m);
            if (name === ROBOTS) world.takeRobotsPose(m);
        });
    }
    telemetry.follow(`${ROBOTS}/terrain`, (m) => world.surface.cover(m));
    telemetry.follow('/motors/states', (m) => world.robot.takeMotors(m));
    telemetry.follow('/autonomy/state', (m) => world.takeRoute(m));
    telemetry.follow('/control/state');
    telemetry.follow(TRUTH, (m) => world.takeTruth(m));
    telemetry.follow('/station/view', (view) => {
        world.chase.obey(view, VIEW_STEP_S);
        if (view.action === NEXT_CAMERA) world.chase.choose(world.chase.view + 1);
        if (view.action === RESET_CAMERA) world.chase.choose(world.chase.view);
    });

    const buttons = LAYERS.map((name, index) => {
        const button = document.createElement('button');
        button.textContent = name;
        button.onclick = () => choose(index);
        element.querySelector('.layers').append(button);
        return button;
    });
    const choose = (index) => {
        const layer = index % LAYERS.length;
        world.surface.uniforms.layer.value = layer;
        buttons.forEach((b, i) => b.setAttribute('aria-pressed', i === layer));
    };
    choose(0);
    addEventListener('keydown', (event) => {
        if (event.key === 'l') choose(world.surface.uniforms.layer.value + 1);
        if (event.key === 'c') world.chase.choose(world.chase.view + 1);
    });

    let drawnAt = now();
    renderer.setAnimationLoop(() => {
        const seconds = now() - drawnAt;
        if (seconds < FRAME_S - 0.004) return;
        drawnAt = now();

        const { clientWidth: width, clientHeight: height } = element;
        const size = renderer.getSize(new THREE.Vector2());
        if (size.x !== width || size.y !== height) {
            renderer.setSize(width, height);
            world.camera.aspect = width / height;
            world.camera.updateProjectionMatrix();
        }

        world.surface.refresh();
        world.update(Math.min(seconds, 0.1), telemetry.get('/control/state'));
        renderer.render(world.scene, world.camera);
    });

    return () => {
        const pose = source() && telemetry.get(`${source()}/pose`);
        note.textContent = !pose
            ? 'Waiting for perception'
            : pose.is_aligned
              ? VIEWS[world.chase.view]
              : `${VIEWS[world.chase.view]}. Not in the arena yet: the boards weren't seen`;
    };
}
